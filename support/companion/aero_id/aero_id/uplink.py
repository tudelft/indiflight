"""Return path: send a fit to the flight controller on the RX line of the blackbox UART.

Wire format: src/main/flight/ext_model.h (keep in sync). In short:

  packet  0xA5 | seq u8 | len u16 (| 0x4000) | payload | crc16      (CRC16 CCITT-FALSE over seq, len, payload)
  payload 'M' | version u8 | layout u16 | fit_id u16 | chunk u8 | nchunks u8 | data (<= 104 bytes)
  block   nparams u16 | float32[nparams] | flags u16 | crc16

The FC acks in the log: ext_model_id is the fit_id it handled last, ext_model_status its extModelStatus_e
(2 valid, 3 applied, >= 16 rejected). The Uplink resends a block until that ack shows up in the stream.

The serial device is opened for writing only, without touching its settings: bbstream_cli has it open for
reading and has set the baud rate. Packets are paced (one per `interval_s`), because the FC's UART RX
buffer holds 128 bytes and is drained at 100 Hz.
"""

import os
import struct
import threading
import time

import numpy as np

from .model import AERO_NAMES

SYNC = 0xA5
PKT_FLAG = 0x4000
PAYLOAD_MAX = 112
CHUNK_HEADER = 8
CHUNK_DATA = PAYLOAD_MAX - CHUNK_HEADER
MAGIC = ord("M")
VERSION = 1
LAYOUT = 3

FLAG_WIND = 1 << 0
FLAG_FINAL = 1 << 1

# layout 3, the order of extModelParam_e: layout 1 (28 values) with the Phi couplings Cyu, Czv (Phi 0,1 and 1,2)
# appended (layout 2), then the elevon prop-wash terms My_w2d_*, Mz_w2d_* (layout 3; with Ce_m, Ce_n they give
# INDI's elevon freestream/prop-wash ratio, extModelElevonRatios() in ext_model.c). The FC turns Phi about body z so that Cyu vanishes (pos_att_df.c, dfLiftFrame())
PHI_LAYOUT1 = ["Cxu", "Czu", "Cyv", "Czw", "Cmu", "Clv", "Cnv", "Cmw", "Clp", "Cnp", "Cmq", "Cnr"]
PARAMS = (["phi"] + PHI_LAYOUT1 + ["Ce_m", "Ce_n", "d0_0", "d0_1", "Fx_w2_0", "Fx_w2_1", "Fz_w2_0", "Fz_w2_1",
           "mass", "Ixx", "Iyy", "Izz", "wind_n", "wind_e", "wind_d", "Cyu", "Czv",
           "My_w2d_0", "My_w2d_1", "Mz_w2d_0", "Mz_w2d_1"])
ELEVON_W2D = ["My_w2d_0", "My_w2d_1", "Mz_w2d_0", "Mz_w2d_1"]
N_PARAMS = len(PARAMS)  # 34
BLOCK_SIZE = 2 + 4 * N_PARAMS + 2 + 2

STATUS = {0: "none", 1: "receiving", 2: "valid", 3: "applied", 16: "rejected: CRC", 17: "rejected: format",
          18: "rejected: out of range"}
STATUS_ACCEPTED = (2, 3)


def crc16_ccitt_false(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def params_from_result(res):
    """Layout 2 values (dict name -> float) from a model.FitResult. Raises ValueError if one is not finite."""
    aero = dict(zip(AERO_NAMES, res.theta_aero))
    act = dict(zip(res.act_names, res.theta_act))
    wind = res.wind if (res.wind is not None and np.all(np.isfinite(res.wind))) else [0., 0., 0.]
    p = {"phi": res.phi}
    p.update({n: aero[n] for n in PHI_LAYOUT1 + ["Cyu", "Czv"]})
    # elevon freestream terms that were not fitted (no excitation, or switched off) are sent as 0
    p["Ce_m"] = aero["Ce_m"] if np.isfinite(aero["Ce_m"]) else 0.
    p["Ce_n"] = aero["Ce_n"] if np.isfinite(aero["Ce_n"]) else 0.
    p["d0_0"], p["d0_1"] = res.d0
    for n in ("Fx_w2_0", "Fx_w2_1", "Fz_w2_0", "Fz_w2_1"):
        p[n] = act.get(n, np.nan)
    p["mass"] = res.mass
    p["Ixx"], p["Iyy"], p["Izz"] = res.inertia
    p["wind_n"], p["wind_e"], p["wind_d"] = wind
    # elevon prop-wash terms that were not fitted are sent as 0: the FC then keeps indi_tails_freestream
    for n in ELEVON_W2D:
        v = act.get(n, np.nan)
        p[n] = v if np.isfinite(v) else 0.
    bad = [n for n in PARAMS if not np.isfinite(p[n])]
    if bad:
        raise ValueError(f"not finite: {bad}")
    return p


def result_from_json(rec):
    """A fit as written to the --out JSONL, in the form params_from_result() takes."""
    from types import SimpleNamespace
    nan = float("nan")
    num = lambda v: nan if v is None else float(v)
    act = rec["actuation"]
    return SimpleNamespace(theta_aero=np.array([num(rec["aero"][n]) for n in AERO_NAMES]), phi=num(rec["phi"]),
                           d0=tuple(rec["d0"]), act_names=list(act), theta_act=np.array([num(v) for v in act.values()]),
                           mass=rec["mass"], inertia=tuple(rec["inertia"]),
                           wind=None if rec.get("wind") is None else [num(v) for v in rec["wind"]])


def encode_block(params, flags=0):
    """Layout 2 block bytes from a dict of PARAMS."""
    body = struct.pack("<H", N_PARAMS) + struct.pack(f"<{N_PARAMS}f", *[float(params[n]) for n in PARAMS])
    body += struct.pack("<H", flags)
    return body + struct.pack("<H", crc16_ccitt_false(body))


def encode_packet(seq, payload):
    body = bytes([seq & 0xFF]) + struct.pack("<H", len(payload) | PKT_FLAG) + bytes(payload)
    return bytes([SYNC]) + body + struct.pack("<H", crc16_ccitt_false(body))


def block_packets(block, fit_id, seq0=0):
    """The packets that carry one block, one chunk each."""
    chunks = [block[i:i + CHUNK_DATA] for i in range(0, len(block), CHUNK_DATA)]
    out = []
    for k, data in enumerate(chunks):
        payload = struct.pack("<BBHHBB", MAGIC, VERSION, LAYOUT, fit_id, k, len(chunks)) + data
        out.append(encode_packet(seq0 + k, payload))
    return out


class Uplink:
    """Sends fits to the FC and resends each until the log acks it.

    write: a function taking bytes (e.g. Uplink.open_tty(path)), or None to only encode (dry run).
    The newest fit replaces an unacked older one.
    """

    def __init__(self, write, interval_s=0.02, retry_s=0.5, give_up_s=30., log=print):
        self.write = write
        self.interval_s = interval_s
        self.retry_s = retry_s
        self.give_up_s = give_up_s
        self.log = log
        self.next_id = 1
        self.seq = 0
        self.pending = None     # dict(fit_id, packets, t_first, t_last, sends)
        self.acked = None       # (fit_id, status) of the last ack seen
        self.history = []       # (fit_id, outcome)
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = False
        self._thread = threading.Thread(target=self._run, name="uplink", daemon=True)
        self._thread.start()

    @staticmethod
    def open_tty(path):
        """Write-only, no settings changed (bbstream_cli owns the port settings)."""
        fd = os.open(path, os.O_WRONLY | os.O_NOCTTY)

        def write(data):
            view = memoryview(data)
            while view:
                n = os.write(fd, view)
                view = view[n:]
        return write

    def send(self, res, final=True):
        """Queue a fit (model.FitResult). Returns its fit_id, or None if it cannot be sent."""
        try:
            params = params_from_result(res)
        except ValueError as e:
            self.log(f"uplink: fit not sent, {e}")
            return None
        flags = (FLAG_WIND if res.wind is not None and np.all(np.isfinite(res.wind)) else 0) | (FLAG_FINAL if final else 0)
        with self._lock:
            fit_id = self.next_id
            self.next_id = self.next_id % 0xFFFF + 1  # 1 .. 65535, 0 means none
            pk = block_packets(encode_block(params, flags), fit_id, self.seq)
            self.seq = (self.seq + len(pk)) & 0xFF
            if self.pending is not None:
                self.history.append((self.pending["fit_id"], "replaced"))
            self.pending = dict(fit_id=fit_id, packets=pk, t_first=time.monotonic(), t_last=None, sends=0)
        self.log(f"uplink: fit {fit_id} queued ({len(pk)} packets, {sum(map(len, pk))} bytes)")
        self._wake.set()
        return fit_id

    def observe(self, ext_model_id, ext_model_status):
        """Ack fields of the latest rows (arrays, NaN where the log has none)."""
        ids = np.asarray(ext_model_id, float)
        st = np.asarray(ext_model_status, float)
        ok = np.isfinite(ids) & np.isfinite(st)
        if not ok.any():
            return
        k = np.flatnonzero(ok)[-1]
        ack = (int(ids[k]), int(st[k]))
        with self._lock:
            self.acked = ack
            p = self.pending
            if p is not None and ack[0] == p["fit_id"] and (ack[1] in STATUS_ACCEPTED or ack[1] >= 16):
                outcome = STATUS.get(ack[1], str(ack[1]))
                self.history.append((p["fit_id"], outcome))
                self.pending = None
                self.log(f"uplink: fit {ack[0]} {outcome} by the FC after {p['sends']} transmissions, "
                         f"{time.monotonic() - p['t_first']:.2f} s")

    def _run(self):
        while not self._stop:
            with self._lock:
                p = self.pending
                now = time.monotonic()
                due = p is not None and (p["t_last"] is None or now - p["t_last"] >= self.retry_s)
                if p is not None and now - p["t_first"] > self.give_up_s:
                    self.history.append((p["fit_id"], "no ack"))
                    self.log(f"uplink: fit {p['fit_id']} given up, no ack after {self.give_up_s:g} s")
                    self.pending = p = None
                    due = False
                packets = list(p["packets"]) if due else []
                if due:
                    p["t_last"] = now
                    p["sends"] += 1
            for pkt in packets:
                if self.write is not None:
                    try:
                        self.write(pkt)
                    except OSError as e:
                        self.log(f"uplink: write failed: {e}")
                time.sleep(self.interval_s)
            self._wake.wait(timeout=0.05)
            self._wake.clear()

    def close(self, wait_s=0.):
        """Stop, after waiting up to wait_s for a pending fit's ack."""
        t_end = time.monotonic() + wait_s
        while self.pending is not None and time.monotonic() < t_end:
            time.sleep(0.05)
        self._stop = True
        self._wake.set()
        self._thread.join(timeout=1.)


def main(argv=None):
    """Bench test of the return path: send the last final fit of a fits.jsonl to the FC.

    python3 -m aero_id.uplink /dev/serial0 fits.jsonl [--seconds 10]

    The FC takes it disarmed too and keeps it until the next disarm (ext_model.c), so: props off, arm, run this
    while live.sh records; then ext_model_id / ext_model_status in the recorded log show the ack (status 3 =
    applied with ext_model_mode = 2, 2 = valid with mode 1, 16..18 = rejected). It is resent every 0.5 s
    (no ack is read here) until --seconds have passed.
    """
    import argparse
    import json
    p = argparse.ArgumentParser(description=main.__doc__.split("\n")[0])
    p.add_argument("tty")
    p.add_argument("fits", help="--out file of aero_id; its last 'final' (or 'end') line is sent")
    p.add_argument("--seconds", type=float, default=10.)
    args = p.parse_args(argv)
    recs = [json.loads(line) for line in open(args.fits) if line.strip()]
    recs = [r for r in recs if r.get("kind") in ("final", "end")]
    if not recs:
        p.error(f"no final fit in {args.fits}")
    up = Uplink(Uplink.open_tty(args.tty), give_up_s=args.seconds)
    fit_id = up.send(result_from_json(recs[-1]), final=True)
    if fit_id is None:
        return 1
    time.sleep(args.seconds)
    up.close()
    print(f"fit {fit_id} sent {up.history[-1][1] if up.history else ''}; check ext_model_id/ext_model_status in the log")
    return 0


if __name__ == "__main__":
    import sys
    sys.exit(main())
