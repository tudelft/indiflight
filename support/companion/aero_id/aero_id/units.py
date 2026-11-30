"""Raw blackbox integers -> SI, for the columns aero_id uses.

bbstream rows hold the same values as blackbox_decode's CSV (default units), so the conversions are
those of indiflight_log_importer.py. Three of them need header values (acc_1G,
blackbox_high_resolution, motorOutput), which the CSV does not carry: they come from the log header
(bbstream_cli -H, or the .BFL being replayed) or from the command line. So does acc_lpf_hz, the
cutoff of the onboard PT2 of accSmooth, which the other channels get as well (filters.py).
"""

import numpy as np

RADIANS_TO_DEGREES = 57.2957796
UNIT_FLOAT_TO_SIGNED16VB = (127 << 6) - 1
ONE_G = 9.80665
DSHOT_MIN, DSHOT_MAX = 48., 2047.

N_MOTORS = 2  # tailsitter: 2 rotors, 2 elevons


def parse_header(data):
    """'H name:value' lines of a blackbox log (bytes or str) -> {name: value string}.

    Stops at the first non-header line. Returns {} if there is no header.
    """
    if isinstance(data, bytes):
        data = data.decode("latin-1", errors="replace")
    params = {}
    for line in data.splitlines():
        if not line.startswith("H "):
            if params:
                break
            continue
        name, _, value = line[2:].partition(":")
        params[name.strip()] = value.strip()
    return params


def read_params_csv(path):
    """bbstream_cli -H: the format of blackbox_decode --save-headers (also bbstream_cli -H): 'fieldname, fieldvalue', then name,"value" lines -> {name: value string}."""
    import csv
    with open(path, newline="", encoding="latin-1") as f:
        rows = list(csv.reader(f))
    return {r[0]: r[1] for r in rows[1:] if len(r) >= 2}


class Units:
    def __init__(self, acc_1g=2048, high_resolution=0, motor_output=(DSHOT_MIN, DSHOT_MAX), acc_lpf_hz=50.):
        self.acc_lpf_hz = float(acc_lpf_hz)
        self.acc_1g = float(acc_1g)
        self.high_resolution = int(high_resolution)
        self.motor_low, self.motor_high = (float(v) for v in motor_output)

    @classmethod
    def from_header(cls, params, **fallback):
        kw = dict(fallback)
        if "acc_1G" in params:
            kw["acc_1g"] = float(params["acc_1G"])
        if "blackbox_high_resolution" in params:
            kw["high_resolution"] = int(params["blackbox_high_resolution"])
        if "acc_lpf_hz" in params:
            kw["acc_lpf_hz"] = float(params["acc_lpf_hz"]) / 100.  # logged * 100
        if "motorOutput" in params:
            try:
                kw["motor_output"] = tuple(float(v) for v in params["motorOutput"].split(","))
            except ValueError:
                pass
        return cls(**kw)

    def describe(self):
        return (f"acc_1G {self.acc_1g:g}, blackbox_high_resolution {self.high_resolution}, "
                f"motorOutput {self.motor_low:g},{self.motor_high:g}, acc_lpf_hz {self.acc_lpf_hz:g}")


# column groups read from the stream: name -> (raw columns, required)
def needed_columns():
    cols = {
        "loop": (["loopIteration"], True),
        "time": (["time"], True),
        "gyro": ([f"gyroADCafterRpm[{i}]" for i in range(3)], True),
        "acc": ([f"accSmooth[{i}]" for i in range(3)], True),     # onboard PT2 at acc_lpf_hz
        "omega": ([f"omegaUnfiltered[{i}]" for i in range(N_MOTORS)], True),
        "servo": ([f"servo_feedback[{i}]" for i in range(2)], True),
        "quat": ([f"quat[{i}]" for i in range(4)], True),
        "vel": ([f"vel[{i}]" for i in range(3)], True),
        "pos": (["pos[2]"], False),             # height above the arming point: ground contact
        "motor": ([f"motor[{i}]" for i in range(N_MOTORS)], True),
        "fc_phase": (["fc_phase"], False),
        "tt_active": (["tt_active"], False),
        "wind_dir": (["wind_dir"], False),      # onboard wind estimator: from, 0.1 deg (direction mode)
        "wind_state": (["wind_state"], False),
        "ext_model_id": (["ext_model_id"], False),          # ack of the uplink (flight/ext_model.c)
        "ext_model_status": (["ext_model_status"], False),
    }
    return cols


def to_si(group, raw, u):
    """Convert one column group (N, k) of raw values to SI."""
    raw = np.asarray(raw, dtype=float)
    if group == "time":
        return raw * 1e-6  # us -> s
    if group == "gyro":
        return raw / (RADIANS_TO_DEGREES * (10. if u.high_resolution else 1.))
    if group == "acc":
        return raw * (ONE_G / u.acc_1g)
    if group == "omega":
        return raw  # rad/s already
    if group == "servo":
        return raw / (100. * RADIANS_TO_DEGREES)  # centidegrees -> rad
    if group == "quat":
        return raw / UNIT_FLOAT_TO_SIGNED16VB
    if group == "vel":
        return raw / 100.  # cm/s -> m/s
    if group == "pos":
        return raw / 1000.  # mm -> m
    if group == "motor":
        return (raw - u.motor_low) / (u.motor_high - u.motor_low)
    return raw  # loop, fc_phase, tt_active, wind_dir, wind_state: raw integers
