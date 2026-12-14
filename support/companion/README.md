# Companion computer: live blackbox over serial

The flight controller can stream its blackbox log to a companion computer (e.g. Raspberry Pi Zero 2 W)
for in-flight analysis. No MSP is involved, the FC just uses the serial blackbox device.

## Flight controller setup

```
serial <port> 128 115200 57600 0 2000000   # FUNCTION_BLACKBOX (bit 7) on the chosen UART; last field = blackbox baud
set blackbox_device = SERIAL
set blackbox_serial_packets = ON
set blackbox_serial_header_interval = 2    # repeat the header every 2 s, 0 = never
set blackbox_sample_rate = 1/2             # start at 250 Hz, see the budget below
```

Build with a larger UART TX buffer, e.g. `EXTRA_FLAGS=-DUART_TX_BUFFER_SIZE=8192` (default is 256 bytes).
A packet is up to 246 bytes, so the default buffer can hold one packet at best, and every burst (I-frames, the
header) would be dropped.

## Wire format

The plain blackbox stream has no integrity protection: a lost or flipped byte corrupts every following P-frame
(they are deltas). With `blackbox_serial_packets = ON` the stream is cut into packets, and the concatenated
payloads are exactly the plain `.bbl` log.

```
0xA5 | seq u8 | len u16 LE | payload | crc16 u16 LE      CRC16 CCITT-FALSE over seq, len, payload
```

`len` holds the payload length (1..240) in bits 0..12 and flags in bits 13..15. There are two channels, each
with its own `seq`:

- **Data channel** (no flags): the log. Concatenated payloads are the plain `.bbl`.
- **Header channel** (`0x8000`, `FIRST` `0x4000`, `LAST` `0x2000`): while logging, the FC repeats the log header
  every `blackbox_serial_header_interval` seconds (0 = never), so that a receiver that started late or lost
  part of the header can still decode. A copy is a run of packets from `FIRST` to `LAST` with consecutive
  `seq`. The firmware sends it at about a tenth of the line rate, and only when the TX buffer has room, so it
  never displaces data. It costs `BLACKBOX_HEADER_COPY_SIZE` (24 kB) of RAM, on STM32H7 only, and is only
  active for `blackbox_device = SERIAL` with packets on. Flash and SD logging are not affected.

- The FC ends a packet once per `blackboxUpdate()`, so a packet normally holds whole frames, and it also ends
  when 240 bytes are staged. A frame can therefore span two packets.
- If the UART TX buffer cannot take a whole packet, that packet is dropped (never partially sent) and `seq`
  still increments. The receiver sees a gap. With `DEBUG_BB_OUTPUT` the drop counter is `debug[2]`.
- Firmware: `blackbox_io.c` (`serialPacketFlush()`), format in `blackbox_io.h`.

## Pi side

`bbstream/` has a C implementation (library + command line program) that decodes the stream with the unmodified
blackbox-tools parser, see `bbstream/README.md`. The ideas below are the background; `blackbox_packets.py` stays
as the small reference for the packet format.

`blackbox_packets.py` is a reference receiver: `PacketParser.feed(bytes)` yields `(seq, payload, lost)` for data
packets, and collects complete header copies in `PacketParser.header_copies`.
It resyncs on the sync byte after a bad CRC or a false sync. Ideas for the rest:

1. **Hardware.** Use the PL011 UART (`dtoverlay=disable-bt`, or `miniuart-bt` on the Zero 2 W), not the mini-UART,
   whose clock follows the core clock. Disable the serial console. 2 Mbaud works on PL011. Common wiring is
   FC TX -> Pi RX, plus GND. Keep the cable short.
2. **Reader thread.** Read in a dedicated thread (or asyncio) with large reads (4 kB) into a queue. Never let
   analysis code sit between the UART and the kernel buffer: the Pi's UART FIFO is only 16 bytes, and
   overrun there looks like a lost packet. Raising the tty buffer or using `os.read` on the raw fd helps.
3. **Stage 1: unwrap.** Write payloads to disk unchanged (so you always get a normal log, decodable by the
   existing Python tools and Blackbox Explorer) and pass them to stage 2.
4. **Stage 2: incremental frame decoder.** Parse the header lines (`H ...`) once, then decode frames in
   a state machine. The field table gives the encodings and predictors, and P-frames need only the
   previous frame, so it is O(1) state. Use the same logic as `indiflight_log_importer.py` but fed bytes
   instead of a file. Prefer a minimal decoder for just the few fields the analysis needs: Python at
   500 Hz with 400 fields is likely too slow on a Zero 2 W, while a C extension or `numpy`
   vectorised decode of a whole packet is not.
5. **Loss handling.** On `lost > 0` (or a CRC failure), throw away the decoder state, skip until the next
   `I` frame (at most 32 ms of loop time away, `blackboxIInterval`), and mark the gap in the output. A frame
   cut in two by a lost packet is dropped, which is what the CRC buys you.
6. **Timing.** Use the frame's own time field, not arrival time. The serial link adds jitter and buffering.
   The analysis can still run on the latest decoded frame, and should look at the age
   of the newest frame as a health signal for the link.
7. **Late start.** If the Pi starts while the FC is already logging, it has no header from the data channel.
   The header channel repeats it every `blackbox_serial_header_interval` seconds, so start decoding at the next
   copy (`bbstream` does this).
8. **Bandwidth check.** Compute from a real log: `mean P-frame bytes * rate`, plus 6/240 = 2.5 % packet
   overhead, against baud/10 bytes/s. Count in the I-frames too.

Nothing here talks back to the FC. If the Pi must act on its analysis, use a separate, authenticated path
(e.g. MSP set commands) and treat everything from the stream as advisory.

## Model identification: `aero_id/`

`aero_id/` reads bbstream's CSV from a pipe and fits the tailsitter model: actuation, phi-theory aero and elevon
freestream, in one fit with the structure of `tailsitterGlobalPhi.py`. It also estimates the wind speed and refines
the onboard wind direction estimate. Flight phases come from the `fc_phase` log field. Deploy it with the same
container as bbstream. See `aero_id/README.md`.

## Return path to the FC: `ext_model` on the blackbox RX line

aero_id can send its fit back to the FC. It uses the unused RX line of the blackbox UART, with the same `0xA5` packets as the log, so there is no new wire and no new UART.

```sh
./live.sh -d /dev/serial0 -b 2000000 -- --uplink /dev/serial0            # sends the final fit
```

**FC side** (`src/main/flight/ext_model.c`):
- **Build and settings.** Compiled with `USE_EXT_MODEL`, which needs `USE_BLACKBOX`. In packet mode (`blackbox_serial_packets = ON`), the blackbox port is opened `MODE_RXTX`, unless the port is shared.
- **Parsing.** A task at 100 Hz (`TASK_EXT_MODEL`, low priority, never the inner loop) drains the RX buffer and parses.
- **Wire format.** It is documented in `ext_model.h`:
  - Packets carry flag `0x4000` in `len` and are at most 118 bytes, so they fit the 128-byte UART RX buffer.
  - The payload is `'M' | version | layout | fit_id | chunk | nchunks | data`.
  - Layout 3 is a 142-byte block in 2 chunks: 34 float32 values (phi, 12 Phi coefficients, Ce_m and Ce_n, d0, the rotor force constants, mass, inertia, wind, the Phi couplings Cyu and Czv, then the elevon prop-wash terms My_w2d_0/1 and Mz_w2d_0/1), flags and a CRC16. Layouts 1 and 2 (without the couplings, without the prop-wash terms) are no longer accepted.
- **Checks.** Packet CRC, block CRC, version, layout and length, and finite values within bounds. For example, the Phi diagonal must be ≥ 0 and the thrust must point along −z. The first rejection reason is reported.
- **Swap.** An accepted block goes into the other half of a double buffer, which then becomes the active one.
- **`ext_model_mode`:**
  - 0, off (default): the uplink is ignored.
  - 1, shadow: models are validated and acked, but not used.
  - 2, apply: `pos_att_df.c` uses the thrust constants of rotors 0 and 1 (actuators 0 and 1) and, with `ext_model_use_phi = 1`, the force block of Phi (with Cyu and Czv), both per kg, instead of the profile's `position_df_phi` and `position_df_k` (the learned ones too), and subtracts the wind from the velocity in its aero terms. The profile values are not changed. DF turns Phi about body z so that Cyu vanishes (the lift direction) and flies the inversion in that frame.
  - With `ext_model_use_elevon = 1` (default) the tailsitter INDI (`indi.c`, `indi_tails_use_scheduled`) takes the elevon freestream effectiveness from the model: per elevon the servo effectiveness is `cd (omega^2 + ratio |V| max(-w, 0))`, aero_id's regressor `-eta w`, with `ratio` = `Ce_m / My_w2d` for pitch and x force, `Ce_n / Mz_w2d` for yaw (`extModelElevonRatios()`; a ratio outside 100..50000, e.g. an unfitted Ce sent as 0, keeps the profile's `indi_tails_freestream`). V and w (body z) are the airspeed: the model's wind is subtracted from the ground speed. The profile's `indi_tails_freestream` (default 5491 = 0.5 rho A_prop / k, the value hardcoded before 2026-12) is used otherwise, with `w^2` instead of `|V| max(-w, 0)` as before. The fitted ratio is about cos(angle of attack) smaller than the `w^2` one (SIL: 4735 against the true 5491), so don't copy it into `indi_tails_freestream`.
  - With `ext_model_switch_df = 1` (default) the position control switches to DF when the model is applied, whatever `position_attitude_mapping` says. With `ext_model_waypoints = 1` (default) the applied model starts the aero waypoint plan (35 m altitude, long legs, from the current position; `pos_ctl.c`).
- **When the model is used.** Only while armed, and never while the learner query, the catapult launch or the throw idle hold is running. It is dropped at disarm, and nothing is written to the parameter groups or the EEPROM.
- **Ack.** The blackbox fields `ext_model_id` (the fit id handled last) and `ext_model_status` (0 none, 1 receiving, 2 valid, 3 applied, 16 CRC, 17 format, 18 range). Because the ack travels in the log, it is also recorded there. The header has `ext_model_mode`, `ext_model_switch_df`, `ext_model_waypoints`, `ext_model_use_phi` and `ext_model_use_elevon`.

**Companion side** (`aero_id/aero_id/uplink.py`, `--uplink TTY`):
- It opens the tty write-only and leaves its settings alone, because bbstream_cli owns the port.
- It sends one packet per 20 ms (`--uplink-interval-ms`), and resends a fit every 0.5 s until the ack appears in the stream. It stops when the fit is accepted or rejected, and gives up after 30 s.
- A newer fit replaces an unacked one. A fit with NaN values is not sent. Ce terms that were not fitted are sent as 0.

**Tests:**
- `src/test/unit/ext_model_unittest.cc` covers:
  - chunk order, junk bytes and corrupted packets;
  - a bad block CRC, out-of-range values and NaN, the wrong layout;
  - retransmission, replacement and disarm;
  - a golden vector from the Python encoder.
- `aero_id/selftest.py` checks that the encoder produces the same golden vector, and checks the pacing, resending, acks, rejections and replacement.
- SIL: `windSpinTailsitterSim.py --set ext_model_mode=2 --ext-model fits.jsonl` sends a fit from aero_id's output into the MOCKUP, as the companion would (`extModelMockupRx`).
  - In a 3 m/s flight the fit was applied 50 ms after the first packet, and the log shows the ack.
  - Whether the model helps DF is still open. In one pair of DF flights, the one with the model sagged to the ground while hovering in the wind (see the aero_id README).

Options that were considered:

| option | verdict |
|---|---|
| **A. RX line of the blackbox UART**, the same `0xA5` packets in reverse | **implemented**: no new wire or UART, the Pi already has the packet code and a CRC16 |
| B. a new pi-protocol message (`FUNCTION_TELEMETRY_PI`) | only if that port goes to this Pi too: the Zero 2 W has one header UART, and the 2 Mbaud stream uses it |
| C. MSP v2 on a second FC UART, Pi soft-serial TX | soft RX is unreliable, so the ack would still go via the log; needs chunking (192 B inbuf) |
| D. MSP on the blackbox port | impossible while logging: `blackboxOpen()` releases MSP on a shared port |
| E. MSP over USB VCP to the Pi's OTG port | works, but the cable and back-feeding are ugly on a small craft |
