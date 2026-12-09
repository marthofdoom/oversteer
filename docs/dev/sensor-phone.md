# A phone as a vibration sensor (developer note)

The user-facing setup is in docs/seat-shaker.md ("The phone on the seat"); this is the developer's detail. `scripts/seat-shaker-calibrate.py --phone http://HOST:PORT` (with
`--check`, `--replay` or `--interact`) reads a phone along as one more sensor, `phone`, next to `erm` and `hd`. Calibration requires it; the check does not. Only `http://` private-network addresses are accepted.

**Setup.** Phyphox on the phone, our own experiment `data/phyphox/countersteer-seat-shaker.phyphox` (file format 1.21, phyphox 1.3.0 or newer; open it on the phone or via a QR code or `phyphox://` link): the accelerometer with
gravity (`acc_time`, `accX`, `accY`, `accZ`, infinite) and the microphone (`mic`: a rolling buffer of the last 16384 samples at 48000 Hz, `mic_rate`). The plain
"Acceleration with g" experiment still works (no microphone: said in the log). Switch on *Allow remote access* (the app shows `http://IP:8080`). Put the phone on the bare metal of the seat
frame, flat, not on the cushion.

**What the tool does.** `GET /control?cmd=clear` and `start` before a pass; `stop` and `GET
/get?acc_time=full&accX=full&accY=full&accZ=full` after it (JSON `{buffer: {name: {buffer: [...]}}}`, m/s2 with
gravity, about 414 Hz, very low noise). Only `urllib`, every request with a timeout. A phone that stops answering is
said once and the pass goes on without it.

**Alignment.** The phone's clock is its own (on real data its scale against the run's is 1.000 +/- 0.0005; the search allows 3 %). After the pass its high-passed envelope is
cross-correlated with the pad sensor's over the whole run, the scale searched over 0.97 to 1.03 (then refined) and the
offset from the lag: `run time = offset + scale x phone time` (`seat_shaker_phone.align`). A correlation under 0.3 is
no alignment and the phone is left out, said. Its rest is its quietest 2 s.

**Readings.** The phone's mg per step, with its SNR (10 x its own noise, as for the controllers). Where it clears the
SNR rule its level is the absolute reference for the controllers' sensors, which are relative over 100 Hz
(`seat_shaker_cal.TRUST_HZ`): the report lists the absolute levels of the bursts it measured. The LRA sweep is also
read on the phone alone (the tone fitted within +/-3 % of the frequency). The phone samples at about 414 Hz: a tone
from 0.45 x its measured rate up (about 186 Hz) is refused ('nyquist', `cal.NYQUIST_USE`), said; the microphone covers it.

**Raw data.** The `--interact` and `--replay` npz files carry `phone_t` / `phone_a` (on the run's clock),
`phone_raw_t` / `phone_raw_a` (as fetched) and the fit in `meta['phone']`.

**First numbers (2026-12-08, phone on the bare seat metal, LRA at 0.9).** 40 Hz under the noise, 60 Hz 5 mg, 80 Hz
32 mg, 100 Hz 34 mg, 137 Hz 72 mg, 160 Hz 106 mg.

**Microphone.** `Phone.has_mic()` looks for `mic` and `mic_rate` in `/config`; `Phone.mic_snapshot()` asks `/get?mic=full&mic_rate=full` and returns (host
`time.monotonic()` at the request's end, rate, float32 samples) or None (said once). The buffer holds only 0.34 s, so a tone is read by polling during it (a thread:
`Rig.hold_listening`; a request must never sit in the loop that refreshes the outputs). A snapshot counts when it began at least 0.3 s into the tone
(+ 0.1 s of latency allowance) and ended before it did (`cal.mic_inside`); at least 3 per tone. A level is the narrow-band amplitude at the played frequency (Hann-windowed
transform, best within 1.5 %), the silence's largest taken off in power, kept only over 10 x that baseline. The accelerometer's reading is refused from 0.45 x its measured rate
(`cal.NYQUIST_USE`, 'nyquist'). The mic-to-mg ratio is one constant (a small radiator's sound goes with its acceleration), the geometric mean over the frequencies both read; stored only with
3 or more of them and a spread of at most 0.3 (log10), else the microphone's points stay relative (`mic_relative`). Stored per Switch: `mic_response`, `mic_response_amp`, `mic_transfer`, `mic_rows`
([Hz, amplitude, mic level, mic SNR, accelerometer mg, its SNR, why not]), `mic_unfeelable`, `mic_limit_hz`; the low band's floors over the limit are from the table. Motors: each ERM step's spin frequency
(`cal.mic_pitch`: the lowest strong line of 15 to 120 Hz with its 2x or 3x present) replaces the sensors' `hz` (kept as `hz_imu`); `pitch_settle_s` per motor is the time a
0.4/0.7 to 1.0 step (and back) takes to hold its pitch within 10 % (frames of 50 ms, windows of 100 ms; good to the request latency, about 0.1 s).

**Measured with the PC's microphone (2026-12-08), Switch low band at 0.9, relative to 180 Hz.** 120 Hz 0.04, 140 0.11, 160 0.19, 180 1.0 (a sharp resonance near 176 Hz), 200 0.35, 220 0.22, 240 0.19, 260 0.18, 280 0.17, 300 0.10. The DualShock 4's weak motor spins 33 Hz (0.5) to 56 Hz (1.0), the strong 27 Hz (0.4) to 42 Hz (1.0); 0.7 to 1.0 on the weak one takes about 0.85 s to settle.

**Per actuator.** The Switch's two actuators are free-running in phase, and the microphone does not follow the seat from one to the other (measured 2026-12-08, 0.9: seat mg at 99 Hz left 91, right 26, both 91; 140 Hz 43, 152, 134; 160 Hz 222, 270, 252; the microphone's right/left 0.76, 0.73 at the same). The sweep therefore plays each frequency left alone, right alone and both (`Rig.hold(pair=(left, right))`), and every table, mic-to-mg transfer, floor list and unfeelable list is per side: `mic_sides` = {'left' | 'right' | 'both': {'response', 'transfer', 'rows', 'unfeelable', 'floors'}}. The earlier keys (`mic_response`, `mic_transfer`, `mic_rows`, `mic_unfeelable`, the low floors) are 'both', what the shaker plays. A side whose transfer is refused (under 3 frequencies, or spread over 0.3) keeps `mic_relative` points and gives no floors, said in the log. The sweep is about 24 frequencies x 3 x 1.75 s, 2 minutes.
