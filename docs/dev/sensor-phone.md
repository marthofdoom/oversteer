# A phone as a vibration sensor (developer note)

The user-facing setup is in docs/seat-shaker.md ("The phone on the seat"); this is the developer's detail. `scripts/seat-shaker-calibrate.py --phone http://HOST:PORT` (with
`--check`, `--replay` or `--interact`) reads a phone along as one more sensor, `phone`, next to `erm` and `hd`. Calibration requires it; the check does not. Only `http://` private-network addresses are accepted.

**Setup.** Phyphox on the phone, the "Acceleration (without g)" experiment is not wanted: take "Acceleration with g",
and switch on *Allow remote access* (the app shows `http://IP:8080`). Put the phone on the bare metal of the seat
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
over 207 Hz shows at its fold (`cal.fold`) and its level is only a lower bound, said.

**Raw data.** The `--interact` and `--replay` npz files carry `phone_t` / `phone_a` (on the run's clock),
`phone_raw_t` / `phone_raw_a` (as fetched) and the fit in `meta['phone']`.

**First numbers (2026-12-08, phone on the bare seat metal, LRA at 0.9).** 40 Hz under the noise, 60 Hz 5 mg, 80 Hz
32 mg, 100 Hz 34 mg, 137 Hz 72 mg, 160 Hz 106 mg.
