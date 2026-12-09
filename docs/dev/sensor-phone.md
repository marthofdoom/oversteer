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
over 207 Hz is fitted at its true frequency (see the end); only near half the rate or the rate is it refused.

**Raw data.** The `--interact` and `--replay` npz files carry `phone_t` / `phone_a` (on the run's clock),
`phone_raw_t` / `phone_raw_a` (as fetched) and the fit in `meta['phone']`.

**First numbers (2026-12-08, phone on the bare seat metal, LRA at 0.9).** 40 Hz under the noise, 60 Hz 5 mg, 80 Hz
32 mg, 100 Hz 34 mg, 137 Hz 72 mg, 160 Hz 106 mg.

**Over the phone's Nyquist frequency.** The accelerometer reads tones over half its rate (about 207 Hz at 414 Hz) reliably when each tone is fitted by least squares (sine and cosine, mean and slope) at its TRUE frequency with the real timestamps (regular to +/- 0.01 ms), scanning the played frequency x 0.97 .. 1.03 in 121 steps and taking the maximum (the Switch plays about 1.4 % low); no alias bookkeeping is needed
(`cal.tone(..., search=cal.SWEEP_SEARCH, tries=cal.SWEEP_TRIES)`). Its noise is the same fit at that frequency at rest. Tones within `cal.NYQUIST_BAND` (12 Hz) of half the rate and `cal.RATE_BAND` (20 Hz) of the rate repeat only within 13-57 % and are refused ('nyquist').
Measured 2026-12-08 at 0.9 (left / right mg): 160 128/154, 178 192/264, 190 87/149, 199 52/101, 217 37/64, 226 33/58, 241 39/65, 258 34/73, 281 57/91, 300 50/71, 327 62/50 (190 and 199 Hz are within 12 Hz of half the rate, 207 Hz: they repeated only within 13-57 % and are now refused, not played). The actuators are free-running in phase (seat mg at 99 Hz left 91, right 26, both 91; 140 Hz 43, 152, 134), so the sweep (`_tone_sweep`) plays each frequency left alone,
right alone and both (`Rig.hold(pair=(left, right))`). Stored on the Switch: `sweep_sides` = {'left' | 'right' | 'both': {'response' [[Hz, mg at 0.9, 'acc' | 'acc_alias' | 'nyquist' | 'unseen']], 'rows', 'unfeelable', 'floors', 'limits'}}; `sweep_response`, `sweep_rows`, `sweep_unfeelable`, `sweep_limits`, `sweep_response_amp`, `sweep_limit_hz` are 'both'
(the keys that were there before are unchanged; the low floors over half the rate are replaced by the sweep's). `limits` per side: at the ladder's frequencies, 178 Hz and 260 Hz, one tone at `AMP_CEILING` (1.0) against the sweep's at 0.9: more than `cal.NONLINEAR` under the line through 0 means not linear from 1.0 (limit 0.7 of it). The tone is `HD_ON` long (window `TOP_READ`), and skipped wherever the sweep's own amplitude is held under a ladder limit (`_sweep_amp`; the ladder plays cleared frequencies, so nominal ones would miss), the expected ratio using the encoded amplitudes (1.0 plays 0.981). `cal.hd_limits(item, side=None)` folds `sweep_sides[...]['limits']` into the limits the mapper reads (the lowest over the sides, or one side's; files without them read as before). The ladder itself now ends at 1.0 (was 0.98). Tones the phone would refuse are not played (its rate is asked before the sweep, `Phone.measured_rate`); the fit scans 121 frequencies (61 left 6 % of scalloping at 340 Hz).
**Motors.** Each ERM step's spin frequency is `cal.spin_hz` of the phone's window (the lowest strong line of 15 to 120 Hz with its 2x or 3x present, refined by the harmonics; all three axes) and replaces the controllers' `hz` (kept as `hz_imu`); `pitch_settle_s` per motor is the time a 0.4/0.7 to 1.0 step (and back; 0.4 + 0.6 + 0.5 s, one MAX_ON of drive and as long a rest) takes to hold its pitch within 10 %
(frames of 50 ms, windows of 250 ms: the strong motor's 27 Hz needs it) on the phone (`_pitch_step`, `_pitch_results`). Validated on synthetic motors only: trust the figure after a hardware run. When any step has a phone spin frequency, the steps without one lose their controller `hz` (no mixing of folded and true values), and `cal.erm_speeds` ignores a table that falls with the magnitude. The whole sweep takes under three minutes.
