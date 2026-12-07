# Steering force at parking speed (RBR, FH6)

Both games send nothing under about 5 m/s that Newton's lateral force can use, so the racks (`RbrRack`, `ForzaRack`) add two terms from
`ffb_forza.LowSpeedTorque`:

- **Twist (scrub) torque of the tyres.** Mz = (2/3) mu Fz a, a = sqrt(Fz_wheel / (pi p)) for the front axle, faded by exp(-v / 0.5 m/s) to
  exactly 0 at 2.5 m/s (where RBR's derived torque starts: no step). It is played as the driver's column **friction** (`ffb_dyn_friction`,
  `ffb_dynamics.column_targets(twist_nm=...)`, RackForce.twist_hands: through the same assist as the torque, times rho), never as a force from
  the telemetry's steer rate: the driver works friction from the wheel's own measured velocity, so it resists the hands and cannot push a
  released wheel. Without a driver that has `ffb_dyn_friction` it is not played. It goes on top of the wheel's own friction (no column friction is added: ACR's force shows none). It is limited by the driver's friction range (20 % of the
  wheel's peak, 0.6 Nm on a G29-class wheel), so on a G29 it is a firm resistance, not the 20-35 Nm of a stalled column.
- **Jacking.** The kingpin inclination's restoring torque Fz_axle d sin(sigma) sin(delta), d sin(sigma) = 0.017 m, (the caster's left-right load-difference term is removed, JACK_CASTER = 0: the derivations disagree on its sign, Gillespie's +(Fz_L - Fz_R) d sin(tau) cos(delta) against a virtual-work check's -(Fz_L - Fz_R)(r_s sin(nu) + t sin(lambda)) cos(delta); ACR's fitted levers are -0.003..-0.008 (Fabia), ~0 (S4), +0.007 (Abarth); UNRESOLVED). A force from the wheel's angle (delta from the steer channel, slew-limited
  at 4 rad/s, faded in over 0.2 s after a start, a gap or a missing speed), fading out over 2.5-5 m/s (ACR's played force is explained by Mz and Fy alone, R2 0.90-0.97).

ACR's tyre model has no twist torque, so the engine gives ACR the parked twist from its own front loads and speed (RackForce._twist_step, friction only, no jacking); ACR's tyre model has no twist torque (tyre_mz at v < 2.5 m/s, 23 captures, 7 cars: r2 of the law -0.05 .. 0.19, median 0), so the law is the real
tyre's. p is the game's front tyre pressure where it sends one (RBR does, ~220 kPa; ACR and FH6 do not), else 30 psi (206.8 kPa); ASSUMED, not measured: d = 0.08 m, sigma = 12 deg. FH6 has the kingpin term only (no wheel loads).
FH6's rack is ready standing still (the car known and the steer angle read); Newton's torque is faded in over 0.3-1.39 m/s.
