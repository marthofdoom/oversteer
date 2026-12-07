# Steering force at parking speed (RBR, FH6)

Both games send nothing under about 5 m/s that Newton's lateral force can use, so the racks (`RbrRack`, `ForzaRack`) add two terms from
`ffb_forza.LowSpeedTorque`:

- **Twist (scrub) torque of the tyres.** Mz = (2/3) mu Fz a, a = sqrt(Fz_wheel / (pi p)) for the front axle, faded by exp(-v / 0.5 m/s) to
  exactly 0 at 2.5 m/s (where RBR's derived torque starts: no step). It is played as the driver's column **friction** (`ffb_dyn_friction`,
  `ffb_dynamics.column_targets(twist_nm=...)`, RackForce.twist_hands: through the same assist as the torque, times rho), never as a force from
  the telemetry's steer rate: the driver works friction from the wheel's own measured velocity, so it resists the hands and cannot push a
  released wheel. Without a driver that has `ffb_dyn_friction` it is not played. It is limited by the driver's friction range (20 % of the
  wheel's peak, 0.6 Nm on a G29-class wheel), so on a G29 it is a firm resistance, not the 20-35 Nm of a stalled column.
- **Jacking.** The kingpin inclination's restoring torque Fz_axle d sin(sigma) sin(delta), d sin(sigma) = 0.017 m, plus (RBR only: it sends the
  loads) the caster's (Fz_L - Fz_R) R sin(tau) sin(delta), 0.026 m. A force from the wheel's angle (delta from the steer channel, slew-limited
  at 4 rad/s, faded in over 0.2 s after a start, a gap or a missing speed), played at every speed (it is geometry; the derived torque has no term of it).

ACR's tyre model has no twist torque (tyre_mz at v < 2.5 m/s, 23 captures, 7 cars: r2 of the law -0.05 .. 0.19, median 0), so the law is the real
tyre's. ASSUMED, not measured: p = 220 kPa, d = 0.08 m, sigma = 12 deg, R = 0.3 m, tau = 5 deg. FH6 has the kingpin term only (no wheel loads).
FH6's rack is ready standing still (the car known and the steer angle read); Newton's torque is faded in over 0.3-1.39 m/s.
