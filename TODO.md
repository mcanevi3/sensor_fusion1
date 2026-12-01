# TODO

## Done
- [x] Encoder counts -> wheel angle, wheel speed, robot speed, yaw, turns
- [x] 2-state Kalman filter [theta; omega] per wheel (difference-equation form)
- [x] Dead reckoning x/y, end-position error, distance traveled
- [x] Simulator: closed-loop lap of a 3 m x 2 m rectangle, back to the origin (65 s)

## Next
- [ ] test.m cleanup: axis limits for the 3 m track (xlim/ylim [-2 2] clips it), remove dead `sigma_a = 1/2`, keep yaw in radians, separate figures per unit
- [ ] Move the per-wheel Kalman step into a function (left/right are duplicated)
- [ ] Re-tune sigma_a on the new lap data (try 5, 20, 50; compare end-position error)
- [ ] Plot position error over time (interp truth onto encoder time), not only at the end
- [ ] Add a wheel-radius error to the simulation (e.g. right wheel 1-2 % larger than the assumed r) and see how much odometry drifts
- [ ] Fuse the gyro for yaw: estimate gyro bias (still period first, then as a filter state)
- [ ] Later: motor voltage / current as control input in the Kalman prediction

## Later / ideas
- [ ] Look into encoder A/B quadrature channels: how x4 decoding works on the ESP32 PCNT, how direction is detected, and whether to simulate A/B edges instead of only the count register.
