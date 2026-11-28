# PROVISIONAL — pending organizer written confirmation

Status: INCOMPLETE. The staged option is refused by preflight; do not fly this profile.

The offline model treats only armed vehicles as separation participants. Disarmed
vehicles remain physical obstacles. Its physical check uses a 2.7 m horizontal
pad clearance and 3.0 m vertical clearance above another pad; vertical movement
is assumed to occur only above the moving vehicle's own pad. This is an
engineering interpretation, not a determination of competition compliance.

For the real ten-vehicle manifest, sysids 1–5 hold at x = -295 m and sysids
6–10 at x = -322 m; within each group y = -48, -24, 48, 24, 0 m respectively.
All use 20 m altitude. With R_SAFE = 20 m and 1 m per aircraft, the static
minimum distances in metres are: arm 47.17, climb 42.72, exit 23.74, hold
24.00, return 23.74, landing 42.72. The calculation assumes previously
launched aircraft are stationary at their holding points and the moving
vehicle can stall anywhere on the segment. It does not establish real-time
separation in the presence of motion or delayed telemetry.

The live guard forecasts constant-velocity closest approach for five seconds
and requests a stop on a predicted breach, stale position/GPS/heartbeat, a
bad GPS fix or an EKF variance warning. This is not a proof that a maneuver
can stop before a breach: the implementation has no verified bound on
acceleration, telemetry age or command/braking latency. The launch executor,
monitored reverse recovery, and battery-time budget are not implemented.
The example configuration's mission times are placeholders, not a verified
timeline or battery margin.
