# Goubi Robotdog Course Context

This workspace supports a machine-dog course. The near-term engineering goal is to understand and use the robot's interfaces, then build a simple LiDAR-based navigation demo and turn the implementation into next-term teaching material. The robot is a Luwu M-series dog with a Raspberry Pi compute board, XGO-controlled servos, a head display/launcher, and a tail-mounted 2D LiDAR.

## Current control investigation (2026-11-04)

The user's intended navigation behavior is continuous tracking of a smoothed
A* path using odometry feedback and overlapping translation/yaw commands.
Supervised one-second probes now demonstrate continuous forward motion and
simultaneous forward/left-turn motion with normal stopping; the prior pulse
wrapper imposed an intermediate zero after every command. This supports
investigating a continuous onboard executor before replacing vendor gait
control. Closed-loop curve tracking and changing-speed response are not yet
validated. A two-second forward-to-left-arc trial also transitioned without
stopping and stopped stably. Direct protocol probes show 0x65 returns the
preceding query's payload, even firmware ASCII, in valid response frames;
do not fuse `read_imu()` as inertial data. Separate yaw was sampled at 20 Hz
in supervised left/right turns and agreed with settled LiDAR angles within
0.7 degrees, with normal stopping and some transient reverse changes. It is
a candidate heading observation, not validated gyro or ground truth; absolute
sensor latency remains unknown. See the
2026-11-04 probe evidence in `docs/robotdog/README.md` before using that data.
An offline causal yaw smoother (80 ms exponential time constant) reduces
reverse steps in both captures with about 50 ms extra t90 versus raw yaw.
It has wrap/staleness/input validation tests, but is not live or fused into
navigation; reduced variation is not proven accuracy without ground truth.
The browser now has a simulation-only continuous curve follower with velocity
integration, overlapping translation/yaw, acceleration limits, sampled circular
footprint collision checks, stale-feedback/command stops, and goal slowdown.
The actual sample map completes in about 42.35 simulated seconds with maximum
cross-track error 6.26 cm. This ideal kinematic model does not include XGO
deadbands, gait, sensor noise or the offline yaw smoother; the live hardware
path remains the original pulse controller. Preview for this session uses
port 8766; the older process on 8765 was not restarted.
The continuous executor state machine now has a shadow-only JSONL worker:
changed targets persist, receive-time leases expire after at most 250 ms,
and stop/fault/expiry latches the session closed. Seven tests and a temporary
Pi-side shadow run passed (six updates, two target changes, no intermediate
stop, expiry after 251.4 ms). It has no hardware adapter or UI integration.
Before live integration, establish transit-age rejection and calibrate the
physical v/omega-to-XGO mapping, including yaw deadband while moving.
Initial one-second combined-motion measurements (forward=10) found yaw=+6
essentially straight (-0.5°), while +7 and +10 both turned left about 14°.
Operator confirmed these behaviors and stable stops. Continuous settings
therefore do not establish continuous proportional curvature response;
separate steady-state response from start/stop transients before live mapping.
A supervised four-second moving transition (forward 10; yaw 0→7→10) now
completed continuously with normal stopping. User saw a tighter latter arc;
later one-second slope estimates were about 20°/s for both settings, without
proving identical response. LiDAR/XGO final yaw differed by about 2.93°.
The user prioritizes actual pose/path-error feedback under slip over precise
open-loop calibration. Proceed toward a bounded short-curve feedback prototype;
do not stall on fitting an exact velocity map. Retain explicit limits for
deadband, command delay, stale pose and sensor disagreement.

## Language

**Configured scene (预设场景):** A physical test area with marked start and goal and known fixed obstacles. Its map may be built on site or supplied in advance; the route is computed from that map and the dog's estimated position.
_Avoid_: 预设路线, when it suggests hard-coded waypoints or timed motion commands.

For hardware facts, connection and debugging procedures, control behavior, and known calibration gaps, read [`docs/robotdog/README.md`](docs/robotdog/README.md). Keep measured facts distinct from assumptions and record new hardware discoveries there.

## Current state

- SSH access is configured through `robotdog.ssh.conf` and the `robotdog` host alias; the hotspot may change the Pi address.
- LiDAR data has been read through the bundled YDLIDAR SDK. The working SDK parser mode is `TYPE_TRIANGLE`; the physical sensor is identified as a YDLIDAR T-mini Plus (ToF).
- The local SSH-backed XGO REPL is in `scripts/robotdog_repl.py`, launched with `scripts/start_robotdog_repl.sh`. Its XGO constructor sends reset/action 255 on connect.
- Short supervised translation and turn estimates agreed with the user's measurements closely enough to proceed with a short preset-scene demo. BreezySLAM runs LiDAR-only at about 10 Hz on the Pi. Relative odometry is anchored manually at the map start and will drift over longer routes; the demo does not require map-based localization or IMU fusion.

## Resume point (2026-10-22)

The robot was charged and the user was present for a fresh marked return run. BreezySLAM was rebuilt from the pinned local source into `/tmp/robotdog-breezyslam-20261022`; no system package or ROS was installed. A continuous 16-second LiDAR stream recorded speed-10 forward for 2 seconds, 2-second stop, then speed-5 backward for 2 seconds. Estimated final planar offset was 3.53 cm, close to the prior run's 3.52 cm. The user estimated about 3 cm left-forward from the floor mark. `turn(+10, runtime=1.0)` estimated -14.0 degrees against an observed 14-degree left turn. `turn(-10, runtime=1.0)` estimated +11.52 degrees and returned within about 3 degrees. Largest frame yaw steps were 4.8 and 4.62 degrees; static yaw drift was only 0.032 degrees over 10 seconds. Low-speed turn commands have a deadband: ±5 and +6 did not move; +7 and -6 did. A paired turn capture estimated -11.89 degrees for an observed 10–15-degree left turn; XGO `read_yaw()` changed +6.34 degrees and raw IMU angle fields stayed zero, so the app does not fuse XGO yaw.

A local browser navigation prototype now runs at `http://127.0.0.1:8765` via `python3 scripts/robotdog_nav_web.py`. It provides an editable binary map, 5 cm default grid, circular footprint inflation, A*, simulated path following, JSON import/export, live LiDAR pose display, and an optional supervised pulse controller. Default 3×3 m dimensions, 29×15.5 cm body estimate, and 5 cm clearance are editable templates, not measured field values. A live read-only session updated the browser at about 10 Hz; stopping released both serial devices. No motion was commanded from the new UI. Next: enter the measured open-area scene and start pose, then perform one supervised integrated route run. Each motion pulse is limited to 0.35 seconds, but independent hardware stop behavior remains unverified; field execution requires an operator ready to stop the dog.

## Navigation UI update (2026-10-22)

- Starting LiDAR odometry anchors the selected blue map start to the robot's current position and resets heading to 0°, defining the robot's current head direction as map-forward for that session. Pose deltas then accumulate relative to this anchor.
- The robot footprint and a forward heading arrow are rendered from the live pose.
- Navigation uses receding-horizon replanning: after each bounded motion pulse completes and a newer LiDAR pose arrives, it reruns A* from the current grid cell and executes only the first segment of the new smoothed route. It turns in place to align, then issues a bounded forward pulse.
- The A* button invokes planning without passing the browser click event as a coordinate. During live odometry it plans only from a fresh robot pose; stale pose clears the old route and reports that planning must wait.
- This code path has not yet been exercised on the physical robot. The UI's operator confirmation and field readiness checks remain required before motion.
