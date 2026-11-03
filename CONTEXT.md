# Goubi Robotdog Course Context

This workspace supports a machine-dog course. The near-term engineering goal is to understand and use the robot's interfaces, then build a simple LiDAR-based navigation demo and turn the implementation into next-term teaching material. The robot is a Luwu M-series dog with a Raspberry Pi compute board, XGO-controlled servos, a head display/launcher, and a tail-mounted 2D LiDAR.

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
