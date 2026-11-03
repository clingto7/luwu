# Machine Dog: Hardware, LiDAR, and Debugging

This is the working reference for the Luwu M-series machine dog in the course workspace. Facts below come from read-only inspection of the Raspberry Pi, the installed XGO/YDLIDAR SDKs and launcher apps, short LiDAR runs, and user-observed movement. Product specifications are labeled separately from measurements on this robot.

## Hardware and software map

- **Compute:** Raspberry Pi Compute Module 5 Lite, hostname `raspberrypi`, Debian 13.
- **Robot:** Luwu firmware `M-6.0.2`, M-series / XGO Mini family. Python package `xgolib` 1.1.5 is installed at `/usr/local/lib/python3.13/dist-packages/xgolib`.
- **Motion controller:** XGO library opens `/dev/ttyAMA0`. Its `XGO(...)` constructor sends reset/action 255, so creating an XGO instance has a physical side effect.
- **Display:** the head screen boots into Luwu's GUI launcher. The launcher is useful evidence for vendor-supported functions and command sequences.
- **LiDAR:** tail-mounted 2D scanner connected through a CP2102 USB serial bridge, normally `/dev/ttyUSB0` at 230400 baud. The scanner label reads `YDTMP-12 25AMZ0002`; SDK identity and product information identify the sensor as YDLIDAR T-mini Plus.
- **LiDAR software:** launcher app `/opt/luwu-os/apps/radar/main.py`; bundled SDK `/opt/luwu-os/libs/ydlidar_sdk`. No ROS installation was found during the initial device inspection; direct SDK access is the known working path.

## LiDAR facts and data format

### Sensor specifications

YDLIDAR describes the T-mini Plus as a 360-degree ToF lidar, with a 4 kHz sample rate, 6–12 Hz scan frequency, and range specifications depending on target reflectivity: 0.05–12 m at 80% reflectivity and 0.05–4 m at 10%. Its nominal angular resolution is 0.54 degrees. These are manufacturer specifications, not guarantees for the robot's installation or room conditions.

References: [product page](https://www.ydlidar.com/products/view/27.html), [datasheet](https://www.ydlidar.com/Public/upload/files/2024-05-24/YDLIDAR%20T-mini%20Plus%20Data%20Sheet_V1.1%20%28240131%29.pdf), [user manual](https://www.ydlidar.com/Public/upload/files/2024-05-24/YDLIDAR%20T-mini%20Plus%20User%20Manual_V1.0%20%28231222%29.pdf).

### Launcher configuration and observed scans

The Luwu radar app requests 10 Hz, fixed angular resolution, intensity enabled (8-bit), a nominal -180 to +180 degree scan, and SDK range limits 0.05–64 m. Its UI only displays points within 5 m. Treat the SDK's 64 m setting as a software filter limit, not this sensor's physical measuring range.

On this robot, a 4-second sample produced 40 frames after startup ramp-up, stabilizing near 10 Hz. Each frame contained 410 raw points; typically about 322–341 passed the 0.05–64 m filter. The observed increment was about 0.88 degrees, not the nominal 0.54 degrees. A `scan.size` value of 479 did not match `len(scan.points)` (410), so use the actual point array length. The measured scene's maximum return was around 4.1 m. These figures describe one run and environment.

A second stationary 4-second sample on 2026-10-10 produced 40 frames at a median reported 10 Hz, with 341–367 valid points per frame. The first frame's valid angles spanned about -179.6 to +179.8 degrees and ranges spanned about 0.06–3.61 m. Frame timestamps increased monotonically, and `/dev/ttyUSB0` had no owning process after the reader exited. This confirms planar scan acquisition on this date; it does not validate LiDAR-to-body alignment, mapping, localization, or performance while walking.

In two later stationary 3-second scans, the user placed a trash bin approximately 0.7–1 m ahead and then moved it away without moving the dog. The scans contained 30 and 29 frames, respectively, with median valid counts of 348 and 344. A 1-degree bin comparison showed material changes only near the -180/+180-degree boundary; the bin-present scan had *longer* ranges there. No stable shorter-range sector could be attributed to the bin in front. Thus the dog's forward direction and any front-sector occlusion remain uncalibrated; the result is inconclusive until the target placement and scanner sightline are checked.

The user then placed the bin to the dog's left, roughly 0.6–0.8 m from the scanner, and removed it without moving the dog. In the -100 to -80 degree sector, median per-frame ranges were 0.514 m before placement, 0.305 m with the bin, and 0.578 m after removal. The close return persisted through all sampled frames with the bin and disappeared after removal. This confirms that the scanner detects a side obstacle and places the dog's left near -90 degrees in SDK coordinates.

Finally, the user placed the bin directly behind the scanner, roughly 0.7–1 m away. In the +170 to +180 degree sector, the median per-frame range changed from 3.338 m (before placement) to 0.622 m (with the bin); in the -180 to -175 degree sector it changed from 1.233 m to 0.615 m. The new rear returns stayed within a few millimeters across 24 sampled frames. Thus the dog's rear corresponds approximately to the SDK's -180/+180 degrees, forward to 0 degrees, and left to -90 degrees. A numeric LiDAR-to-body yaw offset beyond these approximate axes has not been measured.

Across the left and rear tests, the -15 to +15 degree sector stayed near 0.085–0.087 m while the targets changed. Given the rear-mounted scanner and forward arm/body, this is likely a physical front-sector self-return or occlusion. The experiment establishes that a target straight ahead was not distinguishable in the raw scan; the exact blocked width and the occluding part need visual inspection. Do not use this sector as free-space evidence for forward driving. This limits reactive detection of an unexpected obstacle directly ahead, even if a fixed-map navigation demo can use known obstacles and side/rear features for localization.

Each point from `scripts/read_robotdog_lidar.py` includes:

- `range_m`: distance in meters;
- `angle_rad` and `angle_deg`: SDK point angle;
- `intensity`: returned intensity value.

Each frame also reports `stamp` (nanoseconds), `scan_frequency_hz`, `sample_rate_khz`, raw/valid point counts, and scan configuration including angular bounds/increment, scan period, and range bounds. Do not assume `stamp` is exactly acquisition end time: in the short run, wall-clock delta was roughly 100–150 ms.

### SDK mode gotcha

The physical sensor uses ToF, but the bundled Luwu app and the working SDK path set `TYPE_TRIANGLE`. A direct attempt with `TYPE_TOF` produced checksum errors and failed to start; the failed session was stopped, the serial port released, and a subsequent `TYPE_TRIANGLE` scan succeeded. Keep the physical sensing principle separate from the SDK parser enum. The current reader uses `TYPE_TRIANGLE` because that is the empirically working mode on this firmware/SDK combination.

### Known calibration gap

Stationary target tests place the dog's forward axis near SDK 0 degrees, rear near ±180 degrees, and left near -90 degrees. A near-field forward wedge around -15 to +15 degrees appears persistently blocked; its physical cause, exact edges, and posture dependence are still unknown. Before relying on scan angles for motion, inspect the mount/arm geometry and map usable angular sectors. The task is tracked in [issue 01](../../.scratch/lidar-field-calibration/issues/01-angle-offset-and-occlusion.md).

## Connecting and diagnosing SSH

The workspace SSH alias is `robotdog`, configured in `robotdog.ssh.conf` for user `luwu`, port 22, and the current hotspot address. Public-key login is configured locally; no password belongs in project files. Hotspot DHCP can change the address, so update `HostName` when the robot moves to a new IP.

From the workspace root:

```sh
./scripts/connect_robotdog.sh
nc -vz -w 3 172.20.10.3 22
ssh -vvv -o ConnectTimeout=5 -F robotdog.ssh.conf robotdog
```

`nc` checks whether TCP port 22 is reachable. `ssh -vvv` shows address selection, protocol handshake, host-key checks, and authentication progress. If `Connection closed` appears, use the verbose output to see whether the peer closed before or after SSH identification/authentication; first check that the hotspot IP is still current. `ConnectTimeout` limits waiting for the connection. `-F` forces SSH to use the workspace config.

## LiDAR scan procedure

The scanner helper runs on the Pi with its bundled SDK, but is stored locally. Stream it over SSH:

```sh
ssh -F robotdog.ssh.conf robotdog 'python3 - --duration 4 --aggregate' < scripts/read_robotdog_lidar.py
```

For per-frame summaries, omit `--aggregate`; add `--points` only when full point arrays are needed. Duration is limited to 0.1–10 seconds. The script opens only `/dev/ttyUSB0`, starts the scanner for the requested window, and calls `turnOff()`/disconnect on exit. It does not open the XGO motion serial port. Only one process should own the LiDAR serial device at a time; close the launcher radar view before running another reader if it has the port open.

## Motion controls and local REPL

Run `./scripts/start_robotdog_repl.sh` from the workspace. The prompt stays on the local computer and forwards commands through one persistent SSH process to a short-lived Python worker on the Pi. Starting the REPL constructs `XGO(port="/dev/ttyAMA0")`, which sends reset/action 255; the startup banner warns about this. On exit, the worker stops motion axes, disables performance mode if enabled, and closes the serial connection.

Examples:

```text
help
forward 2 1
move 2 0 0 1
pace slow
gait walk
action stand
claw open
imu
quit
```

Movement commands take speed/velocity and duration in seconds; the REPL caps duration at 3 seconds and applies XGO command limits (x ±25, y ±18, yaw ±100). `forward`, `backward`, `left`, `right`, `turn+`, and `turn-` each run one timed axis command. `move <vx> <vy> <yaw> <sec>` combines translation and yaw, then sends stop. `stop` zeros the axes.

`pace slow|normal|high` changes step frequency. `gait walk|trot|high_walk|slow_trot` chooses the gait pattern. These configure subsequent locomotion; they do not initiate movement themselves. The launcher’s M-series group-action presets included in `action` are listed by `actions` (lie, stand, crouch, roll, pitch, yaw, rotate, pee, sit, wave, handshake, look, grab-high/mid/low). The REPL also exposes arm Cartesian/polar position, claw, arm speed, battery/IMU/attitude/motor reads, and performance mode. It does not reproduce the launcher's full camera/vision apps, radar UI, or touchscreen workflow.

The claw convention follows the bundled ball-catching code: values near 0 open the claw and values near 255 close it. The REPL's `claw open` sends 0 and `claw close` sends 255; direct numeric values remain available. This direction was corrected after the user observed that the initial labels were reversed.

The REPL help is an f-string because it interpolates motion limits. Literal braces in that help text must be doubled (`{{` and `}}`); this fixed a startup `SyntaxError` in the displayed arm coordinate ranges. The script was syntax-checked with Python's `compile()` without connecting to the robot.

Motion was tested previously with short, low-speed forward commands (`move_x(2)` for 0.2 s and 1.0 s) and the user confirmed visible movement. Do not infer that every preset, arm range, or combined command has been physically validated.

On 2026-10-10, with the user beside the dog and a clear floor, a one-shot `forward` command at speed 2 for 0.2 s caused a small forward movement and stable stop by user observation. A `turn+` command at speed 3 for 0.2 s caused almost no visible rotation; speed 10 for 0.3 s caused a small rotation and stable stop. Each worker reported issuing the stop command and closing the serial port. The REPL also returned one nine-element `imu` reading and a `yaw` reading. These are interface and brief actuation checks, not odometry or repeatability measurements.

Read-only inspection of the installed `xgolib` on 2026-10-11 found that `move_x(..., runtime=...)` and `turn(..., runtime=...)` implement the duration with `time.sleep()` in the Raspberry Pi Python process, then send a zero-velocity command. `stop()` also sends zero values over the serial port. The observed short stops validate normal completion only; an abrupt worker failure or lost link has not been shown to stop motion. Establish an independent stop mechanism before relying on timed commands for longer movement or autonomous navigation.

On 2026-10-11, with the user beside the dog and the floor clear, simultaneous LiDAR and motion sampling succeeded. A 0.3 s yaw command at speed 10 produced 69 scans and only a slight observed turn; comparing stationary scan profiles before and after suggested about 1 degree of heading change. A 1.0 s yaw command at the same speed produced 80 scans; the user observed a clear turn and stable stop. Excluding the apparent front self-return sector, a simple angular profile comparison favored about 13 degrees of heading change, and post-stop frames retained that offset. During the turn, per-frame estimates jumped, so this does not yet demonstrate reliable continuous localization. A 1.0 s forward command at speed 2 produced 79 scans; the user observed forward motion and stable stop. Scan acquisition continued, but a preliminary point-cloud match did not recover a trustworthy translation from this small move. All three commands reported a stop, and the two serial ports were free afterward. Raw local captures are under `~/Documents/tmp/robotdog-*-20261011.*`.

### Experimental LiDAR pose stream

[BreezySLAM](https://github.com/simondlevy/BreezySLAM), pinned at commit `1170285cd42a88300eddd275fc3df36e642e3a2e`, was built from source in `/tmp/robotdog-breezyslam-20261022` on the Pi on 2026-10-22 after the previous temporary build disappeared. This avoids adding ROS or a system package. The bounded adapter in `scripts/run_robotdog_odometry.py` reads the installed YDLIDAR SDK and emits local LiDAR poses at about 10 Hz. It bins returns into 360 one-degree ranges, ignores the apparent front self-return within ±20 degrees and ranges outside 0.18–4.5 m, then runs BreezySLAM's `RMHC_SLAM`. It does not command motion. The Pi build is temporary and may disappear after reboot.

To run it while the robot is stationary, with the launcher radar view closed:

```sh
ssh -F robotdog.ssh.conf robotdog \
  'PYTHONPATH=/tmp/robotdog-breezyslam-20261022/python python3 -u - --duration 10' \
  < scripts/run_robotdog_odometry.py
```

Use `--points` after `--duration 10` to include full raw frames. Runs are capped at 120 seconds and close the scanner on normal completion or a stop signal. Poses are relative to the first processed scan. Short tests support using the output as the starting pose stream for the preset-scene demo; it is still relative odometry and accumulates drift without map-based correction. The current local-to-map transform uses the measured approximate convention x-forward, y-right, and left turns negative.

Three supervised live runs on 2026-10-11 are preserved under `data/robotdog/2026-10-11/` with conditions in `metadata.json`:

- Stationary: 99 frames over 9.95 s; final estimated drift 6.5 mm and -0.036 degrees. Median update time 2.36 ms.
- `turn(+10, runtime=1.0)`: 79 frames over 8.03 s; final estimated heading change -11.39 degrees. The user saw a clear turn and stable stop. Mid-turn yaw briefly changed in the wrong direction, so individual updates are not reliable enough for feedback control.
- `move_x(10, runtime=1.0)`: 79 frames over 7.96 s; final estimated planar displacement 8.7 cm, with x change 8.59 cm and yaw change 0.89 degrees. The user measured about 9–10 cm using a marked body reference point, and observed a stable stop with no visible turn. This single comparison supports translation estimation at this scale; it does not measure repeatability or long-path drift.
- `move_x(10, runtime=2.0)`: 120 frames over 12.11 s; final estimated planar displacement 18.3 cm, with x change 18.19 cm and yaw change 0.88 degrees. The user measured about 17–18 cm from a new marked start and observed a stable stop with no visible turn or anomaly. Together with the one-second trial, this supports short forward displacement estimation, but does not establish return-path accuracy, lateral-motion accuracy, or long-path drift.
- `move_x(-5, runtime=1.0)`: 80 frames over 8.07 s; final estimated planar displacement 6.0 cm backward, against a user tape estimate of about 7 cm from a new marked start. The user observed backward movement and a stable stop, without visible turn, slip, or anomaly. This verifies reverse-direction response at this speed but is not yet a continuous out-and-back trial.
- A continuous 16-second LiDAR run spanning `move_x(10, runtime=2.0)`, a 2-second stop, and `move_x(-5, runtime=2.0)` captured 160 frames. The final estimated pose was x = 3.19 cm, y = -1.48 cm, yaw = 3.17 degrees relative to the first scan. The user saw the dog end near the start and stop without anomaly, but the ground mark was not accurate enough for a numeric endpoint measurement. First-versus-final stationary scan profiles had a median absolute range difference of 6.7 cm at fixed SDK angles, or 1.7 cm after optimizing an integer angular shift within ±6 degrees; after the forward leg, the best shifted median difference was 18.0 cm. This supports a near return to the original scene but is not independent ground truth for the estimated pose.
- Repeated the same continuous forward-stop-backward sequence on 2026-10-22 with a fresh floor mark. The 160-frame run estimated x = 3.29 cm, y = -1.29 cm, yaw = 2.79 degrees, or 3.53 cm planar offset. The 2026-10-11 run estimated 3.52 cm planar offset; this close repeat shows consistency for this sequence. The user estimated the dog ended about 3 cm left and forward from the mark. Offset magnitude is close, but the measurement is approximate and LiDAR-to-body axes are not calibrated, so directional agreement is not established. The user observed a stable stop without visible turn, slip, or anomaly.
- Repeated `turn(+10, runtime=1.0)` on 2026-10-22 with a marked initial heading. BreezySLAM estimated -14.0 degrees; the user measured an approximately 14-degree left turn. Magnitudes agree, with the raw estimator yaw sign opposite a left-positive body convention in this trial. The dog stopped stably without slip or anomaly. Largest per-frame yaw change was 4.8 degrees in about 0.1 seconds, so the final angle is useful but the instantaneous stream still needs filtering or a better scan matcher before feedback control.
- Then ran `turn(-10, runtime=1.0)` from that orientation. BreezySLAM estimated +11.52 degrees; together the two estimates leave -2.48 degrees residual. The user saw the dog return to its starting heading with about 3 degrees residual, stopping stably without anomaly. This supports turn magnitude, sign mapping, and short-term angular closure; largest per-frame change remained 4.62 degrees, so it does not resolve transient jumps.
- A 10.1-second stationary run immediately after those turns produced 100 frames, 0.032 degrees yaw change, and a largest per-frame yaw change of 0.068 degrees. This makes ordinary stationary yaw noise an unlikely explanation for the multi-degree jumps during turning. Estimated x/y drift was about 1.44 cm in this run; only one stationary trial after motion, so translational drift still needs characterization.
- Tested a slower `turn(5, runtime=2.0)` to see whether slower motion reduces yaw jumps. The script did call `XGO.turn(5, runtime=2.0)`; the driver maps this to VYAW byte 133, then sends zero byte 127 after 2 seconds. A speed-10 turn maps to byte 140. `xgolib` writes the serial packet but provides no acknowledgement, so controller acceptance is not confirmed. The user saw no rotation; BreezySLAM estimated 0.1 degrees, and independent first/last scan-profile comparison found best angular shift 0 degrees. Evidence points to speed 5 being below effective turn response, not a skipped Python call. Do not use speed 5 for turning until a higher threshold is measured.
- `turn(7, runtime=1.0)` produced an approximately 14-degree left turn by the user's floor mark. BreezySLAM estimated -14.58 degrees and raw scan-profile comparison favored 14 degrees. Speed 5 for 2 seconds produced no turn, while speeds 7 and 10 for 1 second each produced about 14 degrees. The response is strongly nonlinear; test speed 6 in the opposite direction next to bracket the effective threshold.
- From the marked left offset, `turn(-6, runtime=1.0)` produced an approximately 12-degree right turn and returned near the prior heading. BreezySLAM estimated +12.38 degrees; raw profile shift was -14 degrees. Speed 5 did not move, while speed 6 did, bracketing the response threshold between command magnitudes 5 and 6 for this floor and posture. Positive speed 6 remains to be checked for symmetry.
- `turn(6, runtime=1.0)` showed no visible rotation, matching a 0-degree raw scan-profile shift and -0.03-degree SLAM estimate. It encodes VYAW byte 135, eight counts above zero byte 127. In contrast, `turn(-6, runtime=1.0)` moved right about 12 degrees. Effective turn response is asymmetric near deadband: positive 6 is ineffective while positive 7 works; negative 6 works. Use the already validated speed 10 for turns until command response is calibrated across both directions.
- `turn(-5, runtime=1.0)` also produced no visible turn; estimator remained at -0.004 degrees and the user confirmed stable stop without anomaly. Thus speed 5 is ineffective in both directions; at speed 6 response was asymmetric in the sampled stance. The usable conservative turn command remains speed 10.
- Repeated `turn(+10, runtime=1.0)` while recording XGO yaw/IMU before and after plus LiDAR odometry. The user observed about 10–15 degrees left, stable stop, and no anomaly. BreezySLAM ended at -11.89 degrees, with a largest frame step of 4.642 degrees and median compute time 2.443 ms. XGO `read_yaw()` changed from -71.80 to -65.46 degrees (+6.34), while the raw `read_imu()` orientation fields stayed zero; gyro fields did not show an obvious yaw response. This does not yet validate XGO yaw as a usable odometry source; confirm the register and IMU field mapping before sensor fusion. Raw captures: `data/robotdog/2026-10-22/turn10_imu.jsonl.gz` and `turn10_imu_xgo.jsonl.gz`.

Three speed-2 one-second forward pulses and one speed-5 one-second forward pulse also stopped normally, but produced movements too small for a useful tape comparison. The live estimator ran at about 10 Hz and computed each update in a few milliseconds. Brief heading errors occurred during turns. The first demo uses a short preset route with a hand-drawn map and start-pose initialization; it does not require map-based relocalization or IMU fusion.

## Useful local tools

- `scripts/inspect_robotdog.sh`: inspect OS, board, Python/XGO, serial devices, and Luwu installation over SSH.
- `scripts/read_robotdog_lidar.py`: bounded SDK scan reader, streamed to Pi as shown above.
- `scripts/run_robotdog_odometry.py`: bounded experimental BreezySLAM pose stream; reads LiDAR only.
- `scripts/robotdog_nav_web.py`: start the local browser map editor, A* planner, live LiDAR pose view, and supervised short-pulse route follower.
- `scripts/capture_robotdog_turn_imu.py`: bounded supervised turn capture with XGO yaw/IMU samples before and after; XGO construction sends reset/action 255.
- `scripts/move_robotdog_once.py`: one-shot low-speed movement helper; dry-run unless `--execute` is supplied. Constructing XGO still sends reset/action 255.
- `scripts/robotdog_repl.py`: local interactive REPL; remote worker is sent through SSH and is not installed as a persistent Pi service.
- `scripts/start_robotdog_repl.sh`: launcher for the local REPL.

## Current limits and next steps

The 2026-10-22 field run measured about 3 cm left-forward return offset; BreezySLAM estimated 3.53 cm planar offset. Speed-10 one-second turns estimated near the observed 10–15 degrees. A paired capture showed XGO `read_yaw()` changing +6.34 degrees for an observed 10–15-degree left turn, while BreezySLAM estimated -11.89 degrees; the raw IMU angle fields were zero. The browser prototype uses LiDAR relative odometry only and does not fuse XGO yaw.

The local navigation UI was opened at `http://127.0.0.1:8765`. Its 3×3 m, 5 cm sample grid plans around one sample obstacle, shows robot footprint inflation, exports/imports map JSON, and can simulate path following. The starting map is [sample-3x3-one-obstacle.json](../../web/robotdog_nav/maps/sample-3x3-one-obstacle.json); it is illustrative, not a survey of the current floor. A live read-only sensor session updated the robot pose in the browser at about 10 Hz; stop closed the session and both serial ports were free. No movement was commanded from the UI, and the full route controller has not been field-tested. To start the UI, run `python3 scripts/robotdog_nav_web.py` from the workspace. The sample dimensions and 29×15.5 cm robot footprint are editable estimates; replace them with field measurements before navigation. Short XGO motion pulses are capped at 0.35 seconds, but the robot has no verified independent hardware watchdog. The next step is to enter the measured open-area map, initialize the real start pose, then do one supervised integrated A* route run while the operator is beside the robot with a stop method ready. A longer route or failed localization still requires stopping rather than blind movement.
