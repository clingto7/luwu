# Pi navigation panel deployment

The panel serves its page, JavaScript, sample map, API and SSE stream from one
HTTP origin. HTTP Basic authentication is optional. With both credential
variables empty, browsers open the panel without a login prompt. On an isolated
robot hotspot this is convenient, but every device connected to that hotspot
can call the robot control APIs. Set both variables on a shared private LAN if
you want a browser login prompt. Bind the service only to the Pi's robot
hotspot or another explicitly selected private interface; never bind it to a
public or wildcard address. HTTP is unencrypted, so use only a trusted private
network either way.

## Install a reviewed revision

On the Pi, clone a reviewed release of this repository to `/opt/robotdog-nav`
and build the bundled BreezySLAM Python extension for that Pi's Python version.
The Luwu OS image must already provide `ydlidar` and `xgolib`; the build also
requires its Python development headers and a C compiler. Keep source
changes on the development Mac. A typical setup is:

```sh
sudo git clone https://github.com/clingto7/luwu.git /opt/robotdog-nav
sudo chown -R luwu:luwu /opt/robotdog-nav
cd /opt/robotdog-nav
git rev-parse --short HEAD
cd third_party/BreezySLAM/python
python3 setup.py build_ext --inplace
cd /opt/robotdog-nav
PYTHONPATH=third_party/BreezySLAM/python python3 -c 'from breezyslam.algorithms import RMHC_SLAM; print("BreezySLAM OK")'
```

Before handing a new dog to a group, close any program using its serial ports
and run the one-command hardware check from an interactive Pi terminal:

```sh
cd /opt/robotdog-nav
python3 scripts/check_robotdog_hardware.py --motion
```

This checks LiDAR frames and odometry first. The short forward and turn probes
begin only after the on-site operator enters `MOVE`; keep at least 1 m clear
around the dog and be ready to stop it. The script prints a `SUMMARY` JSON
record and exits nonzero if any check fails. Omit `--motion` for a sensor-only
check. Over SSH, allocate a terminal with `ssh -t` so confirmation can be
entered. This probe does not replace the field route acceptance below.

The service runs as
`luwu` and joins `dialout` for serial device access; adjust the unit if another
same-model installation uses a different account or device group.

Create `/etc/robotdog-nav.env` from the tracked example, then set the Pi's
private interface address. Leave both credential values empty to disable the
browser login prompt, or set both to enable HTTP Basic authentication:

```sh
sudo install -o root -g root -m 0600 deploy/robotdog-nav.env.example /etc/robotdog-nav.env
sudoedit /etc/robotdog-nav.env
```

Install and start the systemd unit:

```sh
sudo install -o root -g root -m 0644 deploy/robotdog-nav.service /etc/systemd/system/robotdog-nav.service
sudo systemctl daemon-reload
sudo systemctl enable --now robotdog-nav.service
sudo systemctl status robotdog-nav.service
```

Open `http://<pi-private-address>:8765/` from a browser connected to that
private network. If credentials are configured, enter them when prompted.
Check logs with
`sudo journalctl -u robotdog-nav.service -f`. Port and bind address can be
changed in `/etc/robotdog-nav.env`; restart the unit after edits.

## Manual field acceptance (operator supervised)

Record this checklist for each target Pi deployment. One operator must stay
beside the dog at the stop control and be able to stop it immediately. An
additional observer is optional. Keep the dog physically
restrained or otherwise motion-safe until the explicit navigation step. Do not
mark a step passed unless it was performed on the target Pi with the robot.

### Second-browser, host and LiDAR checks

1. Record the deployment revision, Pi address, service port, browser/device,
   date, operator and optional observer. Confirm the browser is on the robot's trusted
   private network and open the page from a second client (not the Pi itself).
2. Open the page without a login prompt when running on the dedicated hotspot,
   then confirm the map, status and live SSE updates load. If Basic Auth is
   enabled for a shared private LAN, authenticate first. Record whether host,
   LiDAR, XGO arm and navigation state are shown as separate statuses. Refresh
   the page and confirm the status recovers.
3. Use **连接机器狗主机**. Confirm the host status reports service/device
   health while XGO remains **未设防**. Do not infer that XGO was initialized
   from host connectivity.
4. With LiDAR stopped, set the blue start cell and enter the measured initial
   heading in degrees (0° means map-up). Record the selected map coordinates,
   heading, and how the robot's nose aligns to the map. Start LiDAR odometry;
   confirm its running status and fresh pose. Confirm the selected heading is
   reflected by the anchored pose/heading arrow and that the start/heading
   cannot be edited during the session.
5. Stop LiDAR. Confirm the UI reports stopped, pose freshness clears, and the
   serial reader releases the device. Restart once and confirm a new session
   produces fresh pose data. Record startup delay, update rate if visible, and
   any errors. Do not arm XGO for these checks.

### Supervised navigation check

1. Confirm the physical scene is clear, obstacles match the entered map, the
   dog is stable, and the operator remains beside it at the established stop
   control, ready to stop immediately. Record the scene and start/goal.
2. Start LiDAR and verify a fresh, plausible pose and the chosen heading. Plan
   the route. Before arming, check the route and footprint against the physical
   scene. If anything is uncertain, stop here.
3. Check the on-page supervision confirmation and explicitly select
   **连接并设防**. Verify the page reports XGO armed. Start navigation only by
   the explicit navigation button while remaining at the stop control. Watch
   the full run; stop immediately for unexpected motion, poor
   localization, an obstacle/map mismatch, or any unsafe condition.
4. Record whether the dog reached the goal region and whether it stopped there
   without another command. Also record route, elapsed time, pose behavior,
   observed deviation, stop behavior, interventions, errors and logs. A failed,
   interrupted or partial run is not a pass; document the concrete blocker.
5. After the run, use the existing stop action if needed, stop LiDAR, and
   confirm the UI shows the resulting states. Do not repeat a run until the
   operator has rechecked the scene and setup.

For the live inflation escape regression, only use a mapped pose that is
inside the inflated clearance band while still in a raw-free map cell. Confirm
the displayed route first exits that band, then remains outside it on the way
to a goal outside the band. Stop the run if the route crosses a raw obstacle,
the pose enters a raw obstacle cell, the goal is in the inflated band, or the
planner reports no safe exit. Record whether escape and continued navigation
worked; do not treat a simulator result as field acceptance.

### Acceptance record

| Field | Record |
| --- | --- |
| Date / operator / optional observer | 2026-12-02 / operator-reported field re-test; identity not recorded |
| Pi address / service port / deployment revision | hotspot deployment / 8765 / 5b6ba12 |
| Second browser and private network | Chrome Incognito on Mac at 172.20.10.3 opened the panel on the Pi hotspot; page rendered without login, assets/map/API returned 200; no motion request sent |
| Host status without XGO arm | Connection step not run; initial API snapshot showed host disconnected and XGO unarmed |
| Initial map cell / heading and alignment | Not recorded for the complete route report |
| LiDAR start, fresh pose, stop and restart | Not recorded for the complete route report |
| Scene / route / goal | Complete route to goal reported by operator; scene and route details not recorded |
| Supervised goal arrival and autonomous stop | Operator later confirmed that a complete route reached the goal and stopped autonomously. Run date, scene, revision and telemetry were not supplied in that confirmation; retain those as unrecorded rather than infer them. |
| Live inflation escape regression | Passed on 2026-12-02; operator reports the replan/escape behavior worked well |
| Deviations / interventions / stop actions | Not recorded for the complete route report |
| Journal or telemetry references / verdict | No logs supplied for the complete route report; operator-reported arrival and autonomous stop passed |

The operator's later confirmation of goal arrival and autonomous stopping is
recorded here as user-reported field evidence. The table still lacks the
per-run measurements and logs required for a fully documented acceptance
record; this does not mean the complete route was untested.

For local development, optionally set both `ROBOTDOG_NAV_USERNAME` and
`ROBOTDOG_NAV_PASSWORD` to enable Basic Auth; leave both empty to disable it.
Set `ROBOTDOG_NAV_BIND` / `ROBOTDOG_NAV_PORT` as needed before running
`python3 scripts/robotdog_nav_web.py`. The default bind is loopback, and public
or wildcard bind addresses are rejected.
