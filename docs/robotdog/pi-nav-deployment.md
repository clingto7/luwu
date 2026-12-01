# Pi navigation panel deployment

The panel serves its page, JavaScript, sample map, API and SSE stream from one
HTTP origin. It requires HTTP Basic credentials for every request; current
browsers show their built-in credential prompt. Bind it to the Pi's address on
the robot's private hotspot or explicitly selected private LAN. Do not bind it
to a public interface. Basic authentication is not encrypted, so use only a
trusted private network.

## Install a reviewed revision

On the Mac, commit and review the source revision first. On the Pi, obtain that
revision in `/opt/robotdog-nav` using the project's approved source transfer
process; do not edit source files on the Pi. Ensure the Pi has the Python
runtime and robot hardware dependencies already installed. The service runs as
`luwu` and joins `dialout` for serial device access; adjust the unit if another
same-model installation uses a different account or device group.

Create `/etc/robotdog-nav.env` from the tracked example, then set the Pi's
private interface address and a unique password:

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
private network, then enter the configured credentials. Check logs with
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
2. Authenticate and confirm the page, map, status and live SSE updates load.
   Record whether host, LiDAR, XGO arm and navigation state are shown as
   separate statuses. Refresh the page and confirm the status recovers.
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

### Acceptance record

| Field | Record |
| --- | --- |
| Date / operator / optional observer | Not yet run |
| Pi address / service port / deployment revision | Not yet run |
| Second browser and private network | Not yet run |
| Host status without XGO arm | Not yet run |
| Initial map cell / heading and alignment | Not yet run |
| LiDAR start, fresh pose, stop and restart | Not yet run |
| Scene / route / goal | Not yet run |
| Supervised goal arrival and autonomous stop | Not yet run |
| Deviations / interventions / stop actions | Not yet run |
| Journal or telemetry references / verdict | Not yet run |

For local development, set `ROBOTDOG_NAV_USERNAME`, `ROBOTDOG_NAV_PASSWORD`,
and optionally `ROBOTDOG_NAV_BIND` / `ROBOTDOG_NAV_PORT` before running
`python3 scripts/robotdog_nav_web.py`. The default bind is loopback. Missing
credentials prevent startup.
