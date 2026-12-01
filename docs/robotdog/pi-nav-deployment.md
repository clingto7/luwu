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

For local development, set `ROBOTDOG_NAV_USERNAME`, `ROBOTDOG_NAV_PASSWORD`,
and optionally `ROBOTDOG_NAV_BIND` / `ROBOTDOG_NAV_PORT` before running
`python3 scripts/robotdog_nav_web.py`. The default bind is loopback. Missing
credentials prevent startup.
