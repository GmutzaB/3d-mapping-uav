# Raspberry Pi 5 scan server setup

Target: Raspberry Pi 5 running Ubuntu Server 24.04 with ROS 2 Jazzy, using the
`ubuntu` user account.

Status: **unverified on hardware; not yet tested on the Pi** as part of preparing this guide.
The commands below were checked against the server code and its README. Run the
setup on the bench first.

## 1. Overview and source of the code

The scan server serves finished LiDAR scans (PLY and PCD point clouds) and a
Three.js 3D viewer to phones connected to the Pi's Wi-Fi hotspot. Three.js is
included in `static/`, so the server and viewer do not need internet access while
running. The server does not import ROS 2 libraries; it only reads scan files that
another process, such as the ROS 2 scan recorder, has saved.

The server code is **not included in this documentation change**. Obtain it from
the team package `uav-app-build.zip`, in the `pi-scan-server/` folder
(`/workspace/uav-app-build/pi-scan-server/` on the team's development workspace),
based on that folder's `README.md`. That copy already includes the update 4
`server.py` and `preflight.py`, which are identical to the files in
`uav-app-update4/pi-scan-server/`, so no separate update is needed.

| File or folder | Purpose |
|---|---|
| `server.py` | HTTP server, command-line options, scan discovery |
| `scans.py` | Reads, cleans, reduces, and caches point clouds |
| `preflight.py` | Read-only health checks served at `/api/preflight` |
| `static/` | Browser 3D viewer and bundled Three.js files |
| `deploy/uav-scan-server.service` | systemd service definition |
| `deploy/setup-hotspot.sh` | Creates the `UAV-Scan` hotspot with NetworkManager |
| `make_sample.py`, `scans/` | Optional synthetic sample scan for testing |
| `tests/` | Automated tests |

The open PR #5 branch contains a separate scan server
(`ros2_ws/src/uav_lidar_bridge/uav_lidar_bridge/scan_server.py`). This guide
describes the `pi-scan-server` package above, which can also read the scan folders
written by the PR #5 recorder.

The server has no login. Anyone connected to the hotspot can read the scans, so use
a strong hotspot passphrase.

> Pending review: the proposed hotspot arm-state gate and the nftables forwarding
> rules are separate changes that are still pending review and are **not part of this setup**.

## 2. Copy the files to the Pi

On the Pi, connected over a network you can still use during setup, create the
folder that the service will serve scans from:

```sh
sudo mkdir -p /home/ubuntu/scans && sudo chown ubuntu:ubuntu /home/ubuntu/scans
```

On the computer holding the team package, go to the folder that contains
`pi-scan-server/` and copy it with either `rsync` or `scp`. Replace `<pi-host>`
with the Pi's current hostname or IP address.

```sh
rsync -av --exclude '__pycache__/' --exclude 'venv/' --exclude 'cache/' pi-scan-server/ ubuntu@<pi-host>:/home/ubuntu/pi-scan-server/
```

or:

```sh
scp -r pi-scan-server ubuntu@<pi-host>:/home/ubuntu/
```

This transfers the server into `/home/ubuntu/pi-scan-server/`, the fixed location
expected by the systemd unit. The service serves a different folder,
`/home/ubuntu/scans/`.

The rest of the commands in this guide run on the Pi as `ubuntu`, unless stated otherwise.

## 3. Python dependencies and virtual environment

Runtime imports are the Python 3 standard library and **numpy** only. The server
code itself imports the local modules `scans` and `preflight`, and `scans.py`,
`make_sample.py`, and the tests import numpy.

The deployed systemd service runs `/usr/bin/python3`, so install the Ubuntu numpy
package for the service:

```sh
sudo apt install python3-numpy
```

For manual runs and tests in a virtual environment, as in the server README:

```sh
cd /home/ubuntu/pi-scan-server
python3 -m venv venv && venv/bin/pip install numpy
```

If `python3 -m venv` is unavailable, install Ubuntu's virtual-environment package
with `sudo apt install python3-venv` and try again. Installing packages needs
internet access. A virtual environment does not change which Python the service
uses; install `python3-numpy` as well if you will run the service.

Run the tests from the server folder:

```sh
venv/bin/python -m unittest discover -s tests -v
```

The README form, `python3 -m unittest discover -s tests -v`, runs the same tests
with the system Python and `python3-numpy`.

## 4. Set up the UAV-Scan hotspot

The hotspot script requires NetworkManager. Ubuntu installations that use
systemd-networkd with hostapd and dnsmasq are not configured by this script; it
exits without changing anything and prints manual steps.

```sh
cd /home/ubuntu/pi-scan-server
sudo ./setup-hotspot.sh
```

The hotspot passphrase is set during setup and kept by the team; it is not
recorded in this guide or in the script. Enter it twice at the hidden prompt.
WPA2 requires 8–63 characters, and the script accepts only printable characters.
NetworkManager stores the passphrase in its connection profile.

The README also documents a non-interactive form using `UAV_AP_PSK`. Replace the
placeholder only if you use that form; the interactive prompt above avoids putting
the passphrase on the command line.

```sh
sudo UAV_AP_PSK='<team-passphrase>' /home/ubuntu/pi-scan-server/deploy/setup-hotspot.sh
```

Default settings:

| Setting | Value |
|---|---|
| Interface | `wlan0` |
| Network name (SSID) | `UAV-Scan` (override with `UAV_AP_SSID`) |
| Address | `10.42.0.1/24` |
| Radio | 2.4 GHz, channel 6 |
| Security | WPA2-PSK (or `UAV_AP_SECURITY=wpa3` for WPA3-SAE) |
| NetworkManager connection | `uav-hotspot`, autoconnect enabled |

Starting the hotspot takes over `wlan0`, so a connection to the Pi over its Wi-Fi
client connection may be lost. Use a local console or another available connection
when changing network settings.

The script does not configure `eth0`, the Unitree L2 LiDAR interface
(`192.168.1.2/24`). It compares the `eth0` addresses and routes before and after
and warns if they differ.

If the script lost its executable permission during copying, restore it with
`chmod +x /home/ubuntu/pi-scan-server/deploy/setup-hotspot.sh`.

Check status or stop the hotspot:

```sh
/home/ubuntu/pi-scan-server/deploy/setup-hotspot.sh --status
sudo /home/ubuntu/pi-scan-server/deploy/setup-hotspot.sh --down
```

Stopping the hotspot keeps the `uav-hotspot` connection profile. Because the
profile has autoconnect enabled, `--down` does not delete it.

## 5. Add scans and run the server manually

Put scans in the folder given to `--scans`:

| Layout | Ready when |
|---|---|
| Flat `*.ply` or `*.pcd` files directly in the folder | The file has not been modified for more than 3 s. Hidden files, `*.tmp`, and `*.part` files are ignored. |
| PR #5 folders `scan_*/map.ply` and `scan_*/scan.json` | `map.ply` exists and `scan.json` contains `"complete": true`. Otherwise the scan shows as still saving and requests for it return HTTP 409. |

The PR #5 recorder configuration uses `scan_dir: ~/scans`, which is
`/home/ubuntu/scans` for the `ubuntu` user. Symbolic links are never listed or
served. Supported formats are PLY (ASCII, binary little-endian, binary big-endian)
and PCD (ASCII, binary, binary compressed).

Scan names must start with a letter or digit and may contain only letters, digits,
spaces, and `_ . ( ) + -`. Names containing `..` are ignored.

To create a synthetic test scan:

```sh
cd /home/ubuntu/pi-scan-server
venv/bin/python make_sample.py
cp scans/sample_house.ply /home/ubuntu/scans/
```

`make_sample.py` always writes to `pi-scan-server/scans/sample_house.ply`, which is
why the service needs the copy into `/home/ubuntu/scans/`.

Start a local test server:

```sh
cd /home/ubuntu/pi-scan-server
venv/bin/python server.py --host 127.0.0.1 --scans ./scans --cache ./cache
```

If the systemd service is already running later, stop it before starting a manual
server on the same port:

```sh
sudo systemctl stop uav-scan-server
```

With the hotspot running, serve the same scans folder as the service:

```sh
cd /home/ubuntu/pi-scan-server
venv/bin/python server.py --host 10.42.0.1 --port 8000 --scans /home/ubuntu/scans --cache ./cache
```

Stop a manual server with Ctrl+C. From a second terminal, check the server:

```sh
curl http://10.42.0.1:8000/health
curl http://10.42.0.1:8000/api/scans
```

`/health` returns `{"ok": true}`. Use `127.0.0.1` instead of `10.42.0.1` if the
manual server was started with `--host 127.0.0.1`.

### Command-line options

`python3 server.py --help` lists the options. Relative paths are relative to the
current working directory; the defaults for `--scans` and `--cache` are relative
to the folder containing `server.py`.

| Option | Default | Meaning |
|---|---|---|
| `--host` | `10.42.0.1` | Address to listen on. Use `127.0.0.1` for local testing, or `0.0.0.0` to allow a phone on the same Wi-Fi to reach a test server. |
| `--port` | `8000` | TCP port. |
| `--scans` | `pi-scan-server/scans` | Folder containing flat `.ply`/`.pcd` files and/or `scan_*` folders. It must already exist. |
| `--cache` | `pi-scan-server/cache` | Writable folder for phone-sized copies. Created if missing. |
| `--max-cache-mb` | `512` | Cache limit. Each unit is 1,048,576 bytes, so 512 is 512 MiB (536,870,912 bytes). Least recently used entries are removed first. |
| `--max-concurrency` | `8` | Maximum number of requests handled at once. Additional requests get HTTP 503. |
| `--socket-timeout` | `30` | Connection timeout, in seconds. |
| `--verbose` | off | Write debug-level logs. |
| `--storage-warn-gb` | `10` | Preflight warning when free space is below this value, in GB (10⁹ bytes). |
| `--storage-fail-gb` | `2` | Preflight failure when free space is below this value, in GB. |
| `--temp-warn-c` | `70` | Preflight warning at or above this CPU temperature, in °C. |
| `--temp-fail-c` | `80` | Preflight failure at or above this CPU temperature, in °C. |
| `--lidar-interface` | `eth0` | Ethernet interface connected to the LiDAR. |
| `--lidar-ip` | `192.168.1.62` | LiDAR IPv4 address. |
| `--lidar-sample-seconds` | `1` | Time over which to check for received LiDAR-interface packets, in seconds; allowed range 0–5 s. |

The cache size, concurrency, and socket timeout must be positive. Storage
thresholds must satisfy 0 ≤ fail ≤ warn, and temperature thresholds must satisfy
0 < warn ≤ fail.

### What the server provides

| Request | Result |
|---|---|
| `GET /` | Browser 3D viewer |
| `GET /health` | `{"ok": true}` |
| `GET /api/scans` | JSON list of scans, newest first |
| `GET /api/scans/<name>/points` | Phone-sized **DSC1** copy |
| `GET /api/scans/<name>/replay` | **DSC2** copy in replay order |
| `GET /api/scans/<name>/original` | Full-resolution original file |
| `GET /api/preflight` | Read-only Pi health checks |
| `GET /scans`, `/scans/<name>`, `/scans/<name>/map.ply` | PR #5 aliases for the list, metadata, and original file |

The phone copy is reduced only when a cleaned scan has more than 1,500,000 points.
It then keeps one point per cubic voxel, starting at 0.02 m and increasing the
voxel size until the cloud fits. Coordinates are in metres, with Z up; in the phone
copy, X and Y are centred.

## 6. Run as a systemd service

The supplied unit runs the server automatically and reads `/home/ubuntu/scans`.
Make sure that folder exists before starting it.

```sh
cd /home/ubuntu/pi-scan-server
sudo cp deploy/uav-scan-server.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now uav-scan-server
journalctl -u uav-scan-server -f
```

The unit starts this command:

```sh
/usr/bin/python3 /home/ubuntu/pi-scan-server/server.py --host 10.42.0.1 --port 8000 --scans /home/ubuntu/scans --cache /var/lib/uav-scan-server/cache --max-cache-mb 512 --max-concurrency 8 --socket-timeout 30
```

| Unit setting | Effect |
|---|---|
| `User=ubuntu`, `Group=ubuntu` | Runs as the `ubuntu` user. |
| `Nice=15` | Lowers the server's CPU scheduling priority to leave capacity for ROS 2, the OAK-D pipeline, and MAVLink. |
| `CPUQuota=150%` | Limits the service to CPU time equivalent to 1.5 CPU cores. |
| `MemoryMax=1536M` | Limits memory to 1536 MiB (1,610,612,736 bytes). |
| `IOSchedulingClass=idle`, `TasksMax=64` | Uses idle disk I/O priority and limits the number of processes and threads. |
| `ReadOnlyPaths=/home/ubuntu/scans`, `ProtectHome=read-only` | The service can read scans but cannot modify them. |
| `StateDirectory=uav-scan-server` | Provides the writable cache at `/var/lib/uav-scan-server/cache`. |
| `Restart=on-failure`, `RestartSec=3` | Restarts after a failure, including when the server starts at boot before the hotspot address exists. |

Whether these limits leave enough capacity for the full ROS 2 stack is **not yet
tested on the Pi**.

To stop the service and return to a manual run, use `sudo systemctl stop uav-scan-server`.

## 7. Connect the iPhone app

1. On the iPhone, open **Settings > Wi-Fi** and join `UAV-Scan` using the team's
   hotspot passphrase. The hotspot has no internet, so iOS may show "No Internet
   Connection". Choose to stay connected.
2. Open **UAV Companion**. Allow Local Network access when prompted; the first
   launch may also ask for Bluetooth and Location access.
3. Open the **Scans** tab and tap the gear button. After a successful load, the
   header is hidden and a small floating gear remains in the upper-right corner.
4. Select the **Pi 5 Hotspot** preset or **Reset to Default**, both of which set
   `http://10.42.0.1:8000/`, then tap **Apply**. This is the app's default address.
5. Tap a scan to open it in 3D. The list refreshes every 4 s while the tab is
   visible; scans that are still saving are greyed out.

Alternatively, open `http://10.42.0.1:8000/` in the phone's web browser.

The current app also has a **Preflight** tab, which reads `/api/preflight`. The
earlier update 3 app has only **Scans** and **Locator**.

For testing against a server on a Mac, put the iPhone and Mac on the same Wi-Fi,
start the Mac server with `--host 0.0.0.0`, and enter `http://<mac-ip>:8000/` under
**Server URL**. Switch back to **Pi 5 Hotspot** afterwards.

The app is installed from Xcode on a Mac. An app signed with a free Personal Team
stops launching after 7 days and must be re-signed by running it again from Xcode.

## 8. Preflight checks

`preflight.py` is a module loaded by `server.py`; it has no separate command-line
interface. Copy it alongside `server.py`, and change its thresholds with the
`server.py` options listed above.

While the service is running:

```sh
curl http://10.42.0.1:8000/api/preflight
```

For a local test server on `127.0.0.1`:

```sh
curl http://127.0.0.1:8000/api/preflight
```

In the iPhone app, open the **Preflight** tab. The checks are read-only and do not
need root. Results are cached for 2 s.

| Check | What it reads | Warning | Failure |
|---|---|---|---|
| `storage` | Free space on the filesystem holding `--scans` | Below 10 GB | Below 2 GB |
| `cpu_temperature` | `/sys/class/thermal/thermal_zone0/temp` | 70 °C or higher | 80 °C or higher |
| `lidar_link` | `eth0` link state, the ARP entry for the LiDAR, and received packets sampled for 1 s | Link is up but the LiDAR has no complete ARP entry | No link, or interface missing |
| `power` | `vcgencmd get_throttled` (3 s timeout) | Throttling now, or under-voltage or throttling since boot | Under-voltage now |
| `server` | Server uptime and number of scans | Information only | Information only |

A value that cannot be read is reported as `unavailable`. `overall` is the worst
status among the four scored checks, ignoring unavailable checks unless all four
are unavailable. Therefore an overall `pass` can still include an unavailable
check; review each check individually.

A passing `lidar_link` check means the LiDAR answered on the network.
`data_flowing: true` means packets arrived on that interface during the sample.
Neither proves that the ROS 2 driver is publishing `/unilidar/cloud`. These checks
only report status; they do not prevent the drone from arming.

## 9. Troubleshooting

| Symptom | What to check |
|---|---|
| `scan folder not found (create it or pass --scans)` | Create the folder or correct `--scans`. The service expects `/home/ubuntu/scans`. |
| `cannot start server` in the logs | Confirm the hotspot address exists with `setup-hotspot.sh --status`, and check that no other server is using port 8000. Also check that the cache folder is writable. |
| `ModuleNotFoundError: No module named 'numpy'` | Install `python3-numpy` for the system Python used by the service, or install numpy into the virtual environment for manual runs. |
| `ModuleNotFoundError` for `preflight` or `scans` | Copy the complete `pi-scan-server` folder; `server.py` needs both modules beside it. |
| Hotspot script says NetworkManager is not installed or not running | Check NetworkManager. The script supports only NetworkManager and changes nothing if it exits for this reason. |
| `passphrases do not match` or `passphrase must be 8-63 characters` | Run the hotspot script again and enter the same 8–63 printable characters twice. |
| `wireless interface wlan0 not found` | The script could not find `wlan0`. Confirm the Wi-Fi interface name before changing anything. |
| Phone cannot open `http://10.42.0.1:8000/` | Confirm the phone is still on `UAV-Scan`, the service is running, and the app uses the **Pi 5 Hotspot** preset. Check `journalctl -u uav-scan-server -f` and the app's Local Network permission. |
| A scan is missing or the list is empty | Check that the file is in the served folder, that `ubuntu` can read it, and that its name meets the rules in section 5. Symbolic links and nested files outside `scan_*` folders are not listed. |
| HTTP 404 | The scan, or the file being served, could not be found or opened. Check the name and file permissions, and that `static/` was copied completely. |
| HTTP 409 | The scan is still saving. Wait more than 3 s for a flat file; for a folder scan, check that `map.ply` exists and `scan.json` has `"complete": true`. |
| HTTP 422 | The file is unsupported, malformed, or over a limit: header at most 64 KiB and 512 lines, at most 50,000,000 declared points, and file at most 2 GiB. The server log has the details. |
| HTTP 503 | The server is busy or low on memory. Retry shortly, or try a smaller scan. |
| HTTP 500 | Check the server log for the underlying error, such as a cache I/O failure. |
| `power` is `unavailable` | Run `vcgencmd get_throttled` on the Pi as `ubuntu`. If it fails, the server reports power status as unavailable. |
| `lidar_link` is `warn` or `fail` | Check LiDAR power, the Ethernet cable, and whether the LiDAR address matches `--lidar-ip`. |
| App's Preflight tab says the server has no `/api/preflight` | The Pi is running an older server. Copy the current `server.py` and `preflight.py`. |
