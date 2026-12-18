# TeleVision: ZED video to the Apple Vision Pro, camera that follows the head

Stereo video from a ZED Mini to a WebXR headset (Apple Vision Pro), based
on [Open-TeleVision](https://github.com/OpenTeleVision/TeleVision). The
headset's head pose comes back as the ROS topic `/television/head_pose`
(`geometry_msgs/PoseStamped`, X forward, Y left, Z up), and the ZED's
2-servo mount follows it.

Runs in Docker on any Linux machine with an NVIDIA GPU. All commands from
this folder; `make help` lists them.

## What you need

- A Linux machine with an NVIDIA GPU (driver >= 570), Docker, and a free
  **USB 3 port** for the ZED.
- The ZED Mini with its own USB 3 cable, plugged **directly into the
  machine**. Through a hub or dock only the ZED's sensors show up and the
  camera fails to open (`lsusb -d 2b03:` must list two lines, `camera`
  and `HID Interface`).
- The camera mount's U2D2 (serial `FTBEO5IA`; the GELLO's is `FTBEO7H2`),
  plugged into the machine too.
- The headset on a **5 GHz Wi-Fi that reaches the machine**. The lab's
  Wi-Fi is 2.4 GHz only: it works, with more and uneven delay. The
  machine's own hotspot (below) is what gave the low delay measured on
  2026-12-07 (a pair of images takes 3 ms to send, 60 pairs/s).

## Once per machine

1. NVIDIA driver >= 570 (`nvidia-smi`) and the
   [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html):

       # Ubuntu: add NVIDIA's repository first (link above). Arch: from the repos.
       sudo apt install nvidia-container-toolkit    # or: sudo pacman -S nvidia-container-toolkit
       sudo nvidia-ctk runtime configure --runtime=docker
       sudo systemctl restart docker

2. Build and start (plug the ZED in first):

       make setup
       make udev           # sudo: lets the container open the ZED
       make usb-latency    # sudo: the mount's U2D2 answers in 1 ms, not 16

3. Network for the headset. Pick one:

   - **Hotspot from this machine (recommended, 5 GHz).** The Wi-Fi card
     must support AP mode on 5 GHz (`iw list`: `* AP` under "Supported
     interface modes" and 5xxx MHz channels). The card can't stay on the
     lab's Wi-Fi at the same time: for internet plug an Ethernet cable
     (the hotspot shares it with the headset).

         nmcli dev wifi hotspot ifname wlan0 con-name television ssid television band a channel 36 password <choose one>

     The machine is `10.42.0.1` on it. Later: `nmcli con up television`
     to start it again, `nmcli con down television` to go back to the
     normal Wi-Fi. If the headset "connects" but never gets an address,
     the firewall is dropping its DHCP: `sudo ufw allow in on wlan0`.
   - **Same local network** (2.4 GHz in the lab): use the machine's IP,
     and `make stream LOW=1` (below).
   - **Tailscale** (machine and headset in the same tailnet): any network,
     but a relay (`tailscale ping <headset>` says `via DERP`) adds delay.
     `make stream LOW=1` too.

4. HTTPS certificate (WebXR pages only open over HTTPS). One of:

   - **Own CA** (hotspot or local network):

         make cert

     It covers this machine's addresses (`HOSTS="..."` to add, e.g.
     `10.42.0.1`). Get `certs/ca/rootCA.pem` to the headset: the easiest
     is to serve it,

         mkdir -p /tmp/ca && cp certs/ca/rootCA.pem /tmp/ca/ && python3 -m http.server 8000 --directory /tmp/ca --bind <this machine's IP>

     then on the headset open `http://<ip>:8000/rootCA.pem` in Safari and
     allow the profile download. Then: Settings > General > VPN & Device
     Management > the `mkcert` profile > Install; then Settings > General >
     About > Certificate Trust Settings > turn `mkcert` on. "Certificate
     Trust Settings" only appears once the profile is installed. Stop the
     HTTP server afterwards (Ctrl+C). Rerun `make cert` if the address
     changes. To use the same CA on another machine (no new profile on the
     headset), copy `certs/ca/` there before its `make cert`.
   - **Tailscale:** `make cert-tailscale` (HTTPS enabled in the tailnet's
     admin console; lasts 90 days).

   Never commit or share `certs/`: it holds the private keys.

5. On the headset: Settings > Apps > Safari > Advanced > Feature Flags >
   WebXR on.

6. Firewall, if there is one: `sudo ufw allow in on wlan0` for the hotspot,
   or `sudo ufw allow 8012` (and 8000 while serving the CA) otherwise.

## Each session

Before either guide: ZED directly in a USB 3 port, mount's U2D2 in, then
`make run` (the container takes the devices present at that moment: if
you plug the ZED in later, `make stop && make run`). `make stop` at the end.

### A. Hotspot 5 GHz (best delay)

1. `nmcli con up television`. Headset: Wi-Fi `television`.
2. `make stream`. The log must say `camera 60 fps`.
3. Headset, Safari: `https://10.42.0.1:8012`, "Enter VR". Bookmark it.
4. Second terminal: `make neck LIVE=1` (next section).
5. At the end: `nmcli con down television` (back to the normal Wi-Fi).

### B. Lab Wi-Fi 2.4 GHz (no hotspot, more delay)

1. Machine and headset on the lab's Wi-Fi (`nmcli con down television`
   if the hotspot is on). Close the desktop's Wi-Fi menu: while it is
   open the machine scans for networks and the video freezes.
2. The machine's IP: `ip -4 addr show wlan0`. If it isn't in the
   certificate, `make cert` (same CA: nothing new on the headset).
3. `make stream LOW=1` (JPEG 60: ~40 Mbit/s instead of ~60, the same
   60 pairs/s; if the log still says `SLOW NETWORK`, add `RES=VGA ROWS=1`).
4. Headset, Safari: `https://<that IP>:8012`, "Enter VR".
5. Second terminal: `make neck LIVE=1`.

"This connection is not private" on the headset = the CA isn't trusted
yet (step 4 of the setup).

Without the ZED or the headset: `make stream-fake` (test pattern: `L` in the
left eye, `R` in the right one, the orange bar in front of the grid), then
`make test-stream` checks it like a headset would, or open
`https://localhost:8012` in a browser on this machine.
`make head-echo` prints the head pose while a headset is in VR.

## Camera that follows the head

The ZED's mount has 2 servos (ID 1 up/down, ID 2 left/right). With
`make stream` running, in a second terminal:

1. **Camera to neutral by hand** (torque is off):

       make neck-read

   shows the angles live; turn and tilt the camera until it reads about
   yaw 55 and pitch 275 (within 5°, or `make neck` refuses). Ctrl+C.
   The servos only accept 0..360°, so the camera's "forward" can't sit
   near yaw 0: if it does, turn the mount's base instead of the camera.
2. **Dry run** (nothing moves), headset on, in VR:

       make neck

   Face the direction the camera points, look straight ahead and keep
   still for 1 s until `Reference set`: that head direction becomes the
   camera's neutral. Turn left, right, up, down and check the goals'
   signs. Don't turn your body during a run. Ctrl+C.
3. **Live:**

       make neck LIVE=1

   Defaults (worked on 2026-12-07): up to 40° from neutral (cut to the
   mount's ends: pitch stops 23° up), 60°/s, 20 Hz, P gain 800. For a run:
   `RANGE=10 SPEED=10` (a new mount or machine: start there), `RATE=`,
   `P_GAIN=`, `I_GAIN=`. Ctrl+C turns the torque off; if it couldn't,
   `make neck-off`.

It stops by itself (torque off) when: the head pose stops for 2 s (headset
off or out of VR), a servo stays more than 5° + 0.3 s of travel from its
goal (stuck or pushed; at 60°/s that is 23°), a servo reports a hardware
error, or the bus fails. The log prints `head yaw/pitch`, each servo's
`goal` and `now`, and every 5 s `Bus time per tick` (must stay below the
period: at 20 Hz it is ~24 of 50 ms; 30 Hz doesn't fit yet).
`make test-neck` checks all this with fake servos.

## Delay: what to look at

Every 5 s the stream logs, per pair of images sent: `waited` (camera
grab to its turn), `encoded` (JPEG) and `sent` (the websocket send: the
network's time for one pair), and `delivered/s`. On the laptop's 5 GHz
hotspot, 2026-12-07: `waited 8 ms, encoded 3 ms, sent 3 ms` at 30 pairs/s,
and 60 pairs/s (now the default) felt better. `SLOW NETWORK` means the
headset's link can't keep up: 5 GHz, or lower `QUALITY` / `RES`. The
headset only ever gets the newest pair; older ones are dropped, never
queued. What's left is the camera's own capture and the headset's
rendering, which we don't control.

Settings: `ros2_ws/television_teleop/config/stream.yaml` and `neck.yaml`,
then restart. For one run: `make stream HZ=30 QUALITY=60 RES=VGA ROWS=1`,
`make neck LIVE=1 RANGE=... SPEED=... RATE=...`.

## Tests

`make test-unit` (no hardware), `make test-stream` (against
`make stream-fake`), `make test-neck` (fake servos and head).

## Status (December 2026)

**Verified** (2026-12-07, a laptop with an NVIDIA GPU, the real ZED Mini,
mount and Apple Vision Pro):

- Video at 60 pairs/s on the laptop's 5 GHz hotspot (`sent` 3 ms).
- On the lab's 2.4 GHz Wi-Fi with `make stream LOW=1`: no pair dropped
  (58 of 58 delivered), `sent` 2-3 ms.
- `make neck LIVE=1` with the defaults (40°, 60°/s, 20 Hz): the camera
  follows the head over the whole range.

**Not done yet:**

- Running it on the lab tower. It needs a 5 GHz link for the headset (its
  own Wi-Fi card as a hotspot, a USB Wi-Fi adapter, or a small 5 GHz access
  point wired to it), `make usb-latency` once, and the same `certs/ca/` so
  the headset keeps trusting it.
- Neck at 30 Hz: the bus takes ~24 ms per tick; it needs Dynamixel Sync
  Read/Write first.
- Neck: `I_GAIN` for the last degree of error, not tuned.
- Less delay: VGA at 100 fps or a lower exposure, not tried.
- From Open-TeleVision, only the video and the head are ported: hand
  tracking to a robot and the imitation learning (`act/`) are not.
