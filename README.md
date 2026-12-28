# g7pro-audio

Userspace PipeWire **full-duplex headset bridge** (48 kHz stereo output + 24 kHz mono mic) for the **GameSir G7 Pro (`3537:109c`)** over its 2.4G Xbox Wireless (GIP) dongle on Linux.

- **No `xone-dkms` or custom kernel module** — works with the stock in-tree `xpad` driver.
- **No root needed at runtime** — runs as an ordinary user process via `uaccess`.
- **Tiny & zero-bloat** — single C11 file (`libusb-1.0` + `libpipewire-0.3`), ~2 MB RAM.
- **Low latency** — ~18–23 ms host/USB output delay (`256/48000` PipeWire quantum + `2×6` = 12 ms USB ISO pool + tight ring).
- **Dynamic PipeWire devices** — creates **GameSir G7 Pro Headset** (`g7pro-headset`) and **GameSir G7 Pro Mic** (`g7pro-mic`) when the dongle connects, removes them cleanly on disconnect, and never hijacks your default devices.
- **On-demand handshake** — if earbuds weren't plugged in at connect time, `if0`/`xpad` stay untouched until you select the headset or mic in your audio settings, which triggers the handshake automatically.

## Requirements

- Linux with PipeWire (`libpipewire-0.3` dev headers) and `libusb-1.0` dev headers
- A C11 compiler (`cc`) and `pkg-config`
- `udev` access for `3537:109c` (see below)

## Install

### 1. udev rule (one-time)

If your distro doesn't already tag `3537:109c` with `uaccess`, install the example rule:

```sh
sudo install -m 644 contrib/70-xbox-gip-3537-109c.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger --subsystem-match=usb
```

Then unplug and replug the 2.4G dongle.

### 2. Build & install

```sh
make
make install-user   # installs to ~/.local/bin/g7pro-audio (no sudo)
```

### 3. Optional systemd user service

```sh
install -Dm644 contrib/g7pro-audio.service ~/.config/systemd/user/g7pro-audio.service
systemctl --user daemon-reload
systemctl --user enable --now g7pro-audio.service
```

Check logs anytime with `journalctl --user -u g7pro-audio -f`.

## Usage

```sh
g7pro-audio                 # PipeWire sink + mic mode (default)
g7pro-audio --vol 60        # headset hardware volume 0–100 (default 80)
g7pro-audio --no-handshake  # skip the interface-0 handshake, stream directly
g7pro-audio --tone          # hardware test: 2.5 s C-major chime, no PipeWire
g7pro-audio --sine          # hardware test: flat 5 s 440 Hz sine, no PipeWire
g7pro-audio --debug         # verbose logging (-v), incl. USB/ring/EP3 IN stats
g7pro-audio --help
```

Select **GameSir G7 Pro Headset** / **GameSir G7 Pro Mic** in KDE Sound Settings, `pavucontrol`, or `wpctl` whenever you want to route audio through the controller's 3.5 mm jack.

## How it works

Verified live against real GameSir G7 Pro (`3537:109c`) hardware, cross-checked against [`dlundqvist/xone`](https://github.com/dlundqvist/xone):

| Interface | Endpoints | Owner |
|---|---|---|
| 0 (`FF/47/D0`) | EP2 interrupt OUT `0x02` / IN `0x82` (64 B) — GIP control | `xpad` (gamepad) |
| 1 alt 1 (`FF/47/D0`) | EP3 iso OUT `0x03` / IN `0x83` (228 B, `bInterval 1`) — audio | `g7pro-audio` |

1. **Brief `if0` handshake:** claims interface 0 with `libusb_set_auto_detach_kernel_driver(h, 1)`, drains EP2 IN, and sends (sequence `1..255`, skipping `0`):
   - `PWR_ON` c0: `05 20 seq 01 00`
   - `PWR_SLEEP` c1: `05 21 seq 01 01`
   - `FMT` c1: `08 21 seq 03 02 09 10` (`in=0x09` 24 kHz mono mic, `out=0x10` 48 kHz stereo S16LE) — waits for `08 21 .. 03 02 09 10` echo
   - `PWR_ON` c1: `05 21 seq 01 00`
   - `VOL` c1: `08 21 seq 08 03 04 <vol> 50 100 00 00 00` — verifies post-command echo (`08 21 .. 08 03 84 <vol|0x80> ...`)
2. **Immediate `if0` release:** the kernel auto-reattaches `xpad` for gamepad input while `g7pro-audio` keeps interface 1 alt 1.
3. **Full-duplex ISO streaming on `if1` alt 1:**
   - **OUT (`EP3 0x03`):** 6 async transfers × 2 packets (12 ms in flight, 10 ms slack). Each 198 B packet is `{60 21 seq C0 81 00}` + 192 B S16LE stereo PCM (48 frames / 1 ms).
   - **IN (`EP3 0x83`):** 1 continuous 8-packet transfer. Each 54 B packet is `{60 21 seq 32}` + LE16 `flow_rate` (`c0 00` = 192) + 48 B S16LE mono PCM (24 frames @ 24 kHz / 1 ms).
4. **PipeWire side:** one `pw_thread_loop` hosting:
   - Sink `g7pro-headset` (`PW_DIRECTION_INPUT`, `Audio/Sink`, `S16LE / 48 kHz / 2ch`, `256/48000`) backed by a 4096-frame lock-free SPSC ring (trimmed `768 → 384`).
   - Source `g7pro-mic` (`PW_DIRECTION_OUTPUT`, `Audio/Source`, `S16LE / 24 kHz / 1ch`, `128/24000`) backed by a 4096-sample lock-free SPSC ring (trimmed `1024 → 512`).
5. **Reconnect & hot-plug handling:**
   - Waits 1 s after a fresh dongle plug-in and retries up to 3 times (2 s apart) so the RF link has time to announce `client=1`.
   - If earbuds still aren't plugged in, leaves `if0`/`xpad` untouched and re-runs the handshake the moment you select the sink or mic in PipeWire (3 s cooldown).
   - Drains all in-flight transfers before closing libusb for crash-free restarts.

## Known limits & notes

- **Tested device:** GameSir G7 Pro (`3537:109c`) over 2.4G Xbox GIP mode only (one dongle per process). Other GIP controllers/dongles may work with different VID/PIDs if their descriptors match, though none have been tested.
- **Polling rate in GIP mode:** the `3537:109c` dongle's own USB descriptor sets `EP2 IN bInterval=2` (500 Hz) and `EP2 OUT bInterval=4` (250 Hz); 1000 Hz is not exposed over USB in Xbox GIP mode.
- **Hardware noise floor:** the controller's 3.5 mm jack has a noticeable analog amp noise floor (hiss). Lowering hardware `--vol` while raising PipeWire software volume can help slightly.
- **Hardware volume:** `--vol` is sent once during the handshake; PipeWire sink volume adjusts software level independently.
- **Simultaneous direct-libusb games:** if a game/app claims interface 0 exclusively (bypassing `xpad`), it cannot run the initial `if0` handshake while the game holds interface 0 — connect the headset first (or use `--no-handshake` if already initialized). Untested in-game with Forza Horizon 6 direct-GIP trigger rumble.

## Acknowledgments

Protocol details verified against the [`dlundqvist/xone`](https://github.com/dlundqvist/xone) and [`medusalix/xone`](https://github.com/medusalix/xone) Linux kernel drivers.

*Disclosure: much of the code, protocol debugging, and documentation in this repository was written with AI assistance and tested/verified on real hardware.*

## License

MIT — see [LICENSE](LICENSE).
