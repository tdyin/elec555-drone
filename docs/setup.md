# Host setup and pinned versions (A03, partial)

Recorded 2026-10-26 on the machine used for the A04 bench check. AI-deck toolchain items are still open because no AI-deck is detected (see [hardware.md](hardware.md)).

## Host

| Item | Value |
| --- | --- |
| OS | Linux Mint (Ubuntu 24.04 base), kernel 7.0.0-38-generic, x86_64 |
| Python | 3.13.9 (miniconda) in project `.venv` |
| Packages | `requirements-lock.txt`; Crazyflie client library `cflib==0.1.34` (`pip install -e '.[hardware]'`) |
| User groups | `plugdev` (required by the udev rules) |

`/etc/udev/rules.d/99-bitcraze.rules` was already present and grants `plugdev` access to:

- Crazyradio `1915:7777` and its bootloader `1915:0101`
- Crazyflie over USB `0483:5740`

## Detected devices

| Device | Evidence |
| --- | --- |
| Crazyradio (PA) dongle | `lsusb`: `1915:7777 Nordic Semiconductor ASA Bitcraze Crazyradio (PA) dongle` |
| Crazyflie 2.1 over USB | `lsusb`: `0483:5740`; `cflib` scan lists `usb://0` |
| Crazyflie over radio | `cflib` scan: `radio://0/80/2M` (default address `E7E7E7E7E7`) |

## Installed firmware

Updated 2026-10-26 13:40 with owner approval to release **2026.10** (`firmware-cf2-2026.10.zip`, SHA-256 `080087c366a0eba3fe98bd14e99725416599bada268ce7ed51f80c91523e77c2`) from [crazyflie-release](https://github.com/bitcraze/crazyflie-release/releases/tag/2026.10).

| Item | Now | Before |
| --- | --- | --- |
| STM32 firmware | `2026.08`, build `54f31e243a0b`, `CLEAN` | `2025.09.1`, build `6532d3876741` |
| nRF51 firmware | `2026.08 (CF21)` | `2025.02 (CF21)` |
| nRF51 bootloader + SoftDevice | `2024.10.0`, S130 (unchanged; flasher skipped it) | same |
| AI-deck ESP32 | **Original firmware `2025.02`** (`aideck_esp.bin`, OTA 2026-10-28); was NanoCockpit `2026.10` from the release zip 2026-10-26 to 10-28 | unknown (`AIDECK: Not setting up WiFi`) |
| AI-deck GAP8 | **`aideck_gap8_wifi_img_streamer_with_ap.bin` 2026.10.2** (OTA 2026-10-28; the factory GAP8 bootloader is still present) | unknown |

Flash command, from a separate cfclient environment (`~/.local/share/cfclient-venv`, cfclient 2026.8.1):

```bash
~/.local/share/cfclient-venv/bin/cfloader flash firmware-cf2-2026.10.zip -w radio://0/80/2M
```

The first attempt failed before writing anything ("Could not connect to bootloader"). The drone dropped back to firmware, and that boot reported 0 decks. A normal reboot restored all 3 decks. A step-by-step probe then reached the bootloader on `radio://0/0/2M/B1FCFBBDD4` (CF2 protocol 0x10), and the second full attempt succeeded. After flashing, the laptop sees the open WiFi network `aideck-nanocockpit`, and the boot log shows `CPX External router initialized`.

### Original firmware (before update)


| Item | Value |
| --- | --- |
| Platform | Crazyflie 2.1, 1024 KB flash, CPU ID `0x343734393034510B0037001E` |
| STM32 firmware | `2025.09.1`, build `6532d3876741`, `CLEAN` (`firmware.modified = 0`) |
| nRF51 firmware | `2025.02 (CF21)` |
| Platform protocol | 10 |
| Estimator / controller | Complementary (1) / PID (1) with no decks; Kalman (2) / PID (1) once the Flow deck is detected |
| Battery thresholds (firmware params) | `pm.lowVoltage = 3.2 V`, `pm.criticalLowVoltage = 3.0 V` |

Do not update firmware casually. The AI-deck GAP8 streamer must come from the matching example release (aideck-gap8-examples 2026.10.x for NanoCockpit); pin the pair together in A05.

## AI-deck camera streaming over the air (A05, current setup)

JTAG flashing failed (see the A05 rows in the [job log](../reports/job-log.md)), so on 2026-10-28 the AI-deck was switched to Bitcraze's *original* firmware combination, which is flashed through the Crazyflie radio. No JTAG is needed because the GAP8 bootloader was never overwritten. Files are in `~/Dev/aideck-ota/`:

| File | Release | SHA-256 |
| --- | --- | --- |
| `aideck_esp-2025.02.bin` | aideck-esp-firmware 2025.02 (no published hash; size 711088 matches the release) | `539c0e5229928db9b7f79bdb24027045d8d556e4717629a09a76273353267f47` |
| `aideck_gap8_wifi_img_streamer_with_ap-2026.10.2.bin` | aideck-gap8-examples 2026.10.2 (matches GitHub's digest) | `709ee438768e1060bd278cb4f0eb983dc252028c79a84f583601ff28dcb06a9b` |

Flash ESP32 first, then GAP8 (props off; about 5 min and 20 s over the radio):

```bash
~/.local/share/cfclient-venv/bin/cfloader flash ~/Dev/aideck-ota/aideck_esp-2025.02.bin deck-bcAI:esp-fw -w radio://0/80/2M
~/.local/share/cfclient-venv/bin/cfloader flash ~/Dev/aideck-ota/aideck_gap8_wifi_img_streamer_with_ap-2026.10.2.bin deck-bcAI:gap8-fw -w radio://0/80/2M
```

(2026-10-28 used the equivalent cflib calls in `data/bench/a05-ota-2026-10-28/ota_flash.py`.) After boot the console shows `ESP32: ... SYS: Initialized`, `GAP8: Setting up WiFi AP`, and the open network `WiFi streaming example` appears; the deck is `192.168.4.1:5000`.

Protocol (`examples/other/wifi-img-streamer/cpx_stream.c`, `opencv-viewer.py`): TCP frames `[u16 length][CPX route][CPX function]`, where **length includes the 2 CPX bytes** (unlike NanoCockpit's TCP length). An image starts with an 11-byte header (`0xBC`, u16 width, u16 height, u8 depth, u8 type 0 = raw / 1 = JPEG, u32 size), followed by data packets. The release image sends raw 324×244 8-bit frames at about 9 fps from a **monochrome** sensor. There is no frame counter, timestamp, or checksum, so age can only be bounded by receive time plus a measured delay (C02). Record with:

```bash
nmcli con up "Auto WiFi streaming example" ifname wlp2s0   # join the deck (drops normal WiFi)
.venv/bin/drone-ranging aideck-record --output data/bench/<new-dir> --frames 100
nmcli con up TY ifname wlp2s0                              # back to normal WiFi
```

`--protocol wifi-img-streamer` (default) talks to `192.168.4.1:5000`.

Known issue: the stream stops after 14-94 frames, and the deck then stops answering on WiFi (no ARP replies) with no console message; a Crazyflie power cycle recovers it. Laptop WiFi power saving is not the cause. This is upstream issue [aideck-gap8-examples #150](https://github.com/bitcraze/aideck-gap8-examples/issues/150) (2025-06 to 2026-10, many users, AP and station mode). It was never fixed in this streamer: Bitcraze closed it on 2026-10-19 recommending the NanoCockpit streamer (JTAG). Workarounds reported there: a delay in the GAP8 capture loop (`wifi-img-streamer.c`), or the LARICS UDP forks of the ESP32 firmware and GAP8 app ([ESP32](https://github.com/larics/aideck-esp-firmware-udp), [GAP8](https://github.com/larics/aideck-gap8-examples)), which need a Crazyflie firmware built with AI-deck WiFi settings.

For bench recording, `aideck-record` can recover from the freeze automatically: it power-cycles the whole Crazyflie over the radio, rejoins the deck's WiFi, waits for ping, and continues the same recording. Each freeze costs about 30 s. **Bench only, props off; never in flight.**

```bash
.venv/bin/drone-ranging aideck-record --output data/bench/<new-dir> --duration-s 180 \
    --recover-uri radio://0/80/2M/E7E7E7E7E7 --wifi-connection "Auto WiFi streaming example"
```

`stream_summary.json` lists every session, why it ended, and how long each recovery took; frames carry `camera_settings.session`. Unplug the JTAG cable from the AI-deck first: with it attached on 2026-10-28, the deck's WiFi never came up and radio connections hung. The NetworkManager profile `Auto WiFi streaming example` has autoconnect and power saving disabled so the laptop does not drop its normal WiFi on its own.

To return to NanoCockpit later: flash the Crazyflie release's ESP32 image (`cfloader flash firmware-cf2-2026.10.zip -w radio://0/80/2M`, or only the `bcAI:esp-fw` target), then the NanoCockpit GAP8 example over JTAG, as below.

## AI-deck camera streaming with NanoCockpit (A05) — JTAG flash not achieved

**Dropped 2026-10-28 by owner decision:** the project uses the over-the-air setup above; JTAG is no longer pursued. Kept for reference only. The NanoCockpit client remains as `aideck-record --protocol nanocockpit`.

Official guides: [AI-deck getting started](https://www.bitcraze.io/documentation/tutorials/getting-started-with-aideck/), [JTAG programmer and connectors](https://www.bitcraze.io/documentation/repository/aideck-gap8-examples/2026.10.2/development/jtag-programmer/), [flashing a ready-made image](https://www.bitcraze.io/documentation/repository/aideck-gap8-examples/2026.10.2/development/flashing/#flashing-a-ready-made-image), [NanoCockpit streamer and viewer](https://www.bitcraze.io/documentation/repository/aideck-gap8-examples/2026.10.2/examples/nanocockpit/streamer/).

Prepared on this laptop on 2026-10-26:

| Item | Location / version |
| --- | --- |
| GAP8 streamer image | `~/Dev/aideck-gap8-examples-2026.10.2/aideck_gap8_nanocockpit_streamer.bin` (release 2026.10.2, SHA-256 `d4adbf6b701ff8b4f887d3c5150593f1c75166ef55226040e21b45114ec07a94`) |
| Examples source | `~/Dev/aideck-gap8-examples-2026.10.2/` (tag 2026.10.2 tarball) |
| Viewer | `nanocockpit/client/aideck_cpx_streamer`, installed with `uv sync` (`~/.local/bin/uv` 0.13.5) |
| Docker | User in the `docker` group (2026-10-27; without re-login, run Docker via `sg docker -c "..."`); image `bitcraze/aideck:3.8.1` pulled |

Hardware for flashing: Olimex ARM-USB-TINY-H plus the ARM-JTAG-20-10 adapter (20-pin to 10-pin, 1.27 mm) and a USB type-B cable (now present). If OpenOCD reports `JTAG scan chain interrogation failed: all ones`, it never reached the chip and wrote nothing: check the header, pin 1 orientation, and seating before retrying (see the A05 rows in the [job log](../reports/job-log.md)). The adapter plugs into the AI-deck's **GAP8** JTAG connector: the left one viewed from above with the camera at the front. Pin 1 is on the left, marked "1" on the underside. Keep the AI-deck mounted on the Crazyflie and powered.

Steps, with props off:

```bash
sudo usermod -aG docker $USER          # once; then log out and back in
docker pull bitcraze/aideck:3.8.1      # while the laptop has internet
cd ~/Dev/aideck-gap8-examples-2026.10.2
docker run --rm -it -v "${PWD}:/module" -w /module \
    --device-cgroup-rule="c 189:* rmw" \
    -v /dev/bus:/dev/bus:ro -v /dev/serial:/dev/serial:ro \
    bitcraze/aideck:3.8.1 \
    bash -c 'source /gap_sdk/configs/ai_deck.sh; f=aideck_gap8_nanocockpit_streamer.bin; gap8-openocd -c "gdb_port disabled; telnet_port disabled; tcl_port disabled" -c "script interface/ftdi/olimex-arm-usb-tiny-h.cfg; script target/gap8revb.tcl; script tcl/flash_image.tcl; script tcl/jtag_boot.tcl; gap_flash_raw_hyper $f $(stat -c %s $f) /gap_sdk/tools/gap8-openocd-tools; exit;"'
```

Then disconnect the programmer and power cycle the Crazyflie. Join the open WiFi `aideck-nanocockpit`; this drops the laptop's normal internet. Then run:

```bash
cd ~/Dev/aideck-gap8-examples-2026.10.2/nanocockpit/client/aideck_cpx_streamer
~/.local/bin/uv run plt_viewer -save ~/Dev/elec555-drone/data/bench/a05-stream
```

or, to get a recording this project can replay and calibrate from (saves to a new directory and prints drop/fault counts):

```bash
cd ~/Dev/elec555-drone
.venv/bin/drone-ranging aideck-record --output data/bench/a05-stream-01 --frames 100
```

The prebuilt streamer is compiled without `CPX_SPI_BIDIRECTIONAL` and without `STREAMER_SEND_CHECKSUM` (`nanocockpit/examples/streamer/config.h`). As a result, replies never reach the GAP8, so there is no round-trip clock mapping, and frames carry no CRC (`unchecked_buffers` in `stream_summary.json`). C02 needs a streamer rebuilt with `CPX_SPI_BIDIRECTIONAL`. The vendor warns this lowers SPI bandwidth, so check the frame rate after the rebuild. Do this only after the stock image works.

The streamer default is HALF format, 160×160 at 60 fps, with fixed exposure. FULL is 320×320. The camera calibration (B03/B04) must use whichever format is finally deployed. This flash overwrites the GAP8 bootloader. Over-the-air GAP8 updates then need the steps in Bitcraze's "switching firmware" guide.

## Startup and the known connection stall

Normal order: plug in Crazyradio, power on the Crazyflie, wait for boot (the self-test LEDs finish), then run:

```bash
.venv/bin/drone-ranging hw-check --output data/bench/<new-dir>
```

On first contact on 2026-10-26, the drone answered link, platform, and log-TOC requests but never answered the memory-subsystem query. This happened over both radio and USB. `cflib` waits on that query before downloading parameters, so the connection never completed. A remote STM32 power cycle fixed it (`hw-check --power-cycle-first`, or `cflib.utils.power_switch.PowerSwitch.stm_power_cycle`; motors stay off). After that, all 8 later connections completed, including 4 reconnect tests. The root cause is not known. Treat a repeat as a fault to log, not a routine step. `hw-check` exits with code 4 and names the stalled phase.

First connection with an empty TOC cache takes about 8 s. Cached reconnects take about 4 s.

## Recovery method (identified, not exercised)

If an STM32/nRF51 flash fails, use the Crazyflie bootloader. Hold the power button for about 3 s from off, until the blue LEDs blink, then flash an official release with `cfloader` from `cflib`/`cfclient` over the Crazyradio. Bitcraze documents this as the "recovery mode" flashing procedure. The AI-deck GAP8 requires a JTAG programmer for recovery; check that one is present during A01.

## Still open for A03

- GAP8 NanoCockpit streamer flash: Olimex ARM-USB-TINY-H is available, but its USB type-B cable is missing. Also confirm the ARM-JTAG-20-10 adapter (20-pin to the AI-deck's 10-pin 1.27 mm connector) is present
- Confirm `cfclient` GUI if wanted for manual inspection (not required by the scripts)
