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
| AI-deck ESP32 | NanoCockpit `2026.10` (from the release zip) | unknown (`AIDECK: Not setting up WiFi`) |
| AI-deck GAP8 | **not flashed**; needs the JTAG programmer | unknown |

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

## AI-deck camera streaming (A05) — prepared, not yet flashed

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
