# Hardware inventory (A01, incomplete)

Detected deck stack (2026-10-26 12:55, 3 decks): AI-deck, Multi-ranger, Flow deck v2.

A01 requires a physical inspection with photographs. This page records only what software could observe on 2026-10-26; physical items stay **untested** until someone checks them on the desk.

| Item | Status | Evidence / action |
| --- | --- | --- |
| Crazyflie 2.1 | Present, working | Boots, self-test passed, firmware 2025.09.1 ([setup.md](setup.md)) |
| Crazyradio (PA) | Present, working | USB `1915:7777`; 2 min of telemetry at 100% link quality |
| AI-deck | Present, detected, boot self-test OK | `deck.bcAI = 1`, deck 0. ESP32 now runs NanoCockpit 2026.10 and broadcasts the open network `aideck-nanocockpit`; the GAP8 streamer is not flashed yet (A05). Version (1.0/1.1) and camera direction need a photo |
| Flow deck v2 | Present, detected, boot self-test OK | `deck.bcFlow2 = 1`, deck 2; its height sensor sets `deck.bcZRanger2 = 1`. Firmware selected the Kalman estimator (2). On desk: `range.zrange` 2-9 mm, `motion.squal` median 17. D01 must verify heights and translations |
| Multi-ranger deck | Present, detected, boot self-test OK | `deck.bcMultiranger = 1`, deck 1. Bench readings: front 256 mm, back 369 mm, right 172 mm, left/up out of range. Its forward sensor may serve the optional O03 reference |
| Battery | Present, untested under load | 4.14 V with USB power attached; 4.05 V on battery alone (2026-10-26 12:50). Measure flight time in D04 |
| Charger / USB cable | Present (USB link works) | — |
| JTAG programmer | Olimex ARM-USB-TINY-H present; **USB type-B cable missing** | Get a USB-B cable. Confirm the ARM-JTAG-20-10 adapter is present. Needed for the GAP8 streamer (A05) |
| Propellers / guards | Unknown | Keep props **removed** for all bench work |
| Camera direction, deck orientation | Unknown | Needs photo once the AI-deck is fitted |
| Total installed mass | **38 g** (owner, 2026-10-26; scale/battery state unrecorded) | Bitcraze lists the Crazyflie 2.1 at 27 g with a 15 g recommended maximum payload. The stack adds about 11 g, leaving about 4 g of margin. Expect reduced thrust margin and flight time; avoid extra payload. Measure hover battery life in D04 |

Bench attitude reading with no decks: roll ≈ 1.3°, pitch ≈ 1.5°. This is consistent with resting on an imperfectly level surface; not a calibration result.

Next actions: photograph the stack (top, side, front with the camera visible), record the AI-deck revision, and obtain a USB-B cable for the Olimex programmer (A05).

## Deck detection fault (2026-10-26, resolved by reseating)

**Resolution:** after the owner reseated the decks, 6 of 6 boots found `3 deck(s) found` with all deck self-tests OK. If detection becomes intermittent again, reseat the pins before suspecting the decks.

The owner reports the AI-deck and positioning deck are fitted, but firmware 2025.09.1 detects none. Each deck carries a 1-wire ID memory that the firmware reads at boot. Boot logs over six remote STM32 power cycles (motors off):

| Boot | Deck lines |
| --- | --- |
| Morning (1) | `DECK_CORE: 0 deck(s) found`, no memory error |
| Afternoon (4 consecutive) | `DECK_BACKEND_OW: Memory error: wrong header ID`, then `0 deck(s) found` |
| Afternoon (1, `hw-check --power-cycle-first`) | `0 deck(s) found`, no memory error; `cflib` warned "Got good count, but no info on mem!" |

Firmware behavior, from [`deck_backend_onewire.c`](https://github.com/bitcraze/crazyflie-firmware/blob/2025.09.1/src/deck/backends/deck_backend_onewire.c) and `deck_info.c`: when a deck's memory fails to decode, `getNextDeck` returns NULL. The caller loops `while (getNextDeck() != NULL)`, so **one unreadable ID memory hides every later deck**. The header byte did not match, so the first 1-wire device responded with invalid data.

The result changes between boots, sometimes finding no 1-wire device and sometimes a corrupt one. This points to an intermittent contact on the 1-wire pin (pin headers not fully seated, bent, or the wrong header type) rather than a missing deck. A blank or corrupt ID memory on one deck is the alternative explanation.

Isolation procedure (power **off** before every change, props off):

1. Remove both decks. Inspect the headers and deck sockets for bent or recessed pins. Use the long pins so both the top and bottom deck get full engagement.
2. Fit only the Flow deck (bottom, arrow forward). Power on and run `hw-check --power-cycle-first --duration-s 10 --reconnects 1 --expect-decks bcFlow2`.
3. Repeat with only the AI-deck (top, arrow forward, `--expect-decks bcAI`).
4. A deck that fails alone has a bad ID memory or connector; one that passes alone but fails stacked points to header engagement.

Firmware 2026.08 registers each 1-wire memory over the radio even when it fails to decode. After an approved firmware update, the raw ID bytes can be read to tell corruption from contact faults. Bitcraze's AI-deck setup also requires that update.
