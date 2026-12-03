# Hardware inventory (A01/A02)

Detected deck stack (2026-10-26 12:55, 3 decks): AI-deck, Multi-ranger, Flow deck v2.

**Update (2026-12-03, owner):** the Multi-ranger deck is not fitted. The G4 flights of 2026-12-01 used the AI-deck and Flow deck v2 only, so the 38 g mass below (measured with the Multi-ranger) overstates the flown vehicle.

Photos (2026-10-26, owner): [top](../photo/drone_top.jpeg), [bottom](../photo/drone_bottom.jpeg), [front](../photo/drone_front.jpeg), [back](../photo/drone_back.jpeg), [left](../photo/drone_left.jpeg), [right](../photo/drone_right.jpeg), [scale](../photo/weight.jpeg). Observations below come from those photos and from software; a photo cannot prove pin engagement or electrical health.

| Item | Status | Evidence / action |
| --- | --- | --- |
| Crazyflie 2.1 | Present, working | "Crazyflie 2.1" printed on the arms; boots, self-test passed, firmware 2026.08 ([setup.md](setup.md)) |
| Crazyradio (PA) | Present, working | USB `1915:7777`; link quality and reconnects in the [job log](../reports/job-log.md). Not photographed |
| AI-deck | Present, detected, boot self-test OK | `deck.bcAI = 1`, deck 0. Photographed with the camera at the front and the u-blox NINA-W102 (ESP32) module at the back. Since 2026-10-28 it runs Bitcraze's original ESP32 firmware and the GAP8 WiFi image streamer, flashed over the radio ([setup.md](setup.md)); the camera is monochrome, 324×244. JTAG could not reach either chip (A05 rows in the [job log](../reports/job-log.md)). **Revision (1.0/1.1) not legible** in the photos; read it from the board silkscreen |
| Flow deck v2 | Present, detected, boot self-test OK | `deck.bcFlow2 = 1`, deck 2 (also sets `deck.bcZRanger2`). Photographed under the base, Rev.A, direction arrow toward the front; flow sensor and ToF windows unobstructed. D01 must verify heights and translations |
| Multi-ranger deck | Present, detected, boot self-test OK | `deck.bcMultiranger = 1`, deck 1. Top of the stack, "UP / FRONT" arrow toward the camera end; up-facing sensor clear. Its forward sensor sits directly above the camera and may serve the optional O03 reference |
| Battery | Present, untested under load | Mounted between the base and the AI-deck; 4.05 V on battery alone (2026-10-26 12:50). Measure flight time in D04 |
| Charger / USB cable | Present (USB link works) | Not photographed |
| JTAG programmer | Olimex ARM-USB-TINY-H present; **USB type-B cable missing** | Get a USB-B cable. Confirm the ARM-JTAG-20-10 adapter is present. Needed for the GAP8 streamer (A05). Not photographed |
| Propellers | Present, **installed in the photos** | Four 2-blade props, no guards. Remove them before any powered bench work |
| Propeller guards | Not seen | Fit compatible guards for D-series flights if available |
| Total installed mass | **38 g** with battery and propellers ([scale photo](../photo/weight.jpeg); kitchen scale, max 5000 g, 1 g resolution, calibration unverified) | Bitcraze lists the Crazyflie 2.1 at 27 g with a 15 g recommended maximum payload, leaving about 4 g of margin. Expect reduced thrust margin and flight time; avoid extra payload |

## Orientation and stack (from photos)

- **Stack, top to bottom:** Multi-ranger, AI-deck, battery on the Crazyflie 2.1 base, Flow deck v2 underneath. This is the order Bitcraze expects: the Multi-ranger's up sensor needs the top and the flow sensor needs the bottom.
- **Front:** motor labels M2 (back-right) and M3 (back-left) are at the battery-lead end, so the camera end is the Crazyflie front (+X). The Multi-ranger and Flow deck arrows also point to this end.
- **Camera:** faces forward along +X, on the vehicle centerline, below the Multi-ranger front sensor and above the battery. Lens unobstructed in the front photo. Image orientation and mirroring are still unknown until A05's printed-arrow test. The front propellers sit near camera height, so check A05 images for blades at the frame edges.
- **Headers:** look straight and evenly seated in the side photos. The 6/6 deck detection after reseating supports good engagement.

## Open issues

1. **Battery lead routing:** the red/black lead loops at the back next to the M3 (back-left) arm, under the propeller arc. Tuck or tie it down so it cannot lift into a propeller. Recheck with a photo.
2. **AI-deck revision:** not readable from these photos. Lift the Multi-ranger or photograph the AI-deck silkscreen.
3. **Accessories:** the radio, charger, spare batteries, and programmer are confirmed by software or owner report but not photographed.
4. **Mounting transform (F01):** the photos give direction only. Camera offset from the body center must be measured for F01.

Bench attitude reading with no decks: roll ≈ 1.3°, pitch ≈ 1.5°. This is consistent with resting on an imperfectly level surface; not a calibration result.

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
