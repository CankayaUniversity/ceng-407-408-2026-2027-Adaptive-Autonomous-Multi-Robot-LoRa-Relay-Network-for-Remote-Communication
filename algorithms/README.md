# Algorithms (C99, ready for the ESP32)

The relay protocol, link monitor, navigation and RV2 positioning from the System Architecture document, written once and used in three places:

| Used by | How |
| --- | --- |
| ESP32 firmware | `esp32/src/main.cpp` calls `lrn_vehicle_*()` |
| Simulator | `../simulation` runs the same files for all vehicles |
| Unit tests | `make test` on a PC |

There is no heap, no Arduino header and no operating system call in `src/`. One vehicle needs 6.9 KB of RAM.

## Files

| File | Content |
| --- | --- |
| `lrn_config` | Parameters of section 4.4, changeable as `KEY=VALUE` text |
| `lrn_packet`, `lrn_crypto` | 7-byte header, AES-128-CTR, 4-byte CMAC, telemetry format |
| `lrn_airtime` | LoRa time on air and the 10 % duty-cycle limit over a sliding hour |
| `lrn_protocol` | Queue, listen-before-talk, forwarding, duplicate filter, ACK and retries |
| `lrn_link` | SNR average, hysteresis, GOOD / WEAK / LOST |
| `lrn_nav` | GPS to local metres, dead reckoning, steps and waypoints |
| `lrn_position` | State machine of RV2 and the three strategies |
| `lrn_graph` | Algebraic connectivity λ₂ for evaluation |
| `lrn_vehicle` | Joins everything; the only header the firmware needs |

## Strategies (`STRATEGY`)

| Value | Name | Behaviour |
| --- | --- | --- |
| 0 | Fixed | RV2 never moves. Baseline for the evaluation. |
| 1 | Documented (default) | Section 6: 2 m steps toward the weaker neighbour, at most 12 m, then back to the last good point. |
| 2 | Adaptive | Waits 45 s to rule out a fade, confirms with a 1 m move, then searches in several directions and stops at the place with the best trusted average. After three searches it parks, reports to the operator and waits 30 minutes (`ADAPT_CONFIRM`, `ADAPT_PAUSE`, `ADAPT_LEASH`). `resume` makes it try at once; send it after RV2 was carried by hand. If a link is then lost and the last good place is more than 30 m away, RV2 drives back there around obstacles. |

Results are in [`../simulation/README.md`](../simulation/README.md).

## Differences from the design documents

1. **Retries.** Section 5 gives a retry the same message ID, and RV2 drops known IDs. A retry therefore never gets past RV2 when only the second hop failed. Here RV2 forgets an ID after 3 s (`RELAY_DEDUP`). Set it to 0 for the documented behaviour.
2. **End of the search.** Section 6 limits one search to 12 m but allows a new one every minute, forever. In the simulation RV2 then never comes to rest. Strategy 1 keeps this behaviour for comparison; strategy 2 stops as described above.
3. **Heading sensor.** A step in a chosen direction needs a heading. HR-16 is optional in the hardware list, but without it RV2 cannot search. The firmware then keeps RV2 fixed.

## ESP32 firmware

`esp32/` is a PlatformIO project with the pins of table 3.1. It covers the radio, GPS, BNO055, motors, battery and settings. The Wi-Fi chat page and MQTT are still to be written; `main.cpp` says where they connect.

```bash
cd algorithms/esp32 && pio run -t upload && pio device monitor
```

The commands for the first start are at the top of `main.cpp`.

**Status:** the logic is tested on a PC with fake hardware (`test/stubs`). It has **not** been compiled with the ESP32 toolchain or run on a board. When the parts arrive:

1. Build it, then run two boards on a desk with antennas connected. Never transmit without an antenna.
2. Measure the values marked `CALIBRATE`: battery divider, wheel speed, lowest motor duty.
3. Check the wheel directions with the wheels off the ground.
4. Test `stop 2` before any autonomous drive.

**Message IDs** are also the encryption nonce. They are 16 bits long, so after 65 536 packets from one vehicle the key must be changed on all vehicles. The firmware keeps used IDs in flash and prints a warning.
