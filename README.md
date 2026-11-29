# KMC-Saddle: open firmware

KMC-Saddle is a soft, washable saddle for a preterm or low-birth-weight baby during kangaroo mother care (KMC). Dry fabric pads and a sealed probe measure the baby's breathing, heart rate and skin temperature. A small battery monitor gives lights and a spoken alert in Kiswahili or English when the baby gets cold, the heart rate drops or breathing pauses. It needs no mains power, Wi-Fi or app.

M5 Engineering Limited (Kenya) makes KMC-Saddle. This repository holds the monitor firmware, released under the Apache License 2.0.

## Status

- Laboratory prototype. The device is not approved for clinical use, and no baby has used it.
- Firmware v1 runs on the factory-assembled board (PCB-A, RP2040 and ADS1292R). The board bring-up was on 14 November 2026.
- The host tests pass: 23 of 23 (`sh firmware/tests/run_tests.sh`).
- The ECG and breathing front end on the board is the next bring-up step.
- The on-device AI models (a signal-quality check and a breathing-pause classifier) are at concept stage. They will be added to this repository with model cards when they are tested.

## Safety rule for the AI

The normal threshold alarm always sounds. An AI model can only add a label, such as "check pads". It can never switch off, delay or downgrade an alarm.

## Layout

| Path | What it is |
|---|---|
| `firmware/kmc_saddle/` | The Arduino-Pico sketch and the firmware core |
| `firmware/tests/` | Host tests against a fake board |
| `firmware/README.md` | Build, test and flash steps |

## Licence

Apache License 2.0. See `LICENSE` and `NOTICE`. The hardware design files and the textile patterns are not in this repository yet.

## Warning

Do not use this firmware or any device built from it to monitor a baby. It is a research prototype with no regulatory approval.
