# KMC-Saddle firmware (PCB-A)

Firmware v1 for the RP2040 on PCB-A, plus host tests that run the same code against a fake board.

## Layout

| Path | What it is |
|---|---|
| `kmc_saddle/kmc_saddle.ino` | Arduino-Pico sketch: watchdog, DRDY interrupt, 10 ms loop |
| `kmc_saddle/src/config.h` | Every threshold, timing and pin in one place (SR-30) |
| `kmc_saddle/src/hal.h` | The only interface between the firmware core and hardware |
| `kmc_saddle/src/fw.cpp` | Modes, alarm state machine (SR-20..SR-30), LEDs, audio sequencer, charging, telemetry |
| `kmc_saddle/src/dsp.cpp` | ECG and breathing detectors |
| `kmc_saddle/src/drivers.cpp` | ADS1292R, DS18B20 (1-Wire on J1.7), LIS2DH12, 74HC595 chain |
| `kmc_saddle/src/hal_rp2040.cpp` | Real HAL: SPI, 1-Wire bit-bang, I2C, I2S on core 1, watchdog |
| `tests/` | Host tests FT-01..FT-23 against a fake board (`sh tests/run_tests.sh`) |

The core never touches registers directly. `hal_rp2040.cpp` implements `hal.h` on the board, and the host tests implement
it with a fake board, so both run identical logic.

## Decisions it follows

ECG gain 1 (CH2SET 0x10), 50 Hz notch, shutdown below 3.4 V for 5 s, speaker capped at 250 mW
(MAX98357A at +6 dB into the FS1511, amplitude limited to 0.477 of full scale). DS18B20 on J1 pin 7, no PCB-B and no piezo.

## Build, test, flash

```sh
sh tests/run_tests.sh                       # host tests, needs g++
arduino-cli core install rp2040:rp2040@6.3.0 \
  --additional-urls https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json
arduino-cli compile --fqbn "rp2040:rp2040:generic:freq=50,flash=16777216_14680064" kmc_saddle
```

Flash with the UF2 from the build folder (hold BOOTSEL), or over SWD on J6. Last compile: 113 380 B flash,
12 720 B RAM, no warnings. Voice prompts are read from LittleFS as `/Pnn_en.raw` (16 kHz mono s16); without them a
two-beep placeholder plays.

## Open design choices

- Values marked `FW CHOICE` in `config.h` and `fw.cpp`: battery low 3.6 V and reserve 3.5 V, 0.1 C temperature
  hysteresis and 2 s persistence, 5 bpm HR hysteresis, 3 s no-beat rule, 15 s quiet-prompt repeat, tone pitches and
  burst patterns.
- The probe contact rule (falling faster than 0.02 C/s for 3 s gives a Sensor alarm) is PROPOSED, and its prompt
  P36 "Skin sensor is off the skin. Put it back on." is new, with no Kiswahili text or recorded clip yet.
- Respiration through dry textile fails in simulation and has no backup; measure it on the phantom first.
