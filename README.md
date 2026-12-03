# QO100-DishCombiner

Coherent combining of two transmitting dishes for the QO-100 (Es'hail-2) DATV uplink at 2.4 GHz.

> **Work in progress.** The dish-combining system itself is not finished yet. What works today is the
> **PE44820 phase-shifter characterization app** and the **ESP32 phase-shifter controller**. Together they can
> measure, model and control a WYDZ-PE44820 module, and they can be used as they are for any other
> application that needs a computer-controlled RF phase shifter.

## Objective

Two independent power amplifiers and two dishes radiate the same signal. When both signals arrive at the
satellite in phase, they add up (constructive interference) and the uplink power increases. A digital phase
shifter in one RF path makes it possible to find, experimentally, the setting that gives the maximum combined
signal. Finding the deepest cancellation null is an alternative optimization method.

```
                        ┌─> PA 1 ──────────────> Dish 1
PlutoSDR ──> Splitter ──┤
                        └─> PE44820 ──> PA 2 ──> Dish 2
                               ▲
                             ESP32  (phase control over USB)
```

Absolute phase accuracy is not important for the final application; the optimum is found by measurement.

## Why combine two dishes?

When two identical transmitters and dishes radiate **in phase**, their *field strengths* add at the satellite.
Twice the field means **four times the power density: +6 dB** compared with one dish and one PA:

- **+3 dB** because twice the RF power is transmitted (two PAs), and
- **+3 dB** because the two dishes together have twice the collecting area (twice the antenna gain).

So **two dishes behave like one larger dish with twice the area**, i.e. √2 ≈ 1.41 times the diameter, fed with
the power of both PAs.

### Numeric example

2400 MHz, 55 % dish efficiency, feedline losses ignored. **EIRP = power + antenna gain.**

| Setup | Power | Antenna gain | EIRP | Improvement |
| --- | --- | --- | --- | --- |
| A. One 1.2 m dish, 50 W | 17 dBW | 27 dBi | 44 dBW | — |
| B. One 1.2 m dish, 100 W | 20 dBW | 27 dBi | 47 dBW | +3 dB |
| **C. Two 1.2 m dishes, 50 W each, in phase** | **20 dBW** | **30 dBi** | **50 dBW** | **+6 dB** |
| D. One 1.7 m dish, 100 W | 20 dBW | 30 dBi | 50 dBW | +6 dB |

In setup C, the total power is 2 × 50 W = 100 W (20 dBW), and the two dishes together act as one antenna with
twice the area: 27 + 3 = 30 dBi. C and D are therefore equivalent.

Two 1.2 m dishes with two 50 W PAs give the same uplink as a 1.7 m dish with a 100 W PA. That can be easier to
build: smaller dishes are cheaper, easier to mount and have less wind load, and two moderate PAs are often more
practical than one large one.

### Why the phase matters

The +6 dB only appears when both signals arrive exactly in phase. For equal amplitudes, the combined power
falls with the phase error Δφ as cos²(Δφ/2):

| Phase error | Loss vs. perfect | Gain over one dish |
| --- | --- | --- |
| 10° | −0.03 dB | +6.0 dB |
| 30° | −0.3 dB | +5.7 dB |
| 60° | −1.3 dB | +4.8 dB |
| 90° | −3.0 dB | +3.0 dB |
| 120° | −6.0 dB | 0 dB |
| 180° | signals cancel | no uplink |

The two paths (cables, PAs, dish feeds) never have identical phase, and the difference is unknown. A random
setting can therefore give anything between +6 dB and total cancellation. The PE44820 in one path, controlled
by the ESP32, lets you find the setting that gives the maximum signal. A precision of a few degrees is
plenty, which the 1.4° steps of the PE44820 easily provide.

The phase shifter sits in the low-level path *before* PA 2, so its insertion loss (about 7 dB) only means PA 2
needs a little more drive; it does not reduce the transmitted power.

## Status

| Part | Status |
| --- | --- |
| ESP32-C6 firmware controlling the PE44820 (serial mode) | Working |
| Characterization app (NanoVNA V2 + ESP32): THROUGH reference, sweeps, model, test | Working |
| Automatic phase optimization using the received QO-100 downlink | Planned |
| Complete dual-dish station | Planned |

![WYDZ-PE44820 phase shifter module](doc/phase-shifter.jpg)

## Hardware

- **WYDZ-PE44820** digital phase shifter module (8-bit, 1.40625° steps), set to **serial mode** with its DIP switch 10.
- **ESP32-C6 SuperMini** (any ESP32 with native USB should work with small pin changes).
- **NanoVNA V2** (S-A-A-2): only needed for characterization. The app uses its binary USB protocol directly;
  calibration done in NanoVNA-Saver is *not* used.
- A regulated **+5 V supply** for the phase shifter module.

### Wiring

| ESP32-C6 | PE44820 module |
| --- | --- |
| GPIO 4 | CLK |
| GPIO 5 | SI |
| GPIO 6 | LE |
| GND | GND |
| — (regulated +5 V supply) | +5V |

The supply and the ESP32 must share GND. Use 3.3 V GPIO signals, and leave 3.3V-IN disconnected when powering
the module from 5 V. See [doc/connections.png](doc/connections.png) and [doc/pinout.png](doc/pinout.png).

## Using the phase shifter from your own application

The ESP32 appears as a USB serial port. Commands are plain ASCII lines terminated by `\n`:

| Send | Reply | Meaning |
| --- | --- | --- |
| `0` … `255` | `OK <word>` | Set the phase control word |
| `ID` | `PE44820-CTRL 1` | Identify the controller (firmware version 1) |
| anything else | `ERROR` | Invalid command |

The control word is the PE44820 phase word: bit 7 = 180°, bit 6 = 90°, … bit 0 = 1.40625°, so the nominal
phase is `word × 1.40625°`. The OPT bit follows D6, as in standard operation. The real phase differs slightly
from nominal; use the characterization app to measure your module at your frequency.

```python
import time
import serial  # pip install pyserial

with serial.Serial("COM46", 115200, timeout=2) as esp:
    time.sleep(1)               # opening the port can restart the ESP32-C6
    esp.reset_input_buffer()
    esp.write(b"64\n")          # 64 × 1.40625° = 90° nominal
    print(esp.readline())       # b'OK 64\r\n'
```

## Characterization app

A Windows desktop app (Python, PyQt6) that measures the phase shifter with the NanoVNA while the ESP32 steps
through the settings. It detects both devices automatically: the NanoVNA by its USB ID and the ESP32 by the
`ID` reply above.

Workflow:

1. **THROUGH reference**: connect the NanoVNA ports with the RF cables only (phase shifter removed).
2. **Build model**: insert the phase shifter; the app runs 10 sweeps of all 256 settings and saves a lookup
   table and a linear phase model for the selected frequency.
3. **Test phase settings**: request any phase; the app selects the control word, sets it and measures the
   real phase and insertion loss.

The *Phase sweep* tab is an optional single quick sweep; it does not save anything.

### Example results (included)

The repository includes the author's measurement files for one module at **2406.5 MHz**
(`through_reference.json`, `phase_sweep.csv`, `repeatability.csv`, `phase_calibration.json`).
Phase model: slope 1.0285, RMS fit error 1.71°; insertion loss 6.5–7.5 dB depending on the setting.
They describe *that* module and cable set: measure your own before relying on the results.

## Getting started

### Firmware

With [PlatformIO](https://platformio.org/): open the folder and run `pio run -t upload`.

Or flash the prebuilt `firmware.factory.bin` from the [Releases](../../releases) page at offset `0x0`, e.g.

```
esptool --chip esp32c6 write_flash 0x0 PE44820-controller-esp32c6-factory.bin
```

### App

- **Windows:** download `PE44820-Characterization.exe` from the [Releases](../../releases) page. Measurement
  files are saved next to the .exe.
- **From source** (Python 3.11):

  ```
  python -m venv .venv
  .venv\Scripts\activate
  pip install -r requirements.txt
  python app.py
  ```

- **Build the .exe:** `pip install pyinstaller` then `pyinstaller PE44820-Characterization.spec`.

## Repository layout

| Path | Content |
| --- | --- |
| `app.py` | Characterization app |
| `src/main.cpp`, `platformio.ini` | ESP32-C6 firmware |
| `doc/` | Wiring, pinout, module documentation, app assets |
| `*.json`, `*.csv` | Example measurement data (see above) |
| `PE44820-Characterization.spec` | PyInstaller build file |

## Reference

- pSemi Application Note 45, PE44820 phase accuracy optimization: <https://www.psemi.com/pdf/app_notes/an45.pdf>

## License

[MIT](LICENSE) © 2026 HB9IIU. Applies to the code and the author's own documentation, images and data;
third-party documents in `doc/` remain the property of their respective owners.

---

73 de HB9IIU
