# QO100-DishCombiner

Coherent combining of two transmitting dishes for the QO-100 (Es'hail-2) DATV uplink at 2.4 GHz.

**Project presentation:** [View the PDF](doc/Presentation/QO100_DishCombiner_HB9IIU_V4.pdf) | [Download the PowerPoint](doc/Presentation/QO100_DishCombiner_HB9IIU_V4.pptx)

> **Work in progress.** The automatic dish combining is not finished yet. What works today:
>
> - **[PE44820 phase shifter](#phase-shifter-pe44820)**: set and measure RF phase
> - **[PE43702 step attenuator](#step-attenuator-pe43702)**: set and measure RF level
> - **[Dish combiner app](#dish-combiner-manual-control)**: one ESP32-C6 on USB and a PC app with an
>   attenuation slider, a phase slider (with fine tune) and the live BATC QO-100 spectrum
> - **[Live NanoVNA monitor](#live-monitor-monitorpy)**: continuous gain and phase readout
>
> The phase shifter and the attenuator can be used as they are in any other application that needs a
> computer-controlled RF phase shifter or attenuator.

## Objective

Two independent power amplifiers and two dishes radiate the same signal. When both signals arrive at the
satellite in phase, they add up (constructive interference) and the uplink power increases. A digital phase
shifter in one RF path makes it possible to find, experimentally, the setting that gives the maximum combined
signal. Finding the deepest cancellation null is an alternative optimization method.

```
                        ┌─> PE43702 ──> PA 1 ──> Dish 1
PlutoSDR ──> Splitter ──┤   attenuator
                        └─> PE44820 ──> PA 2 ──> Dish 2
                            phase shifter
                       both controlled by an ESP32-C6
```

Absolute phase accuracy is not important for the final application; the optimum is found by measurement.

## Why combine two dishes?

When two identical transmitters and dishes radiate **in phase**, their *field strengths* add at the satellite.
Twice the field means **four times the power at the satellite: +6 dB** compared with one dish and one PA.

### Numeric example

2400 MHz, 1.2 m dishes (55 % efficiency), feedline losses ignored:

| | One dish | Two dishes, in phase |
| --- | --- | --- |
| Dishes | 1 × 1.2 m | 2 × 1.2 m |
| Power amplifiers | 1 × 50 W | 2 × 50 W |
| Total power | 50 W = 17 dBW | 100 W = 20 dBW |
| Antenna gain | 27 dBi | 30 dBi |
| **EIRP** (power + gain) | **44 dBW** | **50 dBW** |
| **Result** | reference | **+6 dB = 4 × the power at the satellite** |

Where the +6 dB comes from:

- **+3 dB** from twice the power (two PAs instead of one), and
- **+3 dB** from twice the antenna area (two dishes act together like one antenna).

To get the same +6 dB with a single dish, you would need a **1.7 m dish and a 100 W PA**. Two smaller dishes can
be easier to build: smaller dishes are cheaper, easier to mount and have less wind load, and two moderate PAs are often more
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
| ESP32-C6 firmware for the PE44820 phase shifter (serial mode) | Working |
| Phase shifter characterization app: THROUGH reference, sweeps, model, test | Working |
| ESP32-C6 firmware for the PE43702 attenuator (serial mode) | Working |
| Attenuator characterization app: THROUGH reference, sweeps, model, test | Working |
| Dish combiner app over USB (sliders, BATC spectrum, level plot, NanoVNA test) | Working |
| Dish combiner over Wi-Fi (web page) | Archive, not developed further |
| Live NanoVNA gain and phase monitor | Working |
| Automatic phase optimization using the received QO-100 downlink | Planned |
| Complete dual-dish station | Planned |

Both apps need a **NanoVNA V2** (S-A-A-2) for characterization. They use its binary USB protocol directly;
calibration done in NanoVNA-Saver is *not* used. The controllers are built on an **ESP32-C6 SuperMini**
([pinout](doc/pinout.png)). The phase shifter and attenuator firmwares each control one module; the combiner firmware controls both.

## Phase shifter (PE44820)

![WYDZ-PE44820 phase shifter module](doc/PhaseShifter/phase-shifter.jpg)

**WYDZ-PE44820** digital phase shifter module (8-bit, 1.40625° steps), set to **serial mode** with its DIP
switch 10, powered from a regulated **+5 V supply**.

### Wiring

| ESP32-C6 | PE44820 module |
| --- | --- |
| GPIO 4 | CLK |
| GPIO 5 | SI |
| GPIO 6 | LE |
| GND | GND |
| — (regulated +5 V supply) | +5V |

The supply and the ESP32 must share GND. Use 3.3 V GPIO signals, and leave 3.3V-IN disconnected when powering
the module from 5 V. See [doc/connectionsShifter.png](doc/connectionsShifter.png).

### Serial commands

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

### App: `phaseShifter.py`

1. **THROUGH reference**: connect the NanoVNA ports with the RF cables only (phase shifter removed).
2. **Build model**: insert the phase shifter; the app runs 10 sweeps of all 256 settings and saves a lookup
   table and a linear phase model for the selected frequency.
3. **Test phase settings**: request any phase; the app selects the control word, sets it and measures the
   real phase and insertion loss.

The *Phase sweep* tab is an optional single quick sweep; it does not save anything.

Example results for one module at **2406.5 MHz** are included (`through_reference.json`, `phase_sweep.csv`,
`repeatability.csv`, `phase_calibration.json`): slope 1.0285, RMS fit error 1.71°, insertion loss 6.5–7.5 dB
depending on the setting.

## Step attenuator (PE43702)

![PE43702 attenuator module](doc/Attenuator/DigitalAttenuator.png)

**PE43702** digital step attenuator module (7-bit, 0.25 dB steps, 0–31.75 dB nominal), set to **serial mode**,
powered from a regulated **+5 V supply**.

### Wiring

| ESP32-C6 | Attenuator module |
| --- | --- |
| GPIO 0 | CLK |
| GPIO 1 | DATA |
| GPIO 2 | LE |
| GND | GND |
| — (regulated +5 V supply) | 5V (P1) |

P/S must be HIGH (serial) and all seven parallel inputs LOW. Share the supply ground with the ESP32 and leave
the header's V+ pin unconnected. See [doc/connectionsAttenuator.png](doc/connectionsAttenuator.png).

> **Serial format:** the module tested needs **16 bits** per update, LSB first: the attenuation word followed
> by an address byte `0x00`. Some older PE43702 datasheets describe only 8 bits. With 8 bits, this module
> reacted only to every 8th control word, one setting late.

### Serial commands

| Send | Reply | Meaning |
| --- | --- | --- |
| `0` … `127` | `OK <word>` | Set the attenuation word (nominal `word × 0.25` dB) |
| `ID` | `PE43702-CTRL 1` | Identify the controller (firmware version 1) |
| anything else | `ERROR` | Invalid command |

Until it receives its first command, this firmware prints a welcome message every 2 seconds, so read lines
until you see the reply you expect:

```python
import time
import serial  # pip install pyserial

with serial.Serial("COM46", 115200, timeout=2) as esp:
    time.sleep(1)
    esp.reset_input_buffer()
    esp.write(b"40\n")          # 40 × 0.25 dB = 10 dB nominal
    while (line := esp.readline().strip()) not in (b"OK 40", b"ERROR", b""):
        pass
    print(line)                 # b'OK 40'
```

### App: `attenuator.py`

1. **THROUGH reference**: connect the NanoVNA ports with the RF cables only (attenuator removed).
2. **Attenuation sweep**: optional single quick sweep of all 128 settings.
3. **Build model**: 10 sweeps, averaged into a lookup table and a 4th-order polynomial model.
4. **Test attenuation**: request a value in dB *in addition to* the insertion loss; the app uses the polynomial
   to select the control word, sets it and measures the result.

### Example results at 2395 MHz (included)

| | Measured |
| --- | --- |
| Insertion loss (word 0) | 2.8 dB |
| Real attenuation range | 29.5 dB (nominal 31.75 dB) |
| Accuracy of nominal setting | within 0.5 dB up to 24 dB, 2.3 dB short at maximum |
| Error using the polynomial model | 0.08 dB average, 0.2 dB maximum (calculated from the lookup table) |

The files are `attenuator_through_reference.json`, `attenuator_characterization_sweep.csv`,
`attenuator_repeatability.csv`, `attenuator_lookup_table.csv` and `attenuator_calibration.json`. The latter
holds the polynomial coefficients (highest power first): `attenuation_db = polyval(coefficients, nominal_db)`.

All example data describes one particular module and cable set: measure your own before relying on it.

## Dish combiner (manual control)

One ESP32-C6 controls **both** modules (same wiring as above) and is connected by **USB** to the PC. The PC app
`combiner.py` shows the controls. Nothing is adjusted automatically: you move the sliders.

```
pio run -e combiner-usb-esp32-c6 -t upload
python combiner.py
```

### What the app shows

- **BATC spectrum** of the QO-100 wideband transponder, read from the public BATC server (internet needed).
  Every signal except the beacon shows its level **in dB against the beacon plateau**.
- **Level plot:** click a signal in the spectrum and its level against the beacon is plotted for the last
  2 minutes, which shows how a transmission changes while you adjust the sliders.
- **Attenuation** slider (in addition to the insertion loss) with a selectable range of 5 to 29 dB at its right
  end (10 dB at the start), for a finer setting of small values.
- **Phase** slider (0 to 359°) with a **fine tune** slider of ±15° around it. The fine tune returns to the middle
  when the main slider moves. The phase shifter moves in steps of about 1.45°, so that is also the finest setting.
- **Test with the NanoVNA** (a section you can open and close): with the NanoVNA on one path, press *Start
  measuring*, then *Set zero here*, and move the slider of that path. The app shows the change the model expects,
  the change measured and the difference. Choose *Attenuation path* or *Phase path* (the frequency of the
  matching model is filled in). The NanoVNA is used only while measuring.
- A **green or red LED** at the top shows whether the ESP32 is connected. At every connection both settings
  start at 0.

The app reads the models from `attenuator_calibration.json` and `phase_calibration.json` (the files made by the
two characterization apps, example data included). Without them the sliders are disabled, so nothing uncalibrated
is ever sent. The examples describe one module and cable set: **characterize your own first.**

### Serial commands of `combiner_usb.cpp`

| Send | Reply | Meaning |
| --- | --- | --- |
| `A0` … `A127` | `OK A<n>` | Attenuator control word (nominal 0.25 dB per step) |
| `P0` … `P255` | `OK P<n>` | Phase shifter control word (nominal 1.40625° per step) |
| `ID` | `DISHCOMBINER-CTRL 1` | Identify the controller |
| anything else | `ERROR` | Invalid command |

### Wi-Fi version (archive)

The first version, `src/combiner.cpp`, served the same controls and the BATC spectrum as a **web page from the
ESP32 over Wi-Fi**. It does not work well next to a strong 2.4 GHz DATV transmitter, which disturbs the Wi-Fi
link, so the USB version above replaced it. It is kept as an archive for later tests and is not developed further.

| | USB version (`combiner.py`) | Wi-Fi version (`combiner.cpp`) |
| --- | --- | --- |
| Link to the ESP32 | USB cable | Wi-Fi |
| Models | Read from the calibration files | Constants in the firmware, copied by hand |
| Page | PC window (PyQt6) | Web page in any browser |
| NanoVNA test, fine tune, slider range | Yes | No |

To try it, create `include/wifi_credentials.h` (it is not in the repository, so your password stays private):

```cpp
#define WIFI_SSID "your network"
#define WIFI_PASSWORD "your password"
```

then `pio run -e combiner-esp32-c6 -t upload` and open `http://dishcombiner.local`. There is no password on
the web page, so use it only on a network you trust.

## Live monitor (`monitor.py`)

Shows the gain and phase between the NanoVNA ports **continuously** (about 5 readings per second) in large
numbers and scrolling charts. Connect the NanoVNA to your circuit, move a slider or switch, and watch the
effect. It does not talk to the ESP32.

- Choose the **frequency** (default 2400 MHz).
- The raw reading **includes the cables and is not calibrated**. Press **Set zero here** to subtract the
  present reading: gain and phase are then shown relative to that point, which is what matters when you look
  for changes. **Remove zero** goes back to raw values. Changing the frequency removes the zero.

```
python monitor.py
```

## Getting started

### Firmware

With [PlatformIO](https://platformio.org/), choose the controller you want:

```
pio run -e phase-shifter-esp32-c6 -t upload
pio run -e attenuator-esp32-c6 -t upload
pio run -e combiner-usb-esp32-c6 -t upload     # see Dish combiner
```

If several ports exist, add `--upload-port COMx`. A plain upload without `-e` flashes every environment in turn.

A prebuilt phase shifter firmware is also on the [Releases](../../releases) page (flash at offset `0x0`):

```
esptool --chip esp32c6 write_flash 0x0 PE44820-controller-esp32c6-factory.bin
```

### Apps

From source (Python 3.11):

```
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
python phaseShifter.py      # or: python attenuator.py, python combiner.py, python monitor.py
```

The phase shifter app is also available as a Windows .exe on the [Releases](../../releases) page; build it
yourself with `pip install pyinstaller` and `pyinstaller PE44820-Characterization.spec`.

## Repository layout

| Path | Content |
| --- | --- |
| `phaseShifter.py`, `attenuator.py` | Characterization apps |
| `combiner.py`, `spectrum.py` | Dish combiner app (USB) and its BATC spectrum |
| `monitor.py` | Live NanoVNA gain and phase monitor |
| `src/main.cpp` | Phase shifter firmware |
| `src/attenuator.cpp` | Attenuator firmware |
| `src/combiner_usb.cpp` | Combiner firmware (both modules, USB serial) |
| `src/combiner.cpp` | Wi-Fi web version of the combiner (archive) |
| `platformio.ini` | One build environment per firmware |
| `doc/` | Wiring, pinout, module photos, app assets |
| `*.json`, `*.csv` | Example measurement data |

## Reference

- [pSemi PE43702 digital step attenuator datasheet](doc/Attenuator/PE43702.PDF)
- pSemi Application Note 45, PE44820 phase accuracy optimization: <https://www.psemi.com/pdf/app_notes/an45.pdf>

## License

[MIT](LICENSE) © 2026 HB9IIU. Applies to the code and the author's own documentation, images and data;
third-party documents in `doc/` remain the property of their respective owners.

---

73 de HB9IIU
