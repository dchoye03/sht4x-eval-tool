# T/RH Sensor Evaluation Tool

A desktop evaluation GUI for **SHT4x-compatible temperature/humidity
sensors** driven over an **FT2232H USB-to-I2C bridge**, with automated
**thermal-chamber sweep** support (ESPEC SH/SU bench-top chambers) and a
zero-install Windows deployment path.

Built with Python · PySide6 · pyqtgraph.

## Features

- **Zero-decision launch** — the app auto-connects on start; live numbers
  within a second. Unplugged? A persistent status strip says so, and
  replugging reconnects automatically (the reconnect loop *is* the
  hot-plug support).
- **Live dashboard** — big value cards with session min/max/μ/σ and a raw
  16-bit toggle; dual-axis antialiased chart (temperature left, humidity
  right, axis ticks colored per series) with mouse zoom/pan, pause/resume,
  time windows, and a hover crosshair readout.
- **Automatic channel-fault detection** — raw words pinned at the ADC
  rails (0x0000/0xFFFF) for 3 consecutive samples flag a dead sensing
  element (value turns red, logged, flagged in CSV); a raw word frozen for
  30 samples raises a stuck-channel warning. Motivated by a real field
  failure: a humidity channel stuck at 0xFFFF — a non-physical 119 %RH —
  with perfectly valid CRCs.
- **Thermal-chamber sweep automation** — SET_TEMP → WAIT_TARGET → SOAK →
  TEST → REPORT state machine over ESPEC SH/SU serial protocols
  (field-verified quirks included: LF-only line endings, integer-only
  setpoints, minimum command gaps). Per-sample CSV rows include the
  chamber-vs-sensor error column. A `MOCK` profile runs the whole
  pipeline against a simulated chamber — used for tests and demos alike.
- **Dual driver backends** — the same protocol code runs over
  `pyftdi`/libusb (development) or FTDI's stock **D2XX** driver
  (deployment). Windows installs the FTDI driver automatically, so a
  PyInstaller onefile exe of this app needs **zero end-user setup**.
- **English/Korean UI** with instant switching.
- **Data-integrity rules** — CSV always logs °C plus raw counts regardless
  of the display unit; CRC errors are counted as noise data, never used to
  tear the connection down.

## Why bit-banged I2C?

FTDI's D2XX driver exposes MPSSE but no I2C engine, and pyftdi's engine
only works on pyftdi. To make one code path serve both backends, the
protocol layer synthesizes I2C from just two MPSSE GPIO opcodes
(`SET_BITS_LOW`/`GET_BITS_LOW`), emulating open-drain by direction
switching. Two design rules came out of hard-won measurements:

1. **Flush at byte boundaries.** MPSSE command buffers beyond ~6 KB
   corrupt USB read synchronization — sampled bits become random. This was
   discovered when known-empty I2C addresses started "ACKing" ~50% of the
   time at large delay settings, caught only because every probe run
   included a negative control.
2. **Self-test before trusting a negative.** The standalone scanner
   (`tools/bitbang_scan.py`) proves its ACK-detection path before every
   scan by forcing SDA low during the 9th clock — so "no devices found"
   is a meaningful result, not a broken scanner.

## Layout

```
gui.py           display layer (tabs: Dashboard / Chamber Sweep / Settings)
core.py          palette, sensor polling worker, channel-fault detection
sensor.py        bit-banged I2C engine + SHT4x protocol + CRC-8
transport.py     pyftdi / D2XX transport abstraction
chamber.py       ESPEC SH/SU chamber driver (+ MockChamber)
temp_sweep.py    dependency-injected sweep state machine
tools/           self-validating bus scanner, physical-layer diagnostics
```

Everything above `transport.py` is hardware-driver agnostic; everything
above `sensor.py` is protocol-agnostic display logic.

## Getting started

```bash
pip install -r requirements.txt
python gui.py            # GUI
python gui.py --once     # headless one-shot measurement
python tools/diag.py     # physical-layer diagnostics
```

**Windows drivers**: with the stock FTDI driver (auto-installed by
Windows) the app uses the `d2xx` backend — nothing to set up. To use the
`pyftdi` backend instead, replace the interface driver with WinUSB
(e.g. via Zadig); the two are mutually exclusive per interface and the
app picks whichever is present.

**Packaging**:

```bash
pyinstaller --onefile --windowed --name sensor-eval gui.py
```

The code is frozen-aware: logs and config are written next to the exe,
not into the onefile temp extraction dir.

## Hardware assumptions

- FT2232H channel A, MPSSE pinout AD0=SCL, AD1=SDA-out, AD2=SDA-in
  (AD1/AD2 tied externally), pull-ups on the bus
- Sensor at I2C address 0x44 (0x45 probed as fallback)
- Optional: ESPEC SH/SU-series chamber on RS-485 or GPIB (via Prologix)
  for sweep automation

## License

MIT
