"""Physical-layer I2C diagnostics: pull-ups, drive, loopback, shorts.

The MPSSE I2C pinout uses three pins:
  AD0 = SCL (out), AD1 = SDA-out, AD2 = SDA-in (used for ACK sampling).
AD1 and AD2 must be tied into one SDA node on the bridge board. If that
tie is broken, a slave can ACK all it wants — the master always samples 1
(NACK) and every scan comes back empty. Test 3 checks exactly this.

Caveat worth knowing: if the bridge has its own pull-ups on the FTDI side
of a level shifter, tests 1-4 can all pass with nothing connected
downstream — they prove the FTDI-side net only. Test 5 (an actual probe)
is what proves a slave exists.

Run from the repo root:  python tools/diag.py
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from sensor import SHT4x                                   # noqa: E402
from transport import (SET_BITS_LOW, GET_BITS_LOW,          # noqa: E402
                       SEND_IMMEDIATE, open_transport)

SCL, SDA_O, SDA_I = 0x01, 0x02, 0x04


def set_pins(t, value, direction):
    t.write(bytes([SET_BITS_LOW, value & 0xFF, direction & 0xFF]))


def get_pins(t):
    t.write(bytes([GET_BITS_LOW, SEND_IMMEDIATE]))
    data = t.read(1)
    if not data:
        raise IOError('ADBUS read failed')
    return data[0]


def show(label, v):
    print(f'  {label:<28} 0x{v:02X}  SCL={v & 1} '
          f'SDA_O={(v >> 1) & 1} SDA_I={(v >> 2) & 1}')


def main():
    t = open_transport('auto')
    print(f'transport: {t.name}')
    verdict = []
    try:
        print('=== 1. pull-ups (all pins released) ===')
        set_pins(t, 0x00, 0x00)
        idle = get_pins(t)
        show('high-Z', idle)
        if not (idle & SCL):
            verdict.append('SCL not pulled high — missing pull-up or short')
        if not (idle & SDA_I):
            verdict.append('SDA_I not pulled high — AD2 not on the SDA '
                           'node, or SDA shorted to GND')

        print('=== 2. SCL drive (AD0 low, read back) ===')
        set_pins(t, 0x00, SCL)
        v = get_pins(t)
        show('SCL driven low', v)
        if v & SCL:
            verdict.append('SCL reads high while driven low — AD0 not on '
                           'the SCL node')

        print('=== 3. SDA out->in loopback (AD1 low, read AD2) ===')
        set_pins(t, 0x00, SDA_O)
        v = get_pins(t)
        show('SDA_O driven low', v)
        if v & SDA_I:
            verdict.append('AD2 stays high while AD1 is low — the SDA '
                           'out/in tie is broken; NO slave can ever appear '
                           'to ACK in this state')
        elif not (v & SCL):
            verdict.append('driving SDA also pulled SCL low — lines '
                           'shorted together or swapped')

        # restore: release both lines (inputs; pull-ups take them high)
        set_pins(t, 0x00, 0x00)

        print('=== 4. slave probe ===')
        responders = []
        for addr in (0x44, 0x45):
            dev = SHT4x(t, addr=addr)
            ok = dev.probe()
            print(f'  0x{addr:02X}: {"ACK" if ok else "no response"}')
            if ok:
                responders.append(addr)

        print('=' * 56)
        if verdict:
            print('suspect(s):')
            for i, s in enumerate(verdict, 1):
                print(f'  {i}. {s}')
        elif responders:
            names = ', '.join(f'0x{a:02X}' for a in responders)
            print(f'physical layer OK and a slave responds ({names}) — '
                  f'all good')
        else:
            print('physical layer OK but no slave at 0x44/0x45.')
            print('note: these tests only prove the FTDI-side net — check '
                  'downstream power, cabling, and the sensor itself')
        print('=' * 56)
        return 0
    finally:
        t.close()


if __name__ == '__main__':
    raise SystemExit(main())
