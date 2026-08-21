"""Self-validating I2C bus scanner that bypasses any I2C engine.

Why this exists: when a bus scan returns "no devices", you cannot tell a
dead bus from a broken scanner. This tool solves that by (a) implementing
I2C purely with MPSSE GPIO commands — no library I2C engine in the loop —
and (b) PROVING its own ACK-detection path before every scan by holding
SDA low during the 9th clock and checking that it reads back as an ACK.
Only after that self-test passes is an empty scan a trustworthy result.

Also encoded here: a measured (not documented) FT2232H limit — MPSSE
command buffers beyond ~6 KB corrupt USB read sync and sampled bits become
random. At DELAY=400 every address, including known-empty ones, "ACKed"
~50% of the time. Keep DELAY <= 40 and always run a negative control.

Run from the repo root:  python tools/bitbang_scan.py
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from transport import (SET_BITS_LOW, GET_BITS_LOW, SEND_IMMEDIATE,  # noqa: E402
                       open_transport)

SCL = 0x01     # AD0
SDA = 0x02     # AD1 (drive)
SDA_IN = 0x04  # AD2 (sense; tied to AD1 on the bridge board)

DELAY = 40     # states-per-hold; do NOT raise (see module docstring)


class BitBangI2C:
    """Minimal open-drain I2C master via GPIO direction switching."""

    def __init__(self, transport, delay=DELAY):
        self.t = transport
        self.delay = delay
        self.buf = bytearray()
        self.nsamples = 0

    def hold(self, dirmask):
        self.buf += bytes([SET_BITS_LOW, 0x00, dirmask]) * self.delay

    def sample(self):
        self.buf += bytes([GET_BITS_LOW, SEND_IMMEDIATE])
        self.nsamples += 1

    def run(self):
        self.t.purge()
        self.t.write(bytes(self.buf))
        data = self.t.read(self.nsamples) if self.nsamples else b''
        self.buf = bytearray()
        self.nsamples = 0
        return data

    def probe(self, addr, force_ack=False):
        """Probe one address with a write header. force_ack deliberately
        holds SDA low during the ACK clock — the scanner self-test."""
        self.hold(0x00)                      # idle high
        self.hold(SDA)                       # START
        self.hold(SDA | SCL)
        value = (addr << 1) & 0xFE
        for i in range(7, -1, -1):
            d = SCL if (value >> i) & 1 else (SCL | SDA)
            self.hold(d)
            self.hold(d & ~SCL)
            self.hold(d)
        base = (SCL | SDA) if force_ack else SCL
        self.hold(base)                      # 9th clock
        self.hold(base & ~SCL)
        self.sample()
        self.hold(base)
        self.hold(SDA | SCL)                 # STOP
        self.hold(SDA)
        self.hold(0x00)
        data = self.run()
        if not data:
            return None
        return not (data[0] & SDA_IN)        # SDA low at sample = ACK


def main():
    t = open_transport('auto')
    print(f'transport: {t.name}')
    try:
        bb = BitBangI2C(t)

        print('=== self-test ===')
        forced = bb.probe(0x55, force_ack=True)
        print(f'  forced-ACK test : '
              f'{"detected — scanner OK" if forced else "MISSED — broken"}')
        if not forced:
            print('  cannot trust results; aborting')
            return 1
        released = bb.probe(0x55)
        print(f'  normal probe    : {"ACK" if released else "NACK"}')

        print('=== scan 0x00-0x7F ===')
        found = [a for a in range(0x00, 0x80) if bb.probe(a)]
        if found:
            for a in found:
                note = '  (general call — not a device)' if a == 0x00 else ''
                print(f'  ACK: 0x{a:02X}{note}')
        else:
            print('  nothing — and the self-test above makes this a '
                  'trustworthy negative')
        return 0
    finally:
        t.close()


if __name__ == '__main__':
    raise SystemExit(main())
