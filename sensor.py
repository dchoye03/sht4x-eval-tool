"""SHT4x-compatible temperature/humidity sensor — protocol layer.

Architecture:
  BitBangI2C — implements I2C purely with MPSSE GPIO commands
               (SET_BITS_LOW / GET_BITS_LOW), so it runs unmodified on any
               transport backend (pyftdi or D2XX). The FT2232H has no true
               open-drain mode; we emulate it by direction switching:
               drive-low = pin as output-0, release-high = pin as input
               (the bus pull-ups take it high).
  SHT4x      — the sensor protocol: measure commands, 6-byte reads, CRC-8,
               unit conversion.

A hard-won design constraint (measured, not documented anywhere):
  MPSSE command buffers beyond roughly 6 KB corrupt USB read
  synchronization — sampled bits become essentially random. Discovered via
  negative-control probing (empty I2C addresses started "ACKing" ~50% of
  the time at large delay settings). The engine therefore flushes at byte
  boundaries (~1.6 KB per byte at the default delay), far below the limit.

Protocol (public SHT4x command set):
  measure: 0xFD / 0xF6 / 0xE0  -> wait ~8 ms -> read 6 bytes
           [T_msb, T_lsb, CRC, RH_msb, RH_lsb, CRC]
  The sensor NACKs read headers while a measurement is in progress.
  CRC-8: poly 0x31, init 0xFF, no reflection. Check value: CRC(0xBEEF)=0x92
  T = -45 + 175 * S_T / 65535 [degC],  RH = -6 + 125 * S_RH / 65535 [%]
"""

import time
from dataclasses import dataclass

from transport import (SET_BITS_LOW, GET_BITS_LOW, SEND_IMMEDIATE,
                       open_transport)

SCL = 0x01     # AD0
SDA = 0x02     # AD1 (drive)
SDA_IN = 0x04  # AD2 (sense; tied to AD1 on the bridge board)


class SensorError(Exception):
    """Base for sensor communication failures."""


class NoAckError(SensorError):
    """Address or data byte was NACKed."""


class CrcError(SensorError):
    """Received data failed its CRC check."""


def crc8(data):
    """CRC-8: poly 0x31, init 0xFF, no reflection, xorout 0x00."""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x31) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


# Self-check the implementation against the datasheet test vector at import
# time — never judge data with a broken CRC.
assert crc8(b'\xbe\xef') == 0x92, 'CRC implementation failed its test vector'


class BitBangI2C:
    """Open-drain I2C master emulated via GPIO direction switching.

    dirmask semantics: a set bit drives that pin low (output-0); a clear
    bit releases it (input, pulled high by the bus resistors). The command
    buffer is flushed at byte boundaries — see the module docstring.
    """

    def __init__(self, transport, delay=20):
        self.t = transport
        self.delay = delay          # samples-per-state; keep small (see above)
        self._buf = bytearray()
        self._nsamples = 0

    # --- low-level buffer assembly ---

    def _hold(self, dirmask):
        self._buf += bytes([SET_BITS_LOW, 0x00, dirmask]) * self.delay

    def _sample(self):
        self._buf += bytes([GET_BITS_LOW, SEND_IMMEDIATE])
        self._nsamples += 1

    def _flush(self):
        data = b''
        if self._buf:
            self.t.write(bytes(self._buf))
            if self._nsamples:
                data = self.t.read(self._nsamples)
                if len(data) < self._nsamples:
                    self._buf.clear(); self._nsamples = 0
                    raise SensorError(
                        f'USB short read: {len(data)}/{self._nsamples}')
            self._buf.clear()
            self._nsamples = 0
        return data

    # --- I2C primitives (each flushes to keep buffers small) ---

    def idle(self):
        self._hold(0x00)            # release both lines (pull-ups -> high)
        self._flush()

    def start(self):
        self._hold(0x00)            # SDA high, SCL high
        self._hold(SDA)             # SDA falls while SCL high -> START
        self._hold(SDA | SCL)       # SCL low

    def stop(self):
        self._hold(SDA | SCL)       # SDA low, SCL low
        self._hold(SDA)             # SCL high, SDA still low
        self._hold(0x00)            # SDA rises while SCL high -> STOP
        self._flush()

    def write_byte(self, value):
        """Send one byte; return True if the slave ACKed. (Flushes.)"""
        for i in range(7, -1, -1):
            d = SCL if (value >> i) & 1 else (SCL | SDA)
            self._hold(d)           # SCL low, SDA = bit
            self._hold(d & ~SCL)    # SCL high (data valid)
            self._hold(d)           # SCL low
        # 9th clock: release SDA, sample the slave's ACK
        self._hold(SCL)
        self._hold(0x00)
        self._sample()
        self._hold(SCL)
        data = self._flush()
        return not (data[0] & SDA_IN)

    def read_byte(self, ack):
        """Receive one byte; master ACKs if ack=True else NACKs. (Flushes.)"""
        value = 0
        for _ in range(8):
            self._hold(SCL)         # SCL low, SDA released (slave drives)
            self._hold(0x00)        # SCL high
            self._sample()
        self._hold(SCL)
        d = (SCL | SDA) if ack else SCL
        self._hold(d)
        self._hold(d & ~SCL)
        self._hold(d)
        data = self._flush()
        for b in data:
            value = (value << 1) | (1 if b & SDA_IN else 0)
        return value


@dataclass
class Reading:
    temp_c: float
    rh: float
    s_t: int
    s_rh: int
    raw: bytes


class SHT4x:
    """SHT4x-compatible T/RH sensor at I2C address 0x44."""

    CMD_HIGH, CMD_MED, CMD_LOW = 0xFD, 0xF6, 0xE0
    CMD_SERIAL, CMD_RESET = 0x89, 0x94

    def __init__(self, transport, addr=0x44, delay=20):
        self.addr = addr
        self.bus = BitBangI2C(transport, delay=delay)
        self.bus.idle()

    # --- transactions ---

    def _write_cmd(self, cmd):
        self.bus.start()
        if not self.bus.write_byte(self.addr << 1):
            self.bus.stop()
            raise NoAckError(f'0x{self.addr:02X} write header NACKed')
        ok = self.bus.write_byte(cmd)
        self.bus.stop()
        if not ok:
            raise NoAckError(f'command 0x{cmd:02X} NACKed')

    def _read6(self, retries=8, retry_wait=0.005):
        """Retry the read header until ACKed, then read 6 bytes.

        The sensor NACKs read headers while measuring, so a NACK here just
        means "not ready yet".
        """
        for _ in range(retries):
            self.bus.start()
            if self.bus.write_byte((self.addr << 1) | 1):
                data = bytes(self.bus.read_byte(ack=True) for _ in range(5))
                data += bytes([self.bus.read_byte(ack=False)])
                self.bus.stop()
                return data
            self.bus.stop()
            time.sleep(retry_wait)
        raise NoAckError('read header kept NACKing — measurement not done')

    # --- public API ---

    def probe(self):
        """Is anything ACKing at our address? (write-header probe)"""
        self.bus.start()
        ok = self.bus.write_byte(self.addr << 1)
        self.bus.stop()
        return ok

    def measure(self, cmd=CMD_HIGH, wait=0.010):
        """One measurement. Raises CrcError on checksum mismatch."""
        self._write_cmd(cmd)
        time.sleep(wait)
        raw = self._read6()
        if crc8(raw[0:2]) != raw[2] or crc8(raw[3:5]) != raw[5]:
            raise CrcError(f'CRC mismatch: {raw.hex(" ")}')
        s_t = (raw[0] << 8) | raw[1]
        s_rh = (raw[3] << 8) | raw[4]
        return Reading(
            temp_c=-45.0 + 175.0 * s_t / 65535.0,
            rh=-6.0 + 125.0 * s_rh / 65535.0,
            s_t=s_t, s_rh=s_rh, raw=raw)

    def serial_number(self):
        """Unique serial from OTP (command 0x89), CRC-checked."""
        self._write_cmd(self.CMD_SERIAL)
        time.sleep(0.005)
        raw = self._read6()
        if crc8(raw[0:2]) != raw[2] or crc8(raw[3:5]) != raw[5]:
            raise CrcError(f'serial CRC mismatch: {raw.hex(" ")}')
        return (raw[0] << 24) | (raw[1] << 16) | (raw[3] << 8) | raw[4]

    def soft_reset(self):
        self._write_cmd(self.CMD_RESET)
        time.sleep(0.002)


def _selftest():
    """Exercise the whole stack: transport -> bitbang -> protocol -> CRC."""
    t = open_transport('auto')
    print(f'transport: {t.name}')
    try:
        dev = SHT4x(t)
        if not dev.probe():
            print(f'no ACK at 0x{dev.addr:02X}')
            return 1
        print(f'0x{dev.addr:02X} ACK')
        print(f'serial: 0x{dev.serial_number():08X}')
        r = dev.measure()
        print(f'raw: {r.raw.hex(" ")}')
        print(f'T = {r.temp_c:6.2f} C   RH = {r.rh:6.2f} %')
        return 0
    finally:
        t.close()


if __name__ == '__main__':
    raise SystemExit(_selftest())
