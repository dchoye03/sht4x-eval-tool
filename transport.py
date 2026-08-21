"""FTDI transport abstraction — the key to zero-install deployment.

The bit-banged I2C engine in sensor.py only needs "write bytes / read N
bytes". This module provides those two operations over two mutually
exclusive Windows driver stacks:

  PyFtdiTransport  (development)
      pyftdi + libusb. On Windows this requires replacing the FTDI driver
      with WinUSB (e.g. via Zadig) on the interface.

  D2xxTransport    (deployment)
      FTDI's official D2XX driver + the ftd2xx package. Windows installs
      this driver automatically via Windows Update, so end users install
      nothing.

Only one of the two drivers can own a given USB interface at a time;
open_transport('auto') picks whichever works on the current machine.
"""

import time

# MPSSE opcodes (FTDI AN_108). Shared by both backends.
SET_BITS_LOW = 0x80
GET_BITS_LOW = 0x81
LOOPBACK_OFF = 0x85
SEND_IMMEDIATE = 0x87


class TransportError(Exception):
    """The transport could not be opened or used."""


class PyFtdiTransport:
    """libusb/WinUSB backend (development machines)."""

    name = 'pyftdi'

    def __init__(self, url='ftdi://ftdi:2232h/1'):
        try:
            import libusb_package
            import usb.backend.libusb1
            usb.backend.libusb1.get_backend(
                find_library=libusb_package.find_library)
        except ImportError:
            pass   # macOS/Linux use the system libusb directly
        try:
            from pyftdi.ftdi import Ftdi
        except ImportError as exc:
            raise TransportError(f'pyftdi not installed: {exc}') from exc
        self._ftdi = Ftdi()
        try:
            self._ftdi.open_mpsse_from_url(
                url, direction=0x00, initial=0x00, frequency=1e6)
        except Exception as exc:
            raise TransportError(f'pyftdi open failed: {exc}') from exc

    def write(self, data):
        self._ftdi.write_data(data)

    def read(self, n):
        return bytes(self._ftdi.read_data_bytes(n, 8))

    def purge(self):
        self._ftdi.purge_buffers()

    def close(self):
        try:
            self._ftdi.close()
        except Exception:
            pass


class D2xxTransport:
    """FTDI official D2XX backend (deployment; stock driver).

    MPSSE bring-up follows the standard FTDI AN_135 sequence, including
    the 0xAA bad-command echo to verify synchronization.
    """

    name = 'd2xx'

    def __init__(self, index=None):
        try:
            import ftd2xx
        except ImportError as exc:
            raise TransportError(
                f'ftd2xx not installed (pip install ftd2xx): {exc}') from exc
        if index is None:
            # I2C lives on channel A (ADBUS). An FT2232H enumerates as two
            # interfaces, so pick the device whose description ends in ' A'.
            index = 0
            try:
                n = ftd2xx.createDeviceInfoList()
                found_a = False
                for i in range(n):
                    d = ftd2xx.getDeviceInfoDetail(i)
                    desc = d.get('description') or b''
                    if desc.endswith(b' A'):
                        index = i
                        found_a = True
                        break
                if not found_a and n:
                    only = ftd2xx.getDeviceInfoDetail(0).get('description')
                    if only and only.endswith(b' B'):
                        raise TransportError(
                            'D2XX only sees channel B — channel A (I2C) is '
                            'still bound to another driver (e.g. WinUSB). '
                            'Restore the stock FTDI driver to use D2XX.')
            except TransportError:
                raise
            except Exception:
                pass   # enumeration failed; fall back to index 0
        try:
            self._dev = ftd2xx.open(index)
        except Exception as exc:
            raise TransportError(f'D2XX open failed: {exc}') from exc
        d = self._dev
        try:
            d.resetDevice()
            d.setTimeouts(500, 500)
            d.setLatencyTimer(2)
            d.setBitMode(0x00, 0x00)          # reset controller
            d.setBitMode(0x00, 0x02)          # MPSSE mode
            time.sleep(0.05)
            self.purge()
            # Bad-command echo verifies MPSSE sync (0xAA -> 0xFA 0xAA)
            d.write(bytes([0xAA]))
            resp = d.read(2)
            if resp != b'\xfa\xaa':
                raise TransportError(f'MPSSE sync failed: {resp!r}')
            d.write(bytes([LOOPBACK_OFF]))
        except TransportError:
            d.close()
            raise
        except Exception as exc:
            d.close()
            raise TransportError(f'MPSSE init failed: {exc}') from exc

    def write(self, data):
        self._dev.write(bytes(data))

    def read(self, n):
        out = b''
        deadline = time.time() + 1.0
        while len(out) < n and time.time() < deadline:
            chunk = self._dev.read(n - len(out))
            if chunk:
                out += chunk
        return out

    def purge(self):
        self._dev.purge()

    def close(self):
        try:
            self._dev.setBitMode(0x00, 0x00)
            self._dev.close()
        except Exception:
            pass


def open_transport(backend='auto'):
    """Open a transport. backend: 'auto' | 'pyftdi' | 'd2xx'."""
    if backend == 'pyftdi':
        return PyFtdiTransport()
    if backend == 'd2xx':
        return D2xxTransport()
    errors = []
    for cls in (PyFtdiTransport, D2xxTransport):
        try:
            return cls()
        except TransportError as exc:
            errors.append(f'{cls.name}: {exc}')
    raise TransportError('no usable transport:\n  ' + '\n  '.join(errors))
