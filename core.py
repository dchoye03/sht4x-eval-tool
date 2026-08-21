"""Non-UI application logic shared by the GUI: palette, constants, the
sensor polling worker, and automatic channel-fault detection."""

import queue
import threading
import time

from sensor import SHT4x, SensorError, CrcError
from transport import open_transport, TransportError

# ---- palette (validated light theme) ----
SURFACE = '#fcfcfb'
PAGE = '#f9f9f7'
INK = '#0b0b0b'
INK_2 = '#52514e'
MUTED = '#898781'
BASELINE = '#c3c2b7'
BORDER = '#e5e4df'
C_TEMP = '#eb6834'       # temperature series (left axis)
C_RH = '#2a78d6'         # humidity series (right axis)
GOOD = '#0ca30c'
CRIT = '#d03b3b'
ACCENT = '#1a2a6c'

MAX_POINTS = 43200       # 12 h at 1 s

# (command, duration s) — heater commands from the public command set
HEATER_MODES = {
    '200mW · 1s': (0x39, 1.0), '200mW · 0.1s': (0x32, 0.1),
    '110mW · 1s': (0x2F, 1.0), '110mW · 0.1s': (0x24, 0.1),
    '20mW · 1s': (0x1E, 1.0), '20mW · 0.1s': (0x15, 0.1),
}


def c_to_f(c):
    return c * 9.0 / 5.0 + 32.0


class ChannelHealth:
    """Automatic per-channel fault detection (temperature / humidity).

    RAIL : raw word pinned at 0x0000/0xFFFF (the ADC rails) for RAIL_N
           consecutive samples — the classic signature of a dead sensing
           element (seen in the field: a humidity channel stuck at 0xFFFF,
           i.e. a non-physical 119 %RH, with valid CRCs). Rail values map
           to -45/130 degC and -6/119 %RH — unreachable in normal use.
    STUCK: identical raw word for STUCK_N consecutive samples — healthy
           sensors always jitter by LSBs, so a frozen word is suspicious
           (warning level).
    """

    RAIL_N = 3
    STUCK_N = 30
    RAILS = (0x0000, 0xFFFF)

    def __init__(self):
        self.reset()

    def reset(self):
        self.state = {'t': 'OK', 'rh': 'OK'}
        self._last = {'t': None, 'rh': None}
        self._same = {'t': 0, 'rh': 0}
        self._rail = {'t': 0, 'rh': 0}

    def update(self, s_t, s_rh):
        """Feed one sample; returns the list of channels whose state changed."""
        changed = []
        for ch, raw in (('t', s_t), ('rh', s_rh)):
            self._same[ch] = self._same[ch] + 1 if raw == self._last[ch] else 1
            self._last[ch] = raw
            self._rail[ch] = self._rail[ch] + 1 if raw in self.RAILS else 0
            if self._rail[ch] >= self.RAIL_N:
                new = 'RAIL'
            elif self._same[ch] >= self.STUCK_N:
                new = 'STUCK'
            else:
                new = 'OK'
            if new != self.state[ch]:
                self.state[ch] = new
                changed.append(ch)
        return changed

    def fault_flags(self):
        """Flag string for CSV rows (e.g. 'rh_rail'); empty when healthy."""
        return ';'.join(f'{ch}_{st.lower()}'
                        for ch, st in self.state.items() if st != 'OK')


def rail_flags(s_t, s_rh):
    """Stateless single-sample rail check (for sweep CSV rows)."""
    return ';'.join(k for k, raw in (('t_rail', s_t), ('rh_rail', s_rh))
                    if raw in ChannelHealth.RAILS)


class SensorWorker(threading.Thread):
    """Sensor polling thread with one-shot op queue (heater/reset).

    Owns the transport; reconnects every 2 s on failure — which is also
    what makes hot-plug work: unplugging shows an error state, replugging
    reconnects automatically through the same loop. Results and errors are
    reported through out_q; Qt widgets are never touched from this thread.
    """

    def __init__(self, out_q, backend='auto'):
        super().__init__(daemon=True)
        self.out_q = out_q
        self.backend = backend
        self.interval = 1.0
        self.cmd = SHT4x.CMD_HIGH
        self.ops = queue.Queue()
        self._stop = threading.Event()

    def stop(self):
        self._stop.set()

    def _do_ops(self, dev):
        while True:
            try:
                op = self.ops.get_nowait()
            except queue.Empty:
                return
            kind = op[0]
            if kind == 'heater':
                _, hcmd, dur, label = op
                self.out_q.put(('info', f'heater {label} running...'))
                # heater commands return a measurement taken just before
                # deactivation, so reuse measure() with a longer wait
                r = dev.measure(cmd=hcmd, wait=dur + 0.05)
                self.out_q.put(('reading', time.time(), r))
                self.out_q.put(('info',
                                f'heater {label} done — during-heat reading '
                                f'{r.temp_c:.2f}C / {r.rh:.2f}%'))
            elif kind == 'reset':
                dev.soft_reset()
                self.out_q.put(('info', 'soft reset done'))

    def run(self):
        transport = None
        dev = None
        while not self._stop.is_set():
            try:
                if transport is None:
                    transport = open_transport(self.backend)
                    dev = None
                    for addr in (0x44, 0x45):
                        cand = SHT4x(transport, addr=addr)
                        if cand.probe():
                            dev = cand
                            break
                    if dev is None:
                        raise SensorError('no sensor at 0x44/0x45')
                    serial = dev.serial_number()
                    self.out_q.put(('connected', transport.name,
                                    dev.addr, serial))
                self._do_ops(dev)
                r = dev.measure(cmd=self.cmd)
                self.out_q.put(('reading', time.time(), r))
            except CrcError as exc:
                # a CRC error is noise data, not a link failure — count it,
                # keep the connection
                self.out_q.put(('crcerr', str(exc)))
            except (SensorError, TransportError, OSError) as exc:
                self.out_q.put(('error', str(exc)))
                if transport is not None:
                    transport.close()
                    transport = None
                self._stop.wait(2.0)
                continue
            self._stop.wait(self.interval)
        if transport is not None:
            transport.close()
