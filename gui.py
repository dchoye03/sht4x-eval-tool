"""SHT4x-compatible T/RH sensor evaluation GUI.

    python gui.py           run the GUI
    python gui.py --once    headless one-shot measurement (stack check)

Design goals (patterned after commercial sensor-eval tools):
  - Zero-decision launch: the app auto-connects immediately; live numbers
    within seconds. No landing page between the user and the data.
  - A persistent connection strip on every screen (state / chip / serial /
    backend / freshness). Unplugged shows "Connect the USB bridge...";
    replugging reconnects automatically via the worker retry loop.
  - Dual-axis live chart (temperature left / humidity right) — the category
    convention for T/RH eval tools; axis tick labels are colored per series
    to keep the pairing legible.
  - Data integrity: CSV always logs degC + raw counts regardless of the
    display unit; CRC errors are counted, never used to tear down the link.
  - i18n: English default, Korean toggle (Settings), stored in config.json.

Architecture: this file is the display layer only. Sensor I/O runs in a
worker thread (core.SensorWorker); the UI drains a queue on a QTimer —
Qt widgets are only ever touched from the main thread.
"""

import csv
import json
import math
import os
import queue
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

from chamber import Chamber, MockChamber, ChamberError
from core import (SensorWorker, ChannelHealth, rail_flags, c_to_f,
                  MAX_POINTS, HEATER_MODES,
                  SURFACE, PAGE, INK, INK_2, MUTED, BASELINE, BORDER,
                  C_TEMP, C_RH, GOOD, CRIT, ACCENT)
from sensor import SHT4x, SensorError, CrcError
from temp_sweep import TempSweep, SweepConfig
from transport import open_transport, TransportError

VERSION = '1.0.0'
APP_NAME = 'T/RH Sensor Eval Tool'


def app_dir():
    """Writable base folder (logs/, config.json).

    A PyInstaller onefile exe runs from a temporary extraction dir, so
    writing next to __file__ would scatter logs into temp — write next to
    the exe instead.
    """
    if getattr(sys, 'frozen', False):
        return Path(sys.executable).parent
    return Path(__file__).parent


CONFIG_PATH = app_dir() / 'config.json'

# ---------------- i18n (English default, Korean toggle) ----------------

def _load_lang():
    try:
        return json.loads(CONFIG_PATH.read_text(encoding='utf-8'))['lang']
    except Exception:
        return 'en'


LANG = _load_lang()

S = {  # key: (en, ko)
    'title': (APP_NAME, 'T/RH 센서 평가 툴'),
    'tab_dash': ('Dashboard', '대시보드'),
    'tab_sweep': ('Chamber Sweep', '챔버 스윕'),
    'tab_settings': ('Settings', '설정'),
    'connect_usb': ('○ Connect the USB bridge…', '○ USB 브릿지를 연결하세요…'),
    'connecting': ('○ Connecting…', '○ 연결 중…'),
    'connected': ('● Connected', '● 연결됨'),
    'reconnecting': ('● Connection lost — retrying', '● 연결 끊김 — 재연결 중'),
    'no_sensor': ('● Link OK, sensor not responding — check wiring',
                  '● 링크 정상, 센서 무응답 — 배선 확인'),
    'stopped': ('○ Stopped', '○ 정지됨'),
    'live': ('live', '실시간'),
    'ago': ('s ago', '초 전'),
    'temp': ('Temperature', '온도'),
    'humi': ('Humidity', '습도'),
    'start': ('Start', '시작'),
    'stop': ('Stop', '정지'),
    'pause': ('Pause', '일시정지'),
    'resume': ('Resume', '재개'),
    'window': ('Window', '시간 창'),
    'win_30s': ('30 s', '30초'), 'win_2m': ('2 min', '2분'),
    'win_10m': ('10 min', '10분'), 'win_all': ('All', '전체'),
    'raw': ('raw', 'raw 값'),
    'csv_log': ('CSV logging', 'CSV 기록'),
    'open_folder': ('Open folder', '폴더 열기'),
    'elapsed': ('elapsed', '경과'),
    'samples': ('samples', '샘플'),
    'crc_err': ('CRC errors', 'CRC 오류'),
    'logging_to': ('Logging: ', '기록 중: '),
    'saved': ('Saved: ', '저장됨: '),
    'grp_meas': ('Measurement', '측정'),
    'precision': ('Precision', '정밀도'),
    'p_high': ('High', '고정밀'), 'p_med': ('Medium', '중간'),
    'p_low': ('Low power', '저전력'),
    'interval': ('Interval (s)', '주기 (초)'),
    'grp_dev': ('Device', '장치'),
    'heater': ('Heater', '히터'),
    'run_heater': ('Run heater', '히터 실행'),
    'heater_warn': ('For de-condensation. Max duty cycle 10% — do not run '
                    'continuously',
                    '결로 제거용. 최대 듀티 10% — 연속 실행 금지'),
    'soft_reset': ('Soft reset (0x94)', '소프트 리셋 (0x94)'),
    'reset_lbl': ('Reset', '리셋'),
    'grp_conn': ('Connection', '연결'),
    'backend': ('Driver backend', '드라이버 백엔드'),
    'backend_note': ('Applied from the next connection', '다음 연결부터 적용'),
    'grp_lang': ('Language', '언어'),
    'lang_note': ('Applies immediately', '즉시 적용'),
    'needs_run': ('Available while measuring', '측정 중에만 사용 가능'),
    'chamber': ('Chamber', '챔버'),
    'profile': ('Profile', '프로파일'),
    'mock': ('MOCK (simulation)', 'MOCK (시뮬레이션)'),
    'port': ('Port', '포트'),
    'refresh': ('Refresh', '새로고침'),
    'no_port': ('(no ports)', '(포트 없음)'),
    'grp_sweep': ('Sweep configuration', '스윕 설정'),
    'temps': ('Temperatures (°C, integers)', '온도 목록 (°C, 정수)'),
    'soak': ('Soak (min)', '포화 시간 (분)'),
    'tol': ('Tolerance (±°C)', '도달 허용오차 (±°C)'),
    'poll': ('Chamber poll (s)', '챔버 폴링 (초)'),
    'nsamp': ('Samples per temp', '온도당 샘플 수'),
    'gap': ('Sample gap (s)', '샘플 간격 (초)'),
    'sweep_start': ('Start sweep', '스윕 시작'),
    'abort_now': ('Abort now', '즉시 중단'),
    'abort_step': ('Abort after step', '현재 스텝 후 중단'),
    'grp_prog': ('Progress', '진행'),
    'state': ('State', '상태'),
    'progress': ('Progress', '진행'),
    'idle': ('Idle', '대기'),
    'target': ('target', '목표'),
    'soak_left': ('soak left', '포화 남음'),
    'm_file': ('&File', '파일(&F)'),
    'm_data_folder': ('Open data log folder', '데이터 로그 폴더 열기'),
    'm_err_log': ('Open error log', '오류 로그 열기'),
    'm_exit': ('E&xit', '종료(&X)'),
    'm_tools': ('&Tools', '도구(&T)'),
    'm_toggle': ('Start/stop measurement', '측정 시작/정지'),
    'm_help': ('&Help', '도움말(&H)'),
    'm_sysinfo': ('System information', '시스템 정보'),
    'm_about': ('About', '정보'),
    'sweep_running_block': ('Chamber sweep running — dashboard resumes after',
                            '챔버 스윕 실행 중 — 종료 후 대시보드 재개'),
    'copy': ('Copy', '복사'),
}


def tr(key):
    return S[key][0 if LANG == 'en' else 1]


def build_app(auto_start=True):
    from PySide6 import QtCore, QtGui, QtWidgets
    import numpy as np
    import pyqtgraph as pg

    pg.setConfigOptions(antialias=True, background=SURFACE, foreground=INK_2)

    WIN_KEYS = ['win_30s', 'win_2m', 'win_10m', 'win_all']
    WIN_SECS = dict(zip(WIN_KEYS, [30, 120, 600, None]))
    PREC_KEYS = ['p_high', 'p_med', 'p_low']
    PREC_CMDS = dict(zip(PREC_KEYS, [SHT4x.CMD_HIGH, SHT4x.CMD_MED,
                                     SHT4x.CMD_LOW]))

    class ValueCard(QtWidgets.QFrame):
        """Big current value + session min/max/mean/stddev + raw toggle."""

        def __init__(self, label, color, unit):
            super().__init__()
            self.setObjectName('card')
            self.setMinimumWidth(340)
            self.setMaximumWidth(560)
            self.setSizePolicy(QtWidgets.QSizePolicy.Policy.Expanding,
                               QtWidgets.QSizePolicy.Policy.Preferred)
            lay = QtWidgets.QVBoxLayout(self)
            lay.setContentsMargins(14, 10, 14, 10)
            lay.setSpacing(2)
            head = QtWidgets.QHBoxLayout()
            chip = QtWidgets.QFrame()
            chip.setFixedSize(10, 10)
            chip.setStyleSheet(f'background:{color}; border:none;')
            head.addWidget(chip)
            t = QtWidgets.QLabel(label)
            t.setStyleSheet(f'color:{INK_2}; font-weight:600;')
            head.addWidget(t)
            head.addStretch()
            lay.addLayout(head)
            row = QtWidgets.QHBoxLayout()
            self.value = QtWidgets.QLabel('--.-')
            f = QtGui.QFont('Segoe UI', 30, QtGui.QFont.Weight.DemiBold)
            self.value.setFont(f)
            self.value.setStyleSheet(f'color:{INK};')
            row.addWidget(self.value)
            self.unit = QtWidgets.QLabel(unit)
            self.unit.setStyleSheet(f'color:{MUTED};')
            row.addWidget(self.unit,
                          alignment=QtCore.Qt.AlignmentFlag.AlignBottom)
            row.addStretch()
            lay.addLayout(row)
            self.sub = QtWidgets.QLabel(' ')
            self.sub.setStyleSheet(
                f'color:{MUTED}; font-family:Consolas,monospace; font-size:9pt;')
            lay.addWidget(self.sub)

        def set(self, value, vmin, vmax, mean, std, raw=None, fmt='{:.2f}'):
            self.value.setText(fmt.format(value))
            sub = (f'min {fmt.format(vmin)}  max {fmt.format(vmax)}  '
                   f'μ {fmt.format(mean)}  σ {std:.3f}')
            if raw is not None:
                sub += f'  raw 0x{raw:04X}'
            self.sub.setText(sub)

        def set_alert(self, on):
            self.value.setStyleSheet(f'color:{CRIT if on else INK};')

    # ---------------- Dashboard (the main screen) ----------------

    class Dashboard(QtWidgets.QWidget):
        def __init__(self, main):
            super().__init__()
            self.main = main
            self.paused = False
            self.health = ChannelHealth()
            self._reset_session()
            self.ts, self.tc, self.rh = [], [], []
            self.csv_file = self.csv_writer = self.csv_path = None

            lay = QtWidgets.QVBoxLayout(self)
            lay.setContentsMargins(12, 10, 12, 8)
            lay.setSpacing(8)

            cards = QtWidgets.QHBoxLayout()
            self.card_t = ValueCard(tr('temp'), C_TEMP, '°C')
            self.card_h = ValueCard(tr('humi'), C_RH, '%RH')
            cards.addStretch()
            cards.addWidget(self.card_t)
            cards.addWidget(self.card_h)
            cards.addStretch()
            lay.addLayout(cards)

            # Dual-axis chart: temperature on the left viewbox, humidity on
            # a second viewbox linked to the right axis (the standard
            # pyqtgraph twin-axis recipe). Axis tick colors match series.
            axis = pg.DateAxisItem(orientation='bottom')
            self.plot = pg.PlotWidget(axisItems={'bottom': axis})
            pi = self.plot.getPlotItem()
            pi.showGrid(x=True, y=True, alpha=0.18)
            pi.getAxis('left').setTextPen(C_TEMP)
            pi.getAxis('left').setPen(pg.mkPen(BASELINE))
            pi.getAxis('bottom').setPen(pg.mkPen(BASELINE))
            pi.getAxis('bottom').setTextPen(MUTED)
            pi.showAxis('right')
            pi.getAxis('right').setTextPen(C_RH)
            pi.getAxis('right').setPen(pg.mkPen(BASELINE))
            pi.setLabel('left', f"{tr('temp')} (°C)")
            pi.setLabel('right', f"{tr('humi')} (%RH)")
            self.vb2 = pg.ViewBox()
            pi.scene().addItem(self.vb2)
            pi.getAxis('right').linkToView(self.vb2)
            self.vb2.setXLink(pi.vb)
            pi.vb.sigResized.connect(self._sync_views)
            self.curve_t = pi.plot(pen=pg.mkPen(C_TEMP, width=2))
            self.curve_h = pg.PlotCurveItem(pen=pg.mkPen(C_RH, width=2))
            self.vb2.addItem(self.curve_h)
            pi.vb.enableAutoRange(y=True)
            self.vb2.enableAutoRange(pg.ViewBox.YAxis, True)
            self.cross = pg.InfiniteLine(
                angle=90, movable=False,
                pen=pg.mkPen(BASELINE, style=QtCore.Qt.PenStyle.DashLine))
            self.cross.hide()
            pi.addItem(self.cross, ignoreBounds=True)
            self.plot.scene().sigMouseMoved.connect(self._on_mouse)
            lay.addWidget(self.plot, stretch=1)
            self.readout = QtWidgets.QLabel('')
            self.readout.setObjectName('muted')
            lay.addWidget(self.readout,
                          alignment=QtCore.Qt.AlignmentFlag.AlignRight)

            ctrl = QtWidgets.QHBoxLayout()
            self.btn_start = QtWidgets.QPushButton(tr('stop'))
            self.btn_start.clicked.connect(main.toggle)
            ctrl.addWidget(self.btn_start)
            self.btn_pause = QtWidgets.QPushButton(tr('pause'))
            self.btn_pause.setCheckable(True)
            self.btn_pause.toggled.connect(self._pause_toggled)
            ctrl.addWidget(self.btn_pause)
            ctrl.addSpacing(10)
            ctrl.addWidget(QtWidgets.QLabel(tr('window')))
            self.win_cb = QtWidgets.QComboBox()
            for k in WIN_KEYS:
                self.win_cb.addItem(tr(k), k)
            self.win_cb.setCurrentIndex(1)
            self.win_cb.currentIndexChanged.connect(lambda _i: self._follow_x())
            ctrl.addWidget(self.win_cb)
            ctrl.addSpacing(10)
            self.unit_c = QtWidgets.QRadioButton('°C')
            self.unit_f = QtWidgets.QRadioButton('°F')
            self.unit_c.setChecked(True)
            for rb in (self.unit_c, self.unit_f):
                rb.toggled.connect(self._unit_changed)
                ctrl.addWidget(rb)
            self.raw_chk = QtWidgets.QCheckBox(tr('raw'))
            self.raw_chk.toggled.connect(lambda _c: self.refresh_cards())
            ctrl.addWidget(self.raw_chk)
            ctrl.addSpacing(14)
            self.csv_chk = QtWidgets.QCheckBox(tr('csv_log'))
            self.csv_chk.toggled.connect(self._csv_toggle)
            ctrl.addWidget(self.csv_chk)
            btn_folder = QtWidgets.QPushButton(tr('open_folder'))
            btn_folder.clicked.connect(
                lambda: self.main.open_path(self.main.logs_dir()))
            ctrl.addWidget(btn_folder)
            ctrl.addStretch()
            self.stats_label = QtWidgets.QLabel('')
            self.stats_label.setObjectName('muted')
            ctrl.addWidget(self.stats_label)
            lay.addLayout(ctrl)

        # -- session --

        def _reset_session(self):
            self.t_min = self.t_max = self.h_min = self.h_max = None
            self.t_sum = self.t_sq = self.h_sum = self.h_sq = 0.0
            self.samples = 0
            self.crc_errors = 0
            self.started_at = None
            self.last_reading = None
            self.last_ts = None

        def start_session(self):
            self._reset_session()
            self.health.reset()
            self.card_t.set_alert(False)
            self.card_h.set_alert(False)
            self.ts.clear(); self.tc.clear(); self.rh.clear()
            self.started_at = time.time()
            self.btn_start.setText(tr('stop'))

        def stop_session(self):
            self.btn_start.setText(tr('start'))

        # -- chart --

        def _sync_views(self):
            pi = self.plot.getPlotItem()
            self.vb2.setGeometry(pi.vb.sceneBoundingRect())
            self.vb2.linkedViewChanged(pi.vb, self.vb2.XAxis)

        def _temp_series(self):
            arr = np.asarray(self.tc)
            return c_to_f(arr) if self.unit_f.isChecked() else arr

        def redraw(self):
            if not self.ts:
                return
            x = np.asarray(self.ts)
            self.curve_t.setData(x, self._temp_series())
            self.curve_h.setData(x, np.asarray(self.rh))

        def _follow_x(self):
            if self.paused or not self.ts:
                return
            win = WIN_SECS[self.win_cb.currentData()]
            pi = self.plot.getPlotItem()
            if win is None:
                pi.vb.enableAutoRange(x=True)
            else:
                pi.vb.disableAutoRange(pg.ViewBox.XAxis)
                pi.vb.setXRange(self.ts[-1] - win, self.ts[-1], padding=0.02)

        def _pause_toggled(self, checked):
            self.paused = checked
            self.btn_pause.setText(tr('resume') if checked else tr('pause'))
            if not checked:
                self.redraw()
                self._follow_x()

        def _unit_changed(self):
            unit = '°F' if self.unit_f.isChecked() else '°C'
            self.plot.getPlotItem().setLabel('left', f"{tr('temp')} ({unit})")
            self.card_t.unit.setText(unit)
            self.refresh_cards()
            self.redraw()

        def _on_mouse(self, pos):
            if not self.ts:
                return
            pi = self.plot.getPlotItem()
            if not pi.vb.sceneBoundingRect().contains(pos):
                self.cross.hide()
                self.readout.setText('')
                return
            x = pi.vb.mapSceneToView(pos).x()
            i = int(np.searchsorted(self.ts, x))
            i = max(0, min(i, len(self.ts) - 1))
            self.cross.setPos(self.ts[i])
            self.cross.show()
            unit = '°F' if self.unit_f.isChecked() else '°C'
            self.readout.setText(
                f'{self._temp_series()[i]:.2f} {unit}   '
                f'{self.rh[i]:.2f} %RH   '
                f'{time.strftime("%H:%M:%S", time.localtime(self.ts[i]))}')

        # -- data --

        def on_reading(self, ts, r):
            self.samples += 1
            self.last_reading = r
            self.last_ts = ts
            self._check_health(r)
            t, h = r.temp_c, r.rh
            self.t_min = t if self.t_min is None else min(self.t_min, t)
            self.t_max = t if self.t_max is None else max(self.t_max, t)
            self.h_min = h if self.h_min is None else min(self.h_min, h)
            self.h_max = h if self.h_max is None else max(self.h_max, h)
            self.t_sum += t; self.t_sq += t * t
            self.h_sum += h; self.h_sq += h * h
            self.ts.append(ts); self.tc.append(t); self.rh.append(h)
            if len(self.ts) > MAX_POINTS:
                del self.ts[:1000]; del self.tc[:1000]; del self.rh[:1000]
            self.refresh_cards()
            if self.csv_writer:
                # data integrity: always degC + raw counts, whatever the
                # display unit says
                self.csv_writer.writerow(
                    [datetime.fromtimestamp(ts).isoformat(),
                     f'{t:.2f}', f'{h:.2f}', r.s_t, r.s_rh,
                     self.health.fault_flags()])
                self.csv_file.flush()

        def _check_health(self, r):
            for ch in self.health.update(r.s_t, r.s_rh):
                st = self.health.state[ch]
                name = tr('temp') if ch == 't' else tr('humi')
                card = self.card_t if ch == 't' else self.card_h
                raw = r.s_t if ch == 't' else r.s_rh
                if st == 'RAIL':
                    msg = (f'⚠ {name}: raw pinned at 0x{raw:04X} — '
                           f'sensor channel fault suspected')
                elif st == 'STUCK':
                    msg = (f'⚠ {name}: raw frozen for '
                           f'{self.health.STUCK_N} samples — check channel')
                else:
                    card.set_alert(False)
                    continue
                card.set_alert(True)
                self.main.set_status(msg, CRIT)
                self.main.log_error(msg)

        def refresh_cards(self):
            r = self.last_reading
            if r is None or self.samples == 0:
                return
            n = self.samples
            t_mean = self.t_sum / n
            h_mean = self.h_sum / n
            t_std = math.sqrt(max(self.t_sq / n - t_mean ** 2, 0.0))
            h_std = math.sqrt(max(self.h_sq / n - h_mean ** 2, 0.0))
            raw_t = r.s_t if self.raw_chk.isChecked() else None
            raw_h = r.s_rh if self.raw_chk.isChecked() else None
            if self.unit_f.isChecked():
                self.card_t.set(c_to_f(r.temp_c), c_to_f(self.t_min),
                                c_to_f(self.t_max), c_to_f(t_mean),
                                t_std * 1.8, raw=raw_t)
            else:
                self.card_t.set(r.temp_c, self.t_min, self.t_max,
                                t_mean, t_std, raw=raw_t)
            self.card_h.set(r.rh, self.h_min, self.h_max,
                            h_mean, h_std, raw=raw_h)

        def update_stats(self, running):
            if self.started_at and running:
                el = int(time.time() - self.started_at)
                elapsed = f'{el // 3600:02d}:{el % 3600 // 60:02d}:{el % 60:02d}'
            else:
                elapsed = '00:00:00'
            self.stats_label.setText(
                f"{tr('elapsed')} {elapsed} · {self.samples} {tr('samples')}"
                f" · {tr('crc_err')} {self.crc_errors}")

        # -- logging --

        def _csv_toggle(self, checked):
            if checked:
                logs = self.main.logs_dir()
                self.csv_path = logs / f"log_{datetime.now():%Y%m%d_%H%M%S}.csv"
                self.csv_file = open(self.csv_path, 'w', newline='',
                                     encoding='utf-8')
                self.csv_writer = csv.writer(self.csv_file)
                self.csv_writer.writerow(
                    ['timestamp', 'temp_c', 'rh_pct', 's_t', 's_rh', 'fault'])
                self.main.set_status(
                    tr('logging_to') + self.csv_path.name, GOOD)
            elif self.csv_file:
                self.csv_file.close()
                self.csv_file = self.csv_writer = None
                self.main.set_status(tr('saved') + self.csv_path.name, MUTED)

        def close_files(self):
            if self.csv_file:
                self.csv_file.close()

    # ---------------- Chamber sweep tab ----------------

    class SweepTab(QtWidgets.QWidget):
        def __init__(self, main):
            super().__init__()
            self.main = main
            outer = QtWidgets.QVBoxLayout(self)
            outer.setContentsMargins(12, 10, 12, 10)
            inner = QtWidgets.QWidget()
            inner.setMaximumWidth(760)
            lay = QtWidgets.QVBoxLayout(inner)
            lay.setContentsMargins(0, 0, 0, 0)
            lay.setSpacing(8)
            wrap = QtWidgets.QHBoxLayout()
            wrap.addStretch()
            wrap.addWidget(inner)
            wrap.addStretch()
            outer.addLayout(wrap)
            outer.addStretch()

            def group(title):
                g = QtWidgets.QGroupBox(title)
                form = QtWidgets.QFormLayout(g)
                form.setLabelAlignment(QtCore.Qt.AlignmentFlag.AlignRight)
                lay.addWidget(g)
                return form

            f1 = group(tr('chamber'))
            self.profile_cb = QtWidgets.QComboBox()
            self.profile_cb.addItems([tr('mock'), 'SH662_RS485', 'SU661_GPIB'])
            f1.addRow(tr('profile'), self.profile_cb)
            prow = QtWidgets.QHBoxLayout()
            self.port_cb = QtWidgets.QComboBox()
            self.port_cb.setMinimumWidth(160)
            prow.addWidget(self.port_cb)
            btn_rf = QtWidgets.QPushButton(tr('refresh'))
            btn_rf.clicked.connect(self.refresh_ports)
            prow.addWidget(btn_rf)
            f1.addRow(tr('port'), prow)
            self.refresh_ports()

            f2 = group(tr('grp_sweep'))
            self.temps_edit = QtWidgets.QLineEdit('-40, -20, 0, 25, 85')
            f2.addRow(tr('temps'), self.temps_edit)
            self.soak_sp = QtWidgets.QDoubleSpinBox()
            self.soak_sp.setRange(0.0, 600.0); self.soak_sp.setDecimals(1)
            self.soak_sp.setValue(10.0)
            f2.addRow(tr('soak'), self.soak_sp)
            self.tol_sp = QtWidgets.QDoubleSpinBox()
            self.tol_sp.setRange(0.1, 10.0); self.tol_sp.setDecimals(1)
            self.tol_sp.setValue(1.0)
            f2.addRow(tr('tol'), self.tol_sp)
            self.poll_sp = QtWidgets.QDoubleSpinBox()
            self.poll_sp.setRange(0.2, 60.0); self.poll_sp.setDecimals(1)
            self.poll_sp.setValue(10.0)
            f2.addRow(tr('poll'), self.poll_sp)
            self.nsamp_sp = QtWidgets.QSpinBox()
            self.nsamp_sp.setRange(1, 1000); self.nsamp_sp.setValue(10)
            f2.addRow(tr('nsamp'), self.nsamp_sp)
            self.gap_sp = QtWidgets.QDoubleSpinBox()
            self.gap_sp.setRange(0.0, 60.0); self.gap_sp.setDecimals(1)
            self.gap_sp.setValue(1.0)
            f2.addRow(tr('gap'), self.gap_sp)

            brow = QtWidgets.QHBoxLayout()
            self.btn_run = QtWidgets.QPushButton(tr('sweep_start'))
            self.btn_run.clicked.connect(self._start)
            brow.addWidget(self.btn_run)
            self.btn_stop_now = QtWidgets.QPushButton(tr('abort_now'))
            self.btn_stop_now.clicked.connect(
                lambda: main.request_sweep_stop(True))
            brow.addWidget(self.btn_stop_now)
            self.btn_stop_step = QtWidgets.QPushButton(tr('abort_step'))
            self.btn_stop_step.clicked.connect(
                lambda: main.request_sweep_stop(False))
            brow.addWidget(self.btn_stop_step)
            brow.addStretch()
            lay.addLayout(brow)

            f3 = group(tr('grp_prog'))
            self.state_lbl = QtWidgets.QLabel(tr('idle'))
            self.state_lbl.setStyleSheet(f'color:{INK}; font-weight:600;')
            f3.addRow(tr('state'), self.state_lbl)
            self.prog_lbl = QtWidgets.QLabel('-')
            f3.addRow(tr('progress'), self.prog_lbl)
            self.log_edit = QtWidgets.QPlainTextEdit()
            self.log_edit.setReadOnly(True)
            self.log_edit.setMaximumHeight(150)
            self.log_edit.setStyleSheet(
                f'background:{SURFACE}; border:1px solid {BORDER}; '
                f'font-family:Consolas,monospace; font-size:9pt;')
            lay.addWidget(self.log_edit)
            rrow = QtWidgets.QHBoxLayout()
            self.result_lbl = QtWidgets.QLabel('')
            self.result_lbl.setObjectName('muted')
            rrow.addWidget(self.result_lbl)
            rrow.addStretch()
            btn_folder = QtWidgets.QPushButton(tr('open_folder'))
            btn_folder.clicked.connect(
                lambda: main.open_path(main.logs_dir()))
            rrow.addWidget(btn_folder)
            lay.addLayout(rrow)
            self.set_running(False)

        def refresh_ports(self):
            self.port_cb.clear()
            try:
                from serial.tools import list_ports
                for p in list_ports.comports():
                    self.port_cb.addItem(f'{p.device}  ({p.description})',
                                         p.device)
            except Exception:
                pass
            if self.port_cb.count() == 0:
                self.port_cb.addItem(tr('no_port'), None)

        def params(self):
            try:
                temps = [int(t.strip()) for t in
                         self.temps_edit.text().replace(';', ',').split(',')
                         if t.strip()]
            except ValueError:
                raise ValueError('integer temperatures only '
                                 '(the chamber rejects decimals)')
            if not temps:
                raise ValueError('temperature list is empty')
            profile = self.profile_cb.currentText()
            profile = 'MOCK' if 'MOCK' in profile else profile
            port = self.port_cb.currentData()
            if profile != 'MOCK' and not port:
                raise ValueError('select a serial port')
            return dict(profile=profile, port=port, temps=temps,
                        soak_min=self.soak_sp.value(),
                        tol_c=self.tol_sp.value(),
                        poll_s=self.poll_sp.value(),
                        n_samples=self.nsamp_sp.value(),
                        gap_s=self.gap_sp.value())

        def _start(self):
            try:
                self.main.start_sweep(self.params())
            except ValueError as e:
                self.log(f'! {e}')

        def log(self, text):
            self.log_edit.appendPlainText(
                f'[{datetime.now():%H:%M:%S}] {text}')

        def set_running(self, running):
            self.btn_run.setEnabled(not running)
            self.btn_stop_now.setEnabled(running)
            self.btn_stop_step.setEnabled(running)

        def show_status(self, st):
            self.state_lbl.setText(f"{st['state']}  {st['msg']}")
            ch = (f"{st['chamber']:.1f}°C" if st['chamber'] is not None
                  else '-')
            soak = (f" · {tr('soak_left')} {st['soak']:.0f}s"
                    if st['state'] == 'SOAK' else '')
            self.prog_lbl.setText(
                f"{st['idx'] + 1}/{st['total']} · {tr('target')} "
                f"{st['set_temp']:g}°C · {ch}{soak}")

    # ---------------- Settings tab ----------------

    class SettingsTab(QtWidgets.QWidget):
        def __init__(self, main):
            super().__init__()
            self.main = main
            outer = QtWidgets.QVBoxLayout(self)
            outer.setContentsMargins(12, 10, 12, 10)
            inner = QtWidgets.QWidget()
            inner.setMaximumWidth(640)
            lay = QtWidgets.QVBoxLayout(inner)
            lay.setContentsMargins(0, 0, 0, 0)
            lay.setSpacing(10)
            wrap = QtWidgets.QHBoxLayout()
            wrap.addStretch()
            wrap.addWidget(inner)
            wrap.addStretch()
            outer.addLayout(wrap)
            outer.addStretch()

            def group(title):
                g = QtWidgets.QGroupBox(title)
                form = QtWidgets.QFormLayout(g)
                form.setLabelAlignment(QtCore.Qt.AlignmentFlag.AlignRight)
                lay.addWidget(g)
                return form

            f1 = group(tr('grp_meas'))
            self.rep_cb = QtWidgets.QComboBox()
            for k in PREC_KEYS:
                self.rep_cb.addItem(tr(k), k)
            f1.addRow(tr('precision'), self.rep_cb)
            self.int_cb = QtWidgets.QComboBox()
            self.int_cb.addItems(['0.5', '1', '2', '5'])
            self.int_cb.setCurrentText('1')
            f1.addRow(tr('interval'), self.int_cb)

            f2 = group(tr('grp_dev'))
            hrow = QtWidgets.QHBoxLayout()
            self.heater_cb = QtWidgets.QComboBox()
            self.heater_cb.addItems(list(HEATER_MODES))
            hrow.addWidget(self.heater_cb)
            self.btn_heater = QtWidgets.QPushButton(tr('run_heater'))
            self.btn_heater.clicked.connect(self._heater)
            hrow.addWidget(self.btn_heater)
            f2.addRow(tr('heater'), hrow)
            warn = QtWidgets.QLabel(tr('heater_warn'))
            warn.setWordWrap(True)
            warn.setStyleSheet(f'color:{MUTED}; font-size:9pt; font-weight:400;')
            f2.addRow('', warn)
            self.btn_reset = QtWidgets.QPushButton(tr('soft_reset'))
            self.btn_reset.clicked.connect(
                lambda: self.main.enqueue_op(('reset',)))
            f2.addRow(tr('reset_lbl'), self.btn_reset)

            f3 = group(tr('grp_conn'))
            self.backend_cb = QtWidgets.QComboBox()
            self.backend_cb.addItems(['auto', 'pyftdi', 'd2xx'])
            f3.addRow(tr('backend'), self.backend_cb)
            note = QtWidgets.QLabel(tr('backend_note'))
            note.setStyleSheet(f'color:{MUTED}; font-size:9pt; font-weight:400;')
            f3.addRow('', note)

            f4 = group(tr('grp_lang'))
            self.lang_cb = QtWidgets.QComboBox()
            self.lang_cb.addItem('English', 'en')
            self.lang_cb.addItem('한국어', 'ko')
            self.lang_cb.setCurrentIndex(0 if LANG == 'en' else 1)
            self.lang_cb.currentIndexChanged.connect(self._lang_changed)
            f4.addRow(tr('grp_lang'), self.lang_cb)
            lnote = QtWidgets.QLabel(tr('lang_note'))
            lnote.setStyleSheet(f'color:{MUTED}; font-size:9pt; font-weight:400;')
            f4.addRow('', lnote)

            self.set_running(False)

        def _heater(self):
            label = self.heater_cb.currentText()
            hcmd, dur = HEATER_MODES[label]
            self.main.enqueue_op(('heater', hcmd, dur, label))

        def _lang_changed(self, _i):
            self.main.change_language(self.lang_cb.currentData())

        def set_running(self, running):
            for b in (self.btn_heater, self.btn_reset):
                b.setEnabled(running)
                b.setToolTip('' if running else tr('needs_run'))

        def rep_cmd(self):
            return PREC_CMDS[self.rep_cb.currentData()]

        def interval(self):
            return float(self.int_cb.currentText())

        def backend(self):
            return self.backend_cb.currentText()

    # ---------------- Main window ----------------

    class MainWindow(QtWidgets.QMainWindow):
        def __init__(self, auto_start=True):
            super().__init__()
            self.setWindowTitle(tr('title'))
            self.resize(900, 680)
            self.setStyleSheet(f'''
                QMainWindow, QWidget {{ background:{PAGE}; color:{INK};
                    font-family:"Segoe UI"; font-size:10pt; }}
                QFrame#card {{ background:{SURFACE};
                    border:1px solid {BORDER}; border-radius:6px; }}
                QPushButton {{ background:{SURFACE}; border:1px solid {BASELINE};
                    border-radius:4px; padding:5px 14px; }}
                QPushButton:hover {{ border-color:{INK_2}; }}
                QPushButton:disabled {{ color:{MUTED}; }}
                QComboBox {{ background:{SURFACE}; border:1px solid {BASELINE};
                    border-radius:4px; padding:3px 8px; }}
                QCheckBox, QRadioButton {{ color:{INK_2}; }}
                QLabel#muted {{ color:{MUTED}; font-size:9pt; }}
                QGroupBox {{ background:{SURFACE}; border:1px solid {BORDER};
                    border-radius:6px; margin-top:8px;
                    padding:12px 8px 8px 8px; font-weight:600; }}
                QGroupBox::title {{ subcontrol-origin: margin; left:10px;
                    color:{INK_2}; }}
                QTabWidget::pane {{ border:none; }}
                QTabBar::tab {{ background:{PAGE}; color:{INK_2};
                    padding:7px 18px; border:none;
                    border-bottom:2px solid transparent; }}
                QTabBar::tab:selected {{ color:{INK}; font-weight:600;
                    border-bottom:2px solid {ACCENT}; }}
            ''')

            self.q = queue.Queue()
            self.worker = None
            self.conn_info = None
            self.sweep = None
            self.sweep_thread = None
            self._resume_after_sweep = False

            central = QtWidgets.QWidget()
            self.setCentralWidget(central)
            vbox = QtWidgets.QVBoxLayout(central)
            vbox.setContentsMargins(0, 0, 0, 0)
            vbox.setSpacing(0)

            # Slim header: app name left, persistent connection strip right
            header = QtWidgets.QFrame()
            header.setFixedHeight(44)
            header.setStyleSheet(
                f'background:{SURFACE}; border-bottom:1px solid {BORDER};')
            hl = QtWidgets.QHBoxLayout(header)
            hl.setContentsMargins(12, 0, 12, 0)
            name = QtWidgets.QLabel(APP_NAME)
            name.setStyleSheet(
                f'color:{ACCENT}; font-size:12pt; font-weight:700; border:none;')
            hl.addWidget(name)
            hl.addStretch()
            self.conn_label = QtWidgets.QLabel(tr('connect_usb'))
            self.conn_label.setStyleSheet(
                f'color:{MUTED}; font-weight:600; border:none;')
            hl.addWidget(self.conn_label)
            hl.addSpacing(12)
            self.age_label = QtWidgets.QLabel('')
            self.age_label.setStyleSheet(
                f'color:{MUTED}; font-size:9pt; border:none;')
            hl.addWidget(self.age_label)
            vbox.addWidget(header)

            self.tabs = QtWidgets.QTabWidget()
            self.dash = Dashboard(self)
            self.sweep_tab = SweepTab(self)
            self.settings = SettingsTab(self)
            self.tabs.addTab(self.dash, tr('tab_dash'))
            self.tabs.addTab(self.sweep_tab, tr('tab_sweep'))
            self.tabs.addTab(self.settings, tr('tab_settings'))
            vbox.addWidget(self.tabs)

            self.status_label = QtWidgets.QLabel('')
            self.status_label.setStyleSheet(f'color:{MUTED}; font-size:9pt;')
            self.statusBar().addWidget(self.status_label, 1)
            ver = QtWidgets.QLabel(f'v{VERSION}')
            ver.setStyleSheet(f'color:{MUTED}; font-size:9pt;')
            self.statusBar().addPermanentWidget(ver)

            self._build_menus()

            self.timer = QtCore.QTimer(self)
            self.timer.timeout.connect(self._poll_queue)
            self.timer.start(150)
            self.sec_timer = QtCore.QTimer(self)
            self.sec_timer.timeout.connect(self._tick)
            self.sec_timer.start(1000)

            if auto_start:
                self.toggle()      # connect immediately on launch

        # -- menus --

        def _build_menus(self):
            mb = self.menuBar()
            m_file = mb.addMenu(tr('m_file'))
            m_file.addAction(tr('m_data_folder'),
                             lambda: self.open_path(self.logs_dir()))
            m_file.addAction(tr('m_err_log'),
                             lambda: self.open_path(self.error_log(),
                                                    create=True))
            m_file.addSeparator()
            act = m_file.addAction(tr('m_exit'), self.close)
            act.setShortcut('Ctrl+Q')
            m_tool = mb.addMenu(tr('m_tools'))
            self.act_toggle = m_tool.addAction(tr('m_toggle'), self.toggle)
            self.act_toggle.setShortcut('Ctrl+R')
            m_tool.addSeparator()
            self.act_reset = m_tool.addAction(
                tr('soft_reset'), lambda: self.enqueue_op(('reset',)))
            self.act_heater = m_tool.addAction(
                tr('run_heater'), self.settings._heater)
            for a in (self.act_reset, self.act_heater):
                a.setEnabled(False)
            m_help = mb.addMenu(tr('m_help'))
            m_help.addAction(tr('m_sysinfo'), self._show_sysinfo)
            m_help.addAction(tr('m_about'), self._about)
            # keep Python references — shiboken garbage-collects QMenus
            # created via addMenu() otherwise ("Internal C++ object deleted")
            self._menus = (m_file, m_tool, m_help)

        # -- language --

        def change_language(self, lang):
            global LANG
            if lang == LANG:
                return
            LANG = lang
            try:
                CONFIG_PATH.write_text(json.dumps({'lang': lang}),
                                       encoding='utf-8')
            except OSError:
                pass
            # Rebuilding the window is the simplest reliable retranslation
            geo = self.geometry()
            was_running = self.worker is not None
            if self.worker is not None:
                self.worker.stop()
                self.worker = None
            new = MainWindow(auto_start=was_running)
            new.setGeometry(geo)
            new.show()
            app = QtWidgets.QApplication.instance()
            app._main_win = new
            self._rebuilding = True
            self.close()

        # -- paths / logging --

        def logs_dir(self):
            logs = app_dir() / 'logs'
            logs.mkdir(exist_ok=True)
            return logs

        def error_log(self):
            return self.logs_dir() / 'errors.log'

        def open_path(self, path, create=False):
            if create and not Path(path).exists():
                Path(path).write_text('', encoding='utf-8')
            if sys.platform == 'win32':
                os.startfile(path)      # noqa: S606
            else:
                import subprocess
                subprocess.Popen(['open' if sys.platform == 'darwin'
                                  else 'xdg-open', str(path)])

        def log_error(self, text):
            try:
                with open(self.error_log(), 'a', encoding='utf-8') as f:
                    f.write(f'{datetime.now().isoformat()}  {text}\n')
            except OSError:
                pass

        def set_status(self, text, color):
            self.status_label.setText(text)
            self.status_label.setStyleSheet(f'color:{color}; font-size:9pt;')

        def _set_conn(self, text, color):
            self.conn_label.setText(text)
            self.conn_label.setStyleSheet(
                f'color:{color}; font-weight:600; border:none;')

        # -- measurement control --

        def toggle(self):
            if self.sweep_thread is not None and self.sweep_thread.is_alive():
                self.set_status(tr('sweep_running_block'), CRIT)
                return
            if self.worker is None:
                self.dash.start_session()
                self.worker = SensorWorker(self.q,
                                           backend=self.settings.backend())
                self._push_settings()
                self.worker.start()
                self.settings.set_running(True)
                self._set_conn(tr('connecting'), MUTED)
                running = True
            else:
                self.worker.stop()
                self.worker = None
                self.dash.stop_session()
                self.settings.set_running(False)
                self._set_conn(tr('stopped'), MUTED)
                running = False
            for a in (self.act_reset, self.act_heater):
                a.setEnabled(running)

        def enqueue_op(self, op):
            if self.worker is not None:
                self.worker.ops.put(op)

        def _push_settings(self):
            if self.worker is not None:
                self.worker.interval = self.settings.interval()
                self.worker.cmd = self.settings.rep_cmd()

        # -- chamber sweep (pauses the dashboard: single I2C bus) --

        def start_sweep(self, params):
            if self.sweep_thread is not None and self.sweep_thread.is_alive():
                return
            self._resume_after_sweep = self.worker is not None
            if self.worker is not None:
                self.worker.stop()
                self.worker = None
                self.dash.stop_session()
            self.sweep_tab.set_running(True)
            self.sweep_tab.log(
                f"start: {params['temps']} C, soak {params['soak_min']:g} min"
                f", {params['n_samples']} samples/temp ({params['profile']})")
            self.sweep_thread = threading.Thread(
                target=self._sweep_main, args=(params,), daemon=True)
            self.sweep_thread.start()

        def request_sweep_stop(self, immediate):
            if self.sweep is not None:
                self.sweep.request_stop(immediate)

        def _sweep_main(self, p):
            """Sweep thread body. Never touches the UI — queue only."""
            ch = None
            transport = None
            try:
                if p['profile'] == 'MOCK':
                    ch = MockChamber(start_c=25.0, rate_c_per_s=2.0)
                else:
                    ch = Chamber(p['port'], profile=p['profile'])
                ch.start()   # power on (the mock also needs this to move)
                transport = open_transport(self.settings.backend())
                dev = None
                for addr in (0x44, 0x45):
                    cand = SHT4x(transport, addr=addr)
                    if cand.probe():
                        dev = cand
                        break
                if dev is None:
                    raise SensorError('no sensor at 0x44/0x45')

                def run_test(temp_c):
                    rows = []
                    for k in range(p['n_samples']):
                        ch_temp, _h, _s = ch.get_mon()
                        ts = datetime.now().isoformat()
                        try:
                            r = dev.measure()
                            flags = rail_flags(r.s_t, r.s_rh)
                            if flags:
                                self.q.put(('sweep_log',
                                            f'rail @{temp_c}C #{k}: {flags}'))
                            rows.append(dict(
                                timestamp=ts, set_temp_c=temp_c,
                                chamber_temp_c=ch_temp, sample=k,
                                sensor_temp_c=round(r.temp_c, 3),
                                sensor_rh=round(r.rh, 3),
                                err_temp_c=round(r.temp_c - ch_temp, 3),
                                s_t=r.s_t, s_rh=r.s_rh, crc_ok=1,
                                fault=flags))
                        except CrcError:
                            rows.append(dict(
                                timestamp=ts, set_temp_c=temp_c,
                                chamber_temp_c=ch_temp, sample=k,
                                sensor_temp_c='', sensor_rh='',
                                err_temp_c='', s_t='', s_rh='', crc_ok=0,
                                fault=''))
                        time.sleep(p['gap_s'])
                    return rows

                cfg = SweepConfig(temps=p['temps'], soak_min=p['soak_min'],
                                  tol_c=p['tol_c'], poll_s=p['poll_s'])

                def cb(st):
                    self.q.put(('sweep_status', dict(
                        state=st.state,
                        idx=min(st.temp_idx, st.temp_total - 1),
                        total=st.temp_total, set_temp=st.set_temp,
                        chamber=st.chamber_temp,
                        soak=st.soak_remaining_s, msg=st.message)))

                self.sweep = TempSweep(ch, run_test, cfg, status_cb=cb)
                st = self.sweep.run()
                path = ''
                if st.rows:
                    path = self.logs_dir() / (
                        f"sweep_{datetime.now():%Y%m%d_%H%M%S}.csv")
                    fields = ['timestamp', 'set_temp_c', 'chamber_temp_c',
                              'sample', 'sensor_temp_c', 'sensor_rh',
                              'err_temp_c', 's_t', 's_rh', 'crc_ok', 'fault']
                    with open(path, 'w', newline='', encoding='utf-8') as f:
                        w = csv.DictWriter(f, fieldnames=fields)
                        w.writeheader()
                        w.writerows(st.rows)
                    path = str(path)
                self.q.put(('sweep_done', st.state, path, st.message))
            except (ChamberError, SensorError, TransportError,
                    OSError) as e:
                self.q.put(('sweep_done', 'ERROR', '',
                            f'{type(e).__name__}: {e}'))
            finally:
                self.sweep = None
                if transport is not None:
                    transport.close()
                if ch is not None:
                    ch.close()

        # -- queue / timers --

        def _poll_queue(self):
            self._push_settings()
            updated = False
            try:
                while True:
                    msg = self.q.get_nowait()
                    kind = msg[0]
                    if kind == 'reading':
                        _, ts, r = msg
                        self.dash.on_reading(ts, r)
                        updated = True
                    elif kind == 'connected':
                        _, backend, addr, serial = msg
                        self.conn_info = (addr, serial, backend)
                        self._set_conn(
                            f"{tr('connected')}  SHT4x @ 0x{addr:02X}  ·  "
                            f"SN 0x{serial:08X}  ·  {backend}", GOOD)
                    elif kind == 'crcerr':
                        self.dash.crc_errors += 1
                        self.set_status(f'CRC: {msg[1]}', CRIT)
                        self.log_error(f'CRC: {msg[1]}')
                    elif kind == 'info':
                        self.set_status(msg[1], INK_2)
                    elif kind == 'error':
                        if 'transport' in msg[1] or 'Transport' in msg[1]:
                            self._set_conn(tr('connect_usb'), MUTED)
                        elif 'no sensor' in msg[1]:
                            self._set_conn(tr('no_sensor'), CRIT)
                        else:
                            self._set_conn(tr('reconnecting'), CRIT)
                        self.set_status(msg[1], CRIT)
                        self.log_error(msg[1])
                    elif kind == 'sweep_status':
                        self.sweep_tab.show_status(msg[1])
                    elif kind == 'sweep_log':
                        self.sweep_tab.log(msg[1])
                    elif kind == 'sweep_done':
                        _, state, path, message = msg
                        self.sweep_thread = None
                        self.sweep_tab.set_running(False)
                        self.sweep_tab.state_lbl.setText(f'{state}  {message}')
                        self.sweep_tab.log(f'done: {state} — {message}')
                        if path:
                            self.sweep_tab.result_lbl.setText(path)
                        if state == 'ERROR':
                            self.log_error(f'sweep: {message}')
                        if self._resume_after_sweep:
                            self._resume_after_sweep = False
                            self.toggle()      # resume dashboard streaming
            except queue.Empty:
                pass
            if updated and not self.dash.paused:
                self.dash.redraw()
                self.dash._follow_x()

        def _tick(self):
            self.dash.update_stats(self.worker is not None)
            if self.dash.last_ts is not None and self.worker is not None:
                age = time.time() - self.dash.last_ts
                self.age_label.setText(
                    tr('live') if age < 2 else f'{age:.0f}{tr("ago")}')
            else:
                self.age_label.setText('')

        # -- dialogs --

        def _show_sysinfo(self):
            if self.conn_info:
                addr, serial, backend = self.conn_info
                conn = (f'sensor @ 0x{addr:02X}\nSN 0x{serial:08X}\n'
                        f'backend: {backend}')
            else:
                conn = 'no connection yet'
            from PySide6 import __version__ as pyside_ver
            info = (f'{APP_NAME} v{VERSION}\n\n{conn}\n\n'
                    f'Python {sys.version.split()[0]}\n'
                    f'PySide6 {pyside_ver} · pyqtgraph {pg.__version__}\n'
                    f'platform: {sys.platform}')
            box = QtWidgets.QMessageBox(self)
            box.setWindowTitle(tr('m_sysinfo'))
            box.setText(info)
            box.setStandardButtons(QtWidgets.QMessageBox.StandardButton.Ok)
            copy_btn = box.addButton(
                tr('copy'), QtWidgets.QMessageBox.ButtonRole.ActionRole)
            box.exec()
            if box.clickedButton() is copy_btn:
                QtWidgets.QApplication.clipboard().setText(info)

        def _about(self):
            QtWidgets.QMessageBox.about(
                self, tr('m_about'),
                f'<b>{APP_NAME}</b> v{VERSION}<br>'
                f'SHT4x-compatible T/RH sensors over FT2232H')

        def closeEvent(self, ev):
            if getattr(self, '_rebuilding', False):
                ev.accept()
                return
            if self.worker is not None:
                self.worker.stop()
            if self.sweep is not None:
                self.sweep.request_stop(immediate=True)
            self.dash.close_files()
            ev.accept()

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv)
    app.setStyle('Fusion')
    win = MainWindow(auto_start=auto_start)
    app._main_win = win
    return app, win


def main():
    if '--once' in sys.argv:
        from sensor import _selftest
        try:
            return _selftest()
        except Exception as exc:
            # a windowed exe pops a blocking dialog on unhandled exceptions —
            # --once reports through the exit code instead
            print(f'selftest failed: {exc}')
            return 1
    app, win = build_app()
    win.show()
    return app.exec()


if __name__ == '__main__':
    raise SystemExit(main())
