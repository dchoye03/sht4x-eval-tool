"""Thermal-sweep state machine: chamber + DUT test automation.

SET_TEMP -> WAIT_TARGET (poll) -> SOAK -> TEST -> REPORT -> next temperature

Pure logic, deliberately GUI-free: the chamber object, the test function,
the clock, and the status callback are all injected, so the whole machine
is unit-testable with MockChamber and a virtual clock — and the same
mechanism doubles as a no-hardware demo mode.

Two abort modes (safety stops):
  request_stop(immediate=True)  : abort at the next poll/countdown point
  request_stop(immediate=False) : finish the current temperature step
                                  (through REPORT), then stop
"""

import threading
import time
from dataclasses import dataclass, field


class SweepAbort(Exception):
    pass


@dataclass
class SweepConfig:
    temps: list          # Celsius setpoints, e.g. [-40, -20, 0, 25, 85]
    soak_min: float      # soak time after reaching target (minutes)
    tol_c: float = 1.0   # arrival tolerance (+/- degC)
    poll_s: float = 10.0  # MON? poll period during WAIT_TARGET/SOAK
    wait_timeout_min: float = 90.0   # max wait for target (safety net)


@dataclass
class SweepStatus:
    state: str = "IDLE"
    temp_idx: int = 0
    temp_total: int = 0
    set_temp: float = 0.0
    chamber_temp: float | None = None
    soak_remaining_s: float = 0.0
    message: str = ""
    rows: list = field(default_factory=list)   # rows accumulated at REPORT


class TempSweep:
    def __init__(self, chamber, run_test_fn, config: SweepConfig,
                 status_cb=None, time_fn=time.time, sleep_fn=None):
        """
        chamber     : Chamber/MockChamber (set_temp/get_mon/power API)
        run_test_fn : run_test_fn(temp_c) -> list[dict] — run the DUT test
                      at one temperature, return CSV rows (host injects the
                      actual implementation)
        status_cb   : status_cb(SweepStatus) — progress notifications
        time_fn/sleep_fn : virtual-clock injection for unit tests
        """
        self.chamber = chamber
        self.run_test_fn = run_test_fn
        self.cfg = config
        self.status_cb = status_cb or (lambda s: None)
        self.time = time_fn
        self.sleep = sleep_fn or time.sleep
        self.status = SweepStatus(temp_total=len(config.temps))
        self._stop_event = threading.Event()
        self._stop_immediate = False

    # ---------------- control ----------------

    def request_stop(self, immediate: bool):
        self._stop_immediate = immediate
        self._stop_event.set()

    def _check_abort(self):
        """Immediate aborts raise here; after-step stops are handled in
        the temperature loop."""
        if self._stop_event.is_set() and self._stop_immediate:
            raise SweepAbort("immediate stop requested")

    # ---------------- helpers ----------------

    def _set_state(self, state: str, msg: str = ""):
        self.status.state = state
        self.status.message = msg
        self.status_cb(self.status)

    def _poll_chamber(self) -> float:
        temp, _humi, _st = self.chamber.get_mon()
        self.status.chamber_temp = temp
        self.status_cb(self.status)
        return temp

    def _wait_poll(self):
        """Sleep one poll period, but react to stop requests within 1 s."""
        end = self.time() + self.cfg.poll_s
        while self.time() < end:
            self._check_abort()
            self.sleep(min(1.0, max(0.0, end - self.time())))

    # ---------------- states ----------------

    def _wait_target(self, target: float):
        self._set_state("WAIT_TARGET", f"waiting for {target:g}C")
        deadline = self.time() + self.cfg.wait_timeout_min * 60.0
        while True:
            self._check_abort()
            temp = self._poll_chamber()
            if abs(temp - target) <= self.cfg.tol_c:
                return
            if self.time() > deadline:
                raise SweepAbort(
                    f"never reached {target:g}C "
                    f"({self.cfg.wait_timeout_min:g} min timeout, "
                    f"currently {temp:g}C)")
            self._wait_poll()

    def _soak(self):
        self._set_state("SOAK", f"soaking {self.cfg.soak_min:g} min")
        end = self.time() + self.cfg.soak_min * 60.0
        while True:
            self._check_abort()
            remaining = end - self.time()
            self.status.soak_remaining_s = max(0.0, remaining)
            self._poll_chamber()
            if remaining <= 0:
                self.status.soak_remaining_s = 0.0
                return
            self._wait_poll()

    # ---------------- main ----------------

    def run(self) -> SweepStatus:
        """Run the sweep. Returns the final SweepStatus
        (state=DONE/ABORTED/ERROR)."""
        try:
            for i, target in enumerate(self.cfg.temps):
                self.status.temp_idx = i
                self.status.set_temp = target

                self._set_state("SET_TEMP", f"TEMP,S{target:g}")
                self._check_abort()
                self.chamber.set_temp(target)

                self._wait_target(target)
                self._soak()

                self._set_state("TEST", f"running test at {target:g}C")
                self._check_abort()
                rows = self.run_test_fn(target)

                self._set_state("REPORT", f"recording {target:g}C results")
                self.status.rows.extend(rows or [])
                self.status_cb(self.status)

                # the "stop after current step" point
                if self._stop_event.is_set():
                    self._set_state(
                        "ABORTED",
                        f"stopped after step {i + 1}/{len(self.cfg.temps)}")
                    return self.status

            self.status.temp_idx = len(self.cfg.temps)
            self._set_state("DONE", "all temperatures complete")
            return self.status

        except SweepAbort as e:
            self._set_state("ABORTED", str(e))
            return self.status
        except Exception as e:                      # noqa: BLE001 — surface to GUI
            self._set_state("ERROR", f"{type(e).__name__}: {e}")
            return self.status
