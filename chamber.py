"""ESPEC bench-top thermal chamber driver (PC side).

Speaks the serial protocol of ESPEC SH/SU-series bench-top chambers.
Two field-verified profiles:

  SU661_GPIB : 115200 baud through a Prologix GPIB-USB converter.
               Init: ++mode 1 / ++auto 1 / ++eos 3 / ++addr 1.
               No command prefix (TEMP,S50). No humidity support; the
               humidity field of MON? comes back empty ("6.7,,OFF,0").
  SH662_RS485: 9600 baud, LF-only line ending (CR does NOT work —
               measured on real hardware!). Commands prefixed "1,"
               (1,TEMP,S50 / 1,MON? ...). Humidity supported.

Response formats (as observed on hardware):
  set commands -> "OK:<echo>" or "NA:<reason>" (e.g. NA:CONTROLLER NOT READY-1)
  TEMP?        -> "22.9,50.0,165.0,-70.0"  (current, target, upper, lower)
  MON?         -> "23.1,79,OFF,0"          (temp, humidity, mode, alarms)

Usage:
    from chamber import Chamber
    ch = Chamber("COM7", profile="SH662_RS485")
    ch.power(True); ch.set_temp(-40)
    cur, target = ch.get_temp()
    temp, humi, status = ch.get_mon()
"""

import time

try:
    import serial
except ImportError:
    serial = None   # allow MockChamber-only use in unit tests


class ChamberError(RuntimeError):
    pass


PROFILES = {
    "SU661_GPIB": {
        "baud": 115200,
        "eol": b"\n",
        "prefix": "",
        "prologix_init": ["++mode 1", "++auto 1", "++eos 3", "++addr 1"],
        "has_humidity": False,
    },
    "SH662_RS485": {
        "baud": 9600,
        "eol": b"\n",          # LF ONLY — CR breaks it (measured)
        "prefix": "1,",
        "prologix_init": [],
        "has_humidity": True,
    },
}

MIN_CMD_GAP_S = 0.3      # minimum gap between commands (manual: 0.1-1 s)
REPLY_TIMEOUT_S = 2.0
RETRIES = 2


class Chamber:
    """Real-chamber driver; absorbs per-profile wiring/command differences."""

    def __init__(self, port: str, profile: str = "SH662_RS485"):
        if profile not in PROFILES:
            raise ChamberError(f"unknown profile: {profile} "
                               f"(choose from {list(PROFILES)})")
        if serial is None:
            raise ChamberError("pyserial required: pip install pyserial")
        self.profile_name = profile
        self.p = PROFILES[profile]
        self.ser = serial.Serial(port, self.p["baud"], timeout=0.2)
        self._last_cmd_t = 0.0
        time.sleep(0.3)
        self.ser.reset_input_buffer()

        # Prologix converter setup (++ commands are consumed by the
        # converter itself; the chamber never sees them)
        for cmd in self.p["prologix_init"]:
            self._write_raw(cmd)
            time.sleep(0.1)
        self.ser.reset_input_buffer()

    # ------------- low level -------------

    def _write_raw(self, cmd: str):
        """Enforce the minimum command gap, then send with the profile EOL."""
        gap = time.time() - self._last_cmd_t
        if gap < MIN_CMD_GAP_S:
            time.sleep(MIN_CMD_GAP_S - gap)
        self.ser.reset_input_buffer()
        self.ser.write(cmd.encode("ascii") + self.p["eol"])
        self.ser.flush()
        self._last_cmd_t = time.time()

    def _read_line(self, timeout_s: float = REPLY_TIMEOUT_S) -> str:
        deadline = time.time() + timeout_s
        buf = b""
        while time.time() < deadline:
            b = self.ser.read(1)
            if not b:
                continue
            if b in (b"\r", b"\n"):
                if buf:
                    return buf.decode(errors="replace").strip()
                continue
            buf += b
        raise ChamberError(f"chamber reply timeout ({timeout_s:.0f}s)")

    def _cmd(self, body: str, expect_ok: bool) -> str:
        """Send with prefix, return one reply line. Retries transient
        failures; an NA: rejection is passed through immediately (retrying
        yields the same answer)."""
        full = self.p["prefix"] + body
        last_err = None
        for _attempt in range(1 + RETRIES):
            try:
                self._write_raw(full)
                reply = self._read_line()
                if expect_ok:
                    if reply.startswith("OK:"):
                        return reply
                    if reply.startswith("NA:"):
                        raise ChamberError(f"'{full}' rejected: {reply}")
                    raise ChamberError(f"'{full}' unexpected reply: {reply!r}")
                return reply
            except ChamberError as e:
                last_err = e
                if "rejected" in str(e):
                    raise
                time.sleep(0.5)
        raise ChamberError(f"'{full}' failed after {RETRIES} retries: {last_err}")

    # ------------- public API -------------

    def power(self, on: bool):
        self._cmd(f"POWER,{'ON' if on else 'OFF'}", expect_ok=True)

    def start(self):
        """Run sequence: POWER,ON plus humidity alarm limits L0/H100 on
        profiles that support humidity."""
        self.power(True)
        if self.p["has_humidity"]:
            self._cmd("HUMI,L0", expect_ok=True)
            self._cmd("HUMI,H100", expect_ok=True)

    def set_temp(self, temp_c: float):
        """Set target temperature, e.g. set_temp(-40) -> TEMP,S-40.

        Measured on real hardware: decimal setpoints (S25.0) are rejected
        with NA:PARA ERR despite what the manual implies — integer-valued
        setpoints only. Target must lie within the chamber's absolute
        limits (fields 3-4 of TEMP?)."""
        if temp_c != int(temp_c):
            raise ChamberError(
                f"integer setpoints only (measured limitation): {temp_c}")
        self._cmd(f"TEMP,S{temp_c:g}", expect_ok=True)

    def get_temp(self) -> tuple[float, float]:
        """(current, target). TEMP? -> '22.9,50.0,165.0,-70.0'"""
        reply = self._cmd("TEMP?", expect_ok=False)
        parts = reply.split(",")
        if len(parts) < 2:
            raise ChamberError(f"TEMP? parse failure: {reply!r}")
        return float(parts[0]), float(parts[1])

    def get_mon(self) -> tuple[float, float | None, str]:
        """(temp, humidity|None, run mode).

        Reply: 'temp[,humidity],mode,alarms'. All three humidity-field
        shapes are accepted:
          '23.1,79,OFF,0'     humidity present
          '6.7,,OFF,0'        empty field (observed on the GPIB profile)
          '23.5, CONSTANT, 0' field omitted entirely (temp-only chambers)
        """
        reply = self._cmd("MON?", expect_ok=False)
        parts = [p.strip() for p in reply.split(",")]
        if len(parts) < 3:
            raise ChamberError(f"MON? parse failure: {reply!r}")
        temp = float(parts[0])

        def _num(s: str) -> bool:
            try:
                float(s)
                return True
            except ValueError:
                return False

        if parts[1] and _num(parts[1]):
            humi, status = float(parts[1]), parts[2]
        elif parts[1] == "":
            humi, status = None, parts[2]
        else:
            humi, status = None, parts[1]
        return temp, humi, status

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class MockChamber:
    """Simulated chamber — same API as Chamber, for tests and demos.

    First-order approximation: on every poll the temperature moves toward
    the target by rate_c_per_s * dt. Inject time_fn for virtual-clock
    unit tests. Note: like the real thing, nothing moves until power(True).
    """

    def __init__(self, start_c: float = 25.0, rate_c_per_s: float = 1.0,
                 time_fn=time.time):
        self.profile_name = "MOCK"
        self.current = start_c
        self.target = start_c
        self.powered = False
        self.rate = rate_c_per_s
        self._time_fn = time_fn
        self._last_t = time_fn()
        self.log: list[str] = []       # call record for assertions

    def _advance(self):
        now = self._time_fn()
        dt = now - self._last_t
        self._last_t = now
        if not self.powered:
            return
        step = self.rate * dt
        if abs(self.target - self.current) <= step:
            self.current = self.target
        else:
            self.current += step if self.target > self.current else -step

    def power(self, on: bool):
        self._advance()
        self.powered = on
        self.log.append(f"POWER,{'ON' if on else 'OFF'}")

    def start(self):
        self.power(True)
        self.log.append("HUMI,L0")
        self.log.append("HUMI,H100")

    def set_temp(self, temp_c: float):
        self._advance()
        self.target = float(temp_c)
        self.log.append(f"TEMP,S{temp_c:g}")

    def get_temp(self):
        self._advance()
        return round(self.current, 1), self.target

    def get_mon(self):
        self._advance()
        return round(self.current, 1), 50.0, "ON" if self.powered else "OFF"

    def close(self):
        self.log.append("CLOSE")
