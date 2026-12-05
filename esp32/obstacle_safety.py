"""RCWL-1601 stop-only obstacle safety controller."""

from machine import Pin, time_pulse_us
from time import sleep_us, ticks_ms, ticks_diff

TRIG_GPIO = 17
ECHO_GPIO = 18
STOP_CM = 20
CLEAR_CM = 20
CLEAR_SAMPLES = 3
NEAR_CONFIRM_SAMPLES = 3
SAMPLE_MS = 65
ECHO_TIMEOUT_US = 25000
ALERT_REPEAT_MS = 1200


class RCWL1601:
    def __init__(self):
        self.trig = Pin(TRIG_GPIO, Pin.OUT, value=0)
        self.echo = Pin(ECHO_GPIO, Pin.IN)
        self.last_duration_us = None

    def read_cm(self):
        self.trig.off()
        sleep_us(2)
        self.trig.on()
        sleep_us(10)
        self.trig.off()
        try:
            duration = time_pulse_us(self.echo, 1, ECHO_TIMEOUT_US)
        except OSError:
            self.last_duration_us = None
            return None
        self.last_duration_us = duration
        cm = duration * 0.01715
        return cm if duration > 0 and 2 <= cm <= 435 else None


class ObstacleController:
    CLEAR = "CLEAR"
    BLOCKED = "BLOCKED"
    LOCKED = "LOCKED"

    def __init__(self, context, sonar=None):
        self.c = context
        self.sonar = sonar or RCWL1601()
        # Start permissive: only three consecutive valid near readings latch a stop.
        self.mode = self.CLEAR
        self.distance_cm = CLEAR_CM
        self.measured_cm = None
        self.reading_valid = False
        self.reading_assumption = "STARTUP_ASSUMED_FAR"
        self.reason = "STARTUP"
        self.last_sample_ms = None
        self.clear_reads = CLEAR_SAMPLES
        self.near_reads = 0
        self.event_id = None
        self.sequence = 0
        self.last_tx_ms = None
        self.peer = None

    def set_peer(self, peer):
        if self.peer is None:
            self.peer = peer

    def water_blocked(self):
        water = self.c.get("water")
        return water is not None and water.blocked()

    def blocked(self):
        return self.mode != self.CLEAR

    def _send(self, radio, text):
        if self.peer is not None:
            try:
                self.c["send_reply"](radio, self.peer, text)
            except Exception as error:
                print("OBSTACLE_TX_ERROR", error)

    def _stop(self, cause):
        self.c["stop_motors"]()
        job = self.c.get("active_path_job")
        if job is not None and not job.get("paused"):
            if job.get("pid_state") is not None:
                job["pid_resume"] = job["pid_state"]
            if "step_started_ms" in job:
                elapsed = max(0, ticks_diff(ticks_ms(), job["step_started_ms"]))
                job["remaining_ms"] = max(0, job["step_duration_ms"] - elapsed)
            else:
                job["remaining_ms"] = job["steps"][job["step_index"]][0]
            job["paused"] = True
        if self.c.get("active_motor_test") is not None:
            self.c["active_motor_test"] = None
            self.c["robot_pose_valid"] = False
        self.mode = self.BLOCKED
        self.clear_reads = 0
        self.reason = cause
        self.sequence += 1
        self.event_id = "O%06X%04X" % (ticks_ms() & 0xFFFFFF,
                                         self.sequence & 0xFFFF)
        self.last_tx_ms = None
        print("OBSTACLE_STOP", cause, self.distance_cm)

    def _resume(self, radio):
        if self.water_blocked():
            return
        self.mode = self.CLEAR
        if self.event_id is not None:
            self._send(radio, "OBSTACLE_RESUMED|%s|OBSTACLE_REMOVED" % self.event_id)
        self.event_id = None
        job = self.c.get("active_path_job")
        if job is not None and job.get("paused"):
            job["paused"] = False
            if job.get("remaining_ms", 0) > 0:
                self.c["start_path_step"](job)
            else:
                job["step_started_ms"] = ticks_ms()
                job["step_duration_ms"] = 0

    def handle_command(self, radio, peer, text):
        if not text.startswith("OBSTACLE_"):
            return False
        if self.peer is not None and peer != self.peer:
            return True
        if text == "OBSTACLE_CLEAR":
            confirmed_near = (self.mode == self.BLOCKED and
                              self.reason == "TOO_CLOSE" and
                              self.near_reads >= NEAR_CONFIRM_SAMPLES)
            if confirmed_near:
                distance = 0.0 if self.distance_cm is None else self.distance_cm
                self._send(radio, "OBSTACLE_ERROR|%s|CONFIRMED_NEAR|%.1f" % (
                    self.event_id or "NONE", distance))
            else:
                cleared_event = self.event_id or "NONE"
                self.mode = self.CLEAR
                self.clear_reads = CLEAR_SAMPLES
                self.event_id = None
                self.reason = "OPERATOR_SET_CLEAR"
                self._send(radio, "OBSTACLE_CLEAR_ACK|%s|CLEAR" % cleared_event)
            return True
        if text == "OBSTACLE_QUERY":
            duration_us = getattr(self.sonar, "last_duration_us", None)
            if duration_us is None:
                echo_us = "INVALID"
            elif duration_us <= 0:
                echo_us = "TIMEOUT(%d)" % duration_us
            else:
                echo_us = str(duration_us)
            measured = ("INVALID" if self.measured_cm is None
                        else "%.1f" % self.measured_cm)
            interpreted = ("INVALID" if self.distance_cm is None
                           else "%.1f" % self.distance_cm)
            self._send(radio, "OBSTACLE_STATUS|%s|%s|%s|%s|%s|%d|%s|%s|%d" % (
                self.event_id or "NONE", self.mode, echo_us, measured,
                interpreted, self.clear_reads, self.reason,
                self.reading_assumption, self.near_reads))
        else:
            self._send(radio, "OBSTACLE_ERROR|%s|UNSUPPORTED_COMMAND" % (
                self.event_id or "NONE"))
        return True

    def service(self, radio):
        if self.mode == self.LOCKED:
            self.c["stop_motors"]()
            return
        now = ticks_ms()
        if self.last_sample_ms is None or ticks_diff(now, self.last_sample_ms) >= SAMPLE_MS:
            self.last_sample_ms = now
            measured_cm = self.sonar.read_cm()
            self.measured_cm = measured_cm
            self.reading_valid = measured_cm is not None
            if measured_cm is None:
                # Invalid echoes always count as far and break a consecutive
                # near-reading run, as requested.
                d = CLEAR_CM
                self.reading_assumption = "INVALID_ASSUMED_FAR"
                self.near_reads = 0
            else:
                d = measured_cm
                self.distance_cm = measured_cm
                self.reading_assumption = "VALID"
                if d < STOP_CM:
                    self.near_reads += 1
                    self.clear_reads = 0
                    if self.near_reads >= NEAR_CONFIRM_SAMPLES:
                        if self.mode != self.BLOCKED or self.event_id is None:
                            self._stop("TOO_CLOSE")
                        else:
                            self.c["stop_motors"]()
                    elif self.mode == self.BLOCKED:
                        self.c["stop_motors"]()
                else:
                    self.near_reads = 0
                    if self.mode == self.BLOCKED:
                        self.clear_reads += 1
                        if self.clear_reads >= CLEAR_SAMPLES:
                            self._resume(radio)
            if measured_cm is None:
                self.distance_cm = d
                if self.mode == self.BLOCKED:
                    self.clear_reads += 1
                    if self.clear_reads >= CLEAR_SAMPLES:
                        self._resume(radio)
        if self.mode == self.BLOCKED and self.event_id is not None:
            if self.last_tx_ms is None or ticks_diff(now, self.last_tx_ms) >= ALERT_REPEAT_MS:
                mission = self.c.get("active_tile_mission")
                job = self.c.get("active_path_job")
                mid = mission["mission_id"] if mission else "NONE"
                seq = job["segment"]["sequence"] if job else -1
                cm = "INVALID" if self.distance_cm is None else "%.1f" % self.distance_cm
                self._send(radio, "OBSTACLE_STOP|%s|%s|%d|%s|%s" % (
                    self.event_id, mid, seq, cm, self.reason))
                self.last_tx_ms = now
