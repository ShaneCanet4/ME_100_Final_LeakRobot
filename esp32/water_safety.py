"""Non-blocking wet/dry interrupt state machine for the Adafruit #4965 sensor."""

from machine import Pin
from time import ticks_ms, ticks_diff

try:
    import urandom
except ImportError:  # Host-based development only.
    import random as urandom

WATER_GPIO = 16  # Feather A2. GPIO5 is reserved for the motor driver.
DRY_STABLE_MS = 1500
ALERT_RETRY_MS = 1500


class WaterSafety:
    CLEAR = "CLEAR"
    ALERT = "ALERT"
    WAIT_DRY = "WAIT_DRY"
    LOCKED = "LOCKED"

    def __init__(self, gpio=WATER_GPIO, dry_ms=DRY_STABLE_MS):
        self.pin = Pin(gpio, Pin.IN, Pin.PULL_DOWN)
        self.pending_irq = 0
        self.state = self.CLEAR
        self.event_id = None
        self._sequence = 0
        self._boot_nonce = urandom.getrandbits(24)
        self.dry_ms = dry_ms
        self.dry_since = None
        self.last_alert_ms = None
        self.pin.irq(trigger=Pin.IRQ_RISING, handler=self._wet_irq)
        if self.pin.value():
            self.pending_irq = 1

    def _wet_irq(self, _pin):
        # IRQ only sets a preallocated integer flag; all work happens in service().
        self.pending_irq = 1

    def wet(self):
        return bool(self.pin.value())

    def blocked(self):
        return self.state != self.CLEAR or bool(self.pending_irq) or self.wet()

    def service(self):
        now = ticks_ms()
        event = None
        if self.state == self.CLEAR and (self.pending_irq or self.wet()):
            self._sequence = (self._sequence + 1) & 0xFFFF
            self.event_id = "W%06X%04X" % (self._boot_nonce, self._sequence)
            self.state = self.ALERT
            self.last_alert_ms = None
            self.dry_since = None
            event = "TRIGGER"
        self.pending_irq = 0
        if self.state in (self.WAIT_DRY, self.LOCKED):
            if self.wet():
                self.dry_since = None
            elif self.dry_since is None:
                self.dry_since = now
            elif (self.state == self.WAIT_DRY and
                  ticks_diff(now, self.dry_since) >= self.dry_ms and not self.wet()):
                self.state = self.CLEAR
                self.dry_since = None
                event = "RESUME"
        return event

    def alert_due(self):
        return (self.state == self.ALERT and
                (self.last_alert_ms is None or
                 ticks_diff(ticks_ms(), self.last_alert_ms) >= ALERT_RETRY_MS))

    def alert_attempted(self):
        self.last_alert_ms = ticks_ms()

    def decision(self, command, event_id):
        if not self.event_id or event_id != self.event_id:
            return "STALE_EVENT", "NONE"
        if command == "LEAK_DECLINE":
            if self.state == self.ALERT:
                self.state = self.WAIT_DRY
                self.dry_since = None
                return "DECLINED_WAIT_DRY", "NONE"
            if self.state == self.WAIT_DRY:
                return "DECLINED_WAIT_DRY", "NONE"
            return "NOT_PENDING", "NONE"
        if command == "LEAK_ACCEPT":
            if self.state in (self.ALERT, self.WAIT_DRY):
                self.state = self.LOCKED
                self.dry_since = None
                return "ACCEPTED_LOCKED", "ACCEPT"
            if self.state == self.LOCKED:
                return "ACCEPTED_LOCKED", "NONE"
            return "NOT_PENDING", "NONE"
        if command == "LEAK_RESET":
            if self.state == self.CLEAR:
                return "READY_RECALIBRATE", "NONE"
            if self.state != self.LOCKED:
                return "NOT_LOCKED", "NONE"
            if (self.wet() or self.dry_since is None or
                    ticks_diff(ticks_ms(), self.dry_since) < self.dry_ms):
                return "SENSOR_NOT_STABLY_DRY", "NONE"
            self.state = self.CLEAR
            self.dry_since = None
            return "READY_RECALIBRATE", "RESET"
        return "UNKNOWN_COMMAND", "NONE"
