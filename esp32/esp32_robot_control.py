"""Robot-side ESP-NOW receiver for motor jogs and scheduled tile paths.

Copy this file, motor_driver.py, motor_test_protocol.py, water_safety.py,
obstacle_safety.py, and lsm6dsox.py to the robot ESP32 root (the host-side
source for each is in this esp32 folder). This firmware
starts with the last measured calibration defaults in motor_test_protocol.py;
the desktop can replace them at run time through its setup popup.
The MOTOR_TEST path is a short manual jog. Planner paths use a declared tile
mission followed by one SEG packet at a time; the robot reports DONE only after
the calibrated time schedule for that segment finishes, and TILE_DONE after
all declared segments finish. This is open-loop confirmation, not position
feedback. Recalibrate on the assembled robot when battery, floor, load, or motor
conditions change; these defaults are open-loop estimates, not feedback.
"""

import network
import espnow
import neopixel
import math
import sys
import uselect
from machine import I2C, Pin
from time import sleep_ms, ticks_ms, ticks_diff

# Optional Feather ESP32-S3 TFT status display, matching the control board.
try:
    from board_display import BoardDisplay
    robot_display = BoardDisplay()
    sys.stdout.write("DISPLAY_READY|TFT\n")
except Exception as error:
    robot_display = None
    sys.stdout.write("DISPLAY_INIT_ERROR|%s\n" % str(error).replace("|", "/"))

# Adafruit ESP32-S3 TFT Feather onboard NeoPixel. GPIO34 enables its power;
# GPIO33 carries the pixel data signal.
try:
    neopixel_power = Pin(34, Pin.OUT)
    neopixel_power.value(1)
    radio_pixel = neopixel.NeoPixel(Pin(33, Pin.OUT), 1)
    radio_pixel[0] = (0, 0, 0)
    radio_pixel.write()
except Exception as error:
    radio_pixel = None
    sys.stdout.write("NEOPIXEL_INIT_ERROR|%s\n" % str(error).replace("|", "/"))

radio_pixel_started_ms = None
radio_pixel_duration_ms = 250
safety_pixel_color = (0, 0, 0)


def flash_radio_pixel(color, duration_ms=250):
    global radio_pixel_started_ms, radio_pixel_duration_ms
    if radio_pixel is None:
        return
    try:
        radio_pixel[0] = color
        radio_pixel.write()
        radio_pixel_started_ms = ticks_ms()
        radio_pixel_duration_ms = duration_ms
    except Exception as error:
        sys.stdout.write("NEOPIXEL_ERROR|%s\n" % str(error).replace("|", "/"))


def service_radio_pixel():
    global radio_pixel_started_ms, safety_pixel_color
    if radio_pixel is None or radio_pixel_started_ms is None:
        return
    if ticks_diff(ticks_ms(), radio_pixel_started_ms) >= radio_pixel_duration_ms:
        radio_pixel[0] = (0, 0, 0)
        radio_pixel.write()
        safety_pixel_color = (0, 0, 0)
        radio_pixel_started_ms = None


def set_safety_pixel(color):
    """Keep the pixel quiet at idle and lit while a sensor alert is active."""
    global radio_pixel_started_ms, safety_pixel_color
    if radio_pixel is None:
        return
    if safety_pixel_color == color and radio_pixel_started_ms is None:
        return
    try:
        radio_pixel[0] = color
        radio_pixel.write()
        safety_pixel_color = color
        radio_pixel_started_ms = None
    except Exception as error:
        sys.stdout.write("NEOPIXEL_ERROR|%s\n" % str(error).replace("|", "/"))


def service_safety_indicators():
    """Show only sensor state transitions; never paint live range values."""
    if water.blocked():
        set_safety_pixel((0, 0, 255))
    elif obstacle.blocked():
        set_safety_pixel((255, 0, 0))
    else:
        set_safety_pixel((0, 0, 0))


def show_status(*lines):
    if robot_display is not None:
        try:
            robot_display.show(lines)
        except Exception as error:
            sys.stdout.write("DISPLAY_ERROR|%s\n" % str(error).replace("|", "/"))


# Load safety modules only after display and NeoPixel initialization so a
# missing upload reports its cause on both the serial console and TFT.
try:
    from water_safety import WaterSafety
    from obstacle_safety import ObstacleController
except Exception as error:
    reason = str(error).replace("|", "/")
    sys.stdout.write("SAFETY_MODULE_IMPORT_ERROR|%s\n" % reason)
    show_status("SAFETY MODULE ERROR", reason[:26])
    while True:
        sleep_ms(1000)


# Motor-jog parsing is optional for radio ping/reply. Load it after status
# hardware so a missing helper cannot prevent the robot receiver from starting.
parse_motor_stop_message = None
parse_motor_test_message = None
try:
    from motor_test_protocol import (
        DEFAULT_DRIVE_SPEED_MM_S,
        DEFAULT_TRACK_WIDTH_MM,
        DEFAULT_PATH_DUTY_U16,
        DEFAULT_START_X_FT,
        DEFAULT_START_Y_FT,
        DEFAULT_START_HEADING_DEGREES,
        parse_motor_stop_message,
        parse_motor_test_message,
    )
except Exception as error:
    sys.stdout.write("MOTOR_TEST_PROTOCOL_IMPORT_ERROR|%s\n" % (
        str(error).replace("|", "/")
    ))
    DEFAULT_DRIVE_SPEED_MM_S = 192.120
    DEFAULT_TRACK_WIDTH_MM = 185.980
    DEFAULT_PATH_DUTY_U16 = 49151
    DEFAULT_START_X_FT = 0.5
    DEFAULT_START_Y_FT = 0.5
    DEFAULT_START_HEADING_DEGREES = 0.0


# Fixed MAC address of the control board. Both ESP32s also use channel 1.
WIFI_CHANNEL = 1
MAX_RADIO_PAYLOAD = 240

# Boot defaults can be replaced by a desktop calibration transaction in RAM.
# A segment acknowledgement means this schedule elapsed; there are no encoders.
DRIVE_SPEED_MM_S = DEFAULT_DRIVE_SPEED_MM_S
PATH_TRACK_WIDTH_MM = DEFAULT_TRACK_WIDTH_MM
TURN_RATE_DEG_S = (
    (2.0 * DRIVE_SPEED_MM_S / PATH_TRACK_WIDTH_MM) * (180.0 / math.pi)
)
PATH_DUTY_U16 = DEFAULT_PATH_DUTY_U16
DRIVE_MOTOR_A_DUTY_U16 = DEFAULT_PATH_DUTY_U16
DRIVE_MOTOR_B_DUTY_U16 = DEFAULT_PATH_DUTY_U16
MAX_PATH_STEP_MS = 8000
MAX_SEGMENT_DISTANCE_FT = 2.5
MAX_TILE_SEGMENTS = 300
# Experimental IMU heading PID. Gains scale motor correction as a fraction of
# the calibrated base PWM per degree and per degree/second. These are cautious
# TT-motor starting estimates, not physically tuned values.
PID_ENABLED = True
PID_KP = 0.012
PID_KI = 0.000
PID_KD = 0.004
PID_GYRO_X_SIGN = -1
PID_MAX_CORRECTION = 1.00
PID_MAX_STEER_CORRECTION = 0.50
PID_MIN_TURN_CORRECTION = 0.35
PID_TURN_TOLERANCE_DEG = 2.0
PID_RATE_TOLERANCE_DPS = 8.0
PID_SETTLE_MS = 150
PID_INTEGRAL_LIMIT = 50.0
START_X_FT = DEFAULT_START_X_FT
START_Y_FT = DEFAULT_START_Y_FT
START_HEADING_DEGREES = DEFAULT_START_HEADING_DEGREES
main_peer_mac = b'\xB8\xF8\x62\xD7\x84\xCC'


def format_mac(mac):
    return ":".join("%02x" % value for value in mac)


try:
    import motor_driver
except Exception as error:
    motor_driver = None
    sys.stdout.write("MOTOR_DRIVER_IMPORT_ERROR|%s\n" % str(error).replace("|", "/"))

active_motor_test = None
active_tile_mission = None
active_path_job = None
last_completed_tile = None
robot_pose_valid = True
water_peer = None
water_cleared_pending = None
water_cleared_last_tx = None


def send_reply(radio, peer_mac, message):
    encoded = message.encode()
    if len(encoded) > MAX_RADIO_PAYLOAD:
        raise ValueError("reply exceeds ESP-NOW packet limit")
    # Reply to the actual sender. This also makes the response path diagnose
    # the board's observed source MAC instead of silently relying on a second
    # copy of the configured address.
    sent = radio.send(peer_mac, encoded)
    sys.stdout.write("TX|%s|%s\n" % (message, str(sent)))
    if not sent:
        show_status("RADIO TX FAILED", message.split("|", 1)[0])
    return sent


def stop_motors():
    if motor_driver is not None and hasattr(motor_driver, "stop"):
        motor_driver.stop()


def new_heading_pid(target_degrees=0.0, turn=False):
    """Start a relative heading estimate at the latest gyro sample."""
    if not PID_ENABLED or imu_sensor is None or imu_gyro_dps is None:
        return None
    return {
        "target": target_degrees,
        "angle": 0.0,
        "gyro_bias": imu_gyro_dps[0],
        "integral": 0.0,
        "last_sample_ms": imu_sample_ms,
        "started_ms": ticks_ms(),
        "settled_since": None,
        "turn": turn,
    }


def update_heading_pid(state, base_duty, left_direction, right_direction):
    """Update differential motor duty from gyro-X relative heading feedback."""
    if state is None or imu_sensor is None:
        return False
    if imu_last_read_error is not None:
        stop_motors()
        return "ERROR"
    if imu_gyro_dps is None:
        return False
    sample_ms = imu_sample_ms
    if sample_ms is None or sample_ms == state["last_sample_ms"]:
        return False
    dt_ms = max(1, ticks_diff(sample_ms, state["last_sample_ms"]))
    dt = min(dt_ms / 1000.0, 0.1)
    state["last_sample_ms"] = sample_ms
    yaw_rate = (imu_gyro_dps[0] - state["gyro_bias"]) * PID_GYRO_X_SIGN
    state["angle"] += yaw_rate * dt
    error = state["target"] - state["angle"]
    state["integral"] = max(-PID_INTEGRAL_LIMIT, min(
        PID_INTEGRAL_LIMIT, state["integral"] + error * dt))
    if state["turn"]:
        correction = PID_KP * error + PID_KI * state["integral"] - PID_KD * yaw_rate
    else:
        # Hold the initial heading during a straight calibration/path pulse.
        correction = PID_KP * state["angle"] + PID_KI * state["integral"] + PID_KD * yaw_rate
    correction_limit = PID_MAX_CORRECTION if state["turn"] else PID_MAX_STEER_CORRECTION
    correction = max(-correction_limit, min(correction_limit, correction))

    if state["turn"]:
        if (abs(error) <= PID_TURN_TOLERANCE_DEG and
                abs(yaw_rate) <= PID_RATE_TOLERANCE_DPS):
            if state["settled_since"] is None:
                state["settled_since"] = sample_ms
            elif ticks_diff(sample_ms, state["settled_since"]) >= PID_SETTLE_MS:
                stop_motors()
                return True
        else:
            state["settled_since"] = None
        if (abs(error) > PID_TURN_TOLERANCE_DEG and
                abs(correction) < PID_MIN_TURN_CORRECTION and correction * error >= 0):
            correction = PID_MIN_TURN_CORRECTION if error > 0 else -PID_MIN_TURN_CORRECTION

    if state["turn"]:
        turn_direction = 1 if correction >= 0 else -1
        duty = int(max(0, min(motor_driver.MAX_DUTY_U16,
                              base_duty * abs(correction))))
        motor_driver.set_motors(duty, turn_direction, duty, -turn_direction)
    else:
        if isinstance(base_duty, tuple):
            left_base, right_base = base_duty
        else:
            left_base = right_base = base_duty
        left_duty = int(max(0, min(motor_driver.MAX_DUTY_U16,
                                   left_base * (1.0 - correction))))
        right_duty = int(max(0, min(motor_driver.MAX_DUTY_U16,
                                    right_base * (1.0 + correction))))
        motor_driver.set_motors(left_duty, left_direction, right_duty, right_direction)
    return False


try:
    water = WaterSafety(gpio=16)
    obstacle = ObstacleController(globals())
except Exception as error:
    reason = str(error).replace("|", "/")
    sys.stdout.write("SAFETY_SENSOR_INIT_ERROR|%s\n" % reason)
    show_status("SAFETY SENSOR ERROR", reason[:26])
    if motor_driver is not None and hasattr(motor_driver, "stop"):
        motor_driver.stop()
    while True:
        sleep_ms(1000)


# The Adafruit ESP32-S3 TFT Feather routes its STEMMA QT bus through these
# pins. GPIO21 also powers the TFT/STEMMA QT regulator on this board.
IMU_I2C_BUS = 0
IMU_SCL_GPIO = 41
IMU_SDA_GPIO = 42
IMU_POWER_GPIO = 21
IMU_SAMPLE_MS = 20
IMU_TELEMETRY_MS = 100
imu_sensor = None
imu_i2c = None
imu_address = None
imu_accel_g = None
imu_gyro_dps = None
imu_sample_ms = None
imu_last_read_error = None
imu_streaming = False
imu_last_telemetry_ms = None
imu_stream_error_reported = False

try:
    from lsm6dsox import LSM6DSOX

    imu_power = Pin(IMU_POWER_GPIO, Pin.OUT)
    imu_power.value(1)
    sleep_ms(50)
    imu_i2c = I2C(IMU_I2C_BUS, scl=Pin(IMU_SCL_GPIO),
                  sda=Pin(IMU_SDA_GPIO), freq=400000)
    imu_devices = imu_i2c.scan()
    for candidate_address in (0x6A, 0x6B):
        if candidate_address in imu_devices:
            try:
                imu_sensor = LSM6DSOX(
                    imu_i2c, address=candidate_address,
                    gyro_odr=104, accel_odr=104,
                    gyro_scale=1000, accel_scale=4)
                imu_address = candidate_address
                break
            except OSError:
                pass
    if imu_sensor is None:
        raise OSError("LSM6DSO not found at I2C 0x6A or 0x6B")
    sys.stdout.write("IMU_READY|LSM6DSO|0x%02X|104HZ\n" % imu_address)
except Exception as error:
    imu_sensor = None
    sys.stdout.write("IMU_INIT_ERROR|%s\n" % str(error).replace("|", "/"))


def read_imu_sample():
    """Read one IMU sample in normal loop context, never from an IRQ callback."""
    global imu_accel_g, imu_gyro_dps, imu_sample_ms, imu_last_read_error
    if imu_sensor is None:
        return False
    try:
        accel = imu_sensor.accel()
        gyro = imu_sensor.gyro()
        imu_accel_g = accel
        imu_gyro_dps = gyro
        imu_sample_ms = ticks_ms()
        imu_last_read_error = None
        return True
    except OSError as error:
        message = str(error).replace("|", "/")
        if message != imu_last_read_error:
            sys.stdout.write("IMU_READ_ERROR|%s\n" % message)
            imu_last_read_error = message
        return False


def service_imu(radio):
    """Sample locally at 50 Hz and stream the latest sample at 10 Hz on demand."""
    global imu_last_telemetry_ms, imu_stream_error_reported
    if imu_sensor is None:
        return
    now = ticks_ms()
    if imu_sample_ms is None or ticks_diff(now, imu_sample_ms) >= IMU_SAMPLE_MS:
        read_imu_sample()
    now = ticks_ms()
    if imu_streaming and imu_last_read_error is not None:
        if not imu_stream_error_reported:
            send_reply(radio, main_peer_mac, "IMU_ERROR|READ_FAILED")
            imu_stream_error_reported = True
        return
    imu_stream_error_reported = False
    if (imu_streaming and imu_accel_g is not None and imu_last_read_error is None and
            (imu_last_telemetry_ms is None or
             ticks_diff(now, imu_last_telemetry_ms) >= IMU_TELEMETRY_MS)):
        ax, ay, az = imu_accel_g
        gx, gy, gz = imu_gyro_dps
        send_reply(radio, main_peer_mac,
                   "IMU_STATUS|READY|%02X|%.4f|%.4f|%.4f|%.3f|%.3f|%.3f" % (
                       imu_address, ax, ay, az, gx, gy, gz))
        imu_last_telemetry_ms = now


def handle_imu_query(radio, peer_mac):
    if imu_sensor is None:
        send_reply(radio, peer_mac, "IMU_ERROR|NOT_INITIALIZED")
        return
    if not read_imu_sample():
        send_reply(radio, peer_mac, "IMU_ERROR|READ_FAILED")
        return
    ax, ay, az = imu_accel_g
    gx, gy, gz = imu_gyro_dps
    send_reply(radio, peer_mac,
               "IMU_STATUS|READY|%02X|%.4f|%.4f|%.4f|%.3f|%.3f|%.3f" % (
                   imu_address, ax, ay, az, gx, gy, gz))


def handle_pid_config(radio, peer_mac, text):
    """Apply experimental gyro-X heading PID settings while motion is idle."""
    global PID_ENABLED, PID_KP, PID_KI, PID_KD, PID_GYRO_X_SIGN
    fields = text.split("|")
    try:
        if len(fields) != 6 or fields[0] != "PID_CONFIG":
            raise ValueError("BAD_FORMAT")
        enabled_text = fields[1].upper()
        if enabled_text not in ("ON", "OFF"):
            raise ValueError("ENABLE_MUST_BE_ON_OR_OFF")
        enabled = enabled_text == "ON"
        kp, ki, kd = map(float, fields[2:5])
        gyro_sign = int(fields[5])
        if any(value != value or abs(value) == float("inf") for value in (kp, ki, kd)):
            raise ValueError("NON_FINITE_GAIN")
        if not (0 <= kp <= 0.1 and 0 <= ki <= 0.01 and 0 <= kd <= 0.1):
            raise ValueError("GAIN_OUT_OF_RANGE")
        if gyro_sign not in (-1, 1):
            raise ValueError("GYRO_X_SIGN_MUST_BE_1_OR_MINUS_1")
        if (active_motor_test is not None or active_path_job is not None or
                active_tile_mission is not None):
            raise ValueError("MOTION_BUSY")
        if enabled and imu_sensor is None:
            raise ValueError("IMU_NOT_INITIALIZED")
        PID_ENABLED = enabled
        PID_KP, PID_KI, PID_KD = kp, ki, kd
        PID_GYRO_X_SIGN = gyro_sign
        send_reply(radio, peer_mac,
                   "PID_CONFIGURED|%s|%.4f|%.4f|%.4f|%d" % (
                       enabled_text, PID_KP, PID_KI, PID_KD, PID_GYRO_X_SIGN))
    except Exception as error:
        reason = str(error).replace("|", "/").replace(" ", "_")
        send_reply(radio, peer_mac, "PID_CONFIG_ERR|%s" % reason)


def handle_drive_pwm_config(radio, peer_mac, text):
    """Set independent forward PWM duties for motor channels A and B."""
    global DRIVE_MOTOR_A_DUTY_U16, DRIVE_MOTOR_B_DUTY_U16
    fields = text.split("|")
    token = fields[1] if len(fields) > 1 else "?"
    try:
        if len(fields) != 4 or fields[0] != "DRIVE_PWM_CONFIG":
            raise ValueError("BAD_FORMAT")
        if not token or len(token) > 20 or any(char in token for char in "|\r\n"):
            raise ValueError("BAD_TOKEN")
        left_percent, right_percent = int(fields[2]), int(fields[3])
        if not 1 <= left_percent <= 75 or not 1 <= right_percent <= 75:
            raise ValueError("DUTY_OUT_OF_RANGE")
        if (active_motor_test is not None or active_path_job is not None or
                active_tile_mission is not None):
            raise ValueError("MOTION_BUSY")
        DRIVE_MOTOR_A_DUTY_U16 = int(round(left_percent * 65535 / 100.0))
        DRIVE_MOTOR_B_DUTY_U16 = int(round(right_percent * 65535 / 100.0))
        send_reply(radio, peer_mac, "DRIVE_PWM_CONFIGURED|%s|%d|%d" % (
            token, left_percent, right_percent))
    except Exception as error:
        reason = str(error).replace("|", "/").replace(" ", "_")
        send_reply(radio, peer_mac, "DRIVE_PWM_CONFIG_ERR|%s|%s" % (token, reason))


def pause_for_leak():
    global active_motor_test, robot_pose_valid
    stop_motors()
    if active_motor_test is not None:
        active_motor_test = None
        robot_pose_valid = False
    job = active_path_job
    if job is not None and not job.get("paused"):
        if job.get("pid_state") is not None:
            job["pid_resume"] = job["pid_state"]
        if "step_started_ms" in job:
            elapsed = max(0, ticks_diff(ticks_ms(), job["step_started_ms"]))
            job["remaining_ms"] = max(0, job["step_duration_ms"] - elapsed)
        else:
            job["remaining_ms"] = job["steps"][job["step_index"]][0]
        job["paused"] = True


def abort_for_leak():
    global active_path_job, active_tile_mission, active_motor_test, robot_pose_valid
    stop_motors()
    if active_path_job is not None or active_motor_test is not None:
        robot_pose_valid = False
    active_path_job = None
    active_tile_mission = None
    active_motor_test = None


def service_water(radio):
    global water_cleared_pending, water_cleared_last_tx
    change = water.service()
    if change == "TRIGGER":
        water_cleared_pending = None
        pause_for_leak()
        sys.stdout.write("WATER_INTERRUPT|%s\n" % water.event_id)
        show_status("LEAK DETECTED", "Motors stopped")
    elif change == "RESUME":
        job = active_path_job
        if job is not None and job.get("paused") and not obstacle.blocked():
            if job.get("remaining_ms", 0) > 0:
                job["paused"] = False
                start_path_step(job)
            else:
                job["paused"] = False
                job["step_started_ms"] = ticks_ms()
                job["step_duration_ms"] = 0
        water_cleared_pending = water.event_id
        water_cleared_last_tx = None
        show_status("LEAK CLEARED", "Path resumed")
    if water_peer is not None and water_cleared_pending is not None and (
            water_cleared_last_tx is None or
            ticks_diff(ticks_ms(), water_cleared_last_tx) >= 1500):
        water_cleared_last_tx = ticks_ms()
        try:
            send_reply(radio, water_peer,
                       "LEAK_CLEARED|%s|RESUMED" % water_cleared_pending)
        except Exception as error:
            sys.stdout.write("LEAK_TX_FAIL|%s\n" % error)
    if water_peer is not None and water.alert_due():
        water.alert_attempted()
        mission = active_tile_mission["mission_id"] if active_tile_mission else "NONE"
        sequence = active_path_job["segment"]["sequence"] if active_path_job else -1
        try:
            send_reply(radio, water_peer, "LEAK_ALERT|%s|%s|%d|WET" % (
                water.event_id, mission, sequence))
        except Exception as error:
            sys.stdout.write("LEAK_TX_FAIL|%s\n" % error)


def handle_water_command(radio, peer_mac, text):
    global water_cleared_pending
    fields = text.split("|")
    if fields[0] == "LEAK_CLEARED_ACK":
        if len(fields) == 2 and fields[1] == water_cleared_pending:
            water_cleared_pending = None
        return True
    if fields[0] == "LEAK_QUERY":
        send_reply(radio, peer_mac, "LEAK_STATUS|%s|%s|%d" % (
            water.event_id or "NONE", water.state, int(water.wet())))
        return True
    if fields[0] not in ("LEAK_ACCEPT", "LEAK_DECLINE", "LEAK_RESET"):
        return False
    if len(fields) != 2 or not fields[1]:
        send_reply(radio, peer_mac, "LEAK_ERROR|NONE|BAD_FORMAT")
        return True
    status, action = water.decision(fields[0], fields[1])
    if action == "ACCEPT":
        abort_for_leak()
    elif action == "RESET":
        stop_motors()
        show_status("LEAK RESET", "Recalibrate to move")
    if status in ("DECLINED_WAIT_DRY", "ACCEPTED_LOCKED"):
        send_reply(radio, peer_mac, "LEAK_DECISION_ACK|%s|%s" % (fields[1], status))
    elif status == "READY_RECALIBRATE":
        send_reply(radio, peer_mac, "LEAK_RESET_ACK|%s|READY_RECALIBRATE" % fields[1])
    else:
        send_reply(radio, peer_mac, "LEAK_ERROR|%s|%s" % (fields[1], status))
    return True


def handle_motor_test_message(radio, peer_mac, text):
    """Start or stop one short, acknowledged open-loop motor jog."""
    global active_motor_test
    global DRIVE_MOTOR_A_DUTY_U16, DRIVE_MOTOR_B_DUTY_U16
    if parse_motor_stop_message is None or parse_motor_test_message is None:
        stop_motors()
        fields = text.split("|")
        token = fields[1] if len(fields) > 1 else "?"
        send_reply(
            radio, peer_mac,
            "MOTOR_TEST_ERR|%s|MOTOR_TEST_PROTOCOL_MISSING" % token,
        )
        return
    if text.startswith("MOTOR_STOP|"):
        token = "?"
        try:
            token = parse_motor_stop_message(text)
            if active_motor_test is None:
                stop_motors()
                send_reply(radio, peer_mac, "MOTOR_TEST_STOPPED|%s|0" % token)
                return
            if token != active_motor_test["test_id"]:
                send_reply(radio, peer_mac, "MOTOR_TEST_ERR|%s|ID_MISMATCH" % token)
                return
            elapsed = ticks_diff(ticks_ms(), active_motor_test["started_ms"])
            stop_motors()
            active_motor_test = None
            show_status("MOTOR STOPPED", "Outputs off")
            send_reply(radio, peer_mac, "MOTOR_TEST_STOPPED|%s|%d" % (token, elapsed))
        except Exception as error:
            reason = str(error).replace("|", "/").replace(" ", "_")
            send_reply(radio, peer_mac, "MOTOR_TEST_ERR|%s|%s" % (token, reason))
        return

    token = "?"
    motors_touched = False
    try:
        command = parse_motor_test_message(text)
        token = command["test_id"]
        if (token.startswith("CAL") and PID_ENABLED and
                (imu_sensor is None or imu_gyro_dps is None or
                 imu_last_read_error is not None)):
            raise RuntimeError("PID_IMU_NOT_READY")
        if active_motor_test is not None:
            send_reply(radio, peer_mac, "MOTOR_TEST_ERR|%s|MOTOR_TEST_BUSY" % token)
            return
        if motor_driver is None or not hasattr(motor_driver, "set_motors"):
            raise RuntimeError("MOTOR_DRIVER_MISSING")
        if not hasattr(motor_driver, "MAX_DUTY_U16"):
            raise RuntimeError("MOTOR_DRIVER_CONFIG_INVALID")
        if command["duty_u16"] > motor_driver.MAX_DUTY_U16:
            raise RuntimeError("DUTY_ABOVE_DRIVER_LIMIT")

        active_motor_test = {
            "test_id": token,
            "started_ms": ticks_ms(),
            "duration_ms": command["duration_ms"],
            "peer_mac": peer_mac,
            "duty_u16": command["duty_u16"],
            "direction_a": command["direction_a"],
            "direction_b": command["direction_b"],
            "pid_state": None,
        }
        if token.startswith("CALD"):
            active_motor_test["drive_duties"] = (
                DRIVE_MOTOR_A_DUTY_U16, DRIVE_MOTOR_B_DUTY_U16)
        # Acknowledge before motor power is applied so the immediate radio
        # reply is not exposed to the motor-start electrical transient.
        if not send_reply(
                radio, peer_mac,
                "MOTOR_TEST_STARTED|%s|%d" % (token, command["duration_ms"])):
            active_motor_test = None
            raise RuntimeError("MOTOR_TEST_START_ACK_FAILED")
        motors_touched = True
        stop_motors()
        if (PID_ENABLED and command["direction_a"] == 1
                and command["direction_b"] == 1
                and imu_sensor is not None):
            active_motor_test["pid_state"] = new_heading_pid()
            if active_motor_test["pid_state"] is not None:
                active_motor_test["pid_base_duty"] = active_motor_test.get(
                    "drive_duties", command["duty_u16"])
        if active_motor_test["pid_state"] is None:
            duties = active_motor_test.get(
                "drive_duties", (command["duty_u16"], command["duty_u16"]))
            motor_driver.set_motors(
                duties[0], command["direction_a"],
                duties[1], command["direction_b"],
            )
        show_status("MOTOR JOG", "Duty %d%%" % int(command["duty_u16"] * 100 / 65535),
                    "%d ms" % command["duration_ms"])
    except Exception as error:
        if motors_touched:
            stop_motors()
            if active_motor_test is not None and active_motor_test["test_id"] == token:
                active_motor_test = None
        reason = str(error).replace("|", "/").replace(" ", "_")
        send_reply(radio, peer_mac, "MOTOR_TEST_ERR|%s|%s" % (token, reason))


def service_motor_test(radio):
    """Service the calibration heading hold and stop each jog at its deadline."""
    global active_motor_test
    if active_motor_test is None:
        return
    if active_motor_test.get("pid_state") is not None:
        outcome = update_heading_pid(
            active_motor_test["pid_state"], active_motor_test["pid_base_duty"],
            active_motor_test["direction_a"], active_motor_test["direction_b"])
        if outcome == "ERROR":
            token = active_motor_test["test_id"]
            peer_mac = active_motor_test["peer_mac"]
            stop_motors()
            active_motor_test = None
            send_reply(radio, peer_mac, "MOTOR_TEST_ERR|%s|PID_IMU_READ_FAILED" % token)
            return
    elapsed = ticks_diff(ticks_ms(), active_motor_test["started_ms"])
    if elapsed >= active_motor_test["duration_ms"]:
        token = active_motor_test["test_id"]
        peer_mac = active_motor_test["peer_mac"]
        stop_motors()
        active_motor_test = None
        show_status("JOG COMPLETE", "Outputs off")
        send_reply(radio, peer_mac, "MOTOR_TEST_DONE|%s|%d" % (token, elapsed))


def parse_mission_start(text):
    fields = text.split("|")
    if len(fields) != 6 or fields[0] != "MISSION_START":
        raise ValueError("EXPECTED_MISSION_START_FORMAT")
    mission_id = fields[1]
    row, column, count = int(fields[2]), int(fields[3]), int(fields[5])
    pattern = fields[4]
    if (not mission_id or pattern not in ("Zigzag", "Circle_spiral")
            or row < 0 or column < 0):
        raise ValueError("BAD_TILE_MISSION_FIELDS")
    if count < 1 or count > MAX_TILE_SEGMENTS:
        raise ValueError("TILE_SEGMENT_COUNT_OUT_OF_RANGE")
    return {"mission_id": mission_id, "row": row, "column": column,
            "pattern": pattern, "segment_count": count}


def path_calibration_error():
    if (DRIVE_SPEED_MM_S is None or TURN_RATE_DEG_S is None
            or PATH_TRACK_WIDTH_MM is None):
        return "PATH_CALIBRATION_REQUIRED"
    for value in (DRIVE_SPEED_MM_S, TURN_RATE_DEG_S, PATH_TRACK_WIDTH_MM):
        if value != value or abs(value) == float("inf") or value <= 0:
            return "PATH_CALIBRATION_INVALID"
    if DRIVE_SPEED_MM_S > 3000 or TURN_RATE_DEG_S > 720:
        return "PATH_CALIBRATION_OUT_OF_RANGE"
    if motor_driver is None or not hasattr(motor_driver, "set_motors"):
        return "MOTOR_DRIVER_MISSING"
    if not hasattr(motor_driver, "MAX_DUTY_U16"):
        return "MOTOR_DRIVER_CONFIG_INVALID"
    if PATH_DUTY_U16 < 1 or PATH_DUTY_U16 > motor_driver.MAX_DUTY_U16:
        return "PATH_DUTY_OUT_OF_RANGE"
    return None


def schedule_segment(segment):
    """Create bounded pivot and drive steps, retaining timed distance fallback."""
    issue = path_calibration_error()
    if issue:
        raise RuntimeError(issue)
    if segment["distance_ft"] > MAX_SEGMENT_DISTANCE_FT:
        raise ValueError("SEGMENT_DISTANCE_OUT_OF_RANGE")
    steps = []
    pivot = segment["pivot_degrees"]
    if abs(pivot) > 0.01:
        duration = int(round(abs(pivot) * 1000.0 / TURN_RATE_DEG_S))
        if duration > MAX_PATH_STEP_MS:
            raise ValueError("PIVOT_DURATION_OUT_OF_RANGE")
        direction = 1 if pivot > 0 else -1
        steps.append((max(1, duration), direction, -direction, pivot))
    distance_mm = segment["distance_ft"] * 304.8
    if distance_mm > 0:
        duration = int(round(distance_mm * 1000.0 / DRIVE_SPEED_MM_S))
        if duration > MAX_PATH_STEP_MS:
            raise ValueError("DRIVE_DURATION_OUT_OF_RANGE")
        steps.append((max(1, duration), 1, 1, None))
    if not steps:
        raise ValueError("EMPTY_SEGMENT")
    return steps


def start_path_step(job):
    duration_ms, left_direction, right_direction, turn_target = job["steps"][job["step_index"]]
    nominal_duration_ms = duration_ms
    duration_ms = job.pop("remaining_ms", duration_ms)
    if water.blocked() or obstacle.blocked():
        job["remaining_ms"] = duration_ms
        job["paused"] = True
        return
    stop_motors()
    if PID_ENABLED and imu_sensor is not None:
        job["pid_state"] = job.pop("pid_resume", None)
        if job["pid_state"] is None:
            job["pid_state"] = new_heading_pid(
                turn_target if turn_target is not None else 0.0,
                turn=turn_target is not None)
        elif imu_gyro_dps is not None:
            job["pid_state"]["last_sample_ms"] = imu_sample_ms
            job["pid_state"]["gyro_bias"] = imu_gyro_dps[0]
            job["pid_state"]["settled_since"] = None
    else:
        job["pid_state"] = None
    if job["pid_state"] is None:
        if turn_target is None:
            left_duty, right_duty = DRIVE_MOTOR_A_DUTY_U16, DRIVE_MOTOR_B_DUTY_U16
        else:
            left_duty = right_duty = PATH_DUTY_U16
        motor_driver.set_motors(left_duty, left_direction, right_duty, right_direction)
    job["step_started_ms"] = ticks_ms()
    job["step_duration_ms"] = duration_ms
    job["step_timeout_ms"] = (max(nominal_duration_ms * 2,
                                  nominal_duration_ms + 1500)
                              if turn_target is not None and job["pid_state"] is not None
                              else duration_ms)


def service_path_execution(radio):
    """Advance the non-blocking timed path and emit segment/tile receipts."""
    global active_path_job, active_tile_mission, last_completed_tile, robot_pose, robot_pose_valid
    job = active_path_job
    if job is None or water.blocked() or obstacle.blocked() or job.get("paused"):
        return
    elapsed_ms = ticks_diff(ticks_ms(), job["step_started_ms"])
    step = job["steps"][job["step_index"]]
    turn_target = step[3]
    pid_state = job.get("pid_state")
    if pid_state is not None:
        base_duty = (PATH_DUTY_U16 if turn_target is not None else
                     (DRIVE_MOTOR_A_DUTY_U16, DRIVE_MOTOR_B_DUTY_U16))
        settled = update_heading_pid(pid_state, base_duty, step[1], step[2])
        if settled == "ERROR":
            mission_id, sequence = job["key"]
            stop_motors()
            active_path_job = None
            active_tile_mission = None
            robot_pose_valid = False
            send_reply(radio, job["peer_mac"],
                       "ERR|%s|%d|PID_IMU_READ_FAILED" % (mission_id, sequence))
            return
        if turn_target is not None and elapsed_ms >= job["step_timeout_ms"] and not settled:
            mission_id, sequence = job["key"]
            stop_motors()
            active_path_job = None
            active_tile_mission = None
            robot_pose_valid = False
            send_reply(radio, job["peer_mac"],
                       "ERR|%s|%d|PID_TURN_TIMEOUT" % (mission_id, sequence))
            return
        if turn_target is not None and not settled:
            return
        if turn_target is None and elapsed_ms < job["step_duration_ms"]:
            return
    elif elapsed_ms < job["step_duration_ms"]:
        return
    motor_driver.stop()
    job["step_index"] += 1
    if job["step_index"] < len(job["steps"]):
        start_path_step(job)
        return

    mission = active_tile_mission
    segment = job["segment"]
    robot_pose = (segment["target_x_ft"], segment["target_y_ft"],
                  segment["target_heading_degrees"])
    sequence = segment["sequence"]
    if mission["next_sequence"] + 1 == mission["segment_count"]:
        expected_x = mission["column"] + 0.5
        expected_y = mission["row"] + 0.5
        if (abs(robot_pose[0] - expected_x) > 0.03
                or abs(robot_pose[1] - expected_y) > 0.03):
            robot_pose_valid = False
            active_path_job = None
            active_tile_mission = None
            send_reply(radio, job["peer_mac"], "ERR|%s|%d|TILE_ENDPOINT_MISMATCH" % (
                mission["mission_id"], sequence
            ))
            return
    mission["next_sequence"] += 1
    active_path_job = None
    send_reply(radio, job["peer_mac"], "DONE|%s|%d|%.4f|%.4f|%.2f" % (
        mission["mission_id"], sequence, robot_pose[0], robot_pose[1],
        robot_pose[2],
    ))
    if mission["next_sequence"] == mission["segment_count"]:
        completed = (mission["mission_id"], mission["row"], mission["column"],
                     mission["segment_count"])
        last_completed_tile = completed
        send_reply(radio, job["peer_mac"], "TILE_DONE|%s|%d|%d|%d" % completed)
        show_status("TILE COMPLETE", "Tile %d,%d" % (mission["row"], mission["column"]),
                    "Outputs stopped")
        active_tile_mission = None


def parse_segment(text):
    """Parse SEG|mission|seq|pivot_deg|distance_ft|x|y|heading."""
    fields = text.split("|")
    if len(fields) != 8 or fields[0] != "SEG":
        raise ValueError("EXPECTED_SEGMENT_FORMAT")
    mission_id = fields[1]
    sequence = int(fields[2])
    if not mission_id or sequence < 0:
        raise ValueError("BAD_MISSION_OR_SEQUENCE")
    segment = {
        "mission_id": mission_id,
        "sequence": sequence,
        "pivot_degrees": float(fields[3]),
        "distance_ft": float(fields[4]),
        "target_x_ft": float(fields[5]),
        "target_y_ft": float(fields[6]),
        "target_heading_degrees": float(fields[7]),
    }
    for value in segment.values():
        if isinstance(value, float) and (value != value or abs(value) == float("inf")):
            raise ValueError("NON_FINITE_SEGMENT_VALUE")
    if abs(segment["pivot_degrees"]) > 180 or segment["distance_ft"] < 0:
        raise ValueError("SEGMENT_OUT_OF_RANGE")
    return segment


def parse_move(text, current_pose):
    """Translate MOVE|id|x|y|heading-or-AUTO|DRIVE/TURN to a segment."""
    fields = text.split("|")
    if len(fields) != 6 or fields[0] != "MOVE":
        raise ValueError("EXPECTED_MOVE_FORMAT")
    move_id = fields[1]
    target_x = float(fields[2])
    target_y = float(fields[3])
    instruction = fields[5].strip().upper()
    current_x, current_y, current_heading = current_pose

    dx = target_x - current_x
    dy = target_y - current_y
    distance = math.hypot(dx, dy)
    if instruction == "TURN":
        if fields[4].upper() == "AUTO":
            raise ValueError("TURN_REQUIRES_HEADING")
        target_heading = float(fields[4]) % 360
        distance = 0.0
    elif instruction == "DRIVE":
        if distance < 1e-6:
            raise ValueError("DRIVE_TARGET_EQUALS_CURRENT_POSITION")
        target_heading = math.degrees(math.atan2(dy, dx)) % 360
        if fields[4].upper() != "AUTO":
            requested_heading = float(fields[4]) % 360
            mismatch = (requested_heading - target_heading + 180) % 360 - 180
            if abs(mismatch) > 3:
                raise ValueError("HEADING_DOES_NOT_POINT_AT_TARGET")
    else:
        raise ValueError("INSTRUCTION_MUST_BE_DRIVE_OR_TURN")

    pivot = (target_heading - current_heading + 180) % 360 - 180
    return {
        "mission_id": move_id,
        "sequence": 0,
        "pivot_degrees": pivot,
        "distance_ft": distance,
        "target_x_ft": target_x,
        "target_y_ft": target_y,
        "target_heading_degrees": target_heading,
    }


def parse_path_config(text):
    """Read measured speed and geometry supplied by the desktop setup flow."""
    fields = text.split("|")
    if len(fields) != 8 or fields[0] != "PATH_CONFIG":
        raise ValueError("EXPECTED_PATH_CONFIG_FORMAT")
    token = fields[1]
    if not token or len(token) > 20 or any(char in token for char in "|\r\n"):
        raise ValueError("BAD_PATH_CONFIG_TOKEN")
    speed_mm_s = float(fields[2])
    track_width_mm = float(fields[3])
    duty_u16 = int(fields[4])
    start_x, start_y, start_heading = map(float, fields[5:8])
    values = (speed_mm_s, track_width_mm, start_x, start_y, start_heading)
    for value in values:
        if value != value or abs(value) == float("inf"):
            raise ValueError("NON_FINITE_PATH_CONFIG")
    if speed_mm_s <= 0 or speed_mm_s > 3000:
        raise ValueError("PATH_SPEED_OUT_OF_RANGE")
    if track_width_mm < 30 or track_width_mm > 1000:
        raise ValueError("PATH_TRACK_WIDTH_OUT_OF_RANGE")
    if duty_u16 < 1 or duty_u16 > 49151:
        raise ValueError("PATH_DUTY_OUT_OF_RANGE")
    if not 0 <= start_x < 10 or not 0 <= start_y < 10 or not 0 <= start_heading < 360:
        raise ValueError("BAD_START_POSE")
    return token, speed_mm_s, track_width_mm, duty_u16, (start_x, start_y, start_heading)


def handle_radio_message(radio, sender_mac, raw_payload, geometry, last_done):
    global robot_pose, robot_pose_valid, active_tile_mission, active_path_job
    global DRIVE_SPEED_MM_S, TURN_RATE_DEG_S, PATH_DUTY_U16, PATH_TRACK_WIDTH_MM
    global water_peer
    global imu_streaming, imu_last_telemetry_ms, imu_stream_error_reported
    try:
        text = raw_payload.decode().strip()
    except Exception:
        send_reply(radio, sender_mac, "ERR|RADIO|NON_TEXT")
        return last_done

    try:
        if text == "IMU_QUERY":
            handle_imu_query(radio, sender_mac)
            return last_done
        if text.startswith("PID_CONFIG|"):
            handle_pid_config(radio, sender_mac, text)
            return last_done
        if text.startswith("DRIVE_PWM_CONFIG|"):
            handle_drive_pwm_config(radio, sender_mac, text)
            return last_done
        if text == "IMU_STREAM|ON":
            if imu_sensor is None:
                send_reply(radio, sender_mac, "IMU_ERROR|NOT_INITIALIZED")
            else:
                imu_streaming = True
                imu_last_telemetry_ms = None
                imu_stream_error_reported = False
                send_reply(radio, sender_mac, "IMU_STREAMING|ON")
            return last_done
        if text == "IMU_STREAM|OFF":
            imu_streaming = False
            imu_last_telemetry_ms = None
            send_reply(radio, sender_mac, "IMU_STREAMING|OFF")
            return last_done
        if obstacle.handle_command(radio, sender_mac, text):
            return last_done
        if text.startswith(("MOTOR_TEST|", "SEG|", "MOVE|", "MISSION_START|")):
            # Refresh the range state before the safety gate evaluates this
            # command, avoiding a stale-reading rejection at a valid distance.
            obstacle.service(radio)
        if obstacle.blocked() and not (text.startswith(("MISSION_STOP|", "RADIO_PING|",
                "LEAK_", "PATH_CONFIG|", "MOTOR_STOP|"))):
            distance = ("INVALID" if obstacle.distance_cm is None
                        else "%.1f" % obstacle.distance_cm)
            send_reply(radio, sender_mac,
                       "OBSTACLE_ERROR|%s|MOTION_BLOCKED|%s|%s|%d|%s|%d" % (
                           obstacle.event_id or "NONE", obstacle.mode,
                           distance, obstacle.clear_reads, obstacle.reason,
                           obstacle.near_reads))
            return last_done
        if handle_water_command(radio, sender_mac, text):
            return last_done
        if water.blocked() and not text.startswith(("MISSION_STOP|", "RADIO_PING|",
                "PATH_CONFIG|", "MOTOR_STOP|")):
            send_reply(radio, sender_mac, "LEAK_ERROR|%s|MOTION_BLOCKED" %
                       (water.event_id or "NONE"))
            return last_done
        if text.startswith("RADIO_PING|"):
            token = text.split("|", 1)[1]
            # Refresh the sonar state immediately before reporting readiness.
            # Otherwise a delayed loop can make blocked() report stale even
            # while the periodic telemetry is showing a clear sensor.
            obstacle.service(radio)
            issue = path_calibration_error()
            if issue is not None:
                path_status = "PATH_NOT_CONFIGURED"
            elif water.blocked():
                path_status = "PATH_BLOCKED_LEAK"
            elif obstacle.blocked():
                path_status = "PATH_BLOCKED_OBSTACLE"
            else:
                path_status = "PATH_READY"
            pose_status = "POSE_VALID" if robot_pose_valid else "POSE_UNKNOWN"
            send_reply(radio, sender_mac, "RADIO_PONG|%s|%s|%s|%.4f|%.4f|%.2f" % (
                token, path_status, pose_status, robot_pose[0], robot_pose[1], robot_pose[2]
            ))
            show_status("RADIO LINK OK", path_status, pose_status)
            return last_done

        if text.startswith("MISSION_STOP|"):
            fields = text.split("|")
            mission_id = fields[1] if len(fields) == 2 else "?"
            if active_tile_mission is not None and active_tile_mission["mission_id"] == mission_id:
                if active_path_job is not None:
                    robot_pose_valid = False
                stop_motors()
                active_path_job = None
                active_tile_mission = None
                send_reply(radio, sender_mac, "MISSION_STOPPED|" + mission_id)
            else:
                send_reply(radio, sender_mac, "ERR|%s|0|MISSION_ID_MISMATCH" % mission_id)
            return last_done

        if text.startswith("MOTOR_TEST|") or text.startswith("MOTOR_STOP|"):
            if active_tile_mission is not None:
                send_reply(radio, sender_mac, "MOTOR_TEST_ERR|?|PATH_BUSY")
                return last_done
            if text.startswith("MOTOR_TEST|"):
                robot_pose_valid = False
            handle_motor_test_message(radio, sender_mac, text)
            return last_done

        if text.startswith("PATH_CONFIG|"):
            if active_tile_mission is not None or active_motor_test is not None:
                send_reply(radio, sender_mac, "PATH_CONFIG_ERR|?|MOTION_BUSY")
                return last_done
            token = text.split("|", 2)[1] if len(text.split("|")) > 1 else "?"
            try:
                token, speed, track, duty, start_pose = parse_path_config(text)
                turn_rate = (2.0 * speed / track) * (180.0 / math.pi)
                if turn_rate > 720:
                    raise ValueError("PATH_TURN_RATE_OUT_OF_RANGE")
                DRIVE_SPEED_MM_S = speed
                PATH_TRACK_WIDTH_MM = track
                TURN_RATE_DEG_S = turn_rate
                PATH_DUTY_U16 = duty
                robot_pose = start_pose
                robot_pose_valid = True
                show_status("PATH CONFIGURED", "Speed %.0f mm/s" % speed,
                            "Pose %.1f,%.1f" % (start_pose[0], start_pose[1]))
                send_reply(radio, sender_mac, "PATH_CONFIGURED|%s|%.3f|%.3f|%d|%.2f" % (
                    token, DRIVE_SPEED_MM_S, TURN_RATE_DEG_S, PATH_DUTY_U16,
                    PATH_TRACK_WIDTH_MM,
                ))
            except Exception as error:
                reason = str(error).replace("|", "/").replace(" ", "_")
                send_reply(radio, sender_mac, "PATH_CONFIG_ERR|%s|%s" % (token, reason))
            return last_done

        if active_motor_test is not None:
            send_reply(radio, sender_mac, "ERR|MOTOR_TEST|BUSY")
            return last_done

        if text.startswith("TASK|"):
            fields = text.split("|")
            task_id = fields[1] if len(fields) > 1 else "?"
            send_reply(radio, sender_mac, "ERR|%s|PATH_SEGMENTS_REQUIRED" % task_id)
            return last_done

        if text.startswith("MISSION_START|"):
            mission = parse_mission_start(text)
            if active_motor_test is not None:
                send_reply(radio, sender_mac, "ERR|%s|0|MOTOR_TEST_BUSY" % mission["mission_id"])
                return last_done
            issue = path_calibration_error()
            if issue:
                send_reply(radio, sender_mac, "ERR|%s|0|%s" % (
                    mission["mission_id"], issue
                ))
                return last_done
            if active_path_job is not None:
                if (active_tile_mission is not None
                        and active_tile_mission["mission_id"] == mission["mission_id"]
                        and active_tile_mission["row"] == mission["row"]
                        and active_tile_mission["column"] == mission["column"]
                        and active_tile_mission["pattern"] == mission["pattern"]
                        and active_tile_mission["segment_count"] == mission["segment_count"]):
                    send_reply(radio, sender_mac, "MISSION_READY|%s|%d" % (
                        mission["mission_id"], mission["segment_count"]
                    ))
                    return last_done
                send_reply(radio, sender_mac, "ERR|%s|0|MISSION_BUSY" % mission["mission_id"])
                return last_done
            if active_tile_mission is not None:
                if (active_tile_mission["mission_id"] == mission["mission_id"]
                        and active_tile_mission["row"] == mission["row"]
                        and active_tile_mission["column"] == mission["column"]
                        and active_tile_mission["pattern"] == mission["pattern"]
                        and active_tile_mission["segment_count"] == mission["segment_count"]):
                    send_reply(radio, sender_mac, "MISSION_READY|%s|%d" % (
                        mission["mission_id"], mission["segment_count"]
                    ))
                else:
                    send_reply(radio, sender_mac, "ERR|%s|0|MISSION_BUSY" % mission["mission_id"])
                return last_done
            if (last_completed_tile is not None
                    and last_completed_tile[0] == mission["mission_id"]):
                send_reply(radio, sender_mac, "TILE_DONE|%s|%d|%d|%d" % last_completed_tile)
                return last_done
            mission["next_sequence"] = 0
            active_tile_mission = mission
            show_status("MISSION READY", "Tile %d,%d" % (mission["row"], mission["column"]),
                        "%d segments" % mission["segment_count"])
            send_reply(radio, sender_mac, "MISSION_READY|%s|%d" % (
                mission["mission_id"], mission["segment_count"]
            ))
            return last_done

        if text.startswith("SEG|"):
            segment = parse_segment(text)
            mission = active_tile_mission
            key = (segment["mission_id"], segment["sequence"])
            if mission is None or mission["mission_id"] != key[0]:
                if (last_completed_tile is not None
                        and last_completed_tile[0] == key[0]
                        and key[1] == last_completed_tile[3] - 1):
                    send_reply(radio, sender_mac, "DONE|%s|%d" % key)
                    send_reply(radio, sender_mac, "TILE_DONE|%s|%d|%d|%d" % last_completed_tile)
                    return last_done
                send_reply(radio, sender_mac, "ERR|%s|%d|NO_ACTIVE_MISSION" % key)
                return last_done
            if active_path_job is not None:
                if active_path_job["key"] == key:
                    send_reply(radio, sender_mac, "RECEIVED|%s|%d" % key)
                else:
                    send_reply(radio, sender_mac, "ERR|%s|%d|SEGMENT_BUSY" % key)
                return last_done
            if key[1] < mission["next_sequence"]:
                send_reply(radio, sender_mac, "DONE|%s|%d" % key)
                if key[1] == mission["segment_count"] - 1 and last_completed_tile:
                    send_reply(radio, sender_mac, "TILE_DONE|%s|%d|%d|%d" % last_completed_tile)
                return last_done
            if key[1] != mission["next_sequence"] or key[1] >= mission["segment_count"]:
                send_reply(radio, sender_mac, "ERR|%s|%d|SEQUENCE_MISMATCH" % key)
                return last_done
            steps = schedule_segment(segment)
            active_path_job = {
                "key": key, "segment": segment, "steps": steps,
                "step_index": 0, "peer_mac": sender_mac,
            }
            show_status("MOVING", "Segment %d/%d" % (
                key[1] + 1, mission["segment_count"]
            ), "Mission " + key[0])
            send_reply(radio, sender_mac, "RECEIVED|%s|%d" % key)
            start_path_step(active_path_job)
            return last_done

        if text.startswith("MOVE|"):
            segment = parse_move(text, robot_pose)
        else:
            segment = parse_segment(text)
        key = (segment["mission_id"], segment["sequence"])
        if key == last_done:
            send_reply(radio, sender_mac, "DONE|%s|%d" % key)
            return last_done

        send_reply(radio, sender_mac, "ERR|%s|%d|MISSION_START_REQUIRED" % key)
        return last_done
    except Exception as error:
        if active_path_job is not None:
            robot_pose_valid = False
        stop_motors()
        active_path_job = None
        active_tile_mission = None
        reason = str(error).replace("|", "/").replace(" ", "_")
        show_status("COMMAND ERROR", reason)
        fields = text.split("|")
        mission = fields[1] if len(fields) > 1 else "?"
        sequence = fields[2] if len(fields) > 2 else "?"
        send_reply(radio, sender_mac, "ERR|%s|%s|%s" % (mission, sequence, reason))
        return last_done


# Bring up Wi-Fi station mode and ESP-NOW on the shared radio channel.
try:
    network.WLAN(network.AP_IF).active(False)
except Exception:
    pass
sta = network.WLAN(network.STA_IF)
try:
    sta.active(False)
except Exception:
    pass
sta.active(True)
try:
    sta.disconnect()
except Exception:
    pass
sta.config(channel=WIFI_CHANNEL)

radio = espnow.ESPNow()
radio.active(True)
if main_peer_mac is not None:
    try:
        radio.add_peer(main_peer_mac, b"", WIFI_CHANNEL)
    except Exception as error:
        sys.stdout.write("ESPNOW_PEER_ERROR|%s\n" % str(error).replace("|", "/"))
last_done = None
displayed_obstacle_event_id = None
robot_pose = (START_X_FT, START_Y_FT, START_HEADING_DEGREES)
serial_poll = uselect.poll()
serial_poll.register(sys.stdin, uselect.POLLIN)

actual_channel = sta.config("channel")
robot_mac_text = format_mac(sta.config("mac"))
sys.stdout.write("ROBOT_READY|%s|%s|%s\n" % (
    str(actual_channel),
    robot_mac_text,
    format_mac(main_peer_mac),
))
if actual_channel != WIFI_CHANNEL:
    sys.stdout.write("WIFI_CHANNEL_ERROR|configured=%d|actual=%s\n" % (
        WIFI_CHANNEL, str(actual_channel)))
show_status("ROBOT READY", "CH%s PEER B8:F8:62" % str(actual_channel),
            "D7:84:CC")
if radio_pixel is not None:
    sys.stdout.write("NEOPIXEL_READY|GPIO33|POWER34\n")
    flash_radio_pixel((0, 255, 0), 400)
    sleep_ms(400)
    service_radio_pixel()

while True:
    loop_phase = "receive"
    try:
        # irecv(0) uses the reusable ESP-NOW receive buffer and returns
        # (None, None) immediately when no packet is ready.
        received = radio.irecv(0)
        if received and received[0] is not None and received[1] is not None:
            sender_mac, raw_payload = received
            if sender_mac != main_peer_mac:
                sys.stdout.write("RX_IGNORED|%s\n" % format_mac(sender_mac))
                flash_radio_pixel((255, 0, 0))
                show_status("RX REJECTED", "Got " + format_mac(sender_mac),
                            "Need B8:F8:62:D7:84:CC")
            else:
                obstacle.set_peer(sender_mac)
                if water_peer is None:
                    water_peer = sender_mac
                # MicroPython's bytes.decode() does not consistently support
                # CPython's ``errors=`` keyword. Keep this compatible with the
                # decode() call used by the command parser below.
                loop_phase = "decode"
                message = raw_payload.decode()
                sys.stdout.write("RX|%s|%s\n" % (format_mac(sender_mac), message))
                loop_phase = "parse-and-reply"
                last_done = handle_radio_message(
                    radio, main_peer_mac, raw_payload, None, last_done
                )

        try:
            service_water(radio)
            obstacle.service(radio)
            service_imu(radio)
            if obstacle.mode == obstacle.BLOCKED and obstacle.event_id is not None:
                if obstacle.event_id != displayed_obstacle_event_id:
                    show_status("OBSTACLE DETECTED", "Motors stopped")
                    displayed_obstacle_event_id = obstacle.event_id
            elif displayed_obstacle_event_id is not None:
                show_status("OBSTACLE CLEAR")
                displayed_obstacle_event_id = None
            service_safety_indicators()
            loop_phase = "motor-service"
            if not water.blocked() and not obstacle.blocked():
                service_motor_test(radio)
            service_path_execution(radio)
        except Exception as error:
            if active_path_job is not None:
                robot_pose_valid = False
            stop_motors()
            active_motor_test = None
            active_path_job = None
            active_tile_mission = None
            show_status("MOTION ERROR", str(error).replace("|", "/"))
            sys.stdout.write("MOTION_SERVICE_ERROR|%s\n" % str(error).replace("|", "/"))
        loop_phase = "usb-poll"
        if serial_poll.poll(0):
            command = sys.stdin.readline().strip()
            fields = command.split("|")
            if len(fields) == 2 and fields[0] == "PING" and fields[1]:
                sys.stdout.write("PONG|%s\n" % fields[1])
            elif len(fields) == 2 and fields[0] == "GET_MAC" and fields[1]:
                sys.stdout.write("MAC|%s|%s|%d\n" % (
                    fields[1], format_mac(sta.config("mac")), WIFI_CHANNEL))
                show_status("USB MAC", format_mac(sta.config("mac")))
    except Exception as error:
        # Keep a malformed packet or an unexpected runtime error from killing
        # the receiver before it can service the NeoPixel timeout.
        sys.stdout.write("LOOP_ERROR|%s|%s\n" % (
            loop_phase, str(error).replace("|", "/")
        ))
    finally:
        try:
            service_radio_pixel()
        except Exception as error:
            sys.stdout.write("NEOPIXEL_SERVICE_ERROR|%s\n" % (
                str(error).replace("|", "/")
            ))
        sleep_ms(10)
