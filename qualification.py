"""Bar02 depth -> PID force -> LUT -> continuous 400 Hz heave PWM.
Plus: ICM-45605 gyro yaw (PID + startup trim) + feedforward surge on the 4 corner T200s.
MISSION: dive -> wait -> surge -> turn 180 -> wait -> surge back -> stop."""
import math
import time
from machine import Pin, PWM, I2C

import bar02
from lut import PAIR_MIN_N, PAIR_MAX_N, PWM_NEUTRAL, finite, pair_force_to_pulse

Kp=400
Ki=0.0
Kd=200
DESIRED_DEPTH = -0.5  # Up-positive controller coordinate, in metres.
ENABLE_THRUSTERS = True
FORCE_DIRECTION = -1
BUOYANCY_COMP_N = 41.0
DENSITY_KG_M3 = 997.0
READ_PAUSE_MS = 200
PWM_FREQ_HZ = 400
ML_PIN, MR_PIN = 4, 6


# ---------------- DEPTH SENSOR PROTECTION (added) ----------------
MAX_DEPTH_RATE_MPS = 1.0     # real dives were ~0.35 m/s; sensor garbage jumps 0.5 m in 0.1 s
DEPTH_JUMP_MARGIN_M = 0.05   # + this, for sensor noise
FAIL_NEUTRAL_READS = 5       # 5 bad reads in a row (~1 s) -> heave thrusters neutral
REOPEN_EVERY_READS = 5       # while the sensor is dead, try to re-open it every 5 bad reads (~1 s)
READ_RETRIES = 1             # a failed read is retried this many times straight away (~25 ms each)
DEPTH_MEDIAN_N = 1           # 1 = OFF. 3 was tested: its delay made the depth loop swing (0.32-0.80 m)
# Bar02 bus: its own bus, I2C1 on GP26/GP27 (your original wiring). IMU is on I2C0 GP16/GP17.
BAR02_I2C_ID = 1
BAR02_SDA = 26
BAR02_SCL = 27
BAR02_I2C_FREQ_HZ = 50000

# ---------------- MISSION (change these) ----------------
DEPTH_OK_M = 0.10            # "reached depth" = within 10 cm of DESIRED_DEPTH
DIVE_TIMEOUT_S = 15.0        # if depth never reached, carry on after this anyway
WAIT_AT_DEPTH_S = 3.0        # 1. dive, then wait here (heading held)
SURGE_SPEED = 1.8            # m/s (drag model)
SURGE_S = 10.0               # 2. surge forward this long
TURN_DEG = 180.0             # 3. then turn this much (+ = right)
TURN_RATE_DPS = 30.0         # turn speed, deg/s (180 deg takes 6 s). Lower = slower turn
TURN_OK_DEG = 5.0            # "turn done" = within 5 deg
TURN_TIMEOUT_S = 10.0        # extra time allowed after the slow turn should have finished
WAIT_AFTER_TURN_S = 2.0      # 4. wait here after the turn
BACK_S = 1e9                 # 5. surge back FOREVER (Ctrl+C stops all thrusters)
DRAG_K = 15.21               # N/(m/s)^2 = 0.5 * 1000 * 0.8 * pi * 0.11^2
RAMP_S = 3.0                 # seconds to reach full surge (inside each surge leg)

# ---------------- YAW (added) ----------------
YAW_Kp = 50.0
YAW_Kd = 18.0
YAW_Ki = 15.0
YAW_I_LIMIT_NM = 10.0        # max torque the integral may add
YAW_I_BAND_DEG = 5.0         # integral only learns when within 5 deg (no wind-up during the turn)
GYRO_TRIM_S = 2.0            # AUV STILL this long after zeroing: measures today's gyro bias
GYRO_TRIM_MAX_DPS = 1.0      # real bias can be ~0.4 deg/s on a warm day; above 1.0 = something wrong
GYRO_STILL_SPREAD_DPS = 0.1  # 1st vs 2nd half of the 2 s differ by more than this = it was moving
YAW_TOLERANCE_DEG = 0.5      # inside +-0.5 deg: no P/D correction (integral still holds)
MAX_TORQUE_NM = 52.0
YAW_MIN_TORQUE_NM = 0.3      # smaller torque -> corners OFF (no 1468/1532 buzzing)
YAW_DIRECTION = 1            # pool-checked 16 Dec
IMU_SDA, IMU_SCL = 16, 17
BIAS_Z_DPS = -0.12518310            # measured
RESIDUAL_DRIFT_DPS = -0.1706 / 60.0 # measured

# ---------------- CORNER THRUSTERS (added) ----------------
ENABLE_CORNERS = True
CORNER_PINS = (3, 2, 8, 7)   # T1 FR, T2 FL, T3 RR, T4 RL
CORNER_DIR = (-1, -1, 1, 1)  # pool-checked 16 Dec: fronts forward BELOW 1500, rears ABOVE 1500
CORNER_PWM_FREQ_HZ = 400     # GP6 (heave) and GP7 share a PWM slice
YAW_ARM_M = 0.391            # (0.2525 + 0.300) / sqrt(2)
FORCE_LIMIT_N = 43.5         # T200 table at 1850 us
PWM_MIN, PWM_MAX = 1150, 1850
DEADBAND_N = 0.04 * 9.80665
LOOP_MS = 10                 # gyro 100 Hz; depth every READ_PAUSE_MS; yaw/surge every 50 ms
CONTROL_EVERY = 5


class DepthController:
    def __init__(self):
        self.previous_depth = None
        self.integral_n = 0.0

    def update(self, depth, dt):
        velocity = 0.0
        if self.previous_depth is not None:
            velocity = (depth - self.previous_depth) / dt
        self.previous_depth = depth
        error = DESIRED_DEPTH - depth
        base_force = Kp * error - Kd * velocity - BUOYANCY_COMP_N
        candidate = self.integral_n + Ki * error * dt
        force = base_force + candidate
        # Integrate only when doing so does not drive further into LUT saturation.
        if ((force > PAIR_MAX_N and error > 0) or
                (force < PAIR_MIN_N and error < 0)):
            force = base_force + self.integral_n
        else:
            self.integral_n = candidate
        mr_command = pair_force_to_pulse(force, FORCE_DIRECTION, deadband_kgf=0.0)
        return mr_command, error, force


class HeaveOutput:
    def __init__(self):
        self.ml = self.mr = None
        try:
            self.ml = PWM(Pin(ML_PIN), freq=PWM_FREQ_HZ, duty_ns=1500000)
            self.mr = PWM(Pin(MR_PIN), freq=PWM_FREQ_HZ, duty_ns=1500000)
        except BaseException:
            self.stop()
            raise

    def write(self, mr_command):
        mr_sent = mr_command if ENABLE_THRUSTERS else PWM_NEUTRAL
        ml_sent = 2 * PWM_NEUTRAL - mr_sent
        self.ml.duty_ns(ml_sent * 1000)
        self.mr.duty_ns(mr_sent * 1000)
        return ml_sent, mr_sent

    def stop(self):
        try:
            if self.ml is not None:
                self.ml.duty_ns(1500000)
        finally:
            if self.mr is not None:
                self.mr.duty_ns(1500000)


# ---------------- T200 table for the corners (your LUT) ----------------
T200_KGF = [-4.07, -4.05, -4.02, -3.96, -3.9, -3.87, -3.82, -3.8, -3.75, -3.71, -3.66, -3.59, -3.52, -3.45, -3.4, -3.31, -3.25, -3.2, -3.11, -3.04, -2.99, -2.94, -2.86, -2.82, -2.77, -2.71, -2.66, -2.58, -2.55, -2.51, -2.45, -2.38, -2.35, -2.28, -2.24, -2.2, -2.12, -2.08, -2.02, -1.98, -1.94, -1.86, -1.81, -1.76, -1.7, -1.67, -1.61, -1.56, -1.51, -1.49, -1.44, -1.4, -1.35, -1.3, -1.26, -1.2, -1.16, -1.12, -1.1, -1.05, -1.02, -0.98, -0.94, -0.9, -0.87, -0.82, -0.78, -0.74, -0.72, -0.68, -0.65, -0.62, -0.58, -0.54, -0.51, -0.48, -0.44, -0.42, -0.39, -0.35, -0.32, -0.29, -0.26, -0.24, -0.21, -0.18, -0.15, -0.13, -0.1, -0.09, -0.07, -0.05, -0.04, 0.0, 0.04, 0.05, 0.08, 0.1, 0.13, 0.15, 0.18, 0.22, 0.25, 0.29, 0.32, 0.36, 0.4, 0.44, 0.47, 0.51, 0.56, 0.6, 0.64, 0.68, 0.72, 0.78, 0.82, 0.87, 0.91, 0.95, 0.99, 1.03, 1.1, 1.14, 1.18, 1.24, 1.28, 1.33, 1.39, 1.44, 1.48, 1.54, 1.59, 1.65, 1.69, 1.76, 1.82, 1.88, 1.93, 1.99, 2.05, 2.12, 2.18, 2.22, 2.28, 2.38, 2.43, 2.52, 2.58, 2.65, 2.73, 2.76, 2.84, 2.89, 2.98, 3.05, 3.11, 3.17, 3.22, 3.3, 3.37, 3.42, 3.51, 3.61, 3.68, 3.74, 3.82, 3.89, 3.96, 4.06, 4.15, 4.25, 4.3, 4.38, 4.51, 4.53, 4.65, 4.71, 4.79, 4.84, 4.93, 5.01, 5.08, 5.14, 5.18, 5.22, 5.25]
T200_PWM = [1100, 1104, 1108, 1112, 1116, 1120, 1124, 1128, 1132, 1136, 1140, 1144, 1148, 1152, 1156, 1160, 1164, 1168, 1172, 1176, 1180, 1184, 1188, 1192, 1196, 1200, 1204, 1208, 1212, 1216, 1220, 1224, 1228, 1232, 1236, 1240, 1244, 1248, 1252, 1256, 1260, 1264, 1268, 1272, 1276, 1280, 1284, 1288, 1292, 1296, 1300, 1304, 1308, 1312, 1316, 1320, 1324, 1328, 1332, 1336, 1340, 1344, 1348, 1352, 1356, 1360, 1364, 1368, 1372, 1376, 1380, 1384, 1388, 1392, 1396, 1400, 1404, 1408, 1412, 1416, 1420, 1424, 1428, 1432, 1436, 1440, 1444, 1448, 1452, 1456, 1460, 1464, 1468, 1472, 1532, 1536, 1540, 1544, 1548, 1552, 1556, 1560, 1564, 1568, 1572, 1576, 1580, 1584, 1588, 1592, 1596, 1600, 1604, 1608, 1612, 1616, 1620, 1624, 1628, 1632, 1636, 1640, 1644, 1648, 1652, 1656, 1660, 1664, 1668, 1672, 1676, 1680, 1684, 1688, 1692, 1696, 1700, 1704, 1708, 1712, 1716, 1720, 1724, 1728, 1732, 1736, 1740, 1744, 1748, 1752, 1756, 1760, 1764, 1768, 1772, 1776, 1780, 1784, 1788, 1792, 1796, 1800, 1804, 1808, 1812, 1816, 1820, 1824, 1828, 1832, 1836, 1840, 1844, 1848, 1852, 1856, 1860, 1864, 1868, 1872, 1876, 1880, 1884, 1888, 1892, 1896, 1900]

def interp(x, xs, ys):
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    i = 1
    while xs[i] < x:
        i += 1
    t = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
    return ys[i - 1] + t * (ys[i] - ys[i - 1])


T200_N = [k * 9.80665 for k in T200_KGF]


def force_to_pulse(force_n):
    """Newtons for ONE thruster -> PWM us (your T200 table)."""
    force_n = max(-FORCE_LIMIT_N, min(FORCE_LIMIT_N, force_n))
    if abs(force_n) < 0.02:
        return 1500
    if abs(force_n) < DEADBAND_N:              # smallest force that really spins
        force_n = DEADBAND_N if force_n > 0 else -DEADBAND_N
    pulse = int(interp(force_n, T200_N, T200_PWM) + 0.5)
    return max(PWM_MIN, min(PWM_MAX, pulse))


class Gyro:
    """ICM-45605 Z gyro -> relative yaw (rad) and yaw rate (rad/s)."""
    def __init__(self):
        self.i2c = I2C(0, sda=Pin(IMU_SDA), scl=Pin(IMU_SCL), freq=50000, timeout=50000)   # same speed as bar02.py
        if 0x69 not in self.i2c.scan():
            raise OSError("ICM-45605 not found on SDA GP%d / SCL GP%d" % (IMU_SDA, IMU_SCL))
        if self.i2c.readfrom_mem(0x69, 0x72, 1)[0] != 0xE5:
            raise OSError("wrong WHO_AM_I")
        self.i2c.writeto_mem(0x69, 0x10, b"\x0c")
        self.i2c.writeto_mem(0x69, 0x1C, b"\x19")
        time.sleep_ms(200)
        self.buf = bytearray(6)
        self.yaw = 0.0
        self.rate = 0.0
        self.trim_dps = 0.0

    def _dps(self):
        self.i2c.readfrom_mem_into(0x69, 0x06, self.buf)
        raw = self.buf[4] | (self.buf[5] << 8)
        if raw >= 32768:
            raw -= 65536
        return raw * 2000 / 32768 - BIAS_Z_DPS - RESIDUAL_DRIFT_DPS

    def calibrate(self, seconds):
        """AUV must be still. Averages the gyro to remove today's leftover bias.
        Returns (trim_dps, spread_dps). Spread = how much the rate wandered -> big = it was moving."""
        vals = []
        end = time.ticks_add(time.ticks_ms(), int(seconds * 1000))
        while time.ticks_diff(end, time.ticks_ms()) > 0:
            vals.append(self._dps())
            time.sleep_ms(10)
        if not vals:
            return 0.0, 0.0
        half = len(vals) // 2
        first = sum(vals[:half]) / max(1, half)
        second = sum(vals[half:]) / max(1, len(vals) - half)
        self.trim_dps = sum(vals) / len(vals)
        self.yaw = 0.0
        self.rate = 0.0
        return self.trim_dps, abs(first - second)

    def read(self, dt):
        dps = self._dps() - self.trim_dps
        r = YAW_DIRECTION * math.radians(dps)
        self.yaw = wrap(self.yaw + r * dt)
        self.rate += 0.25 * (r - self.rate)
        return self.yaw, self.rate


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class YawController:
    def __init__(self):
        self.integral = 0.0              # N.m contributed by Ki

    def update(self, target_deg, yaw, rate, dt):
        error = wrap(math.radians(target_deg) - yaw)
        if abs(error) < math.radians(YAW_I_BAND_DEG):
            self.integral += YAW_Ki * error * dt
        self.integral = max(-YAW_I_LIMIT_NM, min(YAW_I_LIMIT_NM, self.integral))
        if abs(error) < math.radians(YAW_TOLERANCE_DEG):
            torque = self.integral          # close enough: only hold the learned trim
        else:
            torque = YAW_Kp * error - YAW_Kd * rate + self.integral
        torque = max(-MAX_TORQUE_NM, min(MAX_TORQUE_NM, torque))
        return torque, error


class CornerOutput:
    """4 corner T200s at 45 deg. Fx = forward N, Nz = yaw torque N.m (+ = nose right)."""
    def __init__(self):
        self.pwm = []
        try:
            for p in CORNER_PINS:
                self.pwm.append(PWM(Pin(p), freq=CORNER_PWM_FREQ_HZ, duty_ns=1500000))
        except BaseException:
            self.stop()
            raise

    def write(self, fx, nz):
        surge_each = fx / (4 * 0.7071)               # only cos45 of each push is forward
        yaw_each = nz / (4 * YAW_ARM_M)              # 0.391 m lever arm
        # T1 FR, T2 FL, T3 RR, T4 RL : left side (T2, T4) pushes more to turn nose right
        forces = [surge_each - yaw_each, surge_each + yaw_each,
                  surge_each - yaw_each, surge_each + yaw_each]
        sent = []
        for i in range(4):
            if not ENABLE_CORNERS:
                us = PWM_NEUTRAL
            elif CORNER_DIR[i] > 0:
                us = force_to_pulse(forces[i])
            else:
                us = 3000 - force_to_pulse(forces[i])   # mirrored about 1500, like ML = 3000 - MR
            self.pwm[i].duty_ns(us * 1000)
            sent.append(us)
        return sent

    def stop(self):
        for p in self.pwm:
            p.duty_ns(1500000)


def run(sample_period_ms=READ_PAUSE_MS):
    if sample_period_ms <= 0:
        raise ValueError("Read pause must be positive")
    controller = DepthController()
    output = HeaveOutput()
    corners = CornerOutput()
    last_good = None
    ml_sent = mr_sent = PWM_NEUTRAL
    depth = float("nan")
    force = 0.0
    last_valid_depth = None
    recent = []                  # last good depth readings, for the median
    last_valid_ms = 0
    bad_reads = 0
    depth_every = max(1, sample_period_ms // LOOP_MS)

    try:
        print("Hold the sensing face at the water surface to zero.")
        time.sleep_ms(3000)
        bar02.I2C_ID, bar02.SDA_PIN, bar02.SCL_PIN = BAR02_I2C_ID, BAR02_SDA, BAR02_SCL
        bar02.I2C_FREQ_HZ = BAR02_I2C_FREQ_HZ
        print("Bar02 on I2C%d SDA GP%d SCL GP%d at %d Hz" % (BAR02_I2C_ID, BAR02_SDA, BAR02_SCL, BAR02_I2C_FREQ_HZ))
        sensor, surface_pressure = bar02.wait_for_surface()
        gyro = Gyro()
        for attempt in range(3):
            print("Keep the AUV STILL: measuring gyro bias for %.0f s..." % GYRO_TRIM_S)
            trim, spread = gyro.calibrate(GYRO_TRIM_S)
            if abs(trim) <= GYRO_TRIM_MAX_DPS and spread <= GYRO_STILL_SPREAD_DPS:
                break
            print("Trim %.3f deg/s, spread %.3f deg/s -> the AUV was moving. Hold it still, retrying..." % (trim, spread))
        else:
            gyro.trim_dps = 0.0
            trim = 0.0
            print("Could not get a still reading: using trim 0 (stored calibration only).")
        print("Gyro trim = %.4f deg/s. Heading set to 0 = the way the AUV points now." % trim)
        yaw_ctl = YawController()
        phase = "DIVE"
        phase_t0 = 0.0
        target_yaw = 0.0
        print("PHASE DIVE: going to %.2f m" % -DESIRED_DEPTH)
        start = time.ticks_ms()
        last = time.ticks_us()
        n = 0

        while True:
            t = time.ticks_diff(time.ticks_ms(), start) / 1000
            n += 1
            now_us = time.ticks_us()
            dt_gyro = time.ticks_diff(now_us, last) / 1e6
            last = now_us

            # ---------- DEPTH: your loop body, every READ_PAUSE_MS ----------
            # + protection 1: reject impossible jumps (bad readings from I2C noise)
            # + protection 2: heave NEUTRAL after FAIL_NEUTRAL_READS bad reads in a row
            if n % depth_every == 0:
                try:
                    pressure = None
                    for attempt in range(READ_RETRIES + 1):       # retry a failed read straight away
                        try:
                            if sensor.read() is not True:
                                raise OSError("No fresh sensor sample")
                            pressure = sensor.get_pressure()
                            if pressure is None or not finite(pressure):
                                raise OSError("No valid pressure value")
                            break
                        except (OSError, TypeError, ValueError):
                            pressure = None
                            if attempt == READ_RETRIES:
                                raise
                    new_depth = bar02.depth_m(pressure, surface_pressure, DENSITY_KG_M3)
                    now_ms = time.ticks_ms()
                    if last_valid_depth is not None:
                        gap_s = time.ticks_diff(now_ms, last_valid_ms) / 1000
                        allowed = MAX_DEPTH_RATE_MPS * gap_s + DEPTH_JUMP_MARGIN_M
                        if abs(new_depth - last_valid_depth) > allowed:
                            raise ValueError("Rejected jump %.3f -> %.3f m" % (last_valid_depth, new_depth))
                except (OSError, TypeError, ValueError) as exc:
                    # Hardware PWM continues sending the last command.
                    last_good = None
                    controller.previous_depth = None
                    bad_reads += 1
                    if bad_reads >= FAIL_NEUTRAL_READS:
                        output.stop()
                        ml_sent = mr_sent = PWM_NEUTRAL
                        last_valid_depth = None      # re-lock on the next readable value
                        recent = []
                        if bad_reads % REOPEN_EVERY_READS == 0:
                            try:
                                sensor = bar02.open_sensor()   # fresh bus + sensor reset (your bar02 code)
                                print("Bar02 re-opened after %d failed reads" % bad_reads)
                            except (OSError, TypeError, ValueError) as reopen_exc:
                                print("Bar02 re-open failed | %r" % reopen_exc)
                        print("No fresh depth x%d | HEAVE NEUTRAL | %r" % (bad_reads, exc))
                    else:
                        print("No fresh depth | Holding ML=%d MR=%d us | %r" %
                              (ml_sent, mr_sent, exc))
                else:
                    bad_reads = 0
                    last_valid_depth, last_valid_ms = new_depth, now_ms
                    recent.append(new_depth)
                    if len(recent) > DEPTH_MEDIAN_N:
                        recent.pop(0)
                    depth = sorted(recent)[len(recent) // 2]     # median of the last good readings
                    now = now_ms
                    dt = sample_period_ms / 1000
                    if last_good is not None:
                        dt = max(1, time.ticks_diff(now, last_good)) / 1000
                    mr_command, _, force = controller.update(-depth, dt)
                    ml_sent, mr_sent = output.write(mr_command)
                    last_good = now

            # ---------- MISSION: YAW + SURGE ----------
            try:
                yaw, rate = gyro.read(dt_gyro)
            except OSError as exc:
                corners.stop()
                print("IMU read failed | corner thrusters neutral | %r" % exc)
            else:
                if n % CONTROL_EVERY == 0:
                    pt = t - phase_t0                    # time in this phase
                    nxt = None
                    surge_f = 0.0
                    if phase == "DIVE":
                        if (depth == depth and abs(depth + DESIRED_DEPTH) < DEPTH_OK_M) or pt > DIVE_TIMEOUT_S:
                            nxt = "WAIT"
                    elif phase == "WAIT":
                        if pt > WAIT_AT_DEPTH_S:
                            nxt = "SURGE"
                    elif phase == "SURGE":
                        surge_f = DRAG_K * (SURGE_SPEED * min(1.0, pt / RAMP_S)) ** 2
                        if pt > SURGE_S:
                            nxt = "TURN"
                    elif phase == "TURN":
                        turn_time = abs(TURN_DEG) / TURN_RATE_DPS
                        step = min(abs(TURN_DEG), TURN_RATE_DPS * pt)          # target moves slowly
                        target_yaw = turn_start + (step if TURN_DEG >= 0 else -step)
                        yaw_ctl.integral = 0.0                                 # no wind-up while turning
                        if (pt >= turn_time and abs(math.degrees(wrap(math.radians(target_yaw) - yaw))) < TURN_OK_DEG) \
                                or pt > turn_time + TURN_TIMEOUT_S:
                            nxt = "WAIT2"
                    elif phase == "WAIT2":
                        if pt > WAIT_AFTER_TURN_S:
                            nxt = "BACK"
                    elif phase == "BACK":
                        surge_f = DRAG_K * (SURGE_SPEED * min(1.0, pt / RAMP_S)) ** 2
                        if pt > BACK_S:
                            print("MISSION DONE")
                            break
                    if nxt is not None:
                        phase, phase_t0 = nxt, t
                        yaw_ctl.integral = 0.0           # fresh start for each leg
                        if nxt == "TURN":
                            turn_start = target_yaw
                            surge_f = 0.0
                        print("PHASE %s at t=%.1f s (target yaw %.1f deg)" % (nxt, t, target_yaw))
                    if phase == "DIVE":
                        torque = 0.0                     # diving: corners off (like before)
                    else:
                        torque, _ = yaw_ctl.update(target_yaw, yaw, rate, CONTROL_EVERY * LOOP_MS / 1000)
                    if abs(torque) < YAW_MIN_TORQUE_NM:
                        torque = 0.0
                    sent = corners.write(surge_f, torque)
                    print("%s t=%.1f | Depth=%.3f m down | Heave F=%.2f N | ML=%d MR=%d us | "
                          "Yaw=%.1f deg | Yaw Tq=%.2f N.m | Surge F=%.2f N | T1=%d T2=%d T3=%d T4=%d us" %
                          (phase, t, depth, force, ml_sent, mr_sent, math.degrees(yaw), torque,
                           surge_f, sent[0], sent[1], sent[2], sent[3]))

            time.sleep_ms(LOOP_MS)
    except KeyboardInterrupt:
        pass
    finally:
        output.stop()
        corners.stop()
        print("Stopped: all six thrusters 1500 us")


if __name__ == "__main__":
    run()
