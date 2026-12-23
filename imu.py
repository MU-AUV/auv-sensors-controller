"""IMU (ICM-45605) + depth (Bar02) together, with everything we found:
stored bias + residual drift, 2 s startup trim (today's bias, retries if it moved),
IMU on I2C0 GP16/17, Bar02 on its own I2C1 GP26/27, both 50 kHz, read retry, auto re-open.
Run it, keep it still at the surface while it zeros, then move it around.
Every 5 s it prints how many reads worked / failed for each sensor -> use it for the noise tests.
Ctrl+C to stop. Needs nothing else on the Pico."""
import math
import time
from machine import I2C, Pin

# ---------------- BUSES (change to match your wiring) ----------------
IMU_I2C_ID, IMU_SDA, IMU_SCL = 0, 16, 17
I2C_ID, SDA_PIN, SCL_PIN = 1, 26, 27       # Bar02 on its own bus (your original wiring)
I2C_FREQ_HZ = 50000                        # both sensors use this speed
I2C_TIMEOUT_US = 50000

# ---------------- IMU ----------------
IMU_ADDR = 0x69
BIAS_Z_DPS = -0.12518310            # measured
RESIDUAL_DRIFT_DPS = -0.1706 / 60.0 # measured

# ---------------- depth ----------------
DENSITY_KG_M3 = 997.0
GYRO_TRIM_S = 2.0                   # still-calibration at start (removes today's bias)
GYRO_TRIM_MAX_DPS = 1.0             # bigger than this = something is wrong
GYRO_STILL_SPREAD_DPS = 0.1         # 1st vs 2nd half differ more than this = it was moving
READ_RETRIES = 1                    # failed Bar02 read is retried straight away
PRINT_MS = 200                      # one line every 200 ms (same rate as the depth controller)
STATS_EVERY_S = 5.0


# ======================================================================
# Bar02 driver (your bar02.py, unchanged except the bus settings above)
# ======================================================================
MS5837_ADDR = 0x76
MODEL_02BA = 0
CMD_RESET = 0x1E
CMD_ADC_READ = 0x00
CMD_PROM_READ = 0xA0
OSR_4096 = 4
CMD_CONVERT_D1 = 0x40 + 2 * OSR_4096
CMD_CONVERT_D2 = 0x50 + 2 * OSR_4096
CONVERSION_DELAY_MS = 11
DRIVER_ID = "Bar02 Pico"
G = 9.80665
I2C_TIMEOUT_US = 50000


def _crc4(coefficients):
    words = coefficients[:] + [0]
    words[0] &= 0x0FFF
    rem = 0
    for i in range(16):
        word = words[i >> 1]
        rem ^= (word & 0xFF) if i & 1 else (word >> 8)
        for _ in range(8):
            if rem & 0x8000:
                rem = ((rem << 1) ^ 0x3000) & 0xFFFF
            else:
                rem = (rem << 1) & 0xFFFF
    return rem >> 12


class MS5837:
    def __init__(self, i2c):
        self.i2c = i2c
        self.backend = type(i2c).__name__
        self.address = MS5837_ADDR
        self.C = [0] * 7
        self.model = None
        self.model_name = "Unknown MS5837"
        self.D1 = self.D2 = 0
        self._pressure_mbar = self._temperature_c = None
        self.stage = "not initialized"

    def _write(self, command):
        if self.i2c.writeto(self.address, bytes([command])) != 1:
            raise OSError("Short I2C write for command 0x%02X" % command)

    def _command_read(self, command, count):
        # Send the command with a STOP before opening the read transaction.
        self._write(command)
        data = self.i2c.readfrom(self.address, count)
        if len(data) != count:
            raise OSError("Short I2C read for command 0x%02X" % command)
        return data

    def reset(self):
        self.model = None
        self.model_name = "Unknown MS5837"
        self._pressure_mbar = self._temperature_c = None
        self.D1 = self.D2 = 0
        self.stage = "reset"
        self._write(CMD_RESET)
        time.sleep_ms(10)

    def read_prom(self):
        self.model = None
        self.model_name = "Unknown MS5837"
        self.C = [0] * 7
        self._pressure_mbar = self._temperature_c = None
        coefficients = []
        for i in range(7):
            self.stage = "PROM word %d" % i
            data = self._command_read(CMD_PROM_READ + 2*i, 2)
            coefficients.append((data[0] << 8) | data[1])
        self.stage = "PROM validation"
        if not any(coefficients[1:]) or _crc4(coefficients) != coefficients[0] >> 12:
            raise OSError("MS5837 PROM CRC failed or calibration was empty")
        # The installed sensor is explicitly an MS5837-02BA.
        self.model = MODEL_02BA
        self.model_name = "MS5837-02BA (Bar02)"
        self.C = coefficients
        self.stage = "ready"
        return coefficients

    def initialize(self):
        self.reset()
        self.read_prom()
        return True

    def _convert(self, command, name):
        self.stage = name + " conversion command"
        self._write(command)
        time.sleep_ms(CONVERSION_DELAY_MS)
        self.stage = name + " ADC data"
        raw = self._command_read(CMD_ADC_READ, 3)
        value = (raw[0] << 16) | (raw[1] << 8) | raw[2]
        if value == 0 or value == 0xFFFFFF:
            raise OSError("%s invalid raw ADC value 0x%06X" % (name, value))
        return value

    def _calculate(self):
        c = self.C
        dt = self.D2 - 256*c[5]
        temp = 2000 + dt*c[6]/8388608
        t2 = (temp - 2000)**2
        dt2 = dt*dt
        ti = off2 = sens2 = 0
        sens = 65536*c[1] + c[3]*dt/128
        off = 131072*c[2] + c[4]*dt/64
        if temp < 2000:
            ti = 11*dt2/34359738368
            off2 = 31*t2/8
            sens2 = 63*t2/32
        # MS5837-02BA compensated pressure, converted directly to mbar.
        pressure = (self.D1*(sens - sens2)/2097152 - (off - off2))/3276800
        temperature = (temp - ti)/100
        if not 0 < pressure <= 2200:
            raise OSError("Invalid MS5837 pressure: %.1f mbar" % pressure)
        if not -20 <= temperature <= 85:
            raise OSError("Invalid MS5837 temperature: %.1f C" % temperature)
        self._pressure_mbar, self._temperature_c = pressure, temperature

    def read(self):
        self._pressure_mbar = self._temperature_c = None
        if self.model is None:
            raise OSError("MS5837 has not been initialized")
        # One fresh D1/D2 pair per call. The caller decides when to retry.
        self.D1 = self._convert(CMD_CONVERT_D1, "D1 pressure")
        self.D2 = self._convert(CMD_CONVERT_D2, "D2 temperature")
        self.stage = "pressure compensation"
        self._calculate()
        self.stage = "ready"
        return True

    def get_pressure(self):
        return self._pressure_mbar

    def get_temperature(self):
        return self._temperature_c


MS5837_02BA = MS5837
Bar02 = MS5837


def open_sensor():
    from machine import I2C, Pin, SoftI2C

    failures = []
    for backend, factory, args in (
        ("I2C1", I2C, (I2C_ID,)),
        ("SoftI2C", SoftI2C, ()),
    ):
        sensor = None
        try:
            bus = factory(*args, sda=Pin(SDA_PIN), scl=Pin(SCL_PIN),
                          freq=I2C_FREQ_HZ, timeout=I2C_TIMEOUT_US)
            sensor = MS5837(bus)
            sensor.backend = backend
            sensor.initialize()
            sensor.read()  # Check the ADC as well as the reset and PROM.
        except (OSError, TypeError) as exc:
            stage = sensor.stage if sensor is not None else "bus setup"
            failures.append("%s %s: %r" % (backend, stage, exc))
        else:
            return sensor
    raise OSError(" | ".join(failures))


def zero_surface(sensor, samples=20):
    if samples < 3:
        raise ValueError("At least 3 surface samples required")
    total, low, high, good = 0.0, 32000.0, 0.0, 0
    deadline = time.ticks_add(time.ticks_ms(), 5000)
    last_error = ""
    while good < samples and time.ticks_diff(deadline, time.ticks_ms()) > 0:
        try:
            sensor.read()
        except OSError as exc:
            last_error = "%s: %r" % (sensor.stage, exc)
            time.sleep_ms(50)
            continue
        p = sensor.get_pressure()
        total += p
        low, high = min(low, p), max(high, p)
        good += 1
    if good < samples:
        raise OSError("Surface zero got %d/%d valid samples. %s" %
                      (good, samples, last_error))
    pressure = total/good
    if not 500 <= pressure <= 1150:
        raise ValueError("Implausible surface pressure %.2f mbar" % pressure)
    if high-low > 3.0:
        raise ValueError("Surface zero unstable: %.2f mbar spread" % (high-low))
    return pressure


def wait_for_surface():
    while True:
        try:
            sensor = open_sensor()
            surface = zero_surface(sensor)
        except (OSError, ValueError) as exc:
            print("Waiting for valid surface zero:", repr(exc))
            time.sleep_ms(500)
        else:
            print(DRIVER_ID, "|", sensor.backend, "|", sensor.model_name,
                  "| C1:", sensor.C[1])
            print("Surface pressure %.2f mbar" % surface)
            return sensor, surface


def depth_m(pressure, surface, density=997.0):
    return (pressure - surface)*100/(density*G)


# ======================================================================
# IMU
# ======================================================================
class IMU:
    def __init__(self):
        self.i2c = I2C(IMU_I2C_ID, sda=Pin(IMU_SDA), scl=Pin(IMU_SCL),
                       freq=I2C_FREQ_HZ, timeout=I2C_TIMEOUT_US)
        if IMU_ADDR not in self.i2c.scan():
            raise OSError("No ICM-45605 at 0x69 on SDA GP%d / SCL GP%d" % (IMU_SDA, IMU_SCL))
        if self.i2c.readfrom_mem(IMU_ADDR, 0x72, 1)[0] != 0xE5:
            raise OSError("Wrong WHO_AM_I (not ICM-45605)")
        self.i2c.writeto_mem(IMU_ADDR, 0x10, b"\x0c")   # gyro on (same as before)
        self.i2c.writeto_mem(IMU_ADDR, 0x1C, b"\x19")   # gyro +-2000 dps
        time.sleep_ms(200)
        self.buf = bytearray(6)
        self.yaw = 0.0
        self.trim = 0.0

    def _dps(self):
        self.i2c.readfrom_mem_into(IMU_ADDR, 0x06, self.buf)
        raw = self.buf[4] | (self.buf[5] << 8)
        if raw >= 32768:
            raw -= 65536
        return raw * 2000 / 32768 - BIAS_Z_DPS - RESIDUAL_DRIFT_DPS

    def calibrate(self, seconds):
        """Keep it STILL. Measures today's leftover bias."""
        vals = []
        end = time.ticks_add(time.ticks_ms(), int(seconds * 1000))
        while time.ticks_diff(end, time.ticks_ms()) > 0:
            vals.append(self._dps())
            time.sleep_ms(10)
        half = len(vals) // 2
        spread = abs(sum(vals[:half]) / half - sum(vals[half:]) / (len(vals) - half))
        self.trim = sum(vals) / len(vals)
        self.yaw = 0.0
        return self.trim, spread

    def read(self, dt):
        """Return (yaw_deg, rate_dps)."""
        rate = self._dps() - self.trim
        self.yaw = (self.yaw + rate * dt + 180) % 360 - 180
        return self.yaw, rate


# ======================================================================
def run():
    print("IMU  on I2C%d SDA GP%d SCL GP%d" % (IMU_I2C_ID, IMU_SDA, IMU_SCL))
    print("Bar02 on I2C%d SDA GP%d SCL GP%d at %d Hz" % (I2C_ID, SDA_PIN, SCL_PIN, I2C_FREQ_HZ))
    print("Hold the sensing face at the water surface to zero.")
    time.sleep_ms(3000)
    sensor, surface = wait_for_surface()
    imu = IMU()
    for attempt in range(3):
        print("Keep it STILL: measuring today's gyro bias for %.0f s..." % GYRO_TRIM_S)
        trim, spread = imu.calibrate(GYRO_TRIM_S)
        if abs(trim) <= GYRO_TRIM_MAX_DPS and spread <= GYRO_STILL_SPREAD_DPS:
            break
        print("Trim %.3f deg/s, spread %.3f deg/s -> it was moving. Hold it still, retrying..." % (trim, spread))
    else:
        imu.trim = 0.0
        print("Could not get a still reading: using stored calibration only (trim 0).")
    print("Gyro trim = %.3f deg/s. Heading = 0 = the way it points now." % imu.trim)
    print("IMU found. Turn nose RIGHT: yaw must go UP. Ctrl+C stops.")

    imu_ok = imu_bad = bar_ok = bar_bad = 0
    errors = {}
    last = time.ticks_us()
    t_stats = time.ticks_ms()
    try:
        while True:
            now = time.ticks_us()
            dt = time.ticks_diff(now, last) / 1e6
            last = now

            try:
                yaw, rate = imu.read(dt)
                imu_ok += 1
                y = "Yaw=%7.1f deg | Rate=%6.1f deg/s" % (yaw, rate)
            except OSError as exc:
                imu_bad += 1
                y = "IMU ERROR %r" % exc

            try:
                if sensor is None:
                    sensor = open_sensor()          # re-open after a failure
                for attempt in range(READ_RETRIES + 1):
                    try:
                        sensor.read()
                        break
                    except OSError:
                        if attempt == READ_RETRIES:
                            raise
                p = sensor.get_pressure()
                bar_ok += 1
                d = "Depth=%6.3f m | %8.2f mbar | %5.2f C" % (depth_m(p, surface, DENSITY_KG_M3), p, sensor.get_temperature())
            except (OSError, ValueError) as exc:
                bar_bad += 1
                key = str(exc)[:40]
                errors[key] = errors.get(key, 0) + 1
                d = "DEPTH ERROR %r" % exc
                sensor = None

            print(d, "|", y)

            if time.ticks_diff(time.ticks_ms(), t_stats) >= STATS_EVERY_S * 1000:
                t_stats = time.ticks_ms()
                print("---- last %.0f s: IMU ok %d / failed %d | Bar02 ok %d / failed %d (%.0f%% failed)" % (
                      STATS_EVERY_S, imu_ok, imu_bad, bar_ok, bar_bad,
                      100.0 * bar_bad / max(1, bar_ok + bar_bad)))
                for k in errors:
                    print("     %3d x %s" % (errors[k], k))
                imu_ok = imu_bad = bar_ok = bar_bad = 0
                errors = {}
            time.sleep_ms(PRINT_MS)
    except KeyboardInterrupt:
        print("Stopped")


if __name__ == "__main__":
    run()