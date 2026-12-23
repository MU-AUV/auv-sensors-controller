"""MicroPython driver for Blue Robotics Bar02 (MS5837-02BA) pressure sensor.

Commands and compensation follow Blue Robotics' MS5837 drivers:
https://github.com/bluerobotics/BlueRobotics_MS5837_Library
https://github.com/bluerobotics/ms5837-python
"""
import time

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
I2C_ID = 1
SDA_PIN = 26
SCL_PIN = 27
I2C_FREQ_HZ = 50000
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


def monitor(density=997.0, interval_ms=200):
    if not 0 < density < 2000 or interval_ms < 50:
        raise ValueError("Invalid density or interval")
    print("Hold the sensing face at the water surface. Ctrl+C stops.")
    try:
        sensor, surface = wait_for_surface()
        identity = sensor.C[:]
        while True:
            try:
                if sensor is None:
                    candidate = open_sensor()
                    if candidate.C != identity:
                        raise ValueError("Calibration changed. Re-run at the surface.")
                    sensor = candidate
                sensor.read()
                pressure = sensor.get_pressure()
                depth = depth_m(pressure, surface, density)
                print("Depth=%.3f m (down positive) | z=%.3f m | %.2f mbar | %.2f C" %
                      (depth, -depth, pressure, sensor.get_temperature()))
            except OSError as exc:
                print("No fresh depth |", sensor.stage if sensor else "reconnect", "|", repr(exc))
                sensor = None
            time.sleep_ms(interval_ms)
    except KeyboardInterrupt:
        print("Depth monitor stopped.")


if __name__ == "__main__":
    monitor()