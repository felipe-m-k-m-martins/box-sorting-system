"""Python model of the ESP32 decision logic of the box sorting system.

The model reproduces, step by step, the parts of the firmware in
firmware/esp32/box_sorting_esp32/box_sorting_esp32.ino that decide how a
box is classified:

* decoding of the sensor byte sent by the Arduino Mega over I2C
* the limit switch debounce (3 consecutive readings) in pollSensoresMega()
* the per barrier latch (3 consecutive readings) in the EST_ESTEIRA state
* the count of latched barriers that gives P, M, G or ERRO
* the LM35 temperature alarm with hysteresis (on at 45 C, off at 40 C)

Each call to ConveyorRun.step() corresponds to one iteration of the
TaskControle loop (about 50 ms on the board). The model runs on a PC only
and is meant to explore the logic with recorded or synthetic sensor
sequences.

Usage:
    python tools/sorting_model.py SEQUENCE
where SEQUENCE is a comma separated list of sensor bytes in hex or
decimal, for example 0x00,0x01,0x01,0x01,0x03,0x03,0x03,0x08,0x08,0x08
"""

import sys
from dataclasses import dataclass, field

BIT_S1 = 0x01
BIT_S2 = 0x02
BIT_S3 = 0x04
BIT_LIMIT_SWITCH = 0x08
BIT_HEARTBEAT = 0x10
BIT_ALARM = 0x20

STABLE_READINGS = 3
TEMP_ALARM_ON_C = 45.0
TEMP_ALARM_OFF_C = 40.0

CATEGORY_BY_COUNT = {1: "P", 2: "M", 3: "G"}


@dataclass(frozen=True)
class SensorByte:
    s1: bool
    s2: bool
    s3: bool
    limit_switch: bool
    heartbeat: bool
    alarm: bool


def decode_sensor_byte(value):
    """Split the byte sent by the Mega into its sensor flags."""
    if not 0 <= value <= 0xFF:
        raise ValueError(f"sensor byte out of range: {value}")
    return SensorByte(
        s1=bool(value & BIT_S1),
        s2=bool(value & BIT_S2),
        s3=bool(value & BIT_S3),
        limit_switch=bool(value & BIT_LIMIT_SWITCH),
        heartbeat=bool(value & BIT_HEARTBEAT),
        alarm=bool(value & BIT_ALARM),
    )


def category_from_count(count):
    """Category name for a number of latched barriers, as in the firmware."""
    return CATEGORY_BY_COUNT.get(count, "ERRO")


@dataclass
class ConveyorRun:
    """One conveyor run, from the belt start until the limit switch fires."""

    stable_readings: int = STABLE_READINGS
    counts: list = field(default_factory=lambda: [0, 0, 0])
    latches: list = field(default_factory=lambda: [False, False, False])
    limit_count: int = 0
    limit_stable_before: bool = False
    category: str = None

    def step(self, value):
        """Process one sensor byte. Returns the category once the run ends."""
        if self.category is not None:
            return self.category
        reading = decode_sensor_byte(value)

        if reading.limit_switch:
            self.limit_count = min(self.limit_count + 1, 100)
        else:
            self.limit_count = 0
        limit_stable = self.limit_count >= self.stable_readings
        limit_edge = limit_stable and not self.limit_stable_before
        self.limit_stable_before = limit_stable

        if limit_edge:
            self.category = category_from_count(sum(self.latches))
            return self.category

        for i, active in enumerate((reading.s1, reading.s2, reading.s3)):
            self.counts[i] = self.counts[i] + 1 if active else 0
            if self.counts[i] >= self.stable_readings:
                self.latches[i] = True
        return None


def classify_sequence(values, stable_readings=STABLE_READINGS):
    """Run a full sequence of sensor bytes and return the category.

    Returns None if the limit switch never becomes stable.
    """
    run = ConveyorRun(stable_readings=stable_readings)
    for value in values:
        result = run.step(value)
        if result is not None:
            return result
    return None


def lm35_celsius(millivolts):
    """LM35 output (10 mV per degree) converted as in the firmware."""
    return millivolts / 10.0


@dataclass
class TemperatureAlarm:
    """High temperature alarm with hysteresis."""

    active: bool = False

    def update(self, temp_c):
        if not self.active and temp_c >= TEMP_ALARM_ON_C:
            self.active = True
        elif self.active and temp_c <= TEMP_ALARM_OFF_C:
            self.active = False
        return self.active


def parse_sequence(text):
    return [int(item.strip(), 0) for item in text.split(",") if item.strip()]


def main(argv):
    if len(argv) != 2:
        print(__doc__.strip().split("Usage:")[1].strip())
        return 2
    values = parse_sequence(argv[1])
    category = classify_sequence(values)
    if category is None:
        print("limit switch not reached: no classification")
        return 1
    print(f"category: {category}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
