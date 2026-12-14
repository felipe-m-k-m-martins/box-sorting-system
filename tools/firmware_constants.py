"""Read the constants of the ESP32 firmware and print the pin map.

The script parses firmware/esp32/box_sorting_esp32/box_sorting_esp32.ino
and collects every #define with a numeric value and every local
"const int NAME = value;" declaration. It is used by
tools/test_firmware_constants.py to check that the Python model in
tools/sorting_model.py uses the same bit masks, debounce counts and
temperature limits as the firmware, and it prints the ESP32 pin map and
the layout of the sensor byte sent by the Arduino Mega.

Usage:
    python tools/firmware_constants.py            pin map and sensor byte
    python tools/firmware_constants.py --all      every numeric constant
"""

import re
import sys
from pathlib import Path

FIRMWARE = (
    Path(__file__).resolve().parent.parent
    / "firmware" / "esp32" / "box_sorting_esp32" / "box_sorting_esp32.ino"
)

NUMBER = r"(0x[0-9A-Fa-f]+|\d+(?:\.\d+)?)"
DEFINE = re.compile(r"^\s*#define\s+([A-Z][A-Z0-9_]*)\s+" + NUMBER + r"\b")
CONST_INT = re.compile(r"\bconst\s+int\s+([A-Z][A-Z0-9_]*)\s*=\s*" + NUMBER + r"\s*;")
WIRE_BEGIN = re.compile(r"\bWire\.begin\(\s*(\d+)\s*,\s*(\d+)\s*\)")
OLED_BEGIN = re.compile(r"\boled\.begin\([^,]+,\s*(0x[0-9A-Fa-f]+)\s*\)")

PIN_DESCRIPTIONS = {
    "LEDR_PIN": "RGB LED, red (digital)",
    "LEDG_PIN": "RGB LED, green (LEDC PWM, mixes the yellow)",
    "LEDB_PIN": "RGB LED, blue (digital)",
    "TLED_PIN": "RGB LED power enable, set HIGH at start",
    "BUZZ_PIN": "Buzzer",
    "TEMP_PIN": "LM35 analog input",
    "BTN_S4_EMERGENCIA_PIN": "S4 button, emergency (interrupt on falling edge)",
    "BTN_S6_RESET_PIN": "S6 button, reset",
}

SENSOR_BITS = (
    ("BIT_S1", "S1 infrared barrier, labeled small (Pequena) in the firmware"),
    ("BIT_S2", "S2 infrared barrier, labeled medium (Media)"),
    ("BIT_S3", "S3 infrared barrier, labeled large (Grande)"),
    ("BIT_FIMCURSO", "Limit switch at the end of the belt"),
    ("BIT_HEARTBEAT", "Heartbeat, toggles on every loop of the Mega"),
    ("BIT_ALARME", "Alarm sensor"),
)


def _number(text):
    if text.lower().startswith("0x"):
        return int(text, 16)
    if "." in text:
        return float(text)
    return int(text)


def parse_constants(source):
    """Return a dict with every numeric #define and const int in the source."""
    constants = {}
    for line in source.splitlines():
        match = DEFINE.match(line)
        if match:
            constants[match.group(1)] = _number(match.group(2))
            continue
        for match in CONST_INT.finditer(line):
            constants[match.group(1)] = _number(match.group(2))
    return constants


def parse_i2c(source):
    """Return the SDA pin, the SCL pin and the OLED address used in setup()."""
    wire = WIRE_BEGIN.search(source)
    oled = OLED_BEGIN.search(source)
    if not wire or not oled:
        raise ValueError("Wire.begin() or oled.begin() not found in the firmware")
    return int(wire.group(1)), int(wire.group(2)), int(oled.group(1), 16)


def load(path=FIRMWARE):
    source = Path(path).read_text(encoding="utf-8")
    return source, parse_constants(source)


def pin_rows(source, constants):
    """Rows of (GPIO, use) for the ESP32 pins, sorted by GPIO number."""
    rows = [(constants[name], text) for name, text in PIN_DESCRIPTIONS.items()]
    sda, scl, oled = parse_i2c(source)
    mega = constants["MEGA_I2C_ADDR"]
    rows.append((sda, f"I2C SDA, Mega at 0x{mega:02X} and OLED at 0x{oled:02X}"))
    rows.append((scl, "I2C SCL"))
    return sorted(rows)


def sensor_bit_rows(constants):
    """Rows of (bit number, mask, meaning) for the sensor byte from the Mega."""
    rows = []
    for name, text in SENSOR_BITS:
        mask = constants[name]
        rows.append((mask.bit_length() - 1, mask, text))
    return rows


def main(argv):
    source, constants = load()
    if "--all" in argv:
        for name in sorted(constants):
            print(f"{name} = {constants[name]}")
        return 0
    print("ESP32 pins")
    for gpio, text in pin_rows(source, constants):
        print(f"  GPIO{gpio:<3} {text}")
    print("Sensor byte from the Mega")
    for bit, mask, text in sensor_bit_rows(constants):
        print(f"  bit {bit}  0x{mask:02X}  {text}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
