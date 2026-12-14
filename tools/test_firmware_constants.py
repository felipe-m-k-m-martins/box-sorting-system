import re
from pathlib import Path

import serial_log
import sorting_model
from firmware_constants import (
    load,
    parse_constants,
    parse_i2c,
    pin_rows,
    sensor_bit_rows,
)

SOURCE, CONSTANTS = load()
README = Path(__file__).resolve().parent.parent / "README.md"


def test_parse_constants_reads_defines_and_const_int():
    source = "#define A_PIN 19\n#define MASK 0x20\n#define LIM 45.0\n  const int N_MAX = 3;\n"
    assert parse_constants(source) == {"A_PIN": 19, "MASK": 0x20, "LIM": 45.0, "N_MAX": 3}


def test_parse_constants_ignores_text_defines():
    assert parse_constants('#define NOME "abc"\n') == {}


def test_sensor_bits_match_model():
    assert CONSTANTS["BIT_S1"] == sorting_model.BIT_S1
    assert CONSTANTS["BIT_S2"] == sorting_model.BIT_S2
    assert CONSTANTS["BIT_S3"] == sorting_model.BIT_S3
    assert CONSTANTS["BIT_FIMCURSO"] == sorting_model.BIT_LIMIT_SWITCH
    assert CONSTANTS["BIT_HEARTBEAT"] == sorting_model.BIT_HEARTBEAT
    assert CONSTANTS["BIT_ALARME"] == sorting_model.BIT_ALARM


def test_debounce_counts_match_model():
    assert CONSTANTS["LIMITE_LEITURAS_ESTAVEIS"] == sorting_model.STABLE_READINGS
    assert CONSTANTS["LIMITE_CICLO_ESTAVEL"] == sorting_model.STABLE_READINGS


def test_temperature_limits_match_model():
    assert CONSTANTS["LIMITE_TEMP_ALTA"] == sorting_model.TEMP_ALARM_ON_C
    assert CONSTANTS["LIMITE_TEMP_NORMAL"] == sorting_model.TEMP_ALARM_OFF_C


def test_serial_print_period_matches_reader():
    match = re.search(r"tUltimoDiagSensores\s*>=\s*(\d+)", SOURCE)
    assert match is not None
    assert int(match.group(1)) / 1000 == serial_log.PRINT_PERIOD_S


def test_i2c_setup():
    assert parse_i2c(SOURCE) == (21, 22, 0x3C)
    assert CONSTANTS["MEGA_I2C_ADDR"] == 0x08


def test_pins_are_unique():
    gpios = [gpio for gpio, _ in pin_rows(SOURCE, CONSTANTS)]
    assert len(gpios) == len(set(gpios))


def test_sensor_bits_are_single_distinct_bits():
    rows = sensor_bit_rows(CONSTANTS)
    assert [bit for bit, _, _ in rows] == [0, 1, 2, 3, 4, 5]
    assert all(mask == 1 << bit for bit, mask, _ in rows)


def test_readme_pin_table_matches_firmware():
    text = README.read_text(encoding="utf-8")
    listed = {int(g) for g in re.findall(r"^\| GPIO(\d+) \|", text, re.MULTILINE)}
    assert listed == {gpio for gpio, _ in pin_rows(SOURCE, CONSTANTS)}
