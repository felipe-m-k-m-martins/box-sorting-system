import pytest

from sorting_model import (
    TemperatureAlarm,
    category_from_count,
    classify_sequence,
    decode_sensor_byte,
    lm35_celsius,
    parse_sequence,
)

LIMIT = 0x08


def box(barrier_byte, readings=5):
    """Belt sequence: box passes the barriers, then reaches the limit switch."""
    return [0x00] * 2 + [barrier_byte] * readings + [0x00] * 2 + [LIMIT] * 3


def test_decode_sensor_byte_bits():
    reading = decode_sensor_byte(0x3F)
    assert all(
        (reading.s1, reading.s2, reading.s3, reading.limit_switch,
         reading.heartbeat, reading.alarm)
    )
    reading = decode_sensor_byte(0x12)
    assert reading.s2 and reading.heartbeat
    assert not (reading.s1 or reading.s3 or reading.limit_switch or reading.alarm)


def test_decode_rejects_out_of_range():
    with pytest.raises(ValueError):
        decode_sensor_byte(256)


@pytest.mark.parametrize("count, expected", [(0, "ERRO"), (1, "P"), (2, "M"), (3, "G")])
def test_category_from_count(count, expected):
    assert category_from_count(count) == expected


@pytest.mark.parametrize(
    "barriers, expected",
    [(0x01, "P"), (0x03, "M"), (0x07, "G"), (0x04, "P"), (0x05, "M")],
)
def test_classification_by_number_of_barriers(barriers, expected):
    assert classify_sequence(box(barriers)) == expected


def test_heartbeat_bit_does_not_change_result():
    sequence = [value ^ 0x10 if i % 2 else value for i, value in enumerate(box(0x03))]
    assert classify_sequence(sequence) == "M"


def test_two_readings_are_filtered_out():
    sequence = [0x00, 0x07, 0x07, 0x00, 0x01, 0x01, 0x01, 0x00] + [LIMIT] * 3
    assert classify_sequence(sequence) == "P"


def test_latch_holds_after_box_leaves_barrier():
    sequence = [0x01] * 3 + [0x03] * 3 + [0x00] * 10 + [LIMIT] * 3
    assert classify_sequence(sequence) == "M"


def test_no_barrier_gives_error():
    assert classify_sequence([0x00] * 5 + [LIMIT] * 3) == "ERRO"


def test_limit_switch_needs_three_readings():
    assert classify_sequence([0x01] * 4 + [LIMIT] * 2) is None
    assert classify_sequence([0x01] * 4 + [LIMIT] * 2 + [0x00] + [LIMIT] * 3) == "P"


def test_barrier_reading_on_limit_switch_edge_is_not_latched():
    # S2 reaches its third reading on the same loop the limit switch
    # becomes stable, so the box is classified before S2 is latched.
    sequence = [0x01] * 3 + [0x0B] * 3
    assert classify_sequence(sequence) == "P"
    sequence = [0x01] * 3 + [0x03] + [0x0B] * 3
    assert classify_sequence(sequence) == "M"


def test_lm35_conversion():
    assert lm35_celsius(450) == pytest.approx(45.0)


def test_temperature_hysteresis():
    alarm = TemperatureAlarm()
    states = [alarm.update(t) for t in (30, 44.9, 45.0, 42, 40.1, 40.0, 44)]
    assert states == [False, False, True, True, True, False, False]


def test_parse_sequence_accepts_hex_and_decimal():
    assert parse_sequence("0x01, 2,0x08") == [1, 2, 8]
