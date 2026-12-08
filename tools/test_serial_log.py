import pytest

from serial_log import main, parse_line, parse_log, split_runs, summary, transitions
from sorting_model import classify_sequence


def line(s1=False, s2=False, s3=False, fc=False, alarm=False, mega_ok=True, stamp=None):
    """Build a line in the exact format printed by TaskComunicacao."""
    def word(state):
        return "DETECTADO" if state else "livre"

    text = (
        "[SENSORES] S1(Pequena): " + word(s1)
        + " | S2(Media): " + word(s2)
        + " | S3(Grande): " + word(s3)
        + " | FimCurso: " + word(fc)
        + " | Alarme(D35): " + ("ACIONADO !!" if alarm else "livre")
        + ("" if mega_ok else "  !! SEM COMUNICACAO COM O MEGA !!")
    )
    if stamp is not None:
        text = f"{stamp} -> {text}"
    return text


def medium_box_capture():
    return (
        [line()] * 2
        + [line(s1=True)]
        + [line(s1=True, s2=True)] * 2
        + [line()] * 3
        + [line(fc=True)] * 2
    )


def test_parse_line_bits():
    assert parse_line(line()) == (0x00, True)
    assert parse_line(line(s1=True, s3=True)) == (0x05, True)
    assert parse_line(line(fc=True, alarm=True)) == (0x28, True)
    assert parse_line(line(s2=True, mega_ok=False)) == (0x02, False)


def test_other_lines_are_ignored():
    assert parse_line("IP: 192.168.0.10") is None
    capture = ["OLED nao encontrado!", line(s1=True), "....", line()]
    assert [s.value for s in parse_log(capture)] == [0x01, 0x00]


def test_unknown_state_word_is_rejected():
    with pytest.raises(ValueError):
        parse_line(line().replace("S2(Media): livre", "S2(Media): talvez"))


def test_time_from_line_index_without_monitor_stamp():
    samples = parse_log([line()] * 4)
    assert [s.time_s for s in samples] == pytest.approx([0.0, 0.3, 0.6, 0.9])


def test_time_from_serial_monitor_stamp():
    capture = [
        line(stamp="23:59:59.800"),
        line(s1=True, stamp="00:00:00.100"),
        line(stamp="00:00:00.400"),
    ]
    assert [s.time_s for s in parse_log(capture)] == pytest.approx([0.0, 0.3, 0.6])


def test_transitions():
    events = transitions(parse_log([line(), line(s1=True), line(s1=True, mega_ok=False), line()]))
    assert events == [
        (pytest.approx(0.3), "S1", True),
        (pytest.approx(0.6), "Mega I2C", False),
        (pytest.approx(0.9), "S1", False),
        (pytest.approx(0.9), "Mega I2C", True),
    ]


def test_runs_split_at_limit_switch_edge():
    capture = medium_box_capture() + [line()] * 2 + [line(s3=True)] + [line(fc=True)] * 3
    runs = split_runs(parse_log(capture))
    assert [(r.barriers, r.category) for r in runs] == [
        (("S1", "S2"), "M"),
        (("S3",), "P"),
    ]


def test_run_without_barriers_is_error():
    runs = split_runs(parse_log([line()] * 3 + [line(fc=True)]))
    assert runs[0].category == "ERRO"


def test_lines_without_mega_are_not_counted():
    capture = [line(), line(s2=True, mega_ok=False), line(s1=True), line(fc=True)]
    runs = split_runs(parse_log(capture))
    assert runs[0].barriers == ("S1",)


def test_bytes_feed_the_classification_model():
    # Repeating each 300 ms line six times approximates the 50 ms control loop.
    values = [s.value for s in parse_log(medium_box_capture()) for _ in range(6)]
    assert classify_sequence(values) == "M"


def test_summary_and_cli(tmp_path, capsys):
    path = tmp_path / "capture.txt"
    path.write_text("\n".join(medium_box_capture()) + "\n", encoding="utf-8")
    assert main(["serial_log.py", str(path)]) == 0
    out = capsys.readouterr().out
    assert "10 sensor lines" in out
    assert "run 1: 0.0 s to 2.4 s, barriers seen: S1, S2, category M" in out

    assert main(["serial_log.py", str(path), "--bytes"]) == 0
    assert capsys.readouterr().out.strip() == (
        "0x00,0x00,0x01,0x03,0x03,0x00,0x00,0x00,0x08,0x08"
    )


def test_empty_capture():
    assert summary([]) == ["no [SENSORES] lines found"]
