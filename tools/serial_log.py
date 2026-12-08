"""Reader for the [SENSORES] lines that the ESP32 prints on the serial port.

TaskComunicacao prints one line every 300 ms with the raw state of the
three infrared barriers, the limit switch and the alarm sensor, plus a
warning when the Mega stops answering on I2C:

    [SENSORES] S1(Pequena): livre | S2(Media): DETECTADO | S3(Grande): livre | FimCurso: livre | Alarme(D35): livre

This script turns a saved serial monitor capture into sensor bytes with
the same bit layout the Mega sends (see sorting_model.py), lists when each
sensor changed, splits the capture into conveyor runs at each rising edge
of the limit switch and reports which barriers were seen in each run.

The serial lines are sampled every 300 ms while TaskControle reads the
Mega about every 50 ms, so the barriers seen in a run are an estimate of
what the firmware latched, not an exact replay. A barrier active in a
single 300 ms line may or may not have reached the 3 reading latch.

Lines may start with the timestamp the Arduino IDE serial monitor adds
("20:15:03.123 -> "). When present it is used as the time of the line,
otherwise the time is the line index times 300 ms.

Usage:
    python tools/serial_log.py CAPTURE.txt           summary and runs
    python tools/serial_log.py CAPTURE.txt --bytes   comma separated bytes
"""

import re
import sys
from dataclasses import dataclass

from sorting_model import (
    BIT_ALARM,
    BIT_LIMIT_SWITCH,
    BIT_S1,
    BIT_S2,
    BIT_S3,
    category_from_count,
)

PRINT_PERIOD_S = 0.3

FIELDS = (
    ("S1(Pequena)", BIT_S1, "S1"),
    ("S2(Media)", BIT_S2, "S2"),
    ("S3(Grande)", BIT_S3, "S3"),
    ("FimCurso", BIT_LIMIT_SWITCH, "limit switch"),
    ("Alarme(D35)", BIT_ALARM, "alarm"),
)

SENSOR_LINE = re.compile(
    r"\[SENSORES\]\s*"
    r"S1\(Pequena\):\s*(?P<s1>\S+)\s*\|\s*"
    r"S2\(Media\):\s*(?P<s2>\S+)\s*\|\s*"
    r"S3\(Grande\):\s*(?P<s3>\S+)\s*\|\s*"
    r"FimCurso:\s*(?P<fc>\S+)\s*\|\s*"
    r"Alarme\(D35\):\s*(?P<alarm>\S+)"
)
MONITOR_TIME = re.compile(r"^\s*(\d{1,2}):(\d{2}):(\d{2})\.(\d{3})\s*->")
NO_COMM = "SEM COMUNICACAO COM O MEGA"

ACTIVE_WORDS = {"DETECTADO", "ACIONADO"}
IDLE_WORDS = {"livre"}


@dataclass(frozen=True)
class Sample:
    time_s: float
    value: int
    mega_ok: bool


def _active(word):
    if word in ACTIVE_WORDS:
        return True
    if word in IDLE_WORDS:
        return False
    raise ValueError(f"unknown sensor state: {word}")


def _monitor_seconds(line):
    match = MONITOR_TIME.match(line)
    if not match:
        return None
    h, m, s, ms = (int(g) for g in match.groups())
    return h * 3600 + m * 60 + s + ms / 1000.0


def parse_line(line):
    """Return (sensor byte, mega_ok) for a [SENSORES] line, or None."""
    match = SENSOR_LINE.search(line)
    if not match:
        return None
    value = 0
    for group, bit in (("s1", BIT_S1), ("s2", BIT_S2), ("s3", BIT_S3),
                       ("fc", BIT_LIMIT_SWITCH), ("alarm", BIT_ALARM)):
        if _active(match.group(group)):
            value |= bit
    return value, NO_COMM not in line


def parse_log(lines):
    """Parse all [SENSORES] lines of a capture into samples."""
    samples = []
    first_time = None
    previous_time = None
    for line in lines:
        parsed = parse_line(line)
        if parsed is None:
            continue
        value, mega_ok = parsed
        stamp = _monitor_seconds(line)
        if stamp is None:
            time_s = len(samples) * PRINT_PERIOD_S
        else:
            if first_time is None:
                first_time = stamp
            time_s = stamp - first_time
            if previous_time is not None and time_s < previous_time:
                time_s += 24 * 3600
            previous_time = time_s
        samples.append(Sample(time_s, value, mega_ok))
    return samples


def transitions(samples):
    """List (time, sensor name, new state) for every change of a sensor."""
    events = []
    previous = 0
    previous_ok = True
    for sample in samples:
        for _, bit, name in FIELDS:
            if (sample.value ^ previous) & bit:
                events.append((sample.time_s, name, bool(sample.value & bit)))
        if sample.mega_ok != previous_ok:
            events.append((sample.time_s, "Mega I2C", sample.mega_ok))
        previous = sample.value
        previous_ok = sample.mega_ok
    return events


@dataclass(frozen=True)
class Run:
    start_s: float
    end_s: float
    barriers: tuple
    category: str


def split_runs(samples):
    """Split the capture at each rising edge of the limit switch.

    Each run holds the barriers seen since the previous limit switch edge
    and the category that number of barriers gives in the firmware.
    """
    runs = []
    seen = [False, False, False]
    start = samples[0].time_s if samples else 0.0
    limit_before = False
    for sample in samples:
        if not sample.mega_ok:
            limit_before = bool(sample.value & BIT_LIMIT_SWITCH)
            continue
        limit = bool(sample.value & BIT_LIMIT_SWITCH)
        if limit and not limit_before:
            barriers = tuple(name for (_, _, name), hit in zip(FIELDS, seen) if hit)
            runs.append(Run(start, sample.time_s, barriers,
                            category_from_count(len(barriers))))
            seen = [False, False, False]
            start = sample.time_s
        elif not limit:
            for i, bit in enumerate((BIT_S1, BIT_S2, BIT_S3)):
                if sample.value & bit:
                    seen[i] = True
        limit_before = limit
    return runs


def summary(samples):
    lines = []
    if not samples:
        return ["no [SENSORES] lines found"]
    duration = samples[-1].time_s - samples[0].time_s
    lines.append(f"{len(samples)} sensor lines over {duration:.1f} s")
    for _, bit, name in FIELDS:
        active = sum(1 for s in samples if s.value & bit)
        lines.append(f"  {name:<13} active in {active} lines")
    lost = sum(1 for s in samples if not s.mega_ok)
    lines.append(f"  Mega I2C      lost in {lost} lines")
    lines.append("")
    lines.append("changes:")
    for time_s, name, state in transitions(samples):
        if name == "Mega I2C":
            word = "ok" if state else "lost"
        else:
            word = "on" if state else "off"
        lines.append(f"  {time_s:8.1f} s  {name} {word}")
    lines.append("")
    runs = split_runs(samples)
    lines.append(f"conveyor runs ended by the limit switch: {len(runs)}")
    for i, run in enumerate(runs, 1):
        seen = ", ".join(run.barriers) if run.barriers else "none"
        lines.append(f"  run {i}: {run.start_s:.1f} s to {run.end_s:.1f} s, "
                     f"barriers seen: {seen}, category {run.category}")
    return lines


def main(argv):
    args = [a for a in argv[1:] if not a.startswith("--")]
    flags = {a for a in argv[1:] if a.startswith("--")}
    if len(args) != 1 or not flags <= {"--bytes"}:
        usage = __doc__.split("Usage:")[1].strip().splitlines()
        print("\n".join(item.strip() for item in usage))
        return 2
    with open(args[0], encoding="utf-8", errors="replace") as handle:
        samples = parse_log(handle)
    if "--bytes" in flags:
        print(",".join(f"0x{s.value:02X}" for s in samples))
    else:
        print("\n".join(summary(samples)))
    return 0 if samples else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
