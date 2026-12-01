#!/usr/bin/env python3
"""Module 8 live GUI for raw sinusoid diagnostics and corrected TEC control."""

import csv
import logging
import math
import os
import queue
import re
import stat
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import serial
from PySide6 import QtCore, QtWidgets


def expose_macos_qt_plugins():
    if sys.platform != "darwin":
        return

    plugin_root = Path(
        QtCore.QLibraryInfo.path(QtCore.QLibraryInfo.LibraryPath.PluginsPath)
    )
    plugin_dir = plugin_root / "platforms"
    for path in (plugin_root, plugin_dir, *plugin_dir.glob("*.dylib")):
        flags = path.stat().st_flags
        if flags & stat.UF_HIDDEN:
            os.chflags(path, flags & ~stat.UF_HIDDEN)


expose_macos_qt_plugins()

import pyqtgraph as pg
from pyqtgraph.exporters import ImageExporter


SERIAL_PORT = "/dev/cu.usbmodem1101"
BAUD_RATE = 9600
WINDOW_SECONDS = 1200.0
PLOT_UPDATE_MS = 200
CSV_PATH = (
    Path(__file__).resolve().parents[2]
    / "Data"
    / "Module_08"
    / "thermistor_data_multifrequency.csv"
)
STRIP_CHART_DIR = (
    Path(__file__).resolve().parents[2]
    / "strip charts"
    / "module_08"
)
S18_TABLE_PATH = Path(__file__).resolve().parents[2] / "S18_evidence_table.md"
KP_PWM_PER_C = 10.0
MAX_PWM = 255
CHI_HEAT_C_PER_PWM = 0.502

HEAT_COLOR = "#c43b32"
COOL_COLOR = "#2475a8"
MIN_COMMAND_TEMPERATURE_C = -10.0
MAX_SAFE_TEMPERATURE_C = 60.0
S18_MAX_ROD_BASE_TEMPERATURE_C = 56.0
PLOT_BACKGROUND = "#202020"
PLOT_FOREGROUND = "#f0f0f0"
TEMPERATURE_SERIES = (
    ("Setpoint", "setpoint_C", "#ffffff"),
    ("TEC (A0)", "tec_C", "#a020f0"),
    ("T1 (A1)", "rod1_C", "#87ceeb"),
    ("T2 (A2)", "rod2_C", "#8acf00"),
    ("T3 (A3)", "rod3_C", "#ffff00"),
    ("T4 (A4)", "rod4_C", "#ffa500"),
    ("T5 (A5)", "rod5_C", "#ff0000"),
)

# Keep this field order synchronized with the Module_08_multifrequency
# Arduino DATA record.
LEGACY_DATA_RECORD_HEADER = (
    "record_type",
    "elapsed_ms",
    "operating_state",
    "control_mode",
    "run_segment",
    "waveform_active",
    "ta_C",
    "tb_C",
    "ua_pwm",
    "ub_pwm",
    "period_ms",
    "ambient_C",
    "setpoint_C",
    "feedforward_pwm",
    "tec_C",
    "rod1_C",
    "rod2_C",
    "rod3_C",
    "rod4_C",
    "rod5_C",
    "raw_command_pwm",
    "cooling_ratio",
    "applied_signed_pwm",
    "safety",
)
CONTROLLER_GAIN_FIELDS = ("kp_pwm_per_C", "ki_pwm_per_C_s")
MULTIFREQUENCY_RECORD_SUFFIX = (
    "schedule_active",
    "schedule_step",
    "schedule_duration_ms",
    "schedule_elapsed_ms",
    "schedule_held",
    "schedule_finished",
)
DATA_RECORD_HEADER = (
    LEGACY_DATA_RECORD_HEADER + CONTROLLER_GAIN_FIELDS
    + MULTIFREQUENCY_RECORD_SUFFIX
)

MAX_SCHEDULE_STEPS = 12
MAX_SCHEDULE_DURATION_S = 86400
MAX_SCHEDULE_TOTAL_DURATION_S = 86400
SCHEDULE_CONTROL_MODES = {"diag_heat", "open", "p", "pi"}


def validate_schedule_steps(
    steps: list[dict], mode: str, ambient_c: float | None = None
):
    if mode not in SCHEDULE_CONTROL_MODES:
        return None, "Schedules require DIAG_HEAT, OPEN, P, or PI mode."
    if not 1 <= len(steps) <= MAX_SCHEDULE_STEPS:
        return None, f"Add between 1 and {MAX_SCHEDULE_STEPS} schedule steps."

    normalized = []
    total_duration_s = 0
    for index, step in enumerate(steps, start=1):
        try:
            duration_value = float(step["duration_s"])
            mean_c = float(step["mean_c"])
            amplitude_c = float(step["amplitude_c"])
            period_value = float(step["period_s"])
        except (KeyError, TypeError, ValueError):
            return None, f"Step {index} contains a missing or invalid number."
        if not all(
            math.isfinite(value)
            for value in (duration_value, mean_c, amplitude_c, period_value)
        ):
            return None, f"Step {index} values must be finite."
        if not duration_value.is_integer() or not 1 <= duration_value <= MAX_SCHEDULE_DURATION_S:
            return None, f"Step {index} duration must be 1–86400 whole seconds."
        if not period_value.is_integer() or not 100 <= period_value <= 3600:
            return None, f"Step {index} period must be 100–3600 whole seconds."
        if not 0.0 <= amplitude_c <= 25.0:
            return None, f"Step {index} amplitude must be 0–25 °C."
        if (
            mean_c - amplitude_c < MIN_COMMAND_TEMPERATURE_C
            or mean_c + amplitude_c > MAX_SAFE_TEMPERATURE_C
        ):
            return None, (
                f"Step {index} sinusoid must remain within "
                f"{MIN_COMMAND_TEMPERATURE_C:g}–{MAX_SAFE_TEMPERATURE_C:g} °C."
            )
        if mode == "diag_heat":
            if ambient_c is None or not math.isfinite(ambient_c):
                return None, "Wait for a valid ambient reading before sending DIAG_HEAT."
            offset_pwm = (mean_c - ambient_c) / CHI_HEAT_C_PER_PWM
            amplitude_pwm = amplitude_c / CHI_HEAT_C_PER_PWM
            if (
                mean_c - amplitude_c <= ambient_c
                or not offset_pwm > amplitude_pwm > 0.0
                or offset_pwm + amplitude_pwm > MAX_PWM
            ):
                return None, (
                    f"DIAG_HEAT step {index} must satisfy S18.5 "
                    "ua>ub>0 and ua+ub<=255 PWM."
                )
        duration_s = int(duration_value)
        period_s = int(period_value)
        total_duration_s += duration_s
        if total_duration_s > MAX_SCHEDULE_TOTAL_DURATION_S:
            return None, "Total schedule duration cannot exceed 86400 seconds."
        normalized.append(
            {
                "duration_s": duration_s,
                "mean_c": mean_c,
                "amplitude_c": amplitude_c,
                "period_s": period_s,
            }
        )
    return normalized, None


S18_ACTION_LABELS = {
    f"S18.{number}": label
    for number, label in (
        (1, "Verify measurement and safety limits"),
        (2, "Verify live display and saved record"),
        (3, "Apply zero-centered sinusoidal PWM"),
        (4, "Apply positive-only sinusoidal PWM"),
        (5, "Specify setpoint and construct feedforward"),
        (6, "Apply the feedforward command"),
        (7, "Repeat with P and PI control"),
        (8, "Compare measured boundary responses"),
        (9, "Settle, fit, and improve the first pilot run"),
        (10, "Select and test a second usable frequency"),
    )
}

STRIP_CHART_SELECTION_LABELS = {
    "Stage 5": "Stage 5",
    "Stage 6": "Stage 6",
    "other": "other",
}


def update_s18_evidence_table(
    table_path: Path,
    action_id: str,
    evidence: str,
    result: str,
    departure: str,
    preserve_departure: bool = False,
):
    if action_id not in S18_ACTION_LABELS:
        raise ValueError(f"Unknown S18 action {action_id!r}")

    content = table_path.read_text(encoding="utf-8")
    row_pattern = re.compile(
        rf"^\| \*\*{re.escape(action_id)} —.*$",
        flags=re.MULTILINE,
    )
    match = row_pattern.search(content)
    if match is None:
        raise ValueError(f"Could not find {action_id} row in {table_path}")

    def safe_cell(value: str) -> str:
        return " ".join(value.replace("|", r"\|").split())

    if preserve_departure:
        old_cells = match.group().strip().strip("|").split("|")

        def operator_content(value: str, marker: str) -> str:
            value = value.strip()
            if marker in value:
                return value.split(marker, 1)[1].strip()
            if value.startswith("Auto "):
                return ""
            return value

        prior_evidence = operator_content(
            old_cells[1], "; Operator evidence:"
        )
        prior_result = operator_content(old_cells[2], "; Operator result:")
        prior_departure = operator_content(
            old_cells[3], "; Operator departure:"
        )
        evidence = f"Auto evidence: {evidence}"
        result = f"Auto result: {result}"
        if prior_evidence:
            evidence += f"; Operator evidence: {prior_evidence}"
        if prior_result:
            result += f"; Operator result: {prior_result}"
        departure = (
            "Auto note: settling, fits, and procedural observations require "
            "operator verification."
        )
        if prior_departure:
            departure += f"; Operator departure: {prior_departure}"
    new_row = (
        f"| **{action_id} — {S18_ACTION_LABELS[action_id]}** | "
        f"{safe_cell(evidence)} | {safe_cell(result)} | {safe_cell(departure)} |"
    )
    updated = content[: match.start()] + new_row + content[match.end() :]
    temporary_path = table_path.with_name(f".{table_path.name}.tmp")
    temporary_path.write_text(updated, encoding="utf-8")
    temporary_path.replace(table_path)


def parse_serial_record(line: str) -> tuple[dict | None, str | None]:
    try:
        fields = next(csv.reader([line], strict=True))
    except csv.Error as exc:
        return None, f"invalid CSV: {exc}"

    if not fields or fields[0] != "DATA":
        return None, "record does not start with DATA"
    new_format = len(fields) == len(DATA_RECORD_HEADER)
    if not new_format and len(fields) != (
        len(LEGACY_DATA_RECORD_HEADER) + len(MULTIFREQUENCY_RECORD_SUFFIX)
    ):
        return None, (
            f"expected {len(LEGACY_DATA_RECORD_HEADER) + len(MULTIFREQUENCY_RECORD_SUFFIX)} "
            f"or {len(DATA_RECORD_HEADER)} fields, received {len(fields)}"
        )

    try:
        elapsed_ms = int(fields[1])
        run_segment = int(fields[4])
        waveform_active = int(fields[5])
        center_c, amplitude_c = float(fields[6]), float(fields[7])
        offset_pwm, amplitude_pwm = float(fields[8]), float(fields[9])
        period_ms = int(fields[10])
        ambient_c = float(fields[11])
        setpoint_c = float(fields[12])
        feedforward_pwm = float(fields[13])
        temperatures = [float(value) for value in fields[14:20]]
        raw_command_pwm = float(fields[20])
        cooling_ratio = float(fields[21])
        applied_signed_pwm = int(fields[22])
        safety = int(fields[23])
        kp_pwm_per_C = ki_pwm_per_C_s = None
        if new_format:
            gain_fields = [value.strip() for value in fields[24:26]]
            if any(gain_fields) and not all(gain_fields):
                raise ValueError("Kp and Ki must both be present or both be empty")
            if all(gain_fields):
                kp_pwm_per_C, ki_pwm_per_C_s = map(float, gain_fields)
        suffix_start = len(LEGACY_DATA_RECORD_HEADER) + (
            len(CONTROLLER_GAIN_FIELDS) if new_format else 0
        )
        schedule_active = int(fields[suffix_start])
        schedule_step = int(fields[suffix_start + 1])
        schedule_duration_ms = int(fields[suffix_start + 2])
        schedule_elapsed_ms = int(fields[suffix_start + 3])
        schedule_held = int(fields[suffix_start + 4])
        schedule_finished = int(fields[suffix_start + 5])
    except ValueError as exc:
        return None, f"invalid numeric field: {exc}"

    state, mode = fields[2], fields[3]
    if state not in {"RUNNING", "MANUAL", "STOPPED", "SAFETY"}:
        return None, f"unknown operating state {state!r}"
    if mode not in {"MANUAL", "DIAG_SINE", "DIAG_HEAT", "OPEN", "P", "PI"}:
        return None, f"unknown control mode {mode!r}"
    numeric_values = (
        center_c,
        amplitude_c,
        offset_pwm,
        amplitude_pwm,
        ambient_c,
        setpoint_c,
        feedforward_pwm,
        raw_command_pwm,
        cooling_ratio,
        *(
            (kp_pwm_per_C, ki_pwm_per_C_s)
            if kp_pwm_per_C is not None
            else ()
        ),
    )
    if not all(math.isfinite(value) for value in numeric_values):
        return None, "non-finite controller or schedule value"
    if kp_pwm_per_C is not None and not 0.0 <= kp_pwm_per_C <= 100.0:
        return None, "Kp is outside the configured 0–100 PWM/°C range"
    if ki_pwm_per_C_s is not None and not 0.0 <= ki_pwm_per_C_s <= 100.0:
        return None, "Ki is outside the configured 0–100 PWM/(°C s) range"
    if any(not (math.isfinite(value) or math.isnan(value)) for value in temperatures):
        return None, "invalid temperature value"
    if elapsed_ms < 0 or run_segment < 0 or not 100000 <= period_ms <= 3600000:
        return None, "elapsed time, run segment, or period is out of range"
    if waveform_active not in (0, 1):
        return None, "waveform_active must be 0 or 1"
    waveform_active = bool(waveform_active)
    if mode.startswith("DIAG_") and state == "RUNNING" and not waveform_active:
        return None, "running diagnostic mode must report an active waveform"
    if not MIN_COMMAND_TEMPERATURE_C <= setpoint_c <= MAX_SAFE_TEMPERATURE_C:
        return None, "setpoint is outside the configured command range"
    if not MIN_COMMAND_TEMPERATURE_C <= ambient_c <= MAX_SAFE_TEMPERATURE_C:
        return None, "ambient reference is outside the configured command range"
    # Raw-sine amplitude is a PWM command, not a temperature excursion target.
    if mode != "DIAG_SINE" and (
        center_c - abs(amplitude_c) < MIN_COMMAND_TEMPERATURE_C
        or center_c + abs(amplitude_c) > MAX_SAFE_TEMPERATURE_C
    ):
        return None, "temperature sinusoid exceeds the configured safety limits"
    if cooling_ratio <= 0.0:
        return None, "cooling ratio must be positive"
    if not -MAX_PWM <= feedforward_pwm <= MAX_PWM:
        return None, "feedforward PWM is outside the hardware limit"
    if not 0.0 <= offset_pwm <= MAX_PWM or not 0.0 <= amplitude_pwm <= MAX_PWM:
        return None, "diagnostic PWM parameters are outside the hardware limit"
    inactive_diagnostic = (
        mode in {"DIAG_SINE", "DIAG_HEAT"}
        and not waveform_active
        and offset_pwm == 0.0
        and amplitude_pwm == 0.0
        and raw_command_pwm == 0.0
    )
    if mode == "DIAG_SINE" and not inactive_diagnostic:
        if offset_pwm != 0.0 or amplitude_pwm <= 0.0:
            return None, "raw sine requires ua=0 and ub>0"
        expected_amplitude_pwm = amplitude_c / CHI_HEAT_C_PER_PWM
        if abs(center_c - ambient_c) > 0.02 or abs(
            amplitude_pwm - expected_amplitude_pwm
        ) > 0.03:
            return None, "raw sine parameters disagree with the heating-slope conversion"
        if amplitude_pwm > MAX_PWM or abs(raw_command_pwm) > MAX_PWM:
            return None, "raw sine exceeds the hardware PWM limit"
        if state == "RUNNING":
            if abs(raw_command_pwm) > amplitude_pwm + 0.02:
                return None, "raw sine command exceeds its requested amplitude"
        elif raw_command_pwm != 0.0:
            return None, "inactive raw sine must report a zero command"
    elif mode == "DIAG_HEAT" and not inactive_diagnostic:
        if not (offset_pwm > amplitude_pwm > 0.0):
            return None, "heating diagnostic requires ua>ub>0"
        if offset_pwm + amplitude_pwm > MAX_PWM:
            return None, "heating diagnostic exceeds the hardware PWM limit"
        expected_offset_pwm = (center_c - ambient_c) / CHI_HEAT_C_PER_PWM
        expected_amplitude_pwm = amplitude_c / CHI_HEAT_C_PER_PWM
        if abs(offset_pwm - expected_offset_pwm) > 0.03 or abs(
            amplitude_pwm - expected_amplitude_pwm
        ) > 0.03:
            return None, "heating diagnostic parameters disagree with the S18.5 conversion"
        if state == "RUNNING":
            if not 0.0 <= raw_command_pwm <= MAX_PWM:
                return None, "heating diagnostic command left the heating branch or PWM range"
            if not (
                offset_pwm - amplitude_pwm - 0.02
                <= raw_command_pwm
                <= offset_pwm + amplitude_pwm + 0.02
            ):
                return None, "heating diagnostic command exceeds its requested PWM envelope"
        elif raw_command_pwm != 0.0:
            return None, "inactive heating diagnostic must report a zero raw command"
        if center_c - amplitude_c < MIN_COMMAND_TEMPERATURE_C or (
            center_c + amplitude_c > MAX_SAFE_TEMPERATURE_C
        ):
            return None, "heating diagnostic temperature range is outside safety limits"
    elif mode not in {"DIAG_SINE", "DIAG_HEAT"} and (
        offset_pwm != 0.0 or amplitude_pwm != 0.0
    ):
        return None, "non-diagnostic mode must report ua=ub=0"
    if not -MAX_PWM <= applied_signed_pwm <= MAX_PWM:
        return None, "applied signed PWM is outside the hardware limit"
    if mode in {"DIAG_SINE", "DIAG_HEAT"}:
        expected_applied_pwm = math.copysign(
            math.floor(abs(raw_command_pwm) + 0.5), raw_command_pwm
        )
        if abs(applied_signed_pwm - expected_applied_pwm) > 0.01:
            return None, "diagnostic applied PWM does not match the raw command"
    if safety not in (0, 1):
        return None, "safety must be 0 or 1"
    if any(value not in (0, 1) for value in (schedule_active, schedule_held, schedule_finished)):
        return None, "schedule state fields must be 0 or 1"
    if (
        schedule_step < 0
        or schedule_step > MAX_SCHEDULE_STEPS
        or schedule_duration_ms < 0
        or schedule_elapsed_ms < 0
        or schedule_elapsed_ms > schedule_duration_ms
        or (schedule_step > 0 and schedule_duration_ms == 0)
    ):
        return None, "schedule metadata is out of range"
    if schedule_active and (
        mode.lower() not in SCHEDULE_CONTROL_MODES
        or not waveform_active
        or schedule_step == 0
        or schedule_duration_ms == 0
        or schedule_elapsed_ms > schedule_duration_ms
    ):
        return None, "active schedule metadata is inconsistent"
    if schedule_held and not schedule_active:
        return None, "inactive schedule cannot be held"
    if schedule_finished and (
        schedule_active
        or state not in {"STOPPED", "SAFETY"}
        or applied_signed_pwm != 0
        or schedule_step == 0
        or schedule_elapsed_ms != schedule_duration_ms
    ):
        return None, "finished schedule must be stopped at zero output"
    if schedule_step == 0 and (
        schedule_duration_ms != 0 or schedule_elapsed_ms != 0 or schedule_held
    ):
        return None, "empty schedule metadata must have zero duration and elapsed time"
    if state == "SAFETY" and (safety != 0 or applied_signed_pwm != 0):
        return None, "safety state must report safety=0 and zero applied PWM"
    if state != "SAFETY" and safety != 1:
        return None, "unsafe temperature must be reported in the SAFETY state"
    if state == "STOPPED" and applied_signed_pwm != 0:
        return None, "stopped state must report zero applied PWM"
    if (state == "MANUAL" and mode != "MANUAL") or (
        state == "RUNNING" and mode == "MANUAL"
    ):
        return None, "operating state and control mode disagree"
    if not math.isfinite(temperatures[0]) and not (
        math.isnan(temperatures[0]) and state == "SAFETY" and safety == 0
    ):
        return None, "TEC temperature is not finite"

    measurement = {
        "raw_record": line,
        "time_s": elapsed_ms / 1000.0,
        "elapsed_ms": elapsed_ms,
        "operating_state": state,
        "control_mode": mode.lower(),
        "run_segment": run_segment,
        "schedule_step": schedule_step,
        "waveform_active": waveform_active,
        "ta_C": center_c,
        "tb_C": amplitude_c,
        "ua_pwm": offset_pwm,
        "ub_pwm": amplitude_pwm,
        "period_ms": period_ms,
        "ambient_C": ambient_c,
        "setpoint_C": setpoint_c,
        "feedforward_pwm": feedforward_pwm,
        "temperature_C": temperatures[0],
        "tec_C": temperatures[0],
        "rod1_C": temperatures[1],
        "rod2_C": temperatures[2],
        "rod3_C": temperatures[3],
        "rod4_C": temperatures[4],
        "rod5_C": temperatures[5],
        "raw_command_pwm": raw_command_pwm,
        "cooling_ratio": cooling_ratio,
        "applied_signed_pwm": applied_signed_pwm,
        "kp_pwm_per_C": kp_pwm_per_C,
        "ki_pwm_per_C_s": ki_pwm_per_C_s,
        "pwm": abs(applied_signed_pwm),
        "heat_cool": int(applied_signed_pwm > 0),
        "safety": safety,
        "schedule_active": bool(schedule_active),
        "schedule_duration_ms": schedule_duration_ms,
        "schedule_elapsed_ms": schedule_elapsed_ms,
        "schedule_held": bool(schedule_held),
        "schedule_finished": bool(schedule_finished),
    }
    return measurement, None


def parse_measurement(line: str):
    measurement, _ = parse_serial_record(line)
    return measurement


def tec_temperature_is_within_cutoff(temperature_c: float) -> bool:
    return math.isfinite(temperature_c) and temperature_c <= MAX_SAFE_TEMPERATURE_C


def append_raw_record(path: Path, file_handle, raw_record: str):
    fields = next(csv.reader([raw_record], strict=True))
    if len(fields) == (
        len(LEGACY_DATA_RECORD_HEADER) + len(MULTIFREQUENCY_RECORD_SUFFIX)
    ):
        fields[24:24] = ["", ""]
        raw_record = ",".join(fields)
    if file_handle is None:
        path.parent.mkdir(parents=True, exist_ok=True)
        file_handle = path.open("x", encoding="utf-8", newline="")
        file_handle.write(",".join(DATA_RECORD_HEADER) + "\n")
    file_handle.write(raw_record + "\n")
    file_handle.flush()
    return file_handle


def s18_actions_for_record(measurement: dict) -> set[str]:
    actions = {"S18.2"}
    mode = measurement["control_mode"]
    if mode == "diag_sine" and measurement["waveform_active"]:
        actions.add("S18.3")
    elif mode == "diag_heat" and measurement["waveform_active"]:
        actions.update({"S18.4", "S18.5"})
    elif measurement["waveform_active"] and mode in {"open", "p", "pi"}:
        actions.add("S18.6" if mode == "open" else "S18.7")
        if measurement["period_ms"] == 100000:
            actions.update({"S18.8", "S18.9"})
        elif measurement["period_ms"] == 200000:
            actions.add("S18.10")
    return actions


def s18_segment_summary(records: list[dict], action_id: str) -> str:
    latest = records[-1]
    samples = len(records)
    if action_id == "S18.2":
        return (
            f"GUI parsed and saved {samples} valid record(s); latest record has "
            f"TEC={latest['tec_C']:.2f} °C, rods="
            + ", ".join(
                f"{latest[f'rod{number}_C']:.2f}"
                for number in range(1, 6)
            )
            + " °C. Live hardware verification remains an operator check."
        )

    if action_id == "S18.8":
        modes = ", ".join(sorted({item["control_mode"].upper() for item in records}))
        periods = ", ".join(
            f"{period / 1000:g} s"
            for period in sorted({item["period_ms"] for item in records})
        )
        return (
            f"Records saved for modes {modes or 'none'} at periods "
            f"{periods or 'none'}; n={samples}. This is a run inventory, "
            "not a common-setting fit or performance comparison."
        )

    finite_tec = [item["tec_C"] for item in records if math.isfinite(item["tec_C"])]
    if finite_tec:
        tec_summary = (
            f"TEC observed range {min(finite_tec):.2f}–{max(finite_tec):.2f} °C "
            f"(mean {sum(finite_tec) / len(finite_tec):.2f} °C)"
        )
    else:
        tec_summary = "No finite TEC measurements"
    pwm_values = [item["applied_signed_pwm"] for item in records]
    settings = (
        f"mode={latest['control_mode'].upper()}, period="
        f"{latest['period_ms'] / 1000:g} s, segment={latest['run_segment']}, "
        f"n={samples}, signed PWM {min(pwm_values):+d}..{max(pwm_values):+d}"
    )
    if latest["control_mode"] in {"p", "pi"}:
        kp_values = [
            item["kp_pwm_per_C"]
            for item in records
            if item["kp_pwm_per_C"] is not None
        ]
        ki_values = [
            item["ki_pwm_per_C_s"]
            for item in records
            if item["ki_pwm_per_C_s"] is not None
        ]
        if kp_values and ki_values:
            settings += (
                f"; Kp={min(kp_values):g}–{max(kp_values):g} PWM/°C, "
                f"Ki={min(ki_values):g}–{max(ki_values):g} PWM/(°C s)"
            )
    if action_id == "S18.5":
        offset_pwm = (
            latest["ta_C"] - latest["ambient_C"]
        ) / CHI_HEAT_C_PER_PWM
        amplitude_pwm = latest["tb_C"] / CHI_HEAT_C_PER_PWM
        settings += (
            f"; S18.5 calculation ua={offset_pwm:.2f}, "
            f"ub={amplitude_pwm:.2f} PWM"
        )
    return f"{settings}; {tec_summary}. No fit or pass criterion inferred."


def configure_temperature_plot(plot, title: str = "Temperature vs Time"):
    plot.setTitle(title, color=PLOT_FOREGROUND)
    plot.setLabel("left", "Temperature", units="°C", color=PLOT_FOREGROUND)
    plot.setLabel("bottom", "Time", units="s", color=PLOT_FOREGROUND)
    plot.getViewBox().setBackgroundColor(PLOT_BACKGROUND)
    for axis_name in ("left", "bottom"):
        axis = plot.getAxis(axis_name)
        axis.setPen(pg.mkPen(PLOT_FOREGROUND))
        axis.setTextPen(pg.mkPen(PLOT_FOREGROUND))
    plot.showGrid(x=True, y=True, alpha=0.25)
    plot.enableAutoRange(axis="y", enable=True)
    plot.addLegend(labelTextColor=PLOT_FOREGROUND)


def add_temperature_series(plot, records):
    times = [item["time_s"] for item in records]
    return [
        plot.plot(
            times,
            [item[key] for item in records],
            pen=pg.mkPen(color, width=2),
            name=name,
        )
        for name, key, color in TEMPERATURE_SERIES
    ]


def next_strip_chart_trial_number(output_dir: Path) -> int:
    trial_numbers = []
    for path in output_dir.rglob("trial_*") if output_dir.exists() else ():
        folder_match = re.fullmatch(r"trial_(\d+)", path.name)
        file_match = re.fullmatch(r"trial_(\d+)_.*", path.name)
        match = folder_match or file_match
        if match is not None:
            trial_numbers.append(int(match.group(1)))
    return max(trial_numbers, default=0) + 1


def s18_strip_chart_folder(s18_action_id: str = "") -> str:
    if re.fullmatch(r"S18\.(?:[1-9]|10)", s18_action_id):
        return "18." + s18_action_id.removeprefix("S18.")
    if s18_action_id in STRIP_CHART_SELECTION_LABELS:
        return s18_action_id
    return "unlabeled"


def s18_strip_chart_title(
    s18_action_id: str,
    run_label: str,
    trial_number: int,
) -> str:
    if s18_action_id in S18_ACTION_LABELS:
        return f"{s18_action_id} — {S18_ACTION_LABELS[s18_action_id]}"
    if s18_action_id in STRIP_CHART_SELECTION_LABELS:
        return s18_action_id
    return f"Goldilocks run: {run_label or f'Trial {trial_number:03d}'}"


def ensure_s18_strip_chart_folders(output_dir: Path):
    (output_dir / "unlabeled").mkdir(parents=True, exist_ok=True)
    for number in range(1, 11):
        (output_dir / f"18.{number}").mkdir(parents=True, exist_ok=True)
    for folder_name in STRIP_CHART_SELECTION_LABELS:
        (output_dir / folder_name).mkdir(parents=True, exist_ok=True)


def update_s18_strip_chart_sort(output_dir: Path):
    if not output_dir.exists():
        return

    grouped = {action_id: [] for action_id in S18_ACTION_LABELS}
    grouped_selection = {
        selection: [] for selection in STRIP_CHART_SELECTION_LABELS
    }
    unselected = []
    for trial_dir in sorted(output_dir.rglob("trial_*"), key=lambda path: path.as_posix()):
        report_path = trial_dir / "analysis.txt"
        if not report_path.exists():
            continue
        report = report_path.read_text(encoding="utf-8")
        match = re.search(
            r"^S18 evidence selection:\s*(S18\.\d+|Stage 5|Stage 6|other)\b",
            report,
            flags=re.MULTILINE,
        )
        action_id = match.group(1) if match else None
        if action_id in grouped:
            grouped[action_id].append(trial_dir)
        elif action_id in grouped_selection:
            grouped_selection[action_id].append(trial_dir)
        else:
            unselected.append(trial_dir)

    lines = [
        "# Module 8 strip charts sorted by S18 evidence selection",
        "",
        "Each chart is listed under the S18 action selected when it was saved.",
        "",
    ]
    for action_id, label in S18_ACTION_LABELS.items():
        if not grouped[action_id]:
            continue
        lines.append(f"## {action_id} - {label}")
        lines.append("")
        for trial_dir in grouped[action_id]:
            relative = trial_dir.relative_to(output_dir).as_posix()
            lines.append(f"- [{trial_dir.name}]({relative}/)")
        lines.append("")
    for selection in STRIP_CHART_SELECTION_LABELS:
        if not grouped_selection[selection]:
            continue
        lines.append(f"## {selection}")
        lines.append("")
        for trial_dir in grouped_selection[selection]:
            relative = trial_dir.relative_to(output_dir).as_posix()
            lines.append(f"- [{trial_dir.name}]({relative}/)")
        lines.append("")
    if unselected:
        lines.extend(["## Unselected", ""])
        for trial_dir in unselected:
            relative = trial_dir.relative_to(output_dir).as_posix()
            lines.append(f"- [{trial_dir.name}]({relative}/)")
        lines.append("")

    (output_dir / "S18_strip_chart_sort.md").write_text(
        "\n".join(lines),
        encoding="utf-8",
    )


def analyze_strip_chart(records):
    if not records:
        return None

    temperatures = [item["temperature_C"] for item in records]
    times = [item["time_s"] for item in records]
    late_start = max(0, math.floor(len(records) * 0.8))
    steady_temperature = sum(temperatures[late_start:]) / len(temperatures[late_start:])
    start_temperature = temperatures[0]
    setpoint = records[0]["setpoint_C"]
    approach_direction = 1 if setpoint >= start_temperature else -1

    extrema = []
    for index in range(1, len(records) - 1):
        previous = temperatures[index - 1]
        current = temperatures[index]
        following = temperatures[index + 1]
        if current > previous and current > following:
            extrema.append((index, "maximum"))
        elif current < previous and current < following:
            extrema.append((index, "minimum"))

    peak_kind = "maximum" if approach_direction > 0 else "minimum"
    first_peak = next(
        (index for index, kind in extrema if kind == peak_kind),
        None,
    )
    overshoot = (
        approach_direction * (temperatures[first_peak] - steady_temperature)
        if first_peak is not None
        else None
    )

    crossings = []
    if first_peak is not None:
        for index in range(first_peak, len(records) - 1):
            first_delta = temperatures[index] - steady_temperature
            next_delta = temperatures[index + 1] - steady_temperature
            if first_delta * next_delta < 0:
                fraction = -first_delta / (next_delta - first_delta)
                crossing_time = times[index] + fraction * (times[index + 1] - times[index])
                crossings.append(crossing_time)

    later_peaks = [
        {
            "time_s": times[index],
            "temperature_C": temperatures[index],
            "deviation_C": abs(temperatures[index] - steady_temperature),
            "kind": kind,
        }
        for index, kind in extrema
        if first_peak is not None and index > first_peak
    ]
    peak_deviations = [peak["deviation_C"] for peak in later_peaks]
    peaks_decay = bool(peak_deviations) and all(
        later <= earlier for earlier, later in zip(peak_deviations, peak_deviations[1:])
    )

    signed_pwm = [
        item["pwm"] if item["heat_cool"] == 1 else -item["pwm"]
        for item in records
    ]
    saturation_intervals = []
    saturation_start = None
    for index, item in enumerate(records):
        saturated = item["pwm"] >= 255
        if saturated and saturation_start is None:
            saturation_start = index
        if saturation_start is not None and (
            not saturated or index == len(records) - 1
        ):
            saturation_end = index if saturated else index - 1
            saturation_intervals.append(
                {
                    "start_time_s": times[saturation_start],
                    "end_time_s": times[saturation_end],
                    "duration_s": times[saturation_end] - times[saturation_start],
                }
            )
            saturation_start = None

    kp_gains = [
        item.get("kp_pwm_per_C")
        for item in records
        if item.get("kp_pwm_per_C") is not None
    ]
    ki_gains = [
        item.get("ki_pwm_per_C_s")
        for item in records
        if item.get("ki_pwm_per_C_s") is not None
    ]
    sample_intervals = [
        item["sample_interval_s"]
        for item in records
        if item["sample_interval_s"] > 0
    ]
    initial_temperatures = []
    prior_step = None
    prior_setpoint = None
    for item in records:
        step = item["schedule_step"]
        if (
            (step >= 0 and step != prior_step)
            or (step == -1 and (step != prior_step or item["setpoint_C"] != prior_setpoint))
        ):
            initial_temperatures.append(item["step_initial_temperature_C"])
            prior_step = step
            prior_setpoint = item["setpoint_C"]
    return {
        "start_temperature_C": start_temperature,
        "setpoint_C": setpoint,
        "steady_temperature_C": steady_temperature,
        "steady_window_start_s": times[late_start],
        "first_peak": (
            {
                "time_s": times[first_peak],
                "temperature_C": temperatures[first_peak],
            }
            if first_peak is not None
            else None
        ),
        "overshoot_C": overshoot,
        "later_crossings_s": crossings,
        "later_peaks": later_peaks,
        "later_peaks_decay": peaks_decay,
        "signed_pwm_min": min(signed_pwm),
        "signed_pwm_max": max(signed_pwm),
        "saturation_intervals": saturation_intervals,
        "kp_min": min(kp_gains) if kp_gains else None,
        "kp_max": max(kp_gains) if kp_gains else None,
        "ki_min": min(ki_gains) if ki_gains else None,
        "ki_max": max(ki_gains) if ki_gains else None,
        "control_modes": sorted({item["control_mode"] for item in records}),
        "run_label": records[0]["run_label"],
        "initial_temperatures_C": initial_temperatures,
        "sample_interval_s": sample_intervals,
        "pwm_limit": max(item["pwm_limit"] for item in records),
        "anti_windup": records[0]["anti_windup"],
    }


def format_strip_chart_report(
    trial_number: int,
    analysis,
    s18_action_id: str = "",
):
    first_peak = analysis["first_peak"]
    if first_peak is None:
        peak_description = "No local peak detected."
        overshoot_description = "Not available (no local peak detected)."
    else:
        peak_description = (
            f"{first_peak['temperature_C']:.2f} °C at "
            f"{first_peak['time_s']:.2f} s"
        )
        overshoot_description = f"{analysis['overshoot_C']:.2f} °C relative to T_ss"

    if analysis["kp_min"] is None:
        gain_description = "not recorded"
    elif analysis["kp_min"] == analysis["kp_max"]:
        gain_description = f"{analysis['kp_min']:g} PWM/°C"
    else:
        gain_description = (
            f"{analysis['kp_min']:g}–{analysis['kp_max']:g} PWM/°C "
            "(varied during run)"
        )
    ki_description = (
        "not recorded"
        if analysis["ki_min"] is None
        else (
            f"{analysis['ki_min']:g}–{analysis['ki_max']:g} "
            "PWM/(°C s)"
            if analysis["ki_min"] != analysis["ki_max"]
            else f"{analysis['ki_min']:g} PWM/(°C s)"
        )
    )

    crossings = (
        ", ".join(f"{time_s:.2f} s" for time_s in analysis["later_crossings_s"])
        or "none observed"
    )
    peaks = analysis["later_peaks"]
    if peaks:
        peak_description_later = "; ".join(
            f"{peak['kind']} {peak['temperature_C']:.2f} °C at "
            f"{peak['time_s']:.2f} s (|T − T_ss|={peak['deviation_C']:.2f} °C)"
            for peak in peaks
        )
        if len(peaks) == 1:
            decay_description = "only one later peak; decay trend cannot be determined"
        elif analysis["later_peaks_decay"]:
            decay_description = "later peak deviations are non-increasing"
        else:
            decay_description = "later peak deviations are not monotonically decreasing"
        peaks_description = f"{peak_description_later}; {decay_description}"
    else:
        peaks_description = "No later local peaks detected."

    intervals = analysis["saturation_intervals"]
    saturation_description = (
        "; ".join(
            f"{interval['start_time_s']:.2f}–{interval['end_time_s']:.2f} s "
            f"({interval['duration_s']:.2f} s)"
            for interval in intervals
        )
        if intervals
        else "none observed"
    )

    return "\n".join(
        [
            f"Trial {trial_number:03d} strip-chart analysis",
            f"Run label: {analysis['run_label'] or 'Unlabeled'}",
            (
                "S18 evidence selection: "
                f"{s18_action_id}: {S18_ACTION_LABELS[s18_action_id]}"
                if s18_action_id in S18_ACTION_LABELS
                else (
                    f"S18 evidence selection: {s18_action_id}"
                    if s18_action_id in STRIP_CHART_SELECTION_LABELS
                    else "S18 evidence selection: None selected"
                )
            ),
            f"Starting temperature: {analysis['start_temperature_C']:.2f} °C",
            f"Setpoint: {analysis['setpoint_C']:.2f} °C",
            f"K_p: {gain_description}",
            f"K_i: {ki_description}",
            f"Controller mode(s): {', '.join(analysis['control_modes'])}",
            (
                "Initial temperature(s) for the recorded setpoint steps: "
                + ", ".join(f"{value:.2f} °C" for value in analysis["initial_temperatures_C"])
            ),
            f"PWM limit: ±{analysis['pwm_limit']} counts",
            f"Anti-windup: {analysis['anti_windup']}",
            (
                "Sample interval (min/mean/max): "
                f"{min(analysis['sample_interval_s']):.3f}/"
                f"{sum(analysis['sample_interval_s']) / len(analysis['sample_interval_s']):.3f}/"
                f"{max(analysis['sample_interval_s']):.3f} s"
                if analysis["sample_interval_s"]
                else "Sample interval: not available"
            ),
            (
                f"T_ss: {analysis['steady_temperature_C']:.2f} °C "
                f"(mean of final 20% of samples, from "
                f"{analysis['steady_window_start_s']:.2f} s)"
            ),
            f"First peak: {peak_description}",
            f"Overshoot relative to T_ss: {overshoot_description}",
            f"Later crossings of T_ss: {crossings}",
            f"Later peaks: {peaks_description}",
            (
                "Signed PWM (heat positive, cool negative): "
                f"{analysis['signed_pwm_min']:+d} to {analysis['signed_pwm_max']:+d} counts"
            ),
            f"PWM saturation (|PWM| = 255): {saturation_description}",
        ]
    )


def create_strip_chart(
    records,
    trial_number: int,
    output_dir: Path,
    run_label: str = "",
    s18_action_id: str = "",
):
    if not records:
        return None

    ensure_s18_strip_chart_folders(output_dir)
    analysis = analyze_strip_chart(records)
    category_dir = output_dir / s18_strip_chart_folder(s18_action_id)
    trial_dir = category_dir / f"trial_{trial_number:03d}"
    trial_dir.mkdir(parents=True, exist_ok=False)
    chart = pg.GraphicsLayoutWidget()
    chart_title = s18_strip_chart_title(
        s18_action_id,
        run_label,
        trial_number,
    )
    chart.setWindowTitle(
        f"{chart_title}: "
        f"T_start={analysis['start_temperature_C']:.2f} °C, "
        f"T_set={analysis['setpoint_C']:.2f} °C, "
        f"T_ss={analysis['steady_temperature_C']:.2f} °C, "
        f"K_p={analysis['kp_min']:g} PWM/°C"
    )
    temperature_plot = chart.addPlot(row=0, col=0)
    configure_temperature_plot(
        temperature_plot,
        title=chart_title,
    )
    add_temperature_series(temperature_plot, records)
    chart.resize(1200, 900)

    chart_path = trial_dir / "strip_chart.png"
    ImageExporter(chart.ci).export(str(chart_path))

    data_path = trial_dir / "trace.csv"
    with data_path.open("w", encoding="utf-8", newline="") as data_file:
        data_file.write(",".join(DATA_RECORD_HEADER) + "\n")
        for item in records:
            data_file.write(item["raw_record"] + "\n")

    report_path = trial_dir / "analysis.txt"
    report_path.write_text(
        format_strip_chart_report(trial_number, analysis, s18_action_id) + "\n",
        encoding="utf-8",
    )
    update_s18_strip_chart_sort(output_dir)
    chart.close()
    return chart_path


class SerialWorker(QtCore.QThread):
    line_received = QtCore.Signal(str)
    status_changed = QtCore.Signal(str, bool)

    def __init__(self, port: str, baud: int):
        super().__init__()
        self.port = port
        self.baud = baud
        self.commands = queue.Queue()
        self.stop_requested = threading.Event()

    def send_line(self, command: str):
        self.commands.put(f"{command}\n")

    def send_command(self, pwm: int, direction: str):
        self.send_line(f"SET PWM {pwm} DIR {direction}")

    def send_setpoint(self, setpoint_c: float):
        self.send_line(f"SETPOINT {setpoint_c:.1f}")

    def send_mode(self, mode: str):
        self.send_line(f"SET MODE {mode.upper()}")

    def send_gains(self, kp: float, ki: float):
        self.send_line(f"SET KP {kp:.3f}")
        self.send_line(f"SET KI {ki:.5f}")

    def send_sinusoid(self, center_c: float, amplitude_c: float, period_s: int):
        self.send_line(
            f"SET SINE {center_c:.2f} {amplitude_c:.2f} {period_s * 1000}"
        )

    def send_diagnostic_sinusoid(
        self, center_c: float, amplitude_c: float, period_s: int
    ):
        self.send_line(
            f"SET DIAG {center_c:.2f} {amplitude_c:.2f} {period_s * 1000}"
        )

    def stop(self):
        self.send_line("STOP")
        self.stop_requested.set()
        self.wait(2500)

    def run(self):
        try:
            with serial.Serial(
                self.port,
                self.baud,
                timeout=0.5,
                write_timeout=1.0,
            ) as connection:
                self.stop_requested.wait(2.0)
                if self.stop_requested.is_set():
                    return
                connection.reset_input_buffer()
                self.status_changed.emit(f"Connected: {self.port} at {self.baud} baud", True)

                while True:
                    while True:
                        try:
                            command = self.commands.get_nowait()
                        except queue.Empty:
                            break
                        connection.write(command.encode("ascii"))

                    if self.stop_requested.is_set():
                        break

                    raw_line = connection.readline()
                    if raw_line:
                        self.line_received.emit(
                            raw_line.decode("utf-8", errors="replace").rstrip("\r\n")
                        )
        except (serial.SerialException, OSError) as exc:
            self.status_changed.emit(f"Serial unavailable: {exc}", False)


class CalibrationWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Module 8 Multi-frequency TEC Control")
        self.resize(1250, 900)
        self.records = deque(maxlen=6000)
        self.run_records = []
        self.sine_amplitude_temperature_c = 16.0
        self.sine_amplitude_pwm = 50.0
        self.evidence_segments: dict[int, list[dict]] = {}
        self.last_evidence_update_at = 0.0
        self.strip_chart_trial_number = next_strip_chart_trial_number(STRIP_CHART_DIR)
        run_timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.csv_path = CSV_PATH.with_name(
            f"{CSV_PATH.stem}_{run_timestamp}{CSV_PATH.suffix}"
        )
        self.csv_file = None
        self.closing = False
        self.serial_ready = False
        self.data_collection_paused = False
        self.last_valid_record_at = None
        self.malformed_record_count = 0
        self.latest_temperature_c = None
        self.latest_ambient_c = None
        self.latest_measurement_time_s = None
        self.run_initial_temperature_c = None
        self.step_initial_temperature_c = None
        self.last_recorded_run_segment = None
        self.temperature_cutoff_tripped = False
        self.schedule_uploaded = False
        self.schedule_uploaded_mode = None
        self.schedule_upload_pending = False
        self.schedule_active = False
        self.schedule_held = False
        self.schedule_step = 0
        self.schedule_total_steps = 0

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        main_layout = QtWidgets.QHBoxLayout(central)
        left_panel = QtWidgets.QWidget()
        left_layout = QtWidgets.QVBoxLayout(left_panel)
        left_layout.setAlignment(QtCore.Qt.AlignmentFlag.AlignTop)
        main_layout.addWidget(left_panel, 2)

        controls = QtWidgets.QVBoxLayout()
        output_controls = QtWidgets.QHBoxLayout()
        self.heat_button = QtWidgets.QRadioButton("Heat")
        self.cool_button = QtWidgets.QRadioButton("Cool")
        self.heat_button.setChecked(True)
        self.heat_button.setStyleSheet(f"color: {HEAT_COLOR}; font-weight: 600")
        self.cool_button.setStyleSheet(f"color: {COOL_COLOR}; font-weight: 600")
        direction_group = QtWidgets.QButtonGroup(self)
        direction_group.setExclusive(True)
        direction_group.addButton(self.heat_button)
        direction_group.addButton(self.cool_button)

        output_controls.addWidget(QtWidgets.QLabel("Direction"))
        output_controls.addWidget(self.heat_button)
        output_controls.addWidget(self.cool_button)
        output_controls.addStretch(1)
        self.stop_button = QtWidgets.QPushButton("PWM 0")
        output_controls.addWidget(self.stop_button)
        self.pause_collection_button = QtWidgets.QPushButton("Pause")
        self.pause_collection_button.setCheckable(True)
        self.pause_collection_button.setFixedWidth(72)
        self.pause_collection_button.setToolTip(
            "Pause plotting; every valid serial record continues to be saved."
        )
        output_controls.addWidget(self.pause_collection_button)
        controls.addLayout(output_controls)

        pwm_controls = QtWidgets.QHBoxLayout()
        pwm_controls.addWidget(QtWidgets.QLabel("PWM"))
        self.pwm_slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.pwm_slider.setRange(0, 255)
        self.pwm_slider.setValue(0)
        self.pwm_slider.setMinimumWidth(220)
        pwm_controls.addWidget(self.pwm_slider, 1)

        self.pwm_value = QtWidgets.QLabel("0")
        self.pwm_value.setMinimumWidth(36)
        self.pwm_value.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
        pwm_controls.addWidget(self.pwm_value)
        controls.addLayout(pwm_controls)
        left_layout.addLayout(controls)

        control_mode = QtWidgets.QVBoxLayout()
        self.control_mode_value = QtWidgets.QComboBox()
        self.control_mode_value.addItem("Manual", "manual")
        self.control_mode_value.addItem("Diagnostic raw sine", "diag_sine")
        self.control_mode_value.addItem(
            "Diagnostic heating sine", "diag_heat"
        )
        self.control_mode_value.addItem("Open-loop feedforward", "open")
        self.control_mode_value.addItem("P control", "p")
        self.control_mode_value.addItem("PI control", "pi")
        self.setpoint_value = QtWidgets.QDoubleSpinBox()
        self.setpoint_value.setRange(MIN_COMMAND_TEMPERATURE_C, MAX_SAFE_TEMPERATURE_C)
        self.setpoint_value.setDecimals(1)
        self.setpoint_value.setSuffix(" °C")
        self.setpoint_value.setValue(33.0)
        self.setpoint_value.setEnabled(False)
        self.kp_value = QtWidgets.QDoubleSpinBox()
        self.kp_value.setRange(0.0, 100.0)
        self.kp_value.setSingleStep(0.5)
        self.kp_value.setDecimals(1)
        self.kp_value.setSuffix(" PWM/°C")
        self.kp_value.setValue(KP_PWM_PER_C)
        self.kp_value.setEnabled(False)
        self.ki_value = QtWidgets.QDoubleSpinBox()
        self.ki_value.setRange(0.0, 100.0)
        self.ki_value.setSingleStep(0.01)
        self.ki_value.setDecimals(4)
        self.ki_value.setSuffix(" PWM/(°C s)")
        self.ki_value.setValue(5.0)
        self.ki_value.setEnabled(False)
        self.zero_integral_button = QtWidgets.QPushButton("Zero integral")
        self.zero_integral_button.setEnabled(False)
        mode_row = QtWidgets.QHBoxLayout()
        mode_row.addWidget(QtWidgets.QLabel("Controller"))
        mode_row.addWidget(self.control_mode_value, 1)
        setpoint_row = QtWidgets.QHBoxLayout()
        setpoint_row.addWidget(QtWidgets.QLabel("Setpoint"))
        setpoint_row.addWidget(self.setpoint_value, 1)
        gains_row = QtWidgets.QHBoxLayout()
        gains_row.addWidget(QtWidgets.QLabel("Kp"))
        gains_row.addWidget(self.kp_value, 1)
        gains_row.addWidget(QtWidgets.QLabel("Ki"))
        gains_row.addWidget(self.ki_value, 1)
        gains_row.addWidget(self.zero_integral_button)
        control_mode.addLayout(mode_row)
        control_mode.addLayout(setpoint_row)
        control_mode.addLayout(gains_row)
        left_layout.addLayout(control_mode)

        schedule_row = QtWidgets.QHBoxLayout()
        self.sine_center_value = QtWidgets.QDoubleSpinBox()
        self.sine_center_value.setRange(
            MIN_COMMAND_TEMPERATURE_C, MAX_SAFE_TEMPERATURE_C
        )
        self.sine_center_value.setDecimals(1)
        self.sine_center_value.setValue(40.0)
        self.sine_center_value.setSuffix(" °C")
        self.sine_amplitude_value = QtWidgets.QDoubleSpinBox()
        self.sine_amplitude_value.setRange(0.0, 25.0)
        self.sine_amplitude_value.setDecimals(1)
        self.sine_amplitude_value.setValue(self.sine_amplitude_temperature_c)
        self.sine_amplitude_value.setSuffix(" °C")
        self.sine_amplitude_label = QtWidgets.QLabel("Tb")
        self.sine_period_value = QtWidgets.QSpinBox()
        self.sine_period_value.setRange(100, 3600)
        self.sine_period_value.setSingleStep(50)
        self.sine_period_value.setValue(100)
        self.sine_period_value.setSuffix(" s")
        self.sine_button = QtWidgets.QPushButton("Start sinusoid")
        self.sine_button.setCheckable(True)
        self.sine_button.setToolTip(
            "For DIAG_SINE, u_b is entered directly in PWM counts around room "
            "temperature; u_a=0 and the measured-temperature cutoff remains "
            "active. For DIAG_HEAT, "
            "Ta and Tb define a heating-only waveform using S18.5. For OPEN/P/PI, "
            "they define the temperature setpoint schedule. Period must be >= 100 s."
        )
        schedule_row.addWidget(QtWidgets.QLabel("Ta"))
        schedule_row.addWidget(self.sine_center_value)
        schedule_row.addWidget(self.sine_amplitude_label)
        schedule_row.addWidget(self.sine_amplitude_value)
        schedule_row.addWidget(QtWidgets.QLabel("Period"))
        schedule_row.addWidget(self.sine_period_value)
        schedule_row.addWidget(self.sine_button)
        left_layout.addLayout(schedule_row)

        schedule_group = QtWidgets.QGroupBox("Multi-frequency schedule")
        schedule_layout = QtWidgets.QVBoxLayout(schedule_group)
        self.schedule_table = QtWidgets.QTableWidget(1, 4)
        self.schedule_table.setHorizontalHeaderLabels(
            ["Duration (s)", "Mean (°C)", "Amplitude (°C)", "Period (s)"]
        )
        self.schedule_table.horizontalHeader().setSectionResizeMode(
            QtWidgets.QHeaderView.ResizeMode.Stretch
        )
        self.schedule_table.setSelectionBehavior(
            QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows
        )
        self.schedule_table.setMaximumHeight(150)
        for column, value in enumerate(("600", "40.0", "16.0", "100")):
            self.schedule_table.setItem(
                0, column, QtWidgets.QTableWidgetItem(value)
            )
        schedule_layout.addWidget(self.schedule_table)

        schedule_buttons = QtWidgets.QHBoxLayout()
        self.add_schedule_step_button = QtWidgets.QPushButton("Add step")
        self.remove_schedule_step_button = QtWidgets.QPushButton("Remove step")
        self.send_schedule_button = QtWidgets.QPushButton("Send schedule")
        self.start_schedule_button = QtWidgets.QPushButton("Start schedule")
        self.hold_schedule_button = QtWidgets.QPushButton("Hold step")
        self.extend_schedule_value = QtWidgets.QSpinBox()
        self.extend_schedule_value.setRange(1, MAX_SCHEDULE_DURATION_S)
        self.extend_schedule_value.setValue(60)
        self.extend_schedule_value.setSuffix(" s")
        self.extend_schedule_button = QtWidgets.QPushButton("Extend by")
        for widget in (
            self.add_schedule_step_button,
            self.remove_schedule_step_button,
            self.send_schedule_button,
            self.start_schedule_button,
            self.hold_schedule_button,
        ):
            schedule_buttons.addWidget(widget)
        schedule_layout.addLayout(schedule_buttons)
        extension_row = QtWidgets.QHBoxLayout()
        extension_row.addWidget(QtWidgets.QLabel("Extend active step by"))
        extension_row.addWidget(self.extend_schedule_value)
        extension_row.addWidget(self.extend_schedule_button)
        schedule_layout.addLayout(extension_row)
        self.schedule_status_value = QtWidgets.QLabel(
            "Schedule not sent. Use DIAG_HEAT, OPEN, P, or PI mode."
        )
        schedule_layout.addWidget(self.schedule_status_value)
        left_layout.addWidget(schedule_group)

        run_details = QtWidgets.QHBoxLayout()
        self.run_label_value = QtWidgets.QLineEdit()
        self.run_label_value.setPlaceholderText("e.g. open loop, 100 s")
        self.run_label_value.setToolTip(
            "Label this Module 8 control-mode or frequency-comparison run."
        )
        run_details.addWidget(QtWidgets.QLabel("Run label"))
        run_details.addWidget(self.run_label_value, 1)
        left_layout.addLayout(run_details)

        evidence_group = QtWidgets.QGroupBox(
            "S18 evidence (eligible runs update automatically)"
        )
        evidence_layout = QtWidgets.QVBoxLayout(evidence_group)
        evidence_action_row = QtWidgets.QHBoxLayout()
        self.evidence_action_value = QtWidgets.QComboBox()
        self.evidence_action_value.addItem(
            "Select an S18 action for a written observation", ""
        )
        for action_id, label in S18_ACTION_LABELS.items():
            self.evidence_action_value.addItem(f"{action_id}: {label}", action_id)
        for selection in STRIP_CHART_SELECTION_LABELS:
            self.evidence_action_value.addItem(selection, selection)
        evidence_action_row.addWidget(self.evidence_action_value, 2)
        self.evidence_reference_value = QtWidgets.QLineEdit()
        self.evidence_reference_value.setPlaceholderText(
            "Evidence reference/path (for manual checks)"
        )
        evidence_action_row.addWidget(self.evidence_reference_value, 2)
        evidence_layout.addLayout(evidence_action_row)

        evidence_notes_row = QtWidgets.QHBoxLayout()
        self.evidence_result_value = QtWidgets.QLineEdit()
        self.evidence_result_value.setPlaceholderText("Principal result / observation")
        evidence_notes_row.addWidget(self.evidence_result_value, 2)
        self.evidence_departure_value = QtWidgets.QLineEdit()
        self.evidence_departure_value.setPlaceholderText(
            "Departure from procedure or remaining checks"
        )
        evidence_notes_row.addWidget(self.evidence_departure_value, 2)
        self.record_evidence_button = QtWidgets.QPushButton("Record observation")
        evidence_notes_row.addWidget(self.record_evidence_button)
        evidence_layout.addLayout(evidence_notes_row)
        left_layout.addWidget(evidence_group)

        readouts = QtWidgets.QVBoxLayout()
        self.temperature_value = QtWidgets.QLabel("Temperature: -- °C")
        self.time_value = QtWidgets.QLabel("Time: -- s")
        self.measured_pwm_value = QtWidgets.QLabel("Measured PWM: --")
        self.measured_direction = QtWidgets.QLabel("Direction: --")
        self.error_value = QtWidgets.QLabel("Error (T_set − T): -- °C")
        self.control_terms_value = QtWidgets.QLabel(
            "uP: -- PWM    uI: -- PWM    requested/applied: --/-- PWM"
        )
        self.live_control_value = QtWidgets.QLabel(
            "State: --    Mode: --    Segment: --    Setpoint: -- °C    "
            "Tref: -- °C    Feedforward: -- PWM    Raw/applied: --/-- PWM"
        )
        for readout in (
            self.temperature_value,
            self.time_value,
            self.measured_pwm_value,
            self.measured_direction,
            self.error_value,
        ):
            readouts.addWidget(readout)
        left_layout.addLayout(readouts)
        left_layout.addWidget(self.control_terms_value)
        left_layout.addWidget(self.live_control_value)

        safety_controls = QtWidgets.QHBoxLayout()
        self.reset_cutoff_button = QtWidgets.QPushButton("Reset temperature cutoff")
        self.reset_cutoff_button.setEnabled(False)
        safety_controls.addStretch(1)
        safety_controls.addWidget(self.reset_cutoff_button)
        left_layout.addLayout(safety_controls)
        left_layout.addStretch(1)

        self.temperature_plot = pg.PlotWidget(title="Temperature vs Time")
        configure_temperature_plot(self.temperature_plot)
        self.temperature_curves = add_temperature_series(self.temperature_plot, [])
        main_layout.addWidget(self.temperature_plot, 3)

        self.status_label = QtWidgets.QLabel(f"Connecting to {SERIAL_PORT}...")
        self.statusBar().addWidget(self.status_label, 1)

        self.command_timer = QtCore.QTimer(self)
        self.command_timer.setSingleShot(True)
        self.command_timer.setInterval(120)
        self.command_timer.timeout.connect(self.send_current_command)
        self.record_timeout_timer = QtCore.QTimer(self)
        self.record_timeout_timer.setInterval(1000)
        self.record_timeout_timer.timeout.connect(self.check_record_timeout)
        self.record_timeout_timer.start()
        self.schedule_upload_timer = QtCore.QTimer(self)
        self.schedule_upload_timer.setSingleShot(True)
        self.schedule_upload_timer.setInterval(15000)
        self.schedule_upload_timer.timeout.connect(
            self.on_schedule_upload_timeout
        )

        self.pwm_slider.valueChanged.connect(self.on_pwm_changed)
        self.heat_button.toggled.connect(self.on_direction_changed)
        self.cool_button.toggled.connect(self.on_direction_changed)
        self.control_mode_value.currentIndexChanged.connect(self.on_control_mode_changed)
        self.setpoint_value.valueChanged.connect(self.on_setpoint_changed)
        self.kp_value.valueChanged.connect(self.on_kp_changed)
        self.ki_value.valueChanged.connect(self.on_ki_changed)
        self.zero_integral_button.clicked.connect(self.zero_integral)
        self.stop_button.clicked.connect(self.stop_output)
        self.pause_collection_button.toggled.connect(self.on_collection_paused)
        self.reset_cutoff_button.clicked.connect(self.reset_temperature_cutoff)
        self.record_evidence_button.clicked.connect(self.record_manual_evidence)
        self.sine_button.toggled.connect(self.on_sinusoid_toggled)
        self.sine_center_value.valueChanged.connect(self.on_sinusoid_parameters_changed)
        self.sine_amplitude_value.valueChanged.connect(
            self.on_sinusoid_amplitude_changed
        )
        self.sine_period_value.valueChanged.connect(self.on_sinusoid_parameters_changed)
        self.schedule_table.itemChanged.connect(self.on_schedule_edited)
        self.add_schedule_step_button.clicked.connect(self.add_schedule_step)
        self.remove_schedule_step_button.clicked.connect(self.remove_schedule_step)
        self.send_schedule_button.clicked.connect(self.send_schedule)
        self.start_schedule_button.clicked.connect(self.start_schedule)
        self.hold_schedule_button.clicked.connect(self.toggle_schedule_hold)
        self.extend_schedule_button.clicked.connect(self.extend_schedule)

        self.initialize_controller()

        self.plot_timer = QtCore.QTimer(self)
        self.plot_timer.timeout.connect(self.update_plots)
        self.plot_timer.start(PLOT_UPDATE_MS)

        self.serial_worker = SerialWorker(SERIAL_PORT, BAUD_RATE)
        self.serial_worker.line_received.connect(self.on_serial_line)
        self.serial_worker.status_changed.connect(self.on_serial_status)
        self.serial_worker.start()
        self.set_controls_enabled(False)

    def initialize_controller(self):
        self.control_mode_value.setCurrentIndex(0)
        self.pwm_slider.setValue(0)
        self.heat_button.setChecked(True)
        self.control_terms_value.setText(
            "Raw command: 0.00 PWM    Feedforward: 0.00 PWM    Cooling ratio: --"
        )

    def schedule_steps_from_table(self) -> list[dict]:
        steps = []
        for row in range(self.schedule_table.rowCount()):
            values = []
            for column in range(4):
                item = self.schedule_table.item(row, column)
                values.append("" if item is None else item.text().strip())
            steps.append(
                {
                    "duration_s": values[0],
                    "mean_c": values[1],
                    "amplitude_c": values[2],
                    "period_s": values[3],
                }
            )
        return steps

    @QtCore.Slot()
    def on_schedule_edited(self, *_):
        self.schedule_uploaded = False
        self.schedule_uploaded_mode = None
        if not self.schedule_upload_pending:
            self.schedule_status_value.setText(
                "Schedule edited; send it to the Arduino before starting."
            )
        self.set_controls_enabled(self.serial_ready)

    @QtCore.Slot()
    def add_schedule_step(self):
        if self.schedule_table.rowCount() >= MAX_SCHEDULE_STEPS:
            self.schedule_status_value.setText(
                f"A schedule can contain at most {MAX_SCHEDULE_STEPS} steps."
            )
            return
        row = self.schedule_table.rowCount()
        self.schedule_table.insertRow(row)
        for column, value in enumerate(("600", "40.0", "16.0", "100")):
            self.schedule_table.setItem(
                row, column, QtWidgets.QTableWidgetItem(value)
            )
        self.schedule_table.selectRow(row)

    @QtCore.Slot()
    def remove_schedule_step(self):
        row = self.schedule_table.currentRow()
        if row < 0:
            self.schedule_status_value.setText(
                "Select a schedule row to remove."
            )
            return
        self.schedule_table.removeRow(row)
        self.schedule_uploaded = False
        self.schedule_uploaded_mode = None
        self.schedule_status_value.setText(
            "Schedule edited; send it to the Arduino before starting."
        )
        self.set_controls_enabled(self.serial_ready)

    @QtCore.Slot()
    def send_schedule(self):
        if (
            not self.serial_ready
            or not self.serial_worker.isRunning()
            or self.schedule_active
        ):
            self.schedule_status_value.setText(
                "Connect to the Arduino and stop any active schedule before sending."
            )
            return
        steps, error = validate_schedule_steps(
            self.schedule_steps_from_table(),
            self.control_mode_value.currentData(),
            self.latest_ambient_c,
        )
        if steps is None:
            self.schedule_status_value.setText(error)
            return

        if self.sine_button.isChecked():
            self.sine_button.setChecked(False)
        self.schedule_uploaded = False
        self.schedule_uploaded_mode = None
        self.schedule_upload_pending = True
        self.schedule_total_steps = len(steps)
        self.serial_worker.send_line("STOP")
        self.serial_worker.send_line(f"SCHED BEGIN {len(steps)}")
        for index, step in enumerate(steps, start=1):
            self.serial_worker.send_line(
                f"SCHED STEP {index} {step['duration_s']} "
                f"{step['mean_c']:.2f} {step['amplitude_c']:.2f} "
                f"{step['period_s']}"
            )
        self.serial_worker.send_line("SCHED COMMIT")
        self.schedule_upload_timer.start()
        self.schedule_status_value.setText("Sending validated schedule to Arduino…")
        self.set_controls_enabled(self.serial_ready)

    @QtCore.Slot()
    def on_schedule_upload_timeout(self):
        if not self.schedule_upload_pending:
            return
        self.schedule_upload_pending = False
        self.schedule_uploaded = False
        self.schedule_uploaded_mode = None
        self.schedule_status_value.setText(
            "No schedule acknowledgment; verify that the matching "
            "multi-frequency Arduino sketch is uploaded and connected."
        )
        self.set_controls_enabled(self.serial_ready)

    @QtCore.Slot()
    def start_schedule(self):
        mode = self.control_mode_value.currentData()
        if (
            not self.serial_ready
            or not self.serial_worker.isRunning()
            or not self.schedule_uploaded
            or self.schedule_active
            or mode not in SCHEDULE_CONTROL_MODES
            or mode != self.schedule_uploaded_mode
        ):
            self.schedule_status_value.setText(
                "Send the schedule in the selected DIAG_HEAT, OPEN, P, or PI "
                "mode before starting."
            )
            return
        if self.sine_button.isChecked():
            self.sine_button.setChecked(False)
        self.serial_worker.send_line("SCHED START")
        self.schedule_status_value.setText("Starting schedule…")

    @QtCore.Slot()
    def toggle_schedule_hold(self):
        if not self.schedule_active or not self.serial_worker.isRunning():
            return
        command = "SCHED RESUME" if self.schedule_held else "SCHED HOLD"
        self.serial_worker.send_line(command)

    @QtCore.Slot()
    def extend_schedule(self):
        if not self.schedule_active or not self.serial_worker.isRunning():
            return
        self.serial_worker.send_line(
            f"SCHED EXTEND {self.extend_schedule_value.value()}"
        )
        self.schedule_status_value.setText(
            f"Requesting a {self.extend_schedule_value.value()} s extension "
            "to the active step…"
        )

    def update_schedule_display(self, measurement: dict):
        self.schedule_active = measurement["schedule_active"]
        self.schedule_held = measurement["schedule_held"]
        self.schedule_step = measurement["schedule_step"]
        self.schedule_total_steps = max(
            self.schedule_total_steps, self.schedule_step
        )
        current_row = self.schedule_step - 1
        if self.schedule_active and 0 <= current_row < self.schedule_table.rowCount():
            if self.schedule_table.currentRow() != current_row:
                self.schedule_table.selectRow(current_row)
        if self.schedule_active:
            duration_ms = measurement["schedule_duration_ms"]
            elapsed_ms = measurement["schedule_elapsed_ms"]
            remaining_s = max(0, math.ceil((duration_ms - elapsed_ms) / 1000))
            duration_s = duration_ms // 1000
            held_text = "held; waveform continues" if self.schedule_held else "running"
            self.schedule_status_value.setText(
                f"Step {self.schedule_step}/{self.schedule_total_steps}: "
                f"{held_text}, {remaining_s} s remaining of {duration_s} s; "
                f"Ta={measurement['ta_C']:.2f} °C, "
                f"Tb={measurement['tb_C']:.2f} °C, "
                f"period={measurement['period_ms'] / 1000:g} s."
            )
        elif measurement["schedule_finished"]:
            self.schedule_status_value.setText(
                f"Schedule complete ({self.schedule_step} step(s)); "
                "TEC output is zero."
            )
        elif self.schedule_step > 0:
            self.schedule_status_value.setText(
                f"Schedule inactive at step {self.schedule_step}."
            )
        elif self.schedule_uploaded:
            self.schedule_status_value.setText(
                f"Schedule loaded ({self.schedule_total_steps} step(s)); ready."
            )
        self.hold_schedule_button.setText(
            "Resume step" if self.schedule_held else "Hold step"
        )

    def handle_schedule_message(self, line: str) -> bool:
        if line.startswith("ACK,SCHED,"):
            message = line.split(",")
            action = message[2] if len(message) > 2 else ""
            if action == "BEGIN":
                self.schedule_status_value.setText("Arduino accepted schedule upload.")
            elif action == "STEP":
                self.schedule_status_value.setText(
                    f"Arduino accepted schedule step {message[3]}."
                )
            elif action == "COMMIT":
                self.schedule_upload_timer.stop()
                self.schedule_upload_pending = False
                self.schedule_uploaded = True
                self.schedule_uploaded_mode = (
                    self.control_mode_value.currentData()
                )
                self.schedule_status_value.setText(
                    f"Schedule loaded ({self.schedule_total_steps} step(s)); ready."
                )
            elif action == "START":
                self.schedule_active = True
                self.schedule_status_value.setText("Schedule started.")
            elif action == "HOLD":
                self.schedule_held = True
                self.hold_schedule_button.setText("Resume step")
                self.schedule_status_value.setText(
                    "Step held for settling; sinusoidal phase continues."
                )
            elif action == "RESUME":
                self.schedule_held = False
                self.hold_schedule_button.setText("Hold step")
                self.schedule_status_value.setText("Step timer resumed.")
            elif action == "STOP":
                self.schedule_active = False
                self.schedule_held = False
                self.hold_schedule_button.setText("Hold step")
            elif action == "EXTEND":
                self.schedule_status_value.setText("Active step duration extended.")
            self.set_controls_enabled(self.serial_ready)
            return True
        if line.startswith("ERR,SCHED,"):
            if self.schedule_upload_pending:
                self.schedule_upload_timer.stop()
                self.schedule_upload_pending = False
                self.schedule_uploaded = False
                self.schedule_uploaded_mode = None
            reason = line.removeprefix("ERR,SCHED,").replace("_", " ")
            self.schedule_status_value.setText(f"Arduino rejected schedule command: {reason}.")
            self.set_controls_enabled(self.serial_ready)
            return True
        return False

    def set_controls_enabled(self, enabled: bool):
        controls_available = enabled and not self.temperature_cutoff_tripped
        mode = self.control_mode_value.currentData()
        diagnostic_mode = mode in {"diag_sine", "diag_heat"}
        schedule_mode = mode in SCHEDULE_CONTROL_MODES
        schedule_editable = (
            controls_available
            and not self.schedule_active
            and not self.schedule_upload_pending
        )
        manual_enabled = (
            controls_available and mode == "manual"
        )
        feedback_enabled = controls_available and mode in {"p", "pi"}
        self.heat_button.setEnabled(manual_enabled)
        self.cool_button.setEnabled(manual_enabled)
        self.pwm_slider.setEnabled(manual_enabled)
        self.control_mode_value.setEnabled(
            controls_available and not self.schedule_upload_pending
        )
        self.setpoint_value.setEnabled(
            controls_available and not self.sine_button.isChecked()
            and not diagnostic_mode and not self.schedule_active
        )
        self.kp_value.setEnabled(feedback_enabled)
        pi_enabled = feedback_enabled and self.control_mode_value.currentData() == "pi"
        self.ki_value.setEnabled(pi_enabled)
        self.zero_integral_button.setEnabled(pi_enabled)
        self.sine_button.setEnabled(
            controls_available and mode != "manual" and not self.schedule_active
        )
        self.sine_center_value.setEnabled(
            controls_available and mode != "diag_sine" and not self.schedule_active
        )
        self.sine_amplitude_value.setEnabled(
            controls_available and not self.schedule_active
        )
        self.sine_period_value.setEnabled(
            controls_available and not self.schedule_active
        )
        self.schedule_table.setEnabled(schedule_editable)
        self.add_schedule_step_button.setEnabled(
            schedule_editable
            and self.schedule_table.rowCount() < MAX_SCHEDULE_STEPS
        )
        self.remove_schedule_step_button.setEnabled(
            schedule_editable and self.schedule_table.rowCount() > 0
        )
        self.send_schedule_button.setEnabled(
            schedule_editable and schedule_mode
        )
        self.start_schedule_button.setEnabled(
            controls_available
            and schedule_mode
            and self.schedule_uploaded
            and mode == self.schedule_uploaded_mode
            and not self.schedule_active
            and not self.schedule_upload_pending
        )
        self.hold_schedule_button.setEnabled(
            controls_available and self.schedule_active
        )
        self.extend_schedule_value.setEnabled(
            controls_available and self.schedule_active
        )
        self.extend_schedule_button.setEnabled(
            controls_available and self.schedule_active
        )
        self.stop_button.setEnabled(enabled)
        temperature_is_safe = (
            self.latest_temperature_c is not None
            and tec_temperature_is_within_cutoff(self.latest_temperature_c)
        )
        self.reset_cutoff_button.setEnabled(
            enabled and self.temperature_cutoff_tripped and temperature_is_safe
        )

    def configure_sinusoid_amplitude_input(self, mode: str):
        raw_sine = mode == "diag_sine"
        signals_were_blocked = self.sine_amplitude_value.blockSignals(True)
        if raw_sine:
            self.sine_amplitude_label.setText("u_b")
            self.sine_amplitude_value.setRange(0.0, float(MAX_PWM))
            self.sine_amplitude_value.setDecimals(0)
            self.sine_amplitude_value.setSuffix(" PWM")
            self.sine_amplitude_value.setValue(self.sine_amplitude_pwm)
        else:
            self.sine_amplitude_label.setText("Tb")
            self.sine_amplitude_value.setRange(0.0, 25.0)
            self.sine_amplitude_value.setDecimals(1)
            self.sine_amplitude_value.setSuffix(" °C")
            self.sine_amplitude_value.setValue(
                self.sine_amplitude_temperature_c
            )
        self.sine_amplitude_value.blockSignals(signals_were_blocked)

    def current_direction(self) -> str:
        return "HEAT" if self.heat_button.isChecked() else "COOL"

    @QtCore.Slot(bool)
    def on_collection_paused(self, paused: bool):
        self.data_collection_paused = paused
        self.pause_collection_button.setText("Resume" if paused else "Pause")

    @QtCore.Slot(int)
    def on_pwm_changed(self, value: int):
        self.pwm_value.setText(str(value))
        self.command_timer.start()

    @QtCore.Slot(bool)
    def on_direction_changed(self, checked: bool):
        if checked:
            self.send_current_command()

    @QtCore.Slot()
    def stop_output(self):
        self.pwm_slider.setValue(0)
        self.command_timer.stop()
        if self.serial_ready and self.serial_worker.isRunning():
            self.serial_worker.send_line("STOP")
        if self.sine_button.isChecked():
            self.sine_button.setChecked(False)

    @QtCore.Slot(int)
    def on_control_mode_changed(self, index: int):
        self.command_timer.stop()
        mode = self.control_mode_value.currentData()
        self.configure_sinusoid_amplitude_input(mode)
        if mode == "manual" and self.sine_button.isChecked():
            self.sine_button.setChecked(False)
        self.set_controls_enabled(self.serial_ready)
        if self.serial_ready and self.serial_worker.isRunning():
            self.serial_worker.send_mode(mode)
            if self.sine_button.isChecked():
                self.on_sinusoid_toggled(True)
        if mode == "manual":
            self.send_current_command()
        elif mode == "diag_sine":
            self.sine_center_value.setToolTip(
                "Unused in room-centered diagnostic mode; the measured ambient "
                "temperature is the waveform center."
            )
        else:
            self.sine_center_value.setToolTip("Temperature waveform center Ta.")
        if (
            self.schedule_uploaded
            and self.schedule_uploaded_mode is not None
            and mode != self.schedule_uploaded_mode
        ):
            self.schedule_status_value.setText(
                f"Schedule is loaded for {self.schedule_uploaded_mode.upper()}; "
                "resend it to use the selected mode."
            )

    @QtCore.Slot(float)
    def on_setpoint_changed(self, value: float):
        self.update_error_readout(value)
        if self.serial_ready and self.serial_worker.isRunning():
            self.serial_worker.send_setpoint(value)

    @QtCore.Slot(float)
    def on_kp_changed(self, value: float):
        if self.serial_ready and self.serial_worker.isRunning():
            self.serial_worker.send_line(f"SET KP {value:.3f}")

    @QtCore.Slot(float)
    def on_ki_changed(self, value: float):
        if self.serial_ready and self.serial_worker.isRunning():
            self.serial_worker.send_line(f"SET KI {value:.5f}")

    @QtCore.Slot()
    def zero_integral(self):
        if self.serial_ready and self.serial_worker.isRunning():
            self.serial_worker.send_line("RESET INTEGRAL")

    @QtCore.Slot()
    def send_current_command(self):
        if (
            not self.temperature_cutoff_tripped
            and self.control_mode_value.currentData() == "manual"
            and self.serial_ready
            and self.serial_worker.isRunning()
        ):
            self.serial_worker.send_command(self.pwm_slider.value(), self.current_direction())

    @QtCore.Slot(bool)
    def on_sinusoid_toggled(self, enabled: bool):
        self.set_controls_enabled(self.serial_ready)
        if not self.serial_ready or not self.serial_worker.isRunning():
            return
        if enabled:
            mode = self.control_mode_value.currentData()
            if mode == "manual":
                self.status_label.setText(
                    "Select a diagnostic, open-loop, P, or PI mode before starting the waveform."
                )
                self.sine_button.setChecked(False)
                return
            low = self.sine_center_value.value() - self.sine_amplitude_value.value()
            high = self.sine_center_value.value() + self.sine_amplitude_value.value()
            amplitude_c = self.sine_amplitude_value.value()
            if mode == "diag_sine":
                if self.latest_ambient_c is None:
                    self.status_label.setText(
                        "Wait for a valid DATA record before starting a raw diagnostic."
                    )
                    self.sine_button.setChecked(False)
                    return
                center_c = self.latest_ambient_c
                amplitude_pwm = self.sine_amplitude_value.value()
                amplitude_c = amplitude_pwm * CHI_HEAT_C_PER_PWM
                if not 0.0 < amplitude_pwm <= MAX_PWM:
                    self.status_label.setText(
                        "Raw sine rejected: u_b must be between 1 and 255 PWM."
                    )
                    self.sine_button.setChecked(False)
                    return
                self.serial_worker.send_diagnostic_sinusoid(
                    center_c, amplitude_c, self.sine_period_value.value()
                )
                return
            if mode == "diag_heat":
                if self.latest_ambient_c is None:
                    self.status_label.setText(
                        "Wait for a valid DATA record before starting a raw diagnostic."
                    )
                    self.sine_button.setChecked(False)
                    return
                offset_pwm = (
                    self.sine_center_value.value() - self.latest_ambient_c
                ) / CHI_HEAT_C_PER_PWM
                amplitude_pwm = amplitude_c / CHI_HEAT_C_PER_PWM
                if (
                    low < MIN_COMMAND_TEMPERATURE_C
                    or high > MAX_SAFE_TEMPERATURE_C
                    or self.sine_center_value.value() - amplitude_c
                    <= self.latest_ambient_c
                    or not offset_pwm > amplitude_pwm > 0.0
                    or offset_pwm + amplitude_pwm > MAX_PWM
                ):
                    self.status_label.setText(
                        "Heating sine rejected: S18.5 must yield ua>ub>0, "
                        "ua+ub <= 255, and a temperature range within safety limits."
                    )
                    self.sine_button.setChecked(False)
                    return
                self.serial_worker.send_diagnostic_sinusoid(
                    self.sine_center_value.value(),
                    amplitude_c,
                    self.sine_period_value.value(),
                )
                return
            if low < MIN_COMMAND_TEMPERATURE_C or high > MAX_SAFE_TEMPERATURE_C:
                self.status_label.setText(
                    "Sinusoid rejected: setpoint range must remain within "
                    f"{MIN_COMMAND_TEMPERATURE_C:g}–{MAX_SAFE_TEMPERATURE_C:g} °C."
                )
                self.sine_button.setChecked(False)
                return
            self.serial_worker.send_sinusoid(
                self.sine_center_value.value(),
                self.sine_amplitude_value.value(),
                self.sine_period_value.value(),
            )
            return
        self.serial_worker.send_line("SINE OFF")
        if self.control_mode_value.currentData() not in {"diag_sine", "diag_heat"}:
            self.serial_worker.send_setpoint(self.setpoint_value.value())

    @QtCore.Slot(float)
    def on_sinusoid_amplitude_changed(self, value: float):
        if self.control_mode_value.currentData() == "diag_sine":
            self.sine_amplitude_pwm = value
        else:
            self.sine_amplitude_temperature_c = value
        self.on_sinusoid_parameters_changed()

    def on_sinusoid_parameters_changed(self, *_):
        if self.sine_button.isChecked():
            self.on_sinusoid_toggled(True)

    def update_error_readout(self, setpoint_c: float | None = None):
        if self.latest_temperature_c is None:
            self.error_value.setText("Error (T_set − T): -- °C")
            return

        target = self.setpoint_value.value() if setpoint_c is None else setpoint_c
        error = target - self.latest_temperature_c
        self.error_value.setText(f"Error (T_set − T): {error:.2f} °C")

    def trip_temperature_cutoff(self):
        if not self.temperature_cutoff_tripped:
            self.temperature_cutoff_tripped = True
            if self.serial_ready and self.serial_worker.isRunning():
                self.serial_worker.send_line("STOP")
        self.set_controls_enabled(self.serial_ready)

    @QtCore.Slot()
    def reset_temperature_cutoff(self):
        if not self.temperature_cutoff_tripped or self.latest_temperature_c is None:
            return
        if not tec_temperature_is_within_cutoff(self.latest_temperature_c):
            return

        self.temperature_cutoff_tripped = False
        self.set_controls_enabled(self.serial_ready)
        if self.serial_ready and self.serial_worker.isRunning():
            self.serial_worker.send_line("RESET SAFETY")
        if self.sine_button.isChecked():
            self.on_sinusoid_toggled(True)
        elif self.control_mode_value.currentData() == "manual":
            self.send_current_command()
        else:
            self.serial_worker.send_mode(self.control_mode_value.currentData())

    @QtCore.Slot(str, bool)
    def on_serial_status(self, message: str, ready: bool):
        if self.closing:
            return
        self.serial_ready = ready
        self.status_label.setText(message)
        if self.schedule_upload_pending:
            self.schedule_upload_timer.stop()
            self.schedule_upload_pending = False
        self.schedule_uploaded = False
        self.schedule_uploaded_mode = None
        self.schedule_active = False
        self.schedule_held = False
        self.schedule_step = 0
        self.schedule_total_steps = 0
        if ready:
            self.schedule_status_value.setText(
                "Arduino connected; send the schedule before starting it."
            )
        else:
            self.schedule_status_value.setText(
                "Schedule unavailable while the Arduino is disconnected."
            )
        self.set_controls_enabled(ready)
        if ready:
            self.last_valid_record_at = time.monotonic()
            self.serial_worker.send_setpoint(self.setpoint_value.value())
            self.serial_worker.send_gains(
                self.kp_value.value(),
                self.ki_value.value(),
            )
            self.serial_worker.send_mode(self.control_mode_value.currentData())
            if self.sine_button.isChecked():
                self.on_sinusoid_toggled(True)
            if self.control_mode_value.currentData() == "manual":
                self.send_current_command()

    @QtCore.Slot(str)
    def on_serial_line(self, line: str):
        if self.closing:
            return
        if not line:
            return
        if self.handle_schedule_message(line):
            return
        measurement, error = parse_serial_record(line)
        if measurement is None:
            self.malformed_record_count += 1
            logging.getLogger(__name__).warning(
                "Rejected serial record (%s): %r", error, line
            )
            self.status_label.setText(
                f"Malformed/missing DATA record #{self.malformed_record_count}: "
                f"{error}; received {line[:100]!r}"
            )
            return

        previous_measurement_time_s = self.latest_measurement_time_s
        self.last_valid_record_at = time.monotonic()
        self.update_schedule_display(measurement)
        self.latest_temperature_c = measurement["temperature_C"]
        self.latest_ambient_c = measurement["ambient_C"]
        self.latest_measurement_time_s = measurement["time_s"]
        self.update_error_readout(measurement["setpoint_C"])
        temperature_c = measurement["temperature_C"]
        if (
            measurement["safety"] == 0
            or not tec_temperature_is_within_cutoff(temperature_c)
        ):
            self.trip_temperature_cutoff()
        else:
            self.set_controls_enabled(self.serial_ready)
        device_mode = measurement["control_mode"]
        mode_index = self.control_mode_value.findData(device_mode)
        if mode_index >= 0 and mode_index != self.control_mode_value.currentIndex():
            self.control_mode_value.blockSignals(True)
            self.control_mode_value.setCurrentIndex(mode_index)
            self.control_mode_value.blockSignals(False)
            self.configure_sinusoid_amplitude_input(device_mode)
            self.set_controls_enabled(self.serial_ready)

        run_segment_changed = (
            self.last_recorded_run_segment != measurement["run_segment"]
        )
        if run_segment_changed:
            self.step_initial_temperature_c = temperature_c
            self.last_recorded_run_segment = measurement["run_segment"]
        if self.run_initial_temperature_c is None:
            self.run_initial_temperature_c = temperature_c
        measurement.update(
            run_label=self.run_label_value.text().strip(),
            initial_temperature_C=self.run_initial_temperature_c,
            step_initial_temperature_C=self.step_initial_temperature_c,
            sample_interval_s=(
                0.0
                if previous_measurement_time_s is None
                else max(0.0, measurement["time_s"] - previous_measurement_time_s)
            ),
            pwm_limit=MAX_PWM,
            anti_windup="conditional integration after cooling compensation",
            error_C=measurement["setpoint_C"] - temperature_c,
            signed_pwm=measurement["applied_signed_pwm"],
            u_p_pwm=(
                measurement["raw_command_pwm"]
                if device_mode == "p"
                else 0.0
            ),
            u_i_pwm=0.0,
            requested_pwm=measurement["raw_command_pwm"],
        )
        self.run_records.append(measurement.copy())
        if not self.data_collection_paused:
            self.records.append(measurement)

        signed_pwm = measurement["applied_signed_pwm"]
        direction = "HEAT" if signed_pwm > 0 else "COOL" if signed_pwm < 0 else "OFF"
        color = HEAT_COLOR if signed_pwm > 0 else COOL_COLOR
        self.temperature_value.setText(f"Temperature: {measurement['temperature_C']:.2f} °C")
        self.time_value.setText(f"Time: {measurement['time_s']:.2f} s")
        self.measured_pwm_value.setText(f"Applied PWM: {signed_pwm:+d}")
        self.measured_direction.setText(f"Direction: {direction}")
        self.measured_direction.setStyleSheet(f"color: {color}; font-weight: 600")
        self.control_terms_value.setText(
            f"Raw command: {measurement['raw_command_pwm']:.2f} PWM    "
            f"Feedforward: {measurement['feedforward_pwm']:.2f} PWM    "
            f"Cooling ratio: {measurement['cooling_ratio']:.3f}"
        )
        self.live_control_value.setText(
            f"State: {measurement['operating_state']}    "
            f"Mode: {device_mode.upper()}    Segment: {measurement['run_segment']}    "
            f"Schedule step: {measurement['schedule_step']}    "
            f"Setpoint: {measurement['setpoint_C']:.2f} °C    "
            f"Tref: {measurement['ambient_C']:.2f} °C    "
            f"Raw/applied: {measurement['raw_command_pwm']:.2f}/"
            f"{signed_pwm:+d} PWM"
        )
        try:
            self.write_csv_row(measurement)
        except OSError as exc:
            logging.getLogger(__name__).exception("Could not save DATA record")
            self.status_label.setText(
                f"Valid DATA record received but CSV save failed: {exc}"
            )
        else:
            self.status_label.setText(
                f"Receiving valid DATA records; saved to {self.csv_path.name}"
            )
            segment_records = self.evidence_segments.setdefault(
                measurement["run_segment"], []
            )
            segment_records.append(measurement.copy())
            self.refresh_s18_evidence(
                force=(
                    len(segment_records) == 1
                    or time.monotonic() - self.last_evidence_update_at >= 5.0
                )
            )
        rod_base_c = measurement["rod1_C"]
        if (
            math.isfinite(rod_base_c)
            and rod_base_c >= S18_MAX_ROD_BASE_TEMPERATURE_C
        ):
            self.status_label.setStyleSheet(
                f"color: {HEAT_COLOR}; font-weight: 600"
            )
            self.status_label.setText(
                f"WARNING: rod-base T1 is {rod_base_c:.2f} °C; S18 operating "
                f"ceiling is {S18_MAX_ROD_BASE_TEMPERATURE_C:g} °C. "
                f"Reduce output or press {self.stop_button.text()} to stop. "
                f"{self.status_label.text()}"
            )
        else:
            self.status_label.setStyleSheet("")

    def write_csv_row(self, measurement: dict):
        self.csv_file = append_raw_record(
            self.csv_path,
            self.csv_file,
            measurement["raw_record"],
        )

    def refresh_s18_evidence(self, force: bool = False):
        if not force or not self.evidence_segments:
            return
        grouped: dict[str, list[dict]] = {}
        segment_ids: dict[str, set[int]] = {}
        for segment, records in self.evidence_segments.items():
            if not records:
                continue
            for action_id in s18_actions_for_record(records[-1]):
                grouped.setdefault(action_id, []).extend(records)
                segment_ids.setdefault(action_id, set()).add(segment)

        relative_csv_path = self.csv_path.relative_to(S18_TABLE_PATH.parent)
        csv_link = f"[{self.csv_path.name}]({relative_csv_path.as_posix()})"
        try:
            for action_id, action_records in grouped.items():
                segments = ", ".join(
                    str(number) for number in sorted(segment_ids[action_id])
                )
                update_s18_evidence_table(
                    S18_TABLE_PATH,
                    action_id,
                    f"{csv_link}; run segment(s) {segments}",
                    s18_segment_summary(action_records, action_id),
                    "Automatic run summary only; settling, fits, and procedural "
                    "observations must be checked by the operator.",
                    preserve_departure=True,
                )
        except (OSError, ValueError) as exc:
            logging.getLogger(__name__).exception(
                "Could not automatically refresh S18 evidence"
            )
            self.status_label.setText(f"S18 evidence update failed: {exc}")
            return
        self.last_evidence_update_at = time.monotonic()
        self.status_label.setText(
            f"Saved records and refreshed S18 evidence in {S18_TABLE_PATH.name}"
        )

    @QtCore.Slot()
    def record_manual_evidence(self):
        action_id = self.evidence_action_value.currentData()
        evidence = self.evidence_reference_value.text().strip()
        result = self.evidence_result_value.text().strip()
        departure = self.evidence_departure_value.text().strip()
        if not action_id:
            self.status_label.setText("Select an S18 action before recording evidence.")
            return
        if action_id in STRIP_CHART_SELECTION_LABELS:
            self.status_label.setText(
                f"{action_id} is a strip-chart category, not an S18 evidence action."
            )
            return
        if not evidence or not result or not departure:
            self.status_label.setText(
                "Enter an evidence reference, principal result, and procedure "
                "departure/remaining check."
            )
            return
        try:
            update_s18_evidence_table(
                S18_TABLE_PATH,
                action_id,
                evidence,
                result,
                departure,
            )
        except (OSError, ValueError) as exc:
            logging.getLogger(__name__).exception("Could not update S18 evidence table")
            self.status_label.setText(f"S18 evidence update failed: {exc}")
            return
        self.status_label.setText(
            f"Recorded operator evidence for {action_id} in {S18_TABLE_PATH.name}"
        )

    @QtCore.Slot()
    def check_record_timeout(self):
        if not self.serial_ready or self.last_valid_record_at is None:
            return
        if time.monotonic() - self.last_valid_record_at > 5.0:
            self.status_label.setText(
                "Missing DATA records: no valid Arduino record received for 5 seconds."
            )

    def update_plots(self):
        if not self.records:
            return

        latest_time = self.records[-1]["time_s"]
        visible = [
            item for item in self.records
            if latest_time - WINDOW_SECONDS <= item["time_s"] <= latest_time
        ]
        times = [item["time_s"] for item in visible]
        for curve, (_, key, _) in zip(self.temperature_curves, TEMPERATURE_SERIES):
            curve.setData(times, [item[key] for item in visible])

        start_time = max(0.0, latest_time - WINDOW_SECONDS)
        self.temperature_plot.setXRange(start_time, latest_time, padding=0)

    def closeEvent(self, event):
        self.closing = True
        self.command_timer.stop()
        self.plot_timer.stop()
        self.record_timeout_timer.stop()
        self.schedule_upload_timer.stop()
        self.serial_worker.stop()
        if self.csv_file is not None:
            self.csv_file.close()
        try:
            self.refresh_s18_evidence(force=True)
        except (OSError, ValueError) as exc:
            logging.getLogger(__name__).exception("Could not finalize S18 evidence table")
            self.status_label.setText(f"S18 evidence update failed: {exc}")
        create_strip_chart(
            self.run_records,
            self.strip_chart_trial_number,
            STRIP_CHART_DIR,
            self.run_label_value.text().strip(),
            self.evidence_action_value.currentData() or "",
        )
        super().closeEvent(event)


def main():
    app = QtWidgets.QApplication(sys.argv)
    window = CalibrationWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()