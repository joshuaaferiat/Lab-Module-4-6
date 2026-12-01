#!/usr/bin/env python3
"""Analyze saved Module 8 CSV runs without connecting to the Arduino."""

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from Module_08 import (
    DATA_RECORD_HEADER,
    LEGACY_DATA_RECORD_HEADER,
    MAX_PWM,
    parse_serial_record,
)


CHANNELS = (
    ("TEC", "tec_C"),
    ("T1", "rod1_C"),
    ("T2", "rod2_C"),
    ("T3", "rod3_C"),
    ("T4", "rod4_C"),
    ("T5", "rod5_C"),
)
TWO_PI = 2.0 * math.pi
MULTIFREQUENCY_RECORD_SUFFIX = (
    "schedule_active",
    "schedule_step",
    "schedule_duration_ms",
    "schedule_elapsed_ms",
    "schedule_held",
    "schedule_finished",
)


def load_records(csv_path: Path) -> tuple[list[dict], list[dict]]:
    records = []
    rejected = []
    with csv_path.open(encoding="utf-8", newline="") as source:
        reader = csv.reader(source)
        try:
            header = next(reader)
        except StopIteration as exc:
            raise ValueError(f"{csv_path} is empty") from exc
        header_fields = tuple(header)
        base_header = next(
            (
                candidate
                for candidate in (DATA_RECORD_HEADER, LEGACY_DATA_RECORD_HEADER)
                if header_fields in (
                    candidate,
                    candidate + MULTIFREQUENCY_RECORD_SUFFIX,
                )
            ),
            None,
        )
        if base_header is None:
            raise ValueError(
                f"{csv_path} has an unexpected Module 8 header; "
                "raw DATA records were not modified"
            )
        has_schedule_metadata = len(header_fields) > len(base_header)
        for line_number, fields in enumerate(reader, start=2):
            raw_record = ",".join(fields)
            if len(fields) != len(header_fields):
                rejected.append(
                    {
                        "line_number": line_number,
                        "error": (
                            f"expected {len(header_fields)} columns, "
                            f"received {len(fields)}"
                        ),
                        "raw": raw_record,
                    }
                )
                continue
            measurement, error = parse_serial_record(
                ",".join(fields[: len(base_header)])
            )
            if measurement is not None and has_schedule_metadata:
                try:
                    (
                        active,
                        step,
                        duration_ms,
                        elapsed_ms,
                        held,
                        finished,
                    ) = (int(value) for value in fields[len(base_header) :])
                    if (
                        active not in (0, 1)
                        or held not in (0, 1)
                        or finished not in (0, 1)
                        or not 0 <= step <= 12
                        or duration_ms < 0
                        or elapsed_ms < 0
                        or elapsed_ms > duration_ms
                        or (step > 0 and duration_ms == 0)
                        or (held and not active)
                        or (
                            active
                            and (
                                measurement["control_mode"] not in {"open", "p", "pi"}
                                or not measurement["waveform_active"]
                                or step == 0
                                or duration_ms == 0
                            )
                        )
                        or (
                            finished
                            and (
                                active
                                or measurement["operating_state"]
                                not in {"STOPPED", "SAFETY"}
                                or measurement["applied_signed_pwm"] != 0
                                or step == 0
                                or elapsed_ms != duration_ms
                            )
                        )
                        or (
                            step == 0
                            and (duration_ms != 0 or elapsed_ms != 0 or held)
                        )
                    ):
                        raise ValueError("schedule metadata is inconsistent")
                    measurement.update(
                        schedule_active=bool(active),
                        schedule_step=step,
                        schedule_duration_ms=duration_ms,
                        schedule_elapsed_ms=elapsed_ms,
                        schedule_held=bool(held),
                        schedule_finished=bool(finished),
                    )
                except (TypeError, ValueError) as exc:
                    measurement = None
                    error = f"invalid multi-frequency metadata: {exc}"
            if measurement is None:
                rejected.append(
                    {"line_number": line_number, "error": error, "raw": raw_record}
                )
                continue
            measurement["line_number"] = line_number
            records.append(measurement)
    if not records:
        raise ValueError(
            f"No valid DATA records in {csv_path}; "
            f"{len(rejected)} row(s) were rejected"
        )
    return records, rejected


def inspect_segments(records: list[dict]) -> list[dict]:
    grouped: dict[int, list[dict]] = {}
    for record in records:
        grouped.setdefault(record["run_segment"], []).append(record)
    summaries = []
    for segment, items in sorted(grouped.items()):
        periods = sorted({item["period_ms"] / 1000.0 for item in items})
        modes = sorted({item["control_mode"] for item in items})
        kp_values = [
            item["kp_pwm_per_C"]
            for item in items
            if item.get("kp_pwm_per_C") is not None
        ]
        ki_values = [
            item["ki_pwm_per_C_s"]
            for item in items
            if item.get("ki_pwm_per_C_s") is not None
        ]
        summaries.append(
            {
                "segment": segment,
                "start_s": items[0]["time_s"],
                "end_s": items[-1]["time_s"],
                "samples": len(items),
                "periods_s": periods,
                "modes": modes,
                "kp_range": (
                    [min(kp_values), max(kp_values)] if kp_values else None
                ),
                "ki_range": (
                    [min(ki_values), max(ki_values)] if ki_values else None
                ),
                "states": sorted({item["operating_state"] for item in items}),
                "waveform_active_samples": sum(
                    item["waveform_active"] for item in items
                ),
                "saturated_samples": sum(
                    abs(item["raw_command_pwm"]) >= MAX_PWM
                    or abs(item["applied_signed_pwm"]) >= MAX_PWM
                    for item in items
                ),
                "safety_event_samples": sum(
                    item["operating_state"] == "SAFETY" or item["safety"] == 0
                    for item in items
                ),
                "max_tec_c": max(item["tec_C"] for item in items),
                "max_t1_c": max(
                    (item["rod1_C"] for item in items if math.isfinite(item["rod1_C"])),
                    default=None,
                ),
            }
        )
    return summaries


def fit_harmonic(times: np.ndarray, values: np.ndarray, period_s: float) -> dict:
    if len(times) < 6:
        raise ValueError("A sinusoidal fit needs at least six samples")
    if (
        len(times) != len(values)
        or not math.isfinite(period_s)
        or period_s <= 0.0
        or not np.all(np.isfinite(times))
        or np.any(np.diff(times) <= 0.0)
    ):
        raise ValueError("A sinusoidal fit needs increasing finite times and a positive period")
    if not np.all(np.isfinite(values)):
        raise ValueError("A fitted channel contains non-finite measurements")
    omega = TWO_PI / period_s
    phase_time = omega * times
    design = np.column_stack(
        (np.ones_like(times), np.cos(phase_time), np.sin(phase_time))
    )
    coefficients, _, rank, _ = np.linalg.lstsq(design, values, rcond=None)
    if rank != 3:
        raise ValueError("The sinusoidal fit is rank deficient")
    fitted = design @ coefficients
    residuals = values - fitted
    degrees_of_freedom = len(values) - 3
    residual_variance = float(residuals @ residuals / degrees_of_freedom)
    covariance = residual_variance * np.linalg.inv(design.T @ design)

    mean_c, cosine_c, sine_c = coefficients
    amplitude = math.hypot(cosine_c, sine_c)
    phase = math.atan2(-sine_c, cosine_c)
    if amplitude > 0.0:
        amplitude_gradient = np.array([cosine_c, sine_c]) / amplitude
        phase_gradient = np.array([sine_c, -cosine_c]) / amplitude**2
        harmonic_covariance = covariance[1:, 1:]
        amplitude_se = math.sqrt(
            max(0.0, float(amplitude_gradient @ harmonic_covariance @ amplitude_gradient))
        )
        phase_se = math.sqrt(
            max(0.0, float(phase_gradient @ harmonic_covariance @ phase_gradient))
        )
    else:
        amplitude_se = math.sqrt(max(0.0, float(np.trace(covariance[1:, 1:]))))
        phase_se = math.inf

    return {
        "mean": float(mean_c),
        "mean_se": math.sqrt(max(0.0, float(covariance[0, 0]))),
        "amplitude": float(amplitude),
        "amplitude_se": float(amplitude_se),
        "phase_rad": float(phase),
        "phase_se_rad": float(phase_se),
        "phase_deg": math.degrees(phase),
        "phase_se_deg": math.degrees(phase_se),
        "rms_residual": math.sqrt(float(np.mean(residuals**2))),
        "residual_amplitude": float((np.max(residuals) - np.min(residuals)) / 2.0),
        "fitted": fitted,
        "residuals": residuals,
    }


def fit_line(x: np.ndarray, y: np.ndarray) -> dict:
    if len(x) < 3 or len(x) != len(y):
        raise ValueError("A spatial fit needs at least three sensor positions")
    if not np.all(np.isfinite(x)) or not np.all(np.isfinite(y)):
        raise ValueError("A spatial fit contains non-finite positions or values")
    design = np.column_stack((np.ones_like(x), x))
    coefficients, _, rank, _ = np.linalg.lstsq(design, y, rcond=None)
    if rank != 2:
        raise ValueError("The spatial fit is rank deficient")
    fitted = design @ coefficients
    residuals = y - fitted
    dof = len(x) - 2
    variance = float(residuals @ residuals / dof)
    covariance = variance * np.linalg.inv(design.T @ design)
    total = float(np.sum((y - np.mean(y)) ** 2))
    r_squared = 1.0 if total == 0.0 else 1.0 - float(residuals @ residuals) / total
    return {
        "intercept": float(coefficients[0]),
        "slope": float(coefficients[1]),
        "intercept_se": math.sqrt(max(0.0, float(covariance[0, 0]))),
        "slope_se": math.sqrt(max(0.0, float(covariance[1, 1]))),
        "r_squared": r_squared,
        "fitted": fitted,
        "residuals": residuals,
    }


def measurement_aware_slope_se(
    x: np.ndarray,
    y: np.ndarray,
    x_se: np.ndarray,
    y_se: np.ndarray,
    seed: int,
) -> float:
    rng = np.random.default_rng(seed)
    slopes = []
    for _ in range(1500):
        sampled_x = x + rng.normal(0.0, x_se)
        if np.any(np.diff(sampled_x) <= 0.0):
            continue
        sampled_y = y + rng.normal(0.0, y_se)
        coefficients, _, rank, _ = np.linalg.lstsq(
            np.column_stack((np.ones_like(sampled_x), sampled_x)),
            sampled_y,
            rcond=None,
        )
        if rank == 2:
            slopes.append(float(coefficients[1]))
    if len(slopes) < 100:
        raise ValueError(
            "Too few ordered Monte Carlo samples; check position uncertainties"
        )
    return float(np.std(slopes, ddof=1))


def fit_finite_mean(
    positions_m: np.ndarray,
    means_c: np.ndarray,
    mean_uncertainties_c: np.ndarray,
    position_uncertainties_m: np.ndarray,
    room_c: float,
    room_uncertainty_c: float,
    rod_length_m: float,
    rod_length_se_m: float = 0.0,
) -> dict:
    if len(positions_m) < 3 or positions_m[0] != 0.0:
        raise ValueError("The finite mean fit needs T1 at x=0 and two downstream sensors")
    base_excess = means_c[0] - room_c
    if abs(base_excess) < 1e-9:
        raise ValueError("T1 mean must differ measurably from room temperature")
    log_low, log_high = math.log(1e-3), math.log(100.0)

    def fit_mu(
        positions: np.ndarray,
        temperatures: np.ndarray,
        room: float,
        length: float,
    ) -> tuple[float, np.ndarray]:
        if length <= positions[-1]:
            raise ValueError("A sampled sensor position is outside the rod")
        base = temperatures[0] - room

        def evaluate(log_mu: float) -> tuple[float, np.ndarray]:
            mu_value = math.exp(log_mu)
            m_value = mu_value / length
            shape_value = np.cosh(m_value * (length - positions)) / math.cosh(
                mu_value
            )
            fitted_value = room + base * shape_value
            residual_value = temperatures - fitted_value
            return float(residual_value @ residual_value), fitted_value

        grid = np.linspace(log_low, log_high, 400)
        scores = [evaluate(value)[0] for value in grid]
        best = int(np.argmin(scores))
        left = grid[max(0, best - 1)]
        right = grid[min(len(grid) - 1, best + 1)]
        ratio = (math.sqrt(5.0) - 1.0) / 2.0
        c = right - ratio * (right - left)
        d = left + ratio * (right - left)
        for _ in range(70):
            if evaluate(c)[0] < evaluate(d)[0]:
                right, d = d, c
                c = right - ratio * (right - left)
            else:
                left, c = c, d
                d = left + ratio * (right - left)
        log_mu = (left + right) / 2.0
        _, fitted = evaluate(log_mu)
        return math.exp(log_mu), fitted

    mu, fitted = fit_mu(positions_m, means_c, room_c, rod_length_m)
    residuals = means_c - fitted
    rng = np.random.default_rng(1804)
    sampled_mus = []
    sampled_lengths = []
    sampled_mean_lengths = []
    for _ in range(400):
        sampled_positions = positions_m + rng.normal(
            0.0, position_uncertainties_m
        )
        sampled_positions[0] = 0.0
        if np.any(np.diff(sampled_positions) <= 0.0):
            continue
        sampled_length = rod_length_m + rng.normal(0.0, rod_length_se_m)
        if sampled_length <= sampled_positions[-1]:
            continue
        sampled_room = room_c + rng.normal(0.0, room_uncertainty_c)
        sampled_means = means_c + rng.normal(0.0, mean_uncertainties_c)
        sampled_mu, _ = fit_mu(
            sampled_positions, sampled_means, sampled_room, sampled_length
        )
        sampled_mus.append(sampled_mu)
        sampled_lengths.append(sampled_mu / sampled_length)
        sampled_mean_lengths.append(sampled_length / sampled_mu)
    if len(sampled_mus) < 100:
        raise ValueError(
            "Too few valid finite-mean uncertainty samples; check measured geometry"
        )
    mu_se = float(np.std(sampled_mus, ddof=1))
    m = mu / rod_length_m
    m_se = float(np.std(sampled_lengths, ddof=1))
    mean_length_se = float(np.std(sampled_mean_lengths, ddof=1))
    return {
        "mL": mu,
        "mL_se": mu_se,
        "m_per_m": m,
        "m_se_per_m": m_se,
        "mean_length_m": 1.0 / m,
        "mean_length_se_m": mean_length_se,
        "base_mean_c": means_c[0],
        "fitted": fitted,
        "residuals": residuals,
        "rms_residual_c": math.sqrt(float(np.mean(residuals**2))),
        "uncertainty_method": (
            "400 deterministic-seed refits sampling mean/room temperatures, "
            "sensor positions, and rod length"
        ),
    }


def fit_spatial_parameters(
    time_fits: dict[str, dict],
    sensor_labels: list[str],
    positions_m: np.ndarray,
    position_uncertainties_m: np.ndarray,
    room_c: float,
    room_uncertainty_c: float,
    rod_length_m: float,
    rod_length_se_m: float,
) -> dict:
    if len(sensor_labels) < 3 or sensor_labels[0] != "T1":
        raise ValueError("Retain T1 and at least two downstream sensors for spatial fits")
    amplitudes = np.array(
        [time_fits[label]["amplitude"] for label in sensor_labels]
    )
    means = np.array([time_fits[label]["mean"] for label in sensor_labels])
    raw_phases = np.array(
        [time_fits[label]["phase_rad"] for label in sensor_labels]
    )
    phases = np.unwrap(
        np.angle(np.exp(1j * (raw_phases - raw_phases[0])))
    )
    if np.any(amplitudes <= 1e-9):
        raise ValueError("At least one rod-sensor amplitude is too small to fit")
    amplitude_line = fit_line(positions_m, np.log(amplitudes))
    phase_line = fit_line(positions_m, phases)
    q = -amplitude_line["slope"]
    q_prime = -phase_line["slope"]
    amplitude_y_se = np.array(
        [
            time_fits[label]["amplitude_se"] / time_fits[label]["amplitude"]
            for label in sensor_labels
        ]
    )
    phase_y_se = np.array(
        [time_fits[label]["phase_se_rad"] for label in sensor_labels]
    )
    for line, y, point_se in (
        (amplitude_line, np.log(amplitudes), amplitude_y_se),
        (phase_line, phases, phase_y_se),
    ):
        residual_variance = float(
            line["residuals"] @ line["residuals"] / (len(y) - 2)
        )
        point_se[:] = np.sqrt(point_se**2 + residual_variance)
    q_se = measurement_aware_slope_se(
        positions_m,
        np.log(amplitudes),
        position_uncertainties_m,
        amplitude_y_se,
        seed=1801,
    )
    q_prime_se = measurement_aware_slope_se(
        positions_m,
        phases,
        position_uncertainties_m,
        phase_y_se,
        seed=1802,
    )
    if q <= 0.0 or q_prime <= 0.0:
        raise ValueError(
            "Spatial fit must show amplitude decay and downstream phase lag; "
            "inspect sensor order, phase unwrapping, interval, and residuals"
        )

    finite_mean = fit_finite_mean(
        positions_m,
        means,
        np.array([time_fits[label]["mean_se"] for label in sensor_labels]),
        position_uncertainties_m,
        room_c,
        room_uncertainty_c,
        rod_length_m,
        rod_length_se_m,
    )
    period_s = time_fits["TEC"]["period_s"]
    omega = TWO_PI / period_s
    kappa = omega / (2.0 * q * q_prime)
    kappa_se = kappa * math.hypot(q_se / q, q_prime_se / q_prime)
    nu = kappa * (q**2 - q_prime**2)
    nu_dq = kappa * (q + q_prime**2 / q)
    nu_dq_prime = -kappa * (q**2 + q_prime**2) / q_prime
    nu_se = math.hypot(nu_dq * q_se, nu_dq_prime * q_prime_se)
    m_from_oscillation = math.sqrt(q**2 - q_prime**2) if q > q_prime else None
    return {
        "period_s": period_s,
        "q_per_m": q,
        "q_se_per_m": q_se,
        "q_prime_per_m": q_prime,
        "q_prime_se_per_m": q_prime_se,
        "kappa_m2_s": kappa,
        "kappa_se_m2_s": kappa_se,
        "nu_per_s": nu,
        "nu_se_per_s": nu_se,
        "m_from_oscillation_per_m": m_from_oscillation,
        "finite_mean": finite_mean,
        "amplitude_fit": amplitude_line,
        "phase_fit": phase_line,
        "log_amplitudes": np.log(amplitudes),
        "unwrapped_phases_rad": phases,
        "uncertainty_method": (
            "1500 deterministic-seed Monte Carlo slope fits using time-fit, "
            "spatial residual, and sensor-position uncertainties"
        ),
    }


def fit_cycle_stability(
    records: list[dict],
    period_s: float,
    tolerances: dict,
    channel_labels: list[str],
) -> list[dict]:
    start = records[0]["time_s"]
    end = records[-1]["time_s"]
    full_cycles = int((end - start) // period_s)
    summaries = []
    for cycle in range(full_cycles):
        left = start + cycle * period_s
        right = left + period_s
        chunk = [
            item for item in records if left <= item["time_s"] < right
        ]
        if len(chunk) < 6:
            continue
        times = np.array([item["time_s"] for item in chunk])
        channel_fits = {}
        for label, key in CHANNELS:
            if label not in channel_labels:
                continue
            fit = fit_harmonic(
                times,
                np.array([item[key] for item in chunk]),
                period_s,
            )
            channel_fits[label] = {
                "mean_c": fit["mean"],
                "mean_se_c": fit["mean_se"],
                "amplitude_c": fit["amplitude"],
                "amplitude_se_c": fit["amplitude_se"],
                "phase_deg": fit["phase_deg"],
                "phase_se_deg": fit["phase_se_deg"],
                "rms_residual_c": fit["rms_residual"],
                "residual_amplitude_c": fit["residual_amplitude"],
            }
        summaries.append(
            {
                "cycle": cycle + 1,
                "start_s": left,
                "end_s": right,
                "channels": channel_fits,
            }
        )
    for prior, current in zip(summaries, summaries[1:]):
        all_channels_pass = True
        for label in channel_labels:
            prior_fit = prior["channels"][label]
            current_fit = current["channels"][label]
            phase_delta = (
                (current_fit["phase_deg"] - prior_fit["phase_deg"] + 180.0)
                % 360.0
            ) - 180.0
            metrics = {
                "delta_mean_c": abs(current_fit["mean_c"] - prior_fit["mean_c"]),
                "delta_mean_se_c": math.hypot(
                    current_fit["mean_se_c"], prior_fit["mean_se_c"]
                ),
                "delta_amplitude_c": abs(
                    current_fit["amplitude_c"] - prior_fit["amplitude_c"]
                ),
                "delta_amplitude_se_c": math.hypot(
                    current_fit["amplitude_se_c"], prior_fit["amplitude_se_c"]
                ),
                "delta_phase_deg": abs(phase_delta),
                "delta_phase_se_deg": math.hypot(
                    current_fit["phase_se_deg"], prior_fit["phase_se_deg"]
                ),
            }
            metrics["within_tolerances"] = (
                metrics["delta_mean_c"] <= tolerances["mean_c"]
                and metrics["delta_amplitude_c"] <= tolerances["amplitude_c"]
                and metrics["delta_phase_deg"] <= tolerances["phase_deg"]
            )
            current["channels"][label].update(metrics)
            all_channels_pass &= metrics["within_tolerances"]
        current["within_tolerances"] = all_channels_pass
    return summaries


def simulate_one_lump(
    records: list[dict],
    chi_heat_c_per_pwm: float,
    chi_cool_c_per_pwm: float,
    time_constant_s: float,
) -> np.ndarray:
    if time_constant_s <= 0.0:
        raise ValueError("TEC time constant must be positive")
    predicted = np.empty(len(records), dtype=float)
    predicted[0] = records[0]["tec_C"]
    for index in range(1, len(records)):
        prior = records[index - 1]
        current = records[index]
        dt = current["time_s"] - prior["time_s"]
        if dt <= 0.0:
            raise ValueError("Record times must increase for simulation")
        pwm = prior["applied_signed_pwm"]
        chi = chi_heat_c_per_pwm if pwm >= 0 else chi_cool_c_per_pwm
        room_c = prior["ambient_C"]
        equilibrium_c = room_c + chi * pwm
        decay = math.exp(-dt / time_constant_s)
        predicted[index] = equilibrium_c + (
            predicted[index - 1] - equilibrium_c
        ) * decay
    return predicted


def simulate_feedback_controller(
    records: list[dict],
    kp_pwm_per_c: float | np.ndarray,
    ki_pwm_per_c_s: float | np.ndarray,
    chi_heat_c_per_pwm: float,
    chi_cool_c_per_pwm: float,
    time_constant_s: float,
) -> dict:
    def gain_series(value: float | np.ndarray, name: str) -> np.ndarray:
        values = np.asarray(value, dtype=float)
        if values.ndim == 0:
            values = np.full(len(records), float(values))
        if (
            values.shape != (len(records),)
            or not np.all(np.isfinite(values))
            or np.any((values < 0.0) | (values > 100.0))
        ):
            raise ValueError(
                f"{name} must contain one Arduino-range value per record"
            )
        return values

    kp_values = gain_series(kp_pwm_per_c, "Kp")
    ki_values = gain_series(ki_pwm_per_c_s, "Ki")
    if min(chi_heat_c_per_pwm, chi_cool_c_per_pwm, time_constant_s) <= 0.0:
        raise ValueError("Controller simulation requires positive plant parameters")
    cooling_ratio = chi_heat_c_per_pwm / chi_cool_c_per_pwm
    predicted = np.empty(len(records), dtype=float)
    raw_commands = np.zeros(len(records), dtype=float)
    applied_commands = np.zeros(len(records), dtype=float)
    predicted[0] = records[0]["tec_C"]
    integral = 0.0
    for index in range(1, len(records)):
        previous, current = records[index - 1], records[index]
        dt = current["time_s"] - previous["time_s"]
        if dt <= 0.0:
            raise ValueError("Record times must increase for simulation")
        kp = kp_values[index - 1]
        ki = ki_values[index - 1]
        error = previous["setpoint_C"] - predicted[index - 1]
        candidate_integral = integral + error * dt
        raw_command = kp * error + ki * candidate_integral
        compensated = (
            raw_command * cooling_ratio if raw_command < 0.0 else raw_command
        )
        saturating_further = (
            compensated > MAX_PWM and error > 0.0
        ) or (compensated < -MAX_PWM and error < 0.0)
        if saturating_further:
            raw_command = kp * error + ki * integral
            compensated = (
                raw_command * cooling_ratio if raw_command < 0.0 else raw_command
            )
        else:
            integral = candidate_integral
        applied = min(MAX_PWM, max(-MAX_PWM, compensated))
        chi = chi_heat_c_per_pwm if applied >= 0.0 else chi_cool_c_per_pwm
        equilibrium = previous["ambient_C"] + chi * applied
        decay = math.exp(-dt / time_constant_s)
        predicted[index] = equilibrium + (
            predicted[index - 1] - equilibrium
        ) * decay
        raw_commands[index] = raw_command
        applied_commands[index] = applied
    return {
        "temperature_c": predicted,
        "raw_command_pwm": raw_commands,
        "applied_signed_pwm": applied_commands,
        "saturation_count": int(np.count_nonzero(np.abs(applied_commands) >= MAX_PWM)),
        "kp_min": float(np.min(kp_values)),
        "kp_max": float(np.max(kp_values)),
        "ki_min": float(np.min(ki_values)),
        "ki_max": float(np.max(ki_values)),
    }


def simulate_finite_rod(
    times: np.ndarray,
    boundary_c: np.ndarray,
    initial_sensor_temperatures_c: np.ndarray,
    sensor_positions_m: np.ndarray,
    rod_length_m: float,
    room_c: float,
    kappa_m2_s: float,
    nu_per_s: float,
) -> tuple[np.ndarray, np.ndarray]:
    if kappa_m2_s <= 0.0 or nu_per_s < 0.0:
        raise ValueError("Rod simulation requires positive kappa and nonnegative nu")
    intervals = max(30, math.ceil(rod_length_m / 0.005))
    dx = rod_length_m / intervals
    grid = np.linspace(0.0, rod_length_m, intervals + 1)
    unknown_count = intervals
    diffusion = kappa_m2_s / dx**2
    operator = np.zeros((unknown_count, unknown_count), dtype=float)
    for row in range(unknown_count - 1):
        operator[row, row] = -2.0 * diffusion - nu_per_s
        if row > 0:
            operator[row, row - 1] = diffusion
        operator[row, row + 1] = diffusion
    operator[-1, -1] = -2.0 * diffusion - nu_per_s
    operator[-1, -2] = 2.0 * diffusion
    boundary_vector = np.zeros(unknown_count, dtype=float)
    boundary_vector[0] = diffusion

    room_profile = np.asarray(initial_sensor_temperatures_c) - room_c
    state = np.interp(
        grid[1:],
        sensor_positions_m,
        room_profile,
        left=room_profile[0],
        right=room_profile[-1],
    )
    cache: dict[float, tuple[np.ndarray, np.ndarray]] = {}
    output = np.empty((len(times), len(sensor_positions_m)), dtype=float)
    output[0] = np.interp(
        sensor_positions_m,
        grid,
        np.concatenate(([boundary_c[0] - room_c], state)) + room_c,
    )
    for index in range(1, len(times)):
        dt = float(times[index] - times[index - 1])
        if dt <= 0.0:
            raise ValueError("Record times must increase for simulation")
        cache_key = round(dt, 3)
        if cache_key not in cache:
            implicit = np.eye(unknown_count) - cache_key * operator
            transition = np.linalg.solve(implicit, np.eye(unknown_count))
            boundary_gain = np.linalg.solve(implicit, boundary_vector)
            cache[cache_key] = transition, boundary_gain
        transition, boundary_gain = cache[cache_key]
        state = transition @ state + cache_key * boundary_gain * (
            boundary_c[index] - room_c
        )
        full_profile = np.concatenate(([boundary_c[index] - room_c], state)) + room_c
        output[index] = np.interp(sensor_positions_m, grid, full_profile)
    return grid, output


def finite_length_check(
    positions_m: np.ndarray,
    rod_length_m: float,
    q_per_m: float,
    q_prime_per_m: float,
) -> list[dict]:
    spatial_rate = q_per_m + 1j * q_prime_per_m
    finite_transfer = np.cosh(spatial_rate * (rod_length_m - positions_m)) / np.cosh(
        spatial_rate * rod_length_m
    )
    semi_transfer = np.exp(-spatial_rate * positions_m)
    correction = finite_transfer / semi_transfer
    return [
        {
            "position_m": float(position),
            "relative_complex_correction": float(abs(value - 1.0)),
            "relative_amplitude_correction": float(abs(value) - 1.0),
            "phase_correction_deg": float(math.degrees(np.angle(value))),
        }
        for position, value in zip(positions_m, correction)
    ]


def transverse_biot_check(
    kappa_m2_s: float,
    kappa_se_m2_s: float,
    nu_per_s: float,
    nu_se_per_s: float,
    diameter_m: float,
    diameter_se_m: float,
    density_kg_m3: float,
    specific_heat_j_kg_k: float,
) -> dict:
    if nu_per_s <= 0.0:
        return {
            "valid": False,
            "reason": "The fitted nu is nonpositive; h and transverse Bi cannot be inferred.",
        }
    thermal_conductivity = kappa_m2_s * density_kg_m3 * specific_heat_j_kg_k
    convection_coefficient = (
        nu_per_s
        * density_kg_m3
        * specific_heat_j_kg_k
        * diameter_m
        / 4.0
    )
    biot = convection_coefficient * (diameter_m / 2.0) / thermal_conductivity
    thermal_conductivity_se = (
        density_kg_m3 * specific_heat_j_kg_k * kappa_se_m2_s
    )
    convection_coefficient_se = convection_coefficient * math.hypot(
        nu_se_per_s / nu_per_s,
        diameter_se_m / diameter_m,
    )
    biot_se = biot * math.sqrt(
        (nu_se_per_s / nu_per_s) ** 2
        + (2.0 * diameter_se_m / diameter_m) ** 2
        + (kappa_se_m2_s / kappa_m2_s) ** 2
    )
    return {
        "valid": True,
        "thermal_conductivity_w_m_k": thermal_conductivity,
        "thermal_conductivity_se_w_m_k": thermal_conductivity_se,
        "convection_coefficient_w_m2_k": convection_coefficient,
        "convection_coefficient_se_w_m2_k": convection_coefficient_se,
        "transverse_biot_number": biot,
        "transverse_biot_se": biot_se,
    }


def theoretical_finite_rod_traces(result: dict, config: dict) -> np.ndarray:
    fits = result["time_fits"]
    spatial = result["spatial"]
    positions_m = np.asarray(config["sensor_positions_mm"], dtype=float) / 1000.0
    rod_length_m = float(config["rod_length_mm"]) / 1000.0
    omega = TWO_PI / result["period_s"]
    m = spatial["finite_mean"]["m_per_m"]
    mean_shape = np.cosh(m * (rod_length_m - positions_m)) / math.cosh(
        m * rod_length_m
    )
    mean_profile = result["room_c"] + (
        fits["T1"]["mean"] - result["room_c"]
    ) * mean_shape
    spatial_rate = complex(spatial["q_per_m"], spatial["q_prime_per_m"])
    transfer = np.cosh(spatial_rate * (rod_length_m - positions_m)) / np.cosh(
        spatial_rate * rod_length_m
    )
    boundary_amplitude = fits["T1"]["amplitude"]
    boundary_phase = fits["T1"]["phase_rad"]
    oscillation = np.real(
        boundary_amplitude
        * np.exp(1j * boundary_phase)
        * np.exp(1j * omega * result["times"][:, None])
        * transfer[None, :]
    )
    return mean_profile[None, :] + oscillation


def analyze_interval(
    all_records: list[dict],
    interval: dict,
    config: dict,
) -> dict:
    segment = int(interval["segment"])
    start_s, end_s = float(interval["start_s"]), float(interval["end_s"])
    if end_s <= start_s:
        raise ValueError(f"Segment {segment}: end_s must exceed start_s")
    records = [
        item
        for item in all_records
        if item["run_segment"] == segment
        and start_s <= item["time_s"] <= end_s
    ]
    if len(records) < 6:
        raise ValueError(
            f"Segment {segment}: selected interval has only {len(records)} valid samples"
        )
    periods = {item["period_ms"] / 1000.0 for item in records}
    modes = {item["control_mode"] for item in records}
    if len(periods) != 1 or len(modes) != 1:
        raise ValueError(
            f"Segment {segment}: selected interval crosses a mode or period change"
        )
    period_s = periods.pop()
    mode = modes.pop()
    recorded_kp = [item.get("kp_pwm_per_C") for item in records]
    recorded_ki = [item.get("ki_pwm_per_C_s") for item in records]
    has_any_recorded_gains = any(
        value is not None for value in (*recorded_kp, *recorded_ki)
    )
    has_all_recorded_gains = all(
        value is not None for value in (*recorded_kp, *recorded_ki)
    )
    if has_any_recorded_gains and not has_all_recorded_gains:
        raise ValueError(
            f"Segment {segment}: controller gains are missing from some DATA records"
        )
    if has_all_recorded_gains:
        kp_values = np.asarray(recorded_kp, dtype=float)
        ki_values = np.asarray(recorded_ki, dtype=float)
        gain_source = "DATA trace"
    elif mode in {"p", "pi"}:
        if not all(
            key in interval for key in ("kp_pwm_per_c", "ki_pwm_per_c_s")
        ):
            raise ValueError(
                f"Segment {segment}: this legacy P/PI trace has no gain telemetry; "
                "configure Kp and Ki for the interval"
            )
        kp_values = np.full(
            len(records), float(interval["kp_pwm_per_c"]), dtype=float
        )
        ki_values = np.full(
            len(records), float(interval["ki_pwm_per_c_s"]), dtype=float
        )
        gain_source = "analysis config (legacy trace)"
    else:
        kp_values = ki_values = None
        gain_source = "not available"

    def constant_gain(values: np.ndarray | None) -> float | None:
        if values is None or not np.all(values == values[0]):
            return None
        return float(values[0])

    control_settings = {
        "kp_pwm_per_c": constant_gain(kp_values),
        "ki_pwm_per_c_s": constant_gain(ki_values),
        "kp_min": float(np.min(kp_values)) if kp_values is not None else None,
        "kp_max": float(np.max(kp_values)) if kp_values is not None else None,
        "ki_min": float(np.min(ki_values)) if ki_values is not None else None,
        "ki_max": float(np.max(ki_values)) if ki_values is not None else None,
        "gain_source": gain_source,
        "trial_notes": interval.get("trial_notes"),
    }
    times = np.array([item["time_s"] for item in records], dtype=float)
    sensor_labels = interval.get(
        "retained_sensor_labels", ["T1", "T2", "T3", "T4", "T5"]
    )
    perform_spatial_analysis = bool(interval.get("perform_spatial_analysis", True))
    if (
        not isinstance(sensor_labels, list)
        or len(sensor_labels) < (3 if perform_spatial_analysis else 1)
        or sensor_labels[0] != "T1"
        or len(set(sensor_labels)) != len(sensor_labels)
        or any(label not in {f"T{i}" for i in range(1, 6)} for label in sensor_labels)
    ):
        raise ValueError(
            f"Segment {segment}: retain T1 and at least two unique downstream sensors"
        )
    excluded = set(f"T{i}" for i in range(1, 6)) - set(sensor_labels)
    exclusion_reasons = interval.get("exclusion_reasons", {})
    if any(not exclusion_reasons.get(label) for label in excluded):
        raise ValueError(
            f"Segment {segment}: give an exclusion_reasons entry for each excluded sensor"
        )
    time_fits = {}
    for label, key in CHANNELS:
        values = np.array([item[key] for item in records], dtype=float)
        if not np.all(np.isfinite(values)):
            if label == "TEC" or label in sensor_labels:
                raise ValueError(
                    f"Segment {segment}: retained channel {label} has non-finite data"
                )
            time_fits[label] = None
            continue
        time_fits[label] = fit_harmonic(
            times,
            values,
            period_s,
        )
        time_fits[label]["period_s"] = period_s
    time_fits["setpoint"] = fit_harmonic(
        times, np.array([item["setpoint_C"] for item in records]), period_s
    )
    time_fits["raw_pwm"] = fit_harmonic(
        times, np.array([item["raw_command_pwm"] for item in records]), period_s
    )

    tec = time_fits["TEC"]
    setpoint = time_fits["setpoint"]
    tec["mean_error_c"] = tec["mean"] - setpoint["mean"]
    tec["amplitude_ratio"] = (
        tec["amplitude"] / setpoint["amplitude"]
        if setpoint["amplitude"] > 1e-9
        else None
    )
    tec["rms_tracking_error_c"] = math.sqrt(
        float(
            np.mean(
                (
                    np.array([item["tec_C"] for item in records])
                    - np.array([item["setpoint_C"] for item in records])
                )
                ** 2
            )
        )
    )
    tec["saturation_fraction"] = float(
        np.mean(
            [
                abs(item["applied_signed_pwm"]) >= MAX_PWM
                or abs(item["raw_command_pwm"]) >= MAX_PWM
                for item in records
            ]
        )
    )
    tec["saturated_sample_count"] = sum(
        abs(item["applied_signed_pwm"]) >= MAX_PWM
        or abs(item["raw_command_pwm"]) >= MAX_PWM
        for item in records
    )
    tec["phase_lag_from_setpoint_deg"] = math.degrees(
        (setpoint["phase_rad"] - tec["phase_rad"] + math.pi) % TWO_PI
        - math.pi
    )
    tec["phase_lag_from_pwm_deg"] = math.degrees(
        (time_fits["raw_pwm"]["phase_rad"] - tec["phase_rad"] + math.pi) % TWO_PI
        - math.pi
    )
    ambient = float(np.median([item["ambient_C"] for item in records]))
    tec["mean_minus_room_c"] = tec["mean"] - ambient
    tec["sample_count"] = len(records)
    tec["cycle_count"] = (times[-1] - times[0]) / period_s
    sample_intervals = np.diff(times)
    tec["mean_sample_interval_s"] = (
        float(np.mean(sample_intervals)) if len(sample_intervals) else None
    )

    tolerances = config["settling_tolerances"]
    stability = fit_cycle_stability(
        records, period_s, tolerances, ["TEC", *sensor_labels]
    )
    minimum_cycles = int(interval.get("minimum_cycles", 3))
    if minimum_cycles < 1:
        raise ValueError(f"Segment {segment}: minimum_cycles must be positive")
    if len(stability) < minimum_cycles:
        raise ValueError(
            f"Segment {segment}: selected interval contains {len(stability)} "
            f"complete cycle windows; configured minimum is {minimum_cycles}"
        )
    settling_comparisons = [
        cycle for cycle in stability if "within_tolerances" in cycle
    ]
    settling_comparisons_passed = sum(
        cycle["within_tolerances"] for cycle in settling_comparisons
    )
    settling_passed = bool(settling_comparisons) and (
        settling_comparisons_passed == len(settling_comparisons)
    )
    simulation = simulate_one_lump(
        records,
        float(config["chi_heat_c_per_pwm"]),
        float(config["chi_cool_c_per_pwm"]),
        float(config["tec_time_constant_s"]),
    )
    simulation_fit = fit_harmonic(times, simulation, period_s)
    spatial = None
    positions_m = np.array([])
    theoretical_traces = None
    if perform_spatial_analysis:
        all_positions_m = (
            np.asarray(config["sensor_positions_mm"], dtype=float) / 1000.0
        )
        all_position_se_m = (
            np.asarray(config["sensor_position_uncertainties_mm"], dtype=float)
            / 1000.0
        )
        positions_by_label = {
            f"T{i}": all_positions_m[i - 1] for i in range(1, 6)
        }
        position_se_by_label = {
            f"T{i}": all_position_se_m[i - 1] for i in range(1, 6)
        }
        positions_m = np.array([positions_by_label[label] for label in sensor_labels])
        position_uncertainties_m = np.array(
            [position_se_by_label[label] for label in sensor_labels]
        )
        if np.any(np.diff(positions_m) <= 0.0):
            raise ValueError(f"Segment {segment}: retained sensor positions must increase")
        spatial = fit_spatial_parameters(
            time_fits,
            sensor_labels,
            positions_m,
            position_uncertainties_m,
            ambient,
            float(config["room_temperature_uncertainty_c"]),
            float(config["rod_length_mm"]) / 1000.0,
            float(config["rod_length_uncertainty_mm"]) / 1000.0,
        )
        rod_length_m = float(config["rod_length_mm"]) / 1000.0
        spatial["finite_length_check"] = finite_length_check(
            positions_m,
            rod_length_m,
            spatial["q_per_m"],
            spatial["q_prime_per_m"],
        )
        finite_limit = float(
            config["approximation_tolerances"]["finite_length_relative"]
        )
        for check in spatial["finite_length_check"]:
            check["within_configured_tolerance"] = (
                check["relative_complex_correction"] <= finite_limit
            )
        spatial["transverse_biot_check"] = transverse_biot_check(
            spatial["kappa_m2_s"],
            spatial["kappa_se_m2_s"],
            spatial["nu_per_s"],
            spatial["nu_se_per_s"],
            float(config["rod_diameter_mm"]) / 1000.0,
            float(config["rod_diameter_uncertainty_mm"]) / 1000.0,
            float(config["density_kg_m3"]),
            float(config["specific_heat_j_kg_k"]),
        )
        if spatial["transverse_biot_check"]["valid"]:
            spatial["transverse_biot_check"]["within_configured_tolerance"] = (
                spatial["transverse_biot_check"]["transverse_biot_number"]
                <= float(config["approximation_tolerances"]["transverse_biot"])
            )
        spatial["m_from_oscillation_per_m"] = (
            math.sqrt(spatial["q_per_m"] ** 2 - spatial["q_prime_per_m"] ** 2)
            if spatial["q_per_m"] > spatial["q_prime_per_m"]
            else None
        )
        if spatial["m_from_oscillation_per_m"] is not None:
            oscillatory_m = spatial["m_from_oscillation_per_m"]
            oscillatory_m_se = math.hypot(
                spatial["q_per_m"] * spatial["q_se_per_m"],
                spatial["q_prime_per_m"] * spatial["q_prime_se_per_m"],
            ) / oscillatory_m
            spatial["m_from_oscillation_se_per_m"] = oscillatory_m_se
            spatial["m_difference_from_finite_mean_per_m"] = (
                spatial["finite_mean"]["m_per_m"] - oscillatory_m
            )
            spatial["m_difference_se_per_m"] = math.hypot(
                spatial["finite_mean"]["m_se_per_m"], oscillatory_m_se
            )
        if config.get("module7_m_per_m") is not None:
            module7_m = float(config["module7_m_per_m"])
            module7_se = float(config.get("module7_m_se_per_m", 0.0))
            spatial["module7_m_comparison"] = {
                "m_per_m": module7_m,
                "m_se_per_m": module7_se,
                "difference_per_m": spatial["finite_mean"]["m_per_m"] - module7_m,
                "difference_se_per_m": math.hypot(
                    spatial["finite_mean"]["m_se_per_m"], module7_se
                ),
            }
        theoretical_traces = theoretical_finite_rod_traces(
            {
                "time_fits": time_fits,
                "spatial": spatial,
                "period_s": period_s,
                "room_c": ambient,
                "times": times,
            },
            config,
        )
    result = {
        "segment": segment,
        "start_s": start_s,
        "end_s": end_s,
        "period_s": period_s,
        "mode": mode,
        "control_settings": control_settings,
        "record_count": len(records),
        "minimum_cycles": minimum_cycles,
        "complete_cycle_windows": len(stability),
        "settling_comparisons": len(settling_comparisons),
        "settling_comparisons_passed": settling_comparisons_passed,
        "settling_passed": settling_passed,
        "room_c": ambient,
        "sensor_labels": sensor_labels,
        "positions_m": positions_m,
        "exclusion_reasons": exclusion_reasons,
        "perform_spatial_analysis": perform_spatial_analysis,
        "include_in_characteristic_curve": bool(
            interval.get("include_in_characteristic_curve", perform_spatial_analysis)
        ),
        "time_fits": time_fits,
        "spatial": spatial,
        "cycle_stability": stability,
        "one_lump_simulation": {
            "temperature_c": simulation,
            "fit": simulation_fit,
        },
        "theoretical_rod_temperatures_c": theoretical_traces,
        "records": records,
        "times": times,
    }
    if mode in {"p", "pi"}:
        effective_ki_values = (
            np.zeros_like(ki_values) if mode == "p" else ki_values
        )
        feedback = simulate_feedback_controller(
            records,
            kp_values,
            effective_ki_values,
            float(config["chi_heat_c_per_pwm"]),
            float(config["chi_cool_c_per_pwm"]),
            float(config["tec_time_constant_s"]),
        )
        feedback_fit = fit_harmonic(times, feedback["temperature_c"], period_s)
        feedback_fit["rms_tracking_error_c"] = math.sqrt(
            float(
                np.mean(
                    (
                        feedback["temperature_c"]
                        - np.array([item["setpoint_C"] for item in records])
                    )
                    ** 2
                )
            )
        )
        feedback_fit["phase_lag_from_setpoint_deg"] = math.degrees(
            (setpoint["phase_rad"] - feedback_fit["phase_rad"] + math.pi) % TWO_PI
            - math.pi
        )
        feedback_fit["amplitude_ratio"] = (
            feedback_fit["amplitude"] / setpoint["amplitude"]
            if setpoint["amplitude"] > 1e-9
            else None
        )
        result["feedback_simulation"] = {
            **feedback,
            "fit": feedback_fit,
            "kp_pwm_per_c": control_settings["kp_pwm_per_c"],
            "ki_pwm_per_c_s": control_settings["ki_pwm_per_c_s"],
            "kp_min": control_settings["kp_min"],
            "kp_max": control_settings["kp_max"],
            "ki_min": control_settings["ki_min"],
            "ki_max": control_settings["ki_max"],
        }
    return result


def json_safe(value):
    if isinstance(value, dict):
        return {key: json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    if isinstance(value, np.ndarray):
        return json_safe(value.tolist())
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def write_rows(path: Path, rows: list[dict], columns: list[str]):
    with path.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=columns)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key) for key in columns})


def write_interval_plots(result: dict, output_dir: Path, config: dict) -> None:
    segment = result["segment"]
    times = result["times"]
    records = result["records"]
    fits = result["time_fits"]
    period_s = result["period_s"]

    def gain_label(name: str, minimum: float, maximum: float) -> str:
        if minimum == maximum:
            return f"{name}={minimum:g}"
        return f"{name}={minimum:g}–{maximum:g}"

    figure, axes = plt.subplots(3, 1, figsize=(11, 10), sharex=True)
    axes[0].plot(times, [item["tec_C"] for item in records], label="TEC measured")
    axes[0].plot(times, [item["setpoint_C"] for item in records], label="Setpoint")
    axes[0].plot(
        times,
        fits["TEC"]["fitted"],
        "--",
        label=f"TEC fit (A={fits['TEC']['amplitude']:.2f} °C)",
    )
    axes[0].set_ylabel("Temperature (°C)")
    axes[0].legend()
    for label, key in CHANNELS[1:]:
        axes[1].plot(times, [item[key] for item in records], label=f"{label} measured")
        if fits[label] is not None:
            axes[1].plot(times, fits[label]["fitted"], "--", label=f"{label} fit")
    axes[1].set_ylabel("Rod temperature (°C)")
    axes[1].legend(ncol=3, fontsize="small")
    axes[2].plot(
        times,
        [item["applied_signed_pwm"] for item in records],
        label="Applied signed PWM",
    )
    axes[2].plot(
        times,
        [item["raw_command_pwm"] for item in records],
        "--",
        label="Raw command",
    )
    axes[2].set_ylabel("PWM")
    axes[2].set_xlabel("Elapsed time (s)")
    axes[2].legend()
    figure.suptitle(
        f"Segment {segment}: {result['mode'].upper()}, {period_s:g} s"
    )
    figure.tight_layout()
    figure.savefig(output_dir / f"segment_{segment}_boundary.png", dpi=160)
    plt.close(figure)

    if "feedback_simulation" in result:
        feedback = result["feedback_simulation"]
        figure, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
        axes[0].plot(
            times,
            [item["setpoint_C"] for item in records],
            label="Requested setpoint",
        )
        axes[0].plot(times, [item["tec_C"] for item in records], label="TEC measured")
        axes[0].plot(
            times,
            feedback["temperature_c"],
            "--",
            label=(
                f"Reduced-model {result['mode'].upper()} response "
                f"({gain_label('Kp', feedback['kp_min'], feedback['kp_max'])}, "
                f"{gain_label('Ki', feedback['ki_min'], feedback['ki_max'])})"
            ),
        )
        axes[0].set_ylabel("Temperature (°C)")
        axes[0].legend()
        axes[1].plot(
            times,
            [item["applied_signed_pwm"] for item in records],
            label="Measured applied PWM",
        )
        axes[1].plot(
            times,
            feedback["applied_signed_pwm"],
            "--",
            label="Simulated applied PWM",
        )
        axes[1].set_ylabel("Signed PWM")
        axes[1].set_xlabel("Elapsed time (s)")
        axes[1].legend()
        axes[0].set_title(
            f"Segment {segment}: one-lump feedback model; "
            f"RMS tracking error={feedback['fit']['rms_tracking_error_c']:.3f} °C, "
            f"saturation samples={feedback['saturation_count']}"
        )
        figure.tight_layout()
        figure.savefig(
            output_dir / f"segment_{segment}_feedback_simulation.png",
            dpi=160,
        )
        plt.close(figure)

    spatial = result["spatial"]
    if spatial is None:
        return
    all_x_m = np.asarray(config["sensor_positions_mm"], dtype=float) / 1000.0
    labels = result["sensor_labels"]
    x_m = result["positions_m"]
    selected_indices = np.array([int(label[1:]) - 1 for label in labels])
    means = np.array(
        [
            fits[f"T{i}"]["mean"] if fits[f"T{i}"] is not None else np.nan
            for i in range(1, 6)
        ]
    )
    amplitudes = np.array(
        [
            fits[f"T{i}"]["amplitude"] if fits[f"T{i}"] is not None else np.nan
            for i in range(1, 6)
        ]
    )
    phases = spatial["unwrapped_phases_rad"]
    figure, axes = plt.subplots(1, 3, figsize=(14, 4))
    mean_fit = spatial["finite_mean"]
    axes[0].plot(all_x_m, means, "o", color="0.65", label="All measured means")
    axes[0].plot(x_m, means[selected_indices], "o", label="Retained means")
    axes[0].plot(x_m, mean_fit["fitted"], "-", label="Finite-tip fit")
    axes[0].set_ylabel("Mean temperature (°C)")
    axes[1].semilogy(
        all_x_m, amplitudes, "o", color="0.65", label="All measured amplitudes"
    )
    axes[1].semilogy(
        x_m, amplitudes[selected_indices], "o", label="Retained amplitudes"
    )
    axes[1].semilogy(
        x_m,
        np.exp(spatial["amplitude_fit"]["fitted"]),
        "-",
        label=f"Fit: q={spatial['q_per_m']:.3g} 1/m",
    )
    axes[1].set_ylabel("Amplitude (°C)")
    axes[2].plot(
        x_m,
        np.degrees(phases),
        "o",
        label="Retained phase relative to T1",
    )
    axes[2].plot(
        x_m,
        np.degrees(spatial["phase_fit"]["fitted"]),
        "-",
        label=f"Fit: q'={spatial['q_prime_per_m']:.3g} 1/m",
    )
    axes[2].set_ylabel("Phase (degrees)")
    for axis in axes:
        axis.set_xlabel("Position x (m)")
        axis.grid(True, alpha=0.25)
        axis.legend(fontsize="small")
    figure.suptitle(f"Segment {segment}: spatial fits")
    figure.tight_layout()
    figure.savefig(output_dir / f"segment_{segment}_spatial.png", dpi=160)
    plt.close(figure)

    theory = result["theoretical_rod_temperatures_c"]
    figure, axis = plt.subplots(figsize=(11, 6))
    for index in range(5):
        axis.plot(times, theory[:, index], label=f"T{index + 1} finite-rod theory")
    axis.set_xlabel("Elapsed time (s)")
    axis.set_ylabel("Temperature (°C)")
    axis.set_title(f"Segment {segment}: finite insulated-tip theoretical traces")
    axis.legend(ncol=2, fontsize="small")
    axis.grid(True, alpha=0.25)
    figure.tight_layout()
    figure.savefig(output_dir / f"segment_{segment}_theory.png", dpi=160)
    plt.close(figure)

    rod_length_m = float(config["rod_length_mm"]) / 1000.0
    simulated = None
    if spatial["nu_per_s"] >= 0.0:
        initial_rod_temperatures = np.array(
            [
                records[0][f"rod{int(label[1:])}_C"]
                for label in result["sensor_labels"]
            ],
            dtype=float,
        )
        grid, simulated = simulate_finite_rod(
            times,
            result["one_lump_simulation"]["temperature_c"],
            initial_rod_temperatures,
            result["positions_m"],
            rod_length_m,
            result["room_c"],
            spatial["kappa_m2_s"],
            spatial["nu_per_s"],
        )
    figure, axes = plt.subplots(2, 1, figsize=(11, 8), sharex=True)
    axes[0].plot(times, [item["setpoint_C"] for item in records], label="Setpoint")
    axes[0].plot(times, [item["tec_C"] for item in records], label="TEC measured")
    axes[0].plot(
        times,
        result["one_lump_simulation"]["temperature_c"],
        "--",
        label="One-lump TEC simulation",
    )
    axes[0].plot(times, [item["rod1_C"] for item in records], label="T1 measured")
    axes[0].plot(times, theory[:, 0], "--", label="T1 finite-rod theory")
    axes[0].set_ylabel("Boundary temperature (°C)")
    axes[0].legend()
    for sensor_index in range(1, 5):
        label = f"T{sensor_index + 1}"
        key = f"rod{sensor_index + 1}_C"
        axes[1].plot(
            times,
            [item[key] for item in records],
            label=f"{label} measured",
        )
        axes[1].plot(times, theory[:, sensor_index], ":", label=f"{label} theory")
        if simulated is not None and label in result["sensor_labels"]:
            axes[1].plot(
                times,
                simulated[:, result["sensor_labels"].index(label)],
                "--",
                label=f"{label} numerical rod",
            )
    axes[1].set_ylabel("Rod temperature (°C)")
    axes[1].set_xlabel("Elapsed time (s)")
    axes[1].legend(ncol=3, fontsize="small")
    figure.suptitle(
        f"Segment {segment}: matched experiment, theory, and numerical model"
    )
    figure.tight_layout()
    figure.savefig(output_dir / f"segment_{segment}_integrated_comparison.png", dpi=160)
    plt.close(figure)
    if simulated is None:
        result["rod_simulation"] = {
            "available": False,
            "reason": "Negative fitted nu is inconsistent with the passive heat-loss model.",
        }
    else:
        result["rod_simulation"] = {
            "available": True,
            "grid_m": grid,
            "sensor_temperatures_c": simulated,
        }


def weighted_estimate(values: np.ndarray, uncertainties: np.ndarray) -> tuple[float, float]:
    valid = np.isfinite(values) & np.isfinite(uncertainties) & (uncertainties >= 0.0)
    if not np.any(valid):
        raise ValueError("No valid estimates are available for the shared model")
    values, uncertainties = values[valid], uncertainties[valid]
    positive = uncertainties > 0.0
    if not np.any(positive):
        return float(np.mean(values)), 0.0
    weights = np.where(positive, 1.0 / np.maximum(uncertainties, 1e-15) ** 2, 0.0)
    mean = float(np.sum(weights * values) / np.sum(weights))
    return mean, math.sqrt(1.0 / float(np.sum(weights)))


def write_characteristic_plot(
    results: list[dict],
    output_dir: Path,
    config: dict,
) -> dict | None:
    valid = [
        item["spatial"]
        for item in results
        if item.get("spatial") and item["include_in_characteristic_curve"]
    ]
    if not valid:
        return None
    periods = np.array([item["period_s"] for item in valid])
    if len(set(periods.tolist())) != len(periods):
        raise ValueError(
            "Select at most one interval per period for the shared characteristic curve"
        )
    kappa_values = np.array([item["kappa_m2_s"] for item in valid])
    kappa_se_values = np.array([item["kappa_se_m2_s"] for item in valid])
    nu_values = np.array([item["nu_per_s"] for item in valid])
    nu_se_values = np.array([item["nu_se_per_s"] for item in valid])
    positive_nu = nu_values > 0.0
    if not np.any(kappa_values > 0.0) or not np.any(positive_nu):
        return {
            "available": False,
            "reason": "No positive κ/ν pair is available for characteristic-length curves.",
        }
    kappa, kappa_se = weighted_estimate(
        kappa_values[kappa_values > 0.0],
        kappa_se_values[kappa_values > 0.0],
    )
    nu, nu_se = weighted_estimate(
        nu_values[positive_nu], nu_se_values[positive_nu]
    )
    if kappa <= 0.0 or nu <= 0.0:
        return {
            "available": False,
            "reason": "The inverse-variance shared estimate is not physically positive.",
        }

    period_grid = np.linspace(100.0, 500.0, 300)
    omega = TWO_PI / period_grid
    m = math.sqrt(nu / kappa)
    q = np.sqrt((nu + np.sqrt(nu**2 + omega**2)) / (2.0 * kappa))
    q_prime = np.sqrt((-nu + np.sqrt(nu**2 + omega**2)) / (2.0 * kappa))

    figure, axis = plt.subplots(figsize=(8, 6))
    axis.plot(period_grid, np.full_like(period_grid, 1.0 / m), label="Theory 1/m")
    axis.plot(period_grid, 1.0 / q, label="Theory 1/q")
    axis.plot(period_grid, 1.0 / q_prime, label="Theory 1/q'")
    rng = np.random.default_rng(1803)
    samples = []
    for _ in range(1500):
        sampled_kappa = rng.normal(kappa, kappa_se)
        sampled_nu = rng.normal(nu, nu_se)
        if sampled_kappa <= 0.0 or sampled_nu <= 0.0:
            continue
        sampled_m = math.sqrt(sampled_nu / sampled_kappa)
        sampled_q = np.sqrt(
            (sampled_nu + np.sqrt(sampled_nu**2 + omega**2))
            / (2.0 * sampled_kappa)
        )
        sampled_q_prime = np.sqrt(
            (-sampled_nu + np.sqrt(sampled_nu**2 + omega**2))
            / (2.0 * sampled_kappa)
        )
        samples.append(
            np.vstack(
                (
                    np.full_like(period_grid, 1.0 / sampled_m),
                    1.0 / sampled_q,
                    1.0 / sampled_q_prime,
                )
            )
        )
    if len(samples) >= 100:
        sample_array = np.asarray(samples)
        lower, upper = np.quantile(sample_array, (0.025, 0.975), axis=0)
        for index, label in enumerate(("1/m", "1/q", "1/q'")):
            axis.fill_between(
                period_grid,
                lower[index],
                upper[index],
                alpha=0.12,
                label=f"{label} 95% parameter band",
            )
    axis.errorbar(
        periods,
        [item["finite_mean"]["mean_length_m"] for item in valid],
        yerr=[item["finite_mean"]["mean_length_se_m"] for item in valid],
        fmt="o",
        label="Measured finite-rod mean length",
    )
    axis.errorbar(
        periods,
        [1.0 / item["q_per_m"] for item in valid],
        yerr=[item["q_se_per_m"] / item["q_per_m"]**2 for item in valid],
        fmt="s",
        label="Measured amplitude length",
    )
    axis.errorbar(
        periods,
        [1.0 / item["q_prime_per_m"] for item in valid],
        yerr=[
            item["q_prime_se_per_m"] / item["q_prime_per_m"]**2
            for item in valid
        ],
        fmt="^",
        label="Measured phase length",
    )
    axis.set_xlabel("Forcing period τ (s)")
    axis.set_ylabel("Characteristic length (m)")
    axis.set_xticks([100, 200, 300, 400, 500])
    axis.axhline(
        float(config["rod_length_mm"]) / 1000.0,
        color="black",
        linestyle=":",
        label="Measured analysis length L",
    )
    axis.grid(True, alpha=0.25)
    axis.legend(fontsize="x-small", ncol=2)
    figure.tight_layout()
    figure.savefig(output_dir / "characteristic_lengths.png", dpi=160)
    plt.close(figure)
    return {
        "available": True,
        "kappa_m2_s": kappa,
        "kappa_se_m2_s": kappa_se,
        "nu_per_s": nu,
        "nu_se_per_s": nu_se,
        "periods_used_s": periods.tolist(),
        "combination": "separate inverse-variance weighted κ and positive ν estimates",
        "independence_assumption": "κ and ν covariance is not included in the plotted bands",
    }


def analyze_raw_pwm_simulations(
    results: list[dict],
    config: dict,
    output_dir: Path,
) -> list[dict]:
    rows = []
    chi_heat = float(config.get("s18_chi_heat_c_per_pwm", 0.46))
    cooling_values = config.get("s18_cooling_susceptibilities_c_per_pwm", [0.23, 0.46])
    for result in results:
        if result["mode"] not in {"diag_sine", "diag_heat"}:
            continue
        if result["period_s"] not in {100.0, 200.0, 300.0}:
            continue
        cooling_options = (
            cooling_values if result["mode"] == "diag_sine" else [cooling_values[0]]
        )
        records = result["records"]
        times = result["times"]
        pwm_fit = result["time_fits"]["raw_pwm"]
        pwm_offset = float(np.median([item["ua_pwm"] for item in records]))
        pwm_amplitude = float(np.median([item["ub_pwm"] for item in records]))
        figure, axis = plt.subplots(figsize=(10, 5))
        axis.plot(
            times,
            [item["tec_C"] for item in records],
            color="black",
            label="TEC measured",
        )
        for chi_cool in cooling_options:
            simulated = simulate_one_lump(
                records,
                chi_heat,
                float(chi_cool),
                float(config["tec_time_constant_s"]),
            )
            fit = fit_harmonic(times, simulated, result["period_s"])
            lag = math.degrees(
                (pwm_fit["phase_rad"] - fit["phase_rad"] + math.pi) % TWO_PI
                - math.pi
            )
            row = {
                "segment": result["segment"],
                "period_s": result["period_s"],
                "mode": result["mode"],
                "ua_pwm": pwm_offset,
                "ub_pwm": pwm_amplitude,
                "chi_heat_c_per_pwm": chi_heat,
                "chi_cool_c_per_pwm": float(chi_cool),
                "mean_minus_room_c": fit["mean"] - result["room_c"],
                "fundamental_amplitude_c": fit["amplitude"],
                "phase_lag_from_pwm_deg": lag,
                "residual_amplitude_c": fit["residual_amplitude"],
            }
            rows.append(row)
            axis.plot(
                times,
                simulated,
                "--",
                label=(
                    f"Model χc={float(chi_cool):g}: "
                    f"A={fit['amplitude']:.2f} °C, R={fit['residual_amplitude']:.2f} °C"
                ),
            )
        axis.set_xlabel("Elapsed time (s)")
        axis.set_ylabel("TEC temperature (°C)")
        axis.set_title(
            f"S18 raw-PWM model comparison: segment {result['segment']}, "
            f"{result['period_s']:g} s"
        )
        axis.grid(True, alpha=0.25)
        axis.legend(fontsize="small")
        figure.tight_layout()
        figure.savefig(
            output_dir / f"segment_{result['segment']}_raw_pwm_simulation.png",
            dpi=160,
        )
        plt.close(figure)
    if rows:
        write_rows(
            output_dir / "s18_raw_pwm_simulations.csv",
            rows,
            [
                "segment", "period_s", "mode", "chi_heat_c_per_pwm",
                "ua_pwm", "ub_pwm",
                "chi_cool_c_per_pwm", "mean_minus_room_c",
                "fundamental_amplitude_c", "phase_lag_from_pwm_deg",
                "residual_amplitude_c",
            ],
        )
    return rows


def analyze_file(csv_path: Path, config_path: Path, output_dir: Path) -> dict:
    config = json.loads(config_path.read_text(encoding="utf-8"))
    positions = config.get("sensor_positions_mm")
    if not isinstance(positions, list) or len(positions) != 5:
        raise ValueError("Config must give five sensor_positions_mm values (T1–T5)")
    positions_array = np.asarray(positions, dtype=float)
    if not math.isclose(positions_array[0], 0.0, abs_tol=1e-12) or np.any(
        np.diff(positions_array) <= 0.0
    ):
        raise ValueError("Sensor positions must increase strictly, starting with T1 at 0")
    required = (
        "rod_length_mm",
        "rod_length_uncertainty_mm",
        "rod_diameter_mm",
        "rod_diameter_uncertainty_mm",
        "sensor_position_uncertainties_mm",
        "room_temperature_uncertainty_c",
        "density_kg_m3",
        "specific_heat_j_kg_k",
        "chi_heat_c_per_pwm",
        "chi_cool_c_per_pwm",
        "tec_time_constant_s",
        "settling_tolerances",
        "approximation_tolerances",
        "fit_intervals",
    )
    missing = [key for key in required if key not in config]
    if missing:
        raise ValueError(f"Config is missing: {', '.join(missing)}")
    if positions_array[-1] >= float(config["rod_length_mm"]):
        raise ValueError("The last sensor must be inside the measured rod length")
    tolerances = config["settling_tolerances"]
    for key in ("mean_c", "amplitude_c", "phase_deg"):
        if key not in tolerances or float(tolerances[key]) < 0.0:
            raise ValueError(f"settling_tolerances.{key} must be nonnegative")
    if not tolerances.get("rationale"):
        raise ValueError(
            "settling_tolerances.rationale must justify thresholds using noise and fit uncertainty"
        )
    intervals = config["fit_intervals"]
    if not isinstance(intervals, list) or not intervals:
        raise ValueError("fit_intervals must contain selected segment intervals")
    if not config.get("approximation_tolerances"):
        raise ValueError(
            "Config must give Module 7 finite_length_relative and transverse_biot limits"
        )
    for key in ("finite_length_relative", "transverse_biot"):
        if (
            key not in config["approximation_tolerances"]
            or float(config["approximation_tolerances"][key]) <= 0.0
        ):
            raise ValueError(f"approximation_tolerances.{key} must be positive")
    for key in (
        "rod_length_mm",
        "rod_diameter_mm",
        "density_kg_m3",
        "specific_heat_j_kg_k",
        "chi_heat_c_per_pwm",
        "chi_cool_c_per_pwm",
        "tec_time_constant_s",
    ):
        if float(config[key]) <= 0.0:
            raise ValueError(f"{key} must be positive")
    if float(config["rod_length_uncertainty_mm"]) < 0.0:
        raise ValueError("rod_length_uncertainty_mm must be nonnegative")
    if float(config["rod_diameter_uncertainty_mm"]) < 0.0:
        raise ValueError("rod_diameter_uncertainty_mm must be nonnegative")
    if float(config["room_temperature_uncertainty_c"]) < 0.0:
        raise ValueError("room_temperature_uncertainty_c must be nonnegative")
    if config.get("module7_m_se_per_m") is not None and float(
        config["module7_m_se_per_m"]
    ) < 0.0:
        raise ValueError("module7_m_se_per_m must be nonnegative")
    position_uncertainties = config.get("sensor_position_uncertainties_mm")
    if (
        not isinstance(position_uncertainties, list)
        or len(position_uncertainties) != 5
        or any(float(value) < 0.0 for value in position_uncertainties)
    ):
        raise ValueError(
            "sensor_position_uncertainties_mm must give five nonnegative uncertainties"
        )
    if float(position_uncertainties[0]) != 0.0:
        raise ValueError("T1 defines x=0, so its relative position uncertainty must be zero")

    records, rejected = load_records(csv_path)
    summaries = inspect_segments(records)
    results = [
        analyze_interval(records, interval, config)
        for interval in intervals
    ]
    output_dir.mkdir(parents=True, exist_ok=True)
    for result in results:
        write_interval_plots(result, output_dir, config)
    raw_pwm_simulations = analyze_raw_pwm_simulations(
        results, config, output_dir
    )
    shared_parameters = write_characteristic_plot(results, output_dir, config)
    if shared_parameters and shared_parameters.get("available"):
        for result in results:
            spatial = result["spatial"]
            if spatial is None or not result["include_in_characteristic_curve"]:
                continue
            comparisons = {}
            for name, value_key, error_key in (
                ("kappa", "kappa_m2_s", "kappa_se_m2_s"),
                ("nu", "nu_per_s", "nu_se_per_s"),
            ):
                reference = shared_parameters[f"{value_key}"]
                reference_se = shared_parameters[f"{error_key}"]
                combined_se = math.hypot(spatial[error_key], reference_se)
                comparisons[name] = {
                    "difference": spatial[value_key] - reference,
                    "combined_se": combined_se,
                    "standardized_difference": (
                        (spatial[value_key] - reference) / combined_se
                        if combined_se > 0.0
                        else None
                    ),
                    "beyond_two_sigma": (
                        abs(spatial[value_key] - reference) > 2.0 * combined_se
                        if combined_se > 0.0
                        else spatial[value_key] != reference
                    ),
                }
            result["frequency_consistency"] = comparisons
    required_periods = [
        float(value)
        for value in config.get(
            "required_production_periods_s", [100, 200, 300, 400, 500]
        )
    ]
    measured_periods = {
        result["period_s"]
        for result in results
        if result["spatial"] is not None and result["include_in_characteristic_curve"]
    }
    missing_periods = sorted(set(required_periods) - measured_periods)

    fit_rows = []
    spatial_rows = []
    spatial_residual_rows = []
    residual_rows = []
    stability_rows = []
    control_rows = []
    controller_simulation_rows = []
    for result in results:
        for channel, fit in result["time_fits"].items():
            if fit is None:
                continue
            fit_rows.append(
                {
                    "segment": result["segment"],
                    "period_s": result["period_s"],
                    "mode": result["mode"],
                    "channel": channel,
                    "mean": fit["mean"],
                    "mean_se": fit["mean_se"],
                    "amplitude": fit["amplitude"],
                    "amplitude_se": fit["amplitude_se"],
                    "phase_deg": fit["phase_deg"],
                    "phase_se_deg": fit["phase_se_deg"],
                    "rms_residual": fit["rms_residual"],
                    "residual_amplitude": fit["residual_amplitude"],
                }
            )
            if channel in {"TEC", "T1", "T2", "T3", "T4", "T5"}:
                data_key = {
                    "TEC": "tec_C",
                    "T1": "rod1_C",
                    "T2": "rod2_C",
                    "T3": "rod3_C",
                    "T4": "rod4_C",
                    "T5": "rod5_C",
                }[channel]
            elif channel == "setpoint":
                data_key = "setpoint_C"
            else:
                data_key = "raw_command_pwm"
            for record, fitted_value, residual in zip(
                result["records"], fit["fitted"], fit["residuals"]
            ):
                residual_rows.append(
                    {
                        "segment": result["segment"],
                        "time_s": record["time_s"],
                        "channel": channel,
                        "measured": record[data_key],
                        "fitted": fitted_value,
                        "residual": residual,
                    }
                )
        spatial = result["spatial"]
        if spatial is not None:
            spatial_rows.append(
                {
                    "segment": result["segment"],
                    "period_s": result["period_s"],
                    "q_per_m": spatial["q_per_m"],
                    "q_se_per_m": spatial["q_se_per_m"],
                    "q_prime_per_m": spatial["q_prime_per_m"],
                    "q_prime_se_per_m": spatial["q_prime_se_per_m"],
                    "kappa_m2_s": spatial["kappa_m2_s"],
                    "kappa_se_m2_s": spatial["kappa_se_m2_s"],
                    "nu_per_s": spatial["nu_per_s"],
                    "nu_se_per_s": spatial["nu_se_per_s"],
                    "m_mean_per_m": spatial["finite_mean"]["m_per_m"],
                    "m_mean_se_per_m": spatial["finite_mean"]["m_se_per_m"],
                }
            )
            for index, label in enumerate(result["sensor_labels"]):
                fit = result["time_fits"][label]
                spatial_residual_rows.append(
                    {
                        "segment": result["segment"],
                        "period_s": result["period_s"],
                        "sensor": label,
                        "position_m": result["positions_m"][index],
                        "mean_c": fit["mean"],
                        "finite_mean_fit_c": spatial["finite_mean"]["fitted"][index],
                        "mean_residual_c": spatial["finite_mean"]["residuals"][index],
                        "amplitude_c": fit["amplitude"],
                        "log_amplitude": spatial["log_amplitudes"][index],
                        "log_amplitude_fit": spatial["amplitude_fit"]["fitted"][index],
                        "log_amplitude_residual": spatial["amplitude_fit"]["residuals"][index],
                        "phase_relative_to_t1_rad": spatial["unwrapped_phases_rad"][index],
                        "phase_fit_rad": spatial["phase_fit"]["fitted"][index],
                        "phase_residual_rad": spatial["phase_fit"]["residuals"][index],
                    }
                )
        tec = result["time_fits"]["TEC"]
        control_rows.append(
            {
                "segment": result["segment"],
                "period_s": result["period_s"],
                "mode": result["mode"],
                "kp_pwm_per_c": result["control_settings"]["kp_pwm_per_c"],
                "ki_pwm_per_c_s": result["control_settings"]["ki_pwm_per_c_s"],
                "kp_min": result["control_settings"]["kp_min"],
                "kp_max": result["control_settings"]["kp_max"],
                "ki_min": result["control_settings"]["ki_min"],
                "ki_max": result["control_settings"]["ki_max"],
                "gain_source": result["control_settings"]["gain_source"],
                "trial_notes": result["control_settings"]["trial_notes"],
                "mean_error_c": tec["mean_error_c"],
                "amplitude_ratio": tec["amplitude_ratio"],
                "phase_lag_from_setpoint_deg": tec[
                    "phase_lag_from_setpoint_deg"
                ],
                "phase_lag_from_pwm_deg": tec["phase_lag_from_pwm_deg"],
                "rms_tracking_error_c": tec["rms_tracking_error_c"],
                "saturated_sample_count": tec["saturated_sample_count"],
                "saturation_fraction": tec["saturation_fraction"],
                "sample_interval_s": tec["mean_sample_interval_s"],
                "cycles": tec["cycle_count"],
            }
        )
        if "feedback_simulation" in result:
            simulation = result["feedback_simulation"]
            controller_simulation_rows.append(
                {
                    "segment": result["segment"],
                    "period_s": result["period_s"],
                    "mode": result["mode"],
                    "kp_pwm_per_c": simulation["kp_pwm_per_c"],
                    "ki_pwm_per_c_s": simulation["ki_pwm_per_c_s"],
                    "kp_min": simulation["kp_min"],
                    "kp_max": simulation["kp_max"],
                    "ki_min": simulation["ki_min"],
                    "ki_max": simulation["ki_max"],
                    "mean_c": simulation["fit"]["mean"],
                    "amplitude_ratio": simulation["fit"]["amplitude_ratio"],
                    "phase_lag_from_setpoint_deg": simulation["fit"][
                        "phase_lag_from_setpoint_deg"
                    ],
                    "rms_tracking_error_c": simulation["fit"][
                        "rms_tracking_error_c"
                    ],
                    "saturation_count": simulation["saturation_count"],
                }
            )
        for cycle in result["cycle_stability"]:
            for channel, values in cycle["channels"].items():
                stability_rows.append(
                    {
                        "segment": result["segment"],
                        "cycle": cycle["cycle"],
                        "channel": channel,
                        **values,
                        "all_channels_within_tolerances": cycle.get(
                            "within_tolerances"
                        ),
                    }
                )
    write_rows(
        output_dir / "time_fits.csv",
        fit_rows,
        [
            "segment", "period_s", "mode", "channel", "mean", "mean_se",
            "amplitude", "amplitude_se", "phase_deg", "phase_se_deg",
            "rms_residual", "residual_amplitude",
        ],
    )
    write_rows(
        output_dir / "spatial_fits.csv",
        spatial_rows,
        [
            "segment", "period_s", "q_per_m", "q_se_per_m", "q_prime_per_m",
            "q_prime_se_per_m", "kappa_m2_s", "kappa_se_m2_s", "nu_per_s",
            "nu_se_per_s", "m_mean_per_m", "m_mean_se_per_m",
        ],
    )
    write_rows(
        output_dir / "spatial_residuals.csv",
        spatial_residual_rows,
        [
            "segment", "period_s", "sensor", "position_m", "mean_c",
            "finite_mean_fit_c", "mean_residual_c", "amplitude_c",
            "log_amplitude", "log_amplitude_fit", "log_amplitude_residual",
            "phase_relative_to_t1_rad", "phase_fit_rad", "phase_residual_rad",
        ],
    )
    write_rows(
        output_dir / "rejected_records.csv",
        rejected,
        ["line_number", "error", "raw"],
    )
    saturation_events = [
        {
            "line_number": item["line_number"],
            "time_s": item["time_s"],
            "segment": item["run_segment"],
            "mode": item["control_mode"],
            "state": item["operating_state"],
            "raw_command_pwm": item["raw_command_pwm"],
            "applied_signed_pwm": item["applied_signed_pwm"],
            "tec_c": item["tec_C"],
            "t1_c": item["rod1_C"],
        }
        for item in records
        if abs(item["raw_command_pwm"]) >= MAX_PWM
        or abs(item["applied_signed_pwm"]) >= MAX_PWM
    ]
    safety_events = [
        {
            "line_number": item["line_number"],
            "time_s": item["time_s"],
            "segment": item["run_segment"],
            "mode": item["control_mode"],
            "state": item["operating_state"],
            "safety": item["safety"],
            "tec_c": item["tec_C"],
            "t1_c": item["rod1_C"],
        }
        for item in records
        if item["operating_state"] == "SAFETY" or item["safety"] == 0
    ]
    write_rows(
        output_dir / "saturation_events.csv",
        saturation_events,
        [
            "line_number", "time_s", "segment", "mode", "state",
            "raw_command_pwm", "applied_signed_pwm", "tec_c", "t1_c",
        ],
    )
    write_rows(
        output_dir / "safety_events.csv",
        safety_events,
        ["line_number", "time_s", "segment", "mode", "state", "safety", "tec_c", "t1_c"],
    )
    write_rows(
        output_dir / "fit_residuals.csv",
        residual_rows,
        ["segment", "time_s", "channel", "measured", "fitted", "residual"],
    )
    write_rows(
        output_dir / "cycle_stability.csv",
        stability_rows,
        [
            "segment", "cycle", "channel", "mean_c", "mean_se_c",
            "amplitude_c", "amplitude_se_c", "phase_deg", "phase_se_deg",
            "rms_residual_c", "residual_amplitude_c",
            "delta_mean_c", "delta_mean_se_c", "delta_amplitude_c",
            "delta_amplitude_se_c", "delta_phase_deg", "delta_phase_se_deg",
            "within_tolerances", "all_channels_within_tolerances",
        ],
    )
    write_rows(
        output_dir / "control_metrics.csv",
        control_rows,
        [
            "segment", "period_s", "mode", "mean_error_c", "amplitude_ratio",
            "kp_pwm_per_c", "ki_pwm_per_c_s", "trial_notes",
            "kp_min", "kp_max", "ki_min", "ki_max", "gain_source",
            "phase_lag_from_setpoint_deg", "phase_lag_from_pwm_deg",
            "rms_tracking_error_c", "saturated_sample_count",
            "saturation_fraction", "sample_interval_s", "cycles",
        ],
    )
    write_rows(
        output_dir / "feedback_model_metrics.csv",
        controller_simulation_rows,
        [
            "segment", "period_s", "mode", "kp_pwm_per_c", "ki_pwm_per_c_s",
            "kp_min", "kp_max", "ki_min", "ki_max",
            "mean_c", "amplitude_ratio", "phase_lag_from_setpoint_deg",
            "rms_tracking_error_c", "saturation_count",
        ],
    )
    report = {
        "source_csv": str(csv_path),
        "config": config,
        "segments": summaries,
        "rejected_record_count": len(rejected),
        "required_production_periods_s": required_periods,
        "missing_production_periods_s": missing_periods,
        "shared_characteristic_parameters": shared_parameters,
        "raw_pwm_simulations": raw_pwm_simulations,
        "results": results,
    }
    (output_dir / "analysis.json").write_text(
        json.dumps(json_safe(report), indent=2, allow_nan=False),
        encoding="utf-8",
    )
    write_summary(report, output_dir / "summary.txt")
    return report


def write_summary(report: dict, path: Path) -> None:
    lines = [
        f"Module 8 analysis: {report['source_csv']}",
        f"Rejected serial records: {report['rejected_record_count']}",
        "",
        "Segments:",
    ]
    for segment in report["segments"]:
        lines.append(
            f"  {segment['segment']}: {segment['modes']} at "
            f"{segment['periods_s']} s; {segment['samples']} records, "
            f"{segment['states']}, {segment['waveform_active_samples']} active"
            f", {segment['saturated_samples']} saturated, "
            f"{segment['safety_event_samples']} safety-event samples, "
            f"max T1={segment['max_t1_c']}"
        )
    if report["missing_production_periods_s"]:
        lines.extend(
            [
                "",
                "Required production periods not represented by selected intervals: "
                f"{report['missing_production_periods_s']} s.",
            ]
        )
    lines.extend(["", "Selected interval results:"])
    for result in report["results"]:
        tec = result["time_fits"]["TEC"]
        spatial = result["spatial"]
        lines.extend(
            [
                (
                    f"  Segment {result['segment']}: {result['mode'].upper()}, "
                    f"τ={result['period_s']:g} s, "
                    f"n={result['record_count']}, "
                    f"span={tec['cycle_count']:.2f} cycles"
                ),
                (
                    f"    TEC mean={tec['mean']:.3f} ± {tec['mean_se']:.3f} °C, "
                    f"amplitude={tec['amplitude']:.3f} ± "
                    f"{tec['amplitude_se']:.3f} °C, "
                    f"residual amplitude={tec['residual_amplitude']:.3f} °C"
                ),
                (
                    f"    Setpoint tracking: mean error={tec['mean_error_c']:.3f} °C, "
                    f"amplitude ratio={tec['amplitude_ratio']}, "
                    f"phase lag={tec['phase_lag_from_setpoint_deg']:.2f}°"
                ),
            ]
        )
        control = result["control_settings"]
        if control["gain_source"] != "not available":
            lines.append(
                f"    Controller gains ({control['gain_source']}): "
                f"Kp={control['kp_min']:g}–{control['kp_max']:g} PWM/°C, "
                f"Ki={control['ki_min']:g}–{control['ki_max']:g} PWM/(°C s)"
            )
        if spatial is None:
            lines.append("    Spatial Angstrom analysis not requested for this interval.")
        else:
            lines.extend(
                [
                    (
                        f"    Spatial: q={spatial['q_per_m']:.4g} ± "
                        f"{spatial['q_se_per_m']:.2g} 1/m, "
                        f"q'={spatial['q_prime_per_m']:.4g} ± "
                        f"{spatial['q_prime_se_per_m']:.2g} 1/m"
                    ),
                    (
                        f"    κ={spatial['kappa_m2_s']:.5g} ± "
                        f"{spatial['kappa_se_m2_s']:.2g} m²/s; "
                        f"ν={spatial['nu_per_s']:.5g} ± "
                        f"{spatial['nu_se_per_s']:.2g} 1/s"
                    ),
                    (
                        f"    Finite mean fit: mL={spatial['finite_mean']['mL']:.4g} ± "
                        f"{spatial['finite_mean']['mL_se']:.2g}, "
                        f"m={spatial['finite_mean']['m_per_m']:.4g} ± "
                        f"{spatial['finite_mean']['m_se_per_m']:.2g} 1/m"
                    ),
                    (
                        "    Finite-tip correction max="
                        f"{max(row['relative_complex_correction'] for row in spatial['finite_length_check']):.3g}; "
                        f"limit={report['config']['approximation_tolerances']['finite_length_relative']}"
                    ),
                ]
            )
            biot = spatial["transverse_biot_check"]
            if biot["valid"]:
                lines.append(
                    f"    Transverse Bi={biot['transverse_biot_number']:.4g} ± "
                    f"{biot['transverse_biot_se']:.2g}; "
                    f"limit={report['config']['approximation_tolerances']['transverse_biot']}"
                )
            else:
                lines.append(f"    Transverse-Biot check unavailable: {biot['reason']}")
            if spatial.get("module7_m_comparison"):
                comparison = spatial["module7_m_comparison"]
                lines.append(
                    f"    Module 7 m comparison: Δm={comparison['difference_per_m']:.4g} "
                    f"± {comparison['difference_se_per_m']:.2g} 1/m"
                )
        if result["settling_comparisons"]:
            lines.append(
                f"    Cycle settling: {result['settling_comparisons_passed']}/"
                f"{result['settling_comparisons']} consecutive-cycle comparisons "
                f"within configured tolerances across "
                f"{result['complete_cycle_windows']} complete windows; "
                "review residuals and confirm the settled interval manually."
            )
        else:
            lines.append(
                "    Settling check: fewer than two complete cycle windows; "
                "no cycle-to-cycle comparison is available."
            )
    shared = report.get("shared_characteristic_parameters")
    if shared and shared.get("available"):
        lines.extend(
            [
                "",
                "Shared characteristic-curve parameters (review frequency consistency):",
                (
                    f"  κ={shared['kappa_m2_s']:.5g} ± "
                    f"{shared['kappa_se_m2_s']:.2g} m²/s; "
                    f"ν={shared['nu_per_s']:.5g} ± "
                    f"{shared['nu_se_per_s']:.2g} 1/s"
                ),
                f"  Periods used: {shared['periods_used_s']}",
                f"  Combination: {shared['combination']}",
                f"  Band limitation: {shared['independence_assumption']}",
            ]
        )
        for result in report["results"]:
            consistency = result.get("frequency_consistency")
            if consistency:
                lines.append(
                    f"  Segment {result['segment']} ({result['period_s']:g} s) "
                    f"standardized differences: κ="
                    f"{consistency['kappa']['standardized_difference']}, ν="
                    f"{consistency['nu']['standardized_difference']}"
                )
    elif shared:
        lines.extend(["", f"Characteristic curves unavailable: {shared['reason']}"])
    lines.extend(
        [
            "",
            "The raw CSV was not changed. Review selected intervals, residuals, "
            "cycle settling, sensor positions, finite-tip checks, and safety "
            "departures before using any result as evidence.",
        ]
    )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Inspect and analyze saved Module 8 DATA CSV files."
    )
    subparsers = parser.add_subparsers(dest="command", required=True)
    inspect_parser = subparsers.add_parser("inspect", help="list saved run segments")
    inspect_parser.add_argument("csv", type=Path)
    analyze_parser = subparsers.add_parser(
        "analyze", help="fit selected intervals and write Stage 2–6 outputs"
    )
    analyze_parser.add_argument("csv", type=Path)
    analyze_parser.add_argument("config", type=Path)
    analyze_parser.add_argument("--output", type=Path)
    arguments = parser.parse_args(argv)
    try:
        records, rejected = load_records(arguments.csv)
        if arguments.command == "inspect":
            print(f"{arguments.csv}: {len(records)} valid, {len(rejected)} rejected")
            for item in inspect_segments(records):
                print(
                    f"segment {item['segment']}: {item['start_s']:.1f}–"
                    f"{item['end_s']:.1f}s, n={item['samples']}, "
                    f"periods={item['periods_s']}, modes={item['modes']}, "
                    f"Kp={item['kp_range']}, Ki={item['ki_range']}, "
                    f"states={item['states']}, active={item['waveform_active_samples']}"
                )
            return 0
        output_dir = arguments.output or arguments.csv.with_name(
            f"{arguments.csv.stem}_analysis"
        )
        report = analyze_file(arguments.csv, arguments.config, output_dir)
        print(f"Analysis written to {output_dir}")
        print(f"Rejected record count: {report['rejected_record_count']}")
        return 0
    except (OSError, ValueError, KeyError, json.JSONDecodeError) as exc:
        print(f"Module 8 analysis failed: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
