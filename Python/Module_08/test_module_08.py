import csv
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

from Module_08 import (
    DATA_RECORD_HEADER,
    append_raw_record,
    parse_serial_record,
    s18_strip_chart_folder,
    tec_temperature_is_within_cutoff,
)
from analyze_module_08 import (
    analyze_interval,
    finite_length_check,
    fit_harmonic,
    fit_spatial_parameters,
    load_records,
    simulate_feedback_controller,
)


def data_record(
    mode="DIAG_SINE",
    center_c=22.0,
    amplitude_c=25.1,
    amplitude_pwm=50.0,
    raw_command_pwm=50.0,
    applied_pwm=50,
    tec_temperature_c=22.0,
    setpoint_c=22.0,
):
    fields = [
        "DATA",
        "1000",
        "RUNNING",
        mode,
        "1",
        "1",
        f"{center_c:.2f}",
        f"{amplitude_c:.2f}",
        "0.00",
        f"{amplitude_pwm:.2f}",
        "300000",
        "22.00",
        f"{setpoint_c:.2f}",
        "0.00",
        f"{tec_temperature_c:.2f}",
        *(["22.00"] * 5),
        f"{raw_command_pwm:.2f}",
        "3.30000",
        str(applied_pwm),
        "1",
        "10.000",
        "5.00000",
    ]
    return ",".join(fields)


class ParseSerialRecordTests(unittest.TestCase):
    def test_controller_gains_are_parsed_from_each_data_record(self):
        measurement, error = parse_serial_record(data_record())

        self.assertIsNone(error)
        self.assertEqual(measurement["kp_pwm_per_C"], 10.0)
        self.assertEqual(measurement["ki_pwm_per_C_s"], 5.0)

    def test_legacy_record_without_controller_gains_remains_readable(self):
        measurement, error = parse_serial_record(
            ",".join(data_record().split(",")[:24])
        )

        self.assertIsNone(error)
        self.assertIsNone(measurement["kp_pwm_per_C"])
        self.assertIsNone(measurement["ki_pwm_per_C_s"])

    def test_legacy_live_record_is_saved_under_the_current_header(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            csv_path = Path(temporary_directory) / "legacy-live.csv"
            legacy_record = ",".join(data_record().split(",")[:24])
            file_handle = append_raw_record(csv_path, None, legacy_record)
            file_handle.close()

            with csv_path.open(encoding="utf-8", newline="") as source:
                rows = list(csv.reader(source))
            records, rejected = load_records(csv_path)

        self.assertEqual(rows[0], list(DATA_RECORD_HEADER))
        self.assertEqual(len(rows[1]), len(DATA_RECORD_HEADER))
        self.assertEqual(rows[1][24:], ["", ""])
        self.assertEqual(rejected, [])
        self.assertIsNone(records[0]["kp_pwm_per_C"])

    def test_actual_temperature_below_command_minimum_is_not_a_cutoff(self):
        measurement, error = parse_serial_record(
            data_record(tec_temperature_c=-15.0)
        )

        self.assertIsNone(error)
        self.assertEqual(measurement["tec_C"], -15.0)
        self.assertTrue(tec_temperature_is_within_cutoff(-15.0))

    def test_minus_10_c_setpoint_boundary_is_accepted_but_lower_is_rejected(self):
        accepted, accepted_error = parse_serial_record(
            data_record(
                mode="OPEN",
                amplitude_c=0.0,
                amplitude_pwm=0.0,
                raw_command_pwm=0.0,
                applied_pwm=0,
                setpoint_c=-10.0,
            )
        )
        rejected, rejected_error = parse_serial_record(
            data_record(
                mode="OPEN",
                amplitude_c=0.0,
                amplitude_pwm=0.0,
                raw_command_pwm=0.0,
                applied_pwm=0,
                setpoint_c=-10.1,
            )
        )

        self.assertIsNone(accepted_error)
        self.assertIsNotNone(accepted)
        self.assertIsNone(rejected)
        self.assertIn("setpoint", rejected_error)

    def test_minus_10_c_temperature_sinusoid_boundary_is_accepted(self):
        accepted, accepted_error = parse_serial_record(
            data_record(
                mode="OPEN",
                center_c=-5.0,
                amplitude_c=5.0,
                amplitude_pwm=0.0,
                raw_command_pwm=0.0,
                applied_pwm=0,
            )
        )
        rejected, rejected_error = parse_serial_record(
            data_record(
                mode="OPEN",
                center_c=-5.0,
                amplitude_c=5.1,
                amplitude_pwm=0.0,
                raw_command_pwm=0.0,
                applied_pwm=0,
            )
        )

        self.assertIsNone(accepted_error)
        self.assertIsNotNone(accepted)
        self.assertIsNone(rejected)
        self.assertIn("temperature sinusoid", rejected_error)

    def test_upper_cutoff_still_applies_and_nonfinite_temperature_is_unsafe(self):
        self.assertTrue(tec_temperature_is_within_cutoff(60.0))
        self.assertFalse(tec_temperature_is_within_cutoff(60.1))
        self.assertFalse(tec_temperature_is_within_cutoff(float("-inf")))

    def test_raw_sine_accepts_signed_50_pwm_with_wide_temperature_envelope(self):
        for raw_command, applied_pwm in ((50.0, 50), (-50.0, -50)):
            with self.subTest(raw_command=raw_command):
                measurement, error = parse_serial_record(
                    data_record(
                        raw_command_pwm=raw_command,
                        applied_pwm=applied_pwm,
                    )
                )

                self.assertIsNone(error)
                self.assertIsNotNone(measurement)
                self.assertEqual(measurement["ub_pwm"], 50.0)

    def test_raw_sine_still_rejects_pwm_outside_hardware_limit(self):
        measurement, error = parse_serial_record(
            data_record(
                amplitude_c=128.51,
                amplitude_pwm=256.0,
                raw_command_pwm=0.0,
                applied_pwm=0,
            )
        )

        self.assertIsNone(measurement)
        self.assertIn("PWM", error)

    def test_temperature_setpoint_waveform_keeps_temperature_range_check(self):
        measurement, error = parse_serial_record(
            data_record(
                mode="OPEN",
                center_c=-5.0,
                amplitude_pwm=0.0,
                raw_command_pwm=0.0,
                applied_pwm=0,
            )
        )

        self.assertIsNone(measurement)
        self.assertIn("temperature sinusoid", error)


class StripChartFolderTests(unittest.TestCase):
    def test_s18_action_folder_keeps_module_prefix(self):
        self.assertEqual(s18_strip_chart_folder("S18.7"), "18.7")
        self.assertEqual(s18_strip_chart_folder("S18.10"), "18.10")
        self.assertEqual(s18_strip_chart_folder(""), "unlabeled")


class AnalysisFitTests(unittest.TestCase):
    def test_interval_uses_recorded_controller_gains(self):
        records = []
        for sample in range(152):
            fields = data_record(mode="PI").split(",")
            fields[1] = str(sample * 2000)
            fields[10] = "100000"
            fields[8] = fields[9] = "0.00"
            fields[24] = "4.000" if sample % 2 == 0 else "6.000"
            fields[25] = "1.00000" if sample % 2 == 0 else "2.00000"
            measurement, error = parse_serial_record(",".join(fields))
            self.assertIsNone(error)
            records.append(measurement)

        result = analyze_interval(
            records,
            {
                "segment": 1,
                "start_s": 0,
                "end_s": 302,
                "perform_spatial_analysis": False,
                "minimum_cycles": 3,
                "kp_pwm_per_c": 99,
                "ki_pwm_per_c_s": 99,
            },
            {
                "chi_heat_c_per_pwm": 0.1,
                "chi_cool_c_per_pwm": 0.05,
                "tec_time_constant_s": 10,
                "settling_tolerances": {
                    "mean_c": 1,
                    "amplitude_c": 1,
                    "phase_deg": 10,
                },
            },
        )

        self.assertEqual(result["control_settings"]["gain_source"], "DATA trace")
        self.assertEqual(result["control_settings"]["kp_min"], 4.0)
        self.assertEqual(result["control_settings"]["kp_max"], 6.0)
        self.assertEqual(result["control_settings"]["ki_min"], 1.0)
        self.assertEqual(result["control_settings"]["ki_max"], 2.0)
        self.assertEqual(result["feedback_simulation"]["kp_min"], 4.0)
        self.assertEqual(result["feedback_simulation"]["ki_max"], 2.0)

    def test_harmonic_fit_uses_cosine_phase_convention(self):
        period_s = 120.0
        times = np.arange(0.0, 1200.0, 2.0)
        expected_phase = -0.73
        values = 24.0 + 3.2 * np.cos(
            2.0 * np.pi * times / period_s + expected_phase
        )

        fit = fit_harmonic(times, values, period_s)

        self.assertAlmostEqual(fit["mean"], 24.0, places=10)
        self.assertAlmostEqual(fit["amplitude"], 3.2, places=10)
        self.assertAlmostEqual(fit["phase_rad"], expected_phase, places=10)

    def test_spatial_fit_recovers_q_q_prime_and_finite_mean(self):
        positions_m = np.array([0.0, 0.02, 0.04, 0.06, 0.08])
        labels = [f"T{index}" for index in range(1, 6)]
        q, q_prime, m, rod_length_m = 20.0, 17.0, 4.0, 0.3
        room_c, base_mean, base_amplitude = 22.0, 26.0, 4.0
        mean_shape = np.cosh(m * (rod_length_m - positions_m)) / np.cosh(
            m * rod_length_m
        )
        fits = {
            "TEC": {"period_s": 200.0},
        }
        for index, label in enumerate(labels):
            fits[label] = {
                "mean": room_c + (base_mean - room_c) * mean_shape[index],
                "mean_se": 0.01,
                "amplitude": base_amplitude * math.exp(-q * positions_m[index]),
                "amplitude_se": 0.01,
                "phase_rad": -q_prime * positions_m[index],
                "phase_se_rad": 0.001,
            }

        result = fit_spatial_parameters(
            fits,
            labels,
            positions_m,
            np.zeros(5),
            room_c,
            0.0,
            rod_length_m,
            0.0,
        )

        self.assertAlmostEqual(result["q_per_m"], q, places=8)
        self.assertAlmostEqual(result["q_prime_per_m"], q_prime, places=8)
        self.assertAlmostEqual(result["finite_mean"]["mL"], m * rod_length_m, places=4)
        self.assertAlmostEqual(result["kappa_m2_s"], (2 * np.pi / 200) / (2 * q * q_prime))

    def test_finite_tip_check_is_zero_at_the_analysis_base(self):
        checks = finite_length_check(np.array([0.0, 0.05]), 0.3, 20.0, 15.0)

        self.assertAlmostEqual(checks[0]["relative_complex_correction"], 0.0)
        self.assertGreater(checks[1]["relative_complex_correction"], 0.0)

    def test_p_controller_model_tracks_without_saturating(self):
        records = [
            {
                "time_s": float(index),
                "tec_C": 22.0,
                "setpoint_C": 30.0,
                "ambient_C": 22.0,
            }
            for index in range(10)
        ]

        result = simulate_feedback_controller(
            records,
            kp_pwm_per_c=1.0,
            ki_pwm_per_c_s=0.0,
            chi_heat_c_per_pwm=0.5,
            chi_cool_c_per_pwm=0.25,
            time_constant_s=10.0,
        )

        self.assertEqual(result["saturation_count"], 0)
        self.assertGreater(result["temperature_c"][-1], result["temperature_c"][0])
        self.assertTrue(np.all(np.abs(result["applied_signed_pwm"]) <= 255))

    def test_feedback_model_accepts_sampled_gain_changes(self):
        records = [
            {
                "time_s": float(index),
                "tec_C": 22.0,
                "setpoint_C": 30.0,
                "ambient_C": 22.0,
            }
            for index in range(10)
        ]

        result = simulate_feedback_controller(
            records,
            kp_pwm_per_c=np.linspace(1.0, 5.0, len(records)),
            ki_pwm_per_c_s=np.linspace(0.0, 0.9, len(records)),
            chi_heat_c_per_pwm=0.5,
            chi_cool_c_per_pwm=0.25,
            time_constant_s=10.0,
        )

        self.assertEqual(result["kp_min"], 1.0)
        self.assertEqual(result["kp_max"], 5.0)
        self.assertEqual(result["ki_min"], 0.0)
        self.assertAlmostEqual(result["ki_max"], 0.9)


if __name__ == "__main__":
    unittest.main()
