import csv
import tempfile
import unittest
from pathlib import Path

from Module_08_multifrequency import (
    DATA_RECORD_HEADER,
    STRIP_CHART_DIR,
    append_raw_record,
    parse_serial_record,
    s18_strip_chart_folder,
    validate_schedule_steps,
)
from analyze_module_08 import load_records


def schedule_record(
    *,
    mode="OPEN",
    state="RUNNING",
    waveform_active=1,
    schedule_active=1,
    step=1,
    duration_ms=600000,
    elapsed_ms=10000,
    held=1,
    finished=0,
    applied_pwm=0,
):
    center_c, amplitude_c = (40.0, 5.0) if mode == "DIAG_HEAT" else (35.0, 5.0)
    offset_pwm, amplitude_pwm, raw_pwm, applied = (
        (35.86, 9.96, 35.86, 36)
        if mode == "DIAG_HEAT"
        else (0.0, 0.0, 0.0, applied_pwm)
    )
    fields = [
        "DATA",
        "1000",
        state,
        mode,
        "1",
        str(waveform_active),
        f"{center_c:.2f}",
        f"{amplitude_c:.2f}",
        f"{offset_pwm:.2f}",
        f"{amplitude_pwm:.2f}",
        "200000",
        "22.00",
        f"{center_c:.2f}",
        "0.00",
        "22.00",
        *(["22.00"] * 5),
        f"{raw_pwm:.2f}",
        "3.30000",
        str(applied),
        "1",
        "10.000",
        "5.00000",
        str(schedule_active),
        str(step),
        str(duration_ms),
        str(elapsed_ms),
        str(held),
        str(finished),
    ]
    return ",".join(fields)


class MultiFrequencyScheduleTests(unittest.TestCase):
    def test_multifrequency_charts_use_shared_module_08_directory(self):
        self.assertEqual(
            STRIP_CHART_DIR,
            Path(__file__).resolve().parents[2] / "strip charts" / "module_08",
        )

    def test_s18_action_folder_keeps_module_prefix(self):
        self.assertEqual(s18_strip_chart_folder("S18.7"), "18.7")

    def test_schedule_validation_accepts_temperature_and_period_boundaries(self):
        steps, error = validate_schedule_steps(
            [
                {
                    "duration_s": "600",
                    "mean_c": "15",
                    "amplitude_c": "25",
                    "period_s": "100",
                },
                {
                    "duration_s": "900",
                    "mean_c": "50",
                    "amplitude_c": "10",
                    "period_s": "3600",
                },
            ],
            "open",
        )

        self.assertIsNone(error)
        self.assertEqual(len(steps), 2)
        self.assertEqual(steps[0]["period_s"], 100)

    def test_schedule_validation_rejects_out_of_range_steps_and_modes(self):
        invalid_steps, range_error = validate_schedule_steps(
            [
                {
                    "duration_s": "600",
                    "mean_c": "14.9",
                    "amplitude_c": "25",
                    "period_s": "100",
                }
            ],
            "pi",
        )
        oversized_steps, amplitude_error = validate_schedule_steps(
            [
                {
                    "duration_s": "600",
                    "mean_c": "40",
                    "amplitude_c": "25.1",
                    "period_s": "100",
                }
            ],
            "pi",
        )
        diagnostic_steps, mode_error = validate_schedule_steps(
            [
                {
                    "duration_s": "600",
                    "mean_c": "40",
                    "amplitude_c": "10",
                    "period_s": "100",
                }
            ],
            "diag_sine",
        )

        self.assertIsNone(invalid_steps)
        self.assertIn("sinusoid", range_error)
        self.assertIsNone(oversized_steps)
        self.assertIn("amplitude", amplitude_error)
        self.assertIsNone(diagnostic_steps)
        self.assertIn("OPEN, P, or PI", mode_error)

    def test_schedule_validation_limits_total_run_time(self):
        steps, error = validate_schedule_steps(
            [
                {
                    "duration_s": "86400",
                    "mean_c": "40",
                    "amplitude_c": "0",
                    "period_s": "100",
                },
                {
                    "duration_s": "1",
                    "mean_c": "40",
                    "amplitude_c": "0",
                    "period_s": "100",
                },
            ],
            "open",
        )

        self.assertIsNone(steps)
        self.assertIn("Total schedule duration", error)

    def test_diag_heat_schedule_uses_s18_5_heating_bounds(self):
        steps, error = validate_schedule_steps(
            [
                {
                    "duration_s": "600",
                    "mean_c": "40",
                    "amplitude_c": "5",
                    "period_s": "100",
                }
            ],
            "diag_heat",
            ambient_c=22.0,
        )
        rejected, rejection_error = validate_schedule_steps(
            [
                {
                    "duration_s": "600",
                    "mean_c": "26",
                    "amplitude_c": "5",
                    "period_s": "100",
                }
            ],
            "diag_heat",
            ambient_c=22.0,
        )

        self.assertIsNone(error)
        self.assertIsNotNone(steps)
        self.assertIsNone(rejected)
        self.assertIn("S18.5", rejection_error)

    def test_parser_exposes_held_step_metadata(self):
        measurement, error = parse_serial_record(schedule_record())

        self.assertIsNone(error)
        self.assertEqual(measurement["kp_pwm_per_C"], 10.0)
        self.assertEqual(measurement["ki_pwm_per_C_s"], 5.0)
        self.assertTrue(measurement["schedule_active"])
        self.assertTrue(measurement["schedule_held"])
        self.assertEqual(measurement["schedule_step"], 1)
        self.assertEqual(measurement["schedule_duration_ms"], 600000)
        self.assertEqual(measurement["schedule_elapsed_ms"], 10000)

    def test_parser_accepts_s18_5_schedule_telemetry(self):
        measurement, error = parse_serial_record(
            schedule_record(mode="DIAG_HEAT")
        )

        self.assertIsNone(error)
        self.assertEqual(measurement["control_mode"], "diag_heat")
        self.assertTrue(measurement["schedule_active"])
        self.assertAlmostEqual(measurement["ub_pwm"], 9.96)

    def test_parser_accepts_existing_single_frequency_records(self):
        measurement, error = parse_serial_record(
            schedule_record(
                schedule_active=0,
                step=0,
                duration_ms=0,
                elapsed_ms=0,
                held=0,
                finished=0,
            )
        )

        self.assertIsNone(error)
        self.assertFalse(measurement["schedule_active"])
        self.assertEqual(measurement["schedule_step"], 0)

    def test_parser_requires_completed_schedule_to_have_zero_output(self):
        measurement, error = parse_serial_record(
            schedule_record(
                state="STOPPED",
                waveform_active=0,
                schedule_active=0,
                step=2,
                duration_ms=600000,
                elapsed_ms=600000,
                held=0,
                finished=1,
                applied_pwm=20,
            )
        )

        self.assertIsNone(measurement)
        self.assertIn("zero output", error)

    def test_parser_accepts_naturally_finished_schedule_at_zero_output(self):
        measurement, error = parse_serial_record(
            schedule_record(
                state="STOPPED",
                waveform_active=0,
                schedule_active=0,
                step=2,
                duration_ms=600000,
                elapsed_ms=600000,
                held=0,
                finished=1,
            )
        )

        self.assertIsNone(error)
        self.assertTrue(measurement["schedule_finished"])
        self.assertEqual(measurement["applied_signed_pwm"], 0)

    def test_saved_run_analyzer_accepts_schedule_metadata_columns(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            csv_path = Path(temporary_directory) / "schedule.csv"
            with csv_path.open("w", newline="", encoding="utf-8") as output:
                writer = csv.writer(output)
                writer.writerow(DATA_RECORD_HEADER)
                writer.writerow(schedule_record().split(","))

            records, rejected = load_records(csv_path)

        self.assertEqual(rejected, [])
        self.assertEqual(records[0]["schedule_step"], 1)
        self.assertTrue(records[0]["schedule_held"])

    def test_saved_run_analyzer_keeps_accepting_original_csv_header(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            csv_path = Path(temporary_directory) / "original.csv"
            with csv_path.open("w", newline="", encoding="utf-8") as output:
                writer = csv.writer(output)
                writer.writerow(DATA_RECORD_HEADER[:24])
                writer.writerow(schedule_record().split(",")[:24])

            records, rejected = load_records(csv_path)

        self.assertEqual(rejected, [])
        self.assertEqual(len(records), 1)

    def test_saved_run_analyzer_accepts_legacy_scheduled_csv(self):
        legacy_header = (
            DATA_RECORD_HEADER[:24] + DATA_RECORD_HEADER[26:]
        )
        current_fields = schedule_record().split(",")
        legacy_record = current_fields[:24] + current_fields[26:]
        with tempfile.TemporaryDirectory() as temporary_directory:
            csv_path = Path(temporary_directory) / "legacy_schedule.csv"
            with csv_path.open("w", newline="", encoding="utf-8") as output:
                writer = csv.writer(output)
                writer.writerow(legacy_header)
                writer.writerow(legacy_record)

            records, rejected = load_records(csv_path)

        self.assertEqual(rejected, [])
        self.assertTrue(records[0]["schedule_held"])
        self.assertIsNone(records[0]["kp_pwm_per_C"])

    def test_legacy_live_schedule_is_saved_under_the_current_header(self):
        fields = schedule_record().split(",")
        legacy_record = fields[:24] + fields[26:]

        with tempfile.TemporaryDirectory() as temporary_directory:
            csv_path = Path(temporary_directory) / "legacy-live-schedule.csv"
            file_handle = append_raw_record(
                csv_path, None, ",".join(legacy_record)
            )
            file_handle.close()

            with csv_path.open(encoding="utf-8", newline="") as source:
                rows = list(csv.reader(source))
            records, rejected = load_records(csv_path)

        self.assertEqual(rows[0], list(DATA_RECORD_HEADER))
        self.assertEqual(len(rows[1]), len(DATA_RECORD_HEADER))
        self.assertEqual(rows[1][24:26], ["", ""])
        self.assertEqual(rejected, [])
        self.assertEqual(records[0]["schedule_step"], 1)
        self.assertIsNone(records[0]["kp_pwm_per_C"])

    def test_saved_run_analyzer_rejects_rows_with_extra_columns(self):
        with tempfile.TemporaryDirectory() as temporary_directory:
            csv_path = Path(temporary_directory) / "extra-column.csv"
            with csv_path.open("w", newline="", encoding="utf-8") as output:
                writer = csv.writer(output)
                writer.writerow(DATA_RECORD_HEADER)
                writer.writerow(schedule_record().split(","))
                writer.writerow(schedule_record().split(",") + ["unexpected"])

            records, rejected = load_records(csv_path)

        self.assertEqual(len(records), 1)
        self.assertEqual(len(rejected), 1)
        self.assertIn("expected 32 columns", rejected[0]["error"])


if __name__ == "__main__":
    unittest.main()
