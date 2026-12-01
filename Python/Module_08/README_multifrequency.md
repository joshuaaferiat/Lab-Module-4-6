# Module 8 multi-frequency controller

This labeled variant leaves `Module_08.py` and the original Arduino sketch
unchanged:

- GUI: run `python Module_08_multifrequency.py` from this directory.
- Firmware: open and upload
  `Arduino/Module_08_multifrequency/Module_08_multifrequency.ino`.

Use these two labeled files together. The original GUI expects the original
26-field DATA record and cannot parse this variant's extended telemetry.

The GUI sends schedules over the existing serial connection. Select
`DIAG_HEAT`, `OPEN`, `P`, or `PI`, edit the schedule table, and choose
**Send schedule** followed by **Start schedule**. Each row specifies duration,
mean temperature, temperature amplitude, and period. The current row,
elapsed/remaining time, waveform parameters, and hold status are displayed
live and recorded in every DATA row.

The uploaded schedule is validated for the selected mode; resend it after
changing modes.

The operator can hold a step's duration timer while its sinusoid and control
continue running, resume the timer, or extend the active step. Period changes
preserve the current sinusoidal phase. On natural completion, the firmware
disables the controller and sets both TEC outputs to zero. The GUI remains
connected and continues acquiring and saving data.

The Arduino independently validates uploads: 1–12 steps, 1–86400 seconds per
step, no more than 86400 seconds total, 100–3600 second periods, amplitudes
from 0–25 °C, and each temperature waveform within −10–60 °C. Existing TEC
temperature safety, PWM limits, and the GUI's 56 °C rod-base warning remain
in force. The schedule supports temperature setpoints in `OPEN`, `P`, and
`PI`, and S18.5 positive-only raw PWM in `DIAG_HEAT`; the zero-centered
raw-PWM `DIAG_SINE` mode remains available for single-frequency tests.

The CSV keeps the original DATA columns, records Kp and Ki for every sample,
and appends schedule activity, step number, configured and elapsed step
durations, hold state, and completion state. `analyze_module_08.py` accepts
legacy and current CSV headers. This variant writes labeled CSVs under
`Data/Module_08/` and strip charts under
`strip charts/module_08/`, alongside the standard Module 8 trials.
