# Module 8 saved-run analysis

`analyze_module_08.py` analyzes an existing Module 8 CSV and does not connect to
the Arduino or edit the raw file.

The live GUI separately warns when measured rod-base `T1` reaches 56 °C. The
TEC safety cutoff does not trip on low readings; non-finite readings and TEC
temperatures above 60 °C still stop output. Requested setpoints and temperature
sinusoids are accepted from -10 °C through 60 °C. The 60 °C upper cutoff is
unchanged.

```sh
python analyze_module_08.py inspect path/to/thermistor_data.csv
python analyze_module_08.py analyze path/to/thermistor_data.csv analysis_config.json
```

By default, results are written beside the CSV in a new `<csv-name>_analysis/`
directory. Pass `--output path/to/results` to choose another location.

## Configuration

Copy [`analysis_config.example.json`](analysis_config.example.json) and replace
its planning values with measured values before analysis. In particular:

- The example one-inch sensor positions, rod length, diameter, and uncertainties
  are not measurements. `sensor_map.md` currently lists channels but does not
  contain the Module 8 rod geometry or sensor-position uncertainties.
- Set each fitting interval's `segment`, `start_s`, and `end_s` from the saved
  run. These are elapsed seconds in the CSV, not row numbers. Select settled
  intervals; the script reports cycle-to-cycle changes but does not decide
  settling for the operator.
- For S18.9, first analyze a broad interval beginning at the 100 s pilot's
  waveform start, with `perform_spatial_analysis: false` and enough complete
  cycles to compare. Review `cycle_stability.csv` and `fit_residuals.csv` for
  TEC, T1, and the proposed retained sensors. Use the measured noise and
  per-cycle fit uncertainties to justify `settling_tolerances`; the example
  values and rationale are placeholders. Then set the final `start_s` after
  settling, select an interval containing at least five complete cycles, set
  `minimum_cycles: 5`, and rerun with spatial analysis enabled. The script
  reports the comparison results but requires operator confirmation and does
  not choose or certify the settled interval.
- For S18 control intervals that are not being used for Angstrom analysis, set
  `perform_spatial_analysis: false`. Keep
  `include_in_characteristic_curve: false` for controller-comparison intervals; select only one qualified rod
  interval per production period for the shared characteristic curves.
- Use `minimum_cycles: 3` for the S18 control comparisons and at least `5` for
  qualifying pilot/production intervals. Five cycles alone do not establish
  settling.
- Keep `T1` at `x=0`. Retain T1 and at least two downstream sensors. If a sensor
  is omitted, add an `exclusion_reasons` object to that interval with a reason
  for every excluded sensor.
- New DATA traces store `kp_pwm_per_C` and `ki_pwm_per_C_s` on every row,
  including when gains change during a run. The analyzer uses these recorded
  values for P/PI metrics and the reduced controller simulation. For legacy
  traces without gain columns, supply `kp_pwm_per_c` and `ki_pwm_per_c_s` in
  each P/PI interval; these are a fallback, not measured telemetry.
- Set the settling limits and their `rationale`, plus finite-length and
  transverse-Biot tolerances, using your measured noise and Module 7 checks.
  The example thresholds are placeholders, not approved results.
- `chi_heat_c_per_pwm`, `chi_cool_c_per_pwm`, and the one-lump time constant
  must reflect the calibration/model used for the comparison. The separate
  `s18_*` values initialize the course's raw-PWM model comparison.

## Outputs

The analysis saves the per-channel harmonic fits and residuals, controller and
cycle-stability metrics, spatial amplitude/phase and finite-tip mean fits,
uncertainties, finite-length and transverse-Biot checks, a characteristic-length
plot, finite-rod theoretical traces, one-lump raw-PWM and P/PI comparisons, and an
integrated theory/experiment/numerical-model figure. Saturation and safety-event
rows are kept in separate reports. Invalid DATA rows are
listed in `rejected_records.csv`; they are not silently dropped or used as
measurements. The original CSV is unchanged.

The uncertainty estimates include time-fit errors and configured geometry
uncertainties through deterministic Monte Carlo refits. The shared `kappa` and
`nu` curve uses separate inverse-variance weighted estimates; its plotted
parameter bands do not include covariance between `kappa` and `nu`. Review the
per-period values and residuals before using the shared curve.

The local numerical comparison is intentionally a reduced model: it replays the
recorded PWM through a one-lump TEC model, then solves the finite insulated-tip
rod equation numerically. Its focused P/PI model applies the recorded setpoint,
configured gains, cooling compensation, saturation, and anti-windup to the
one-lump plant. It is not a port of the course's detailed coupled TEC/rod
simulator (including Peltier states and sensor lag). Use the course simulator
for its required focused S19 comparison, and identify this reduced-model
assumption in any report. The fitted-interval output is a consistency
comparison when it uses the same data for fitting and plotting, not an
independent validation.
