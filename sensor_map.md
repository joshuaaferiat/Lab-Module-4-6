# Module 7 Thermistor Sensor Map

## Channel assignments

| Arduino channel | Sensor assignment | Warm-response check | Disconnect check |
|---|---|---|---|
| A0 | TEC-base thermistor | Good | Do not disconnect for the rod-fault test; this channel controls the software safety cutoff |
| A1 | Rod thermistor 1 | Good | Good |
| A2 | Rod thermistor 2 | Good | Good |
| A3 | Rod thermistor 3 | Good | Good |
| A4 | Rod thermistor 4 | Good | Good |
| A5 | Rod thermistor 5 | Good | Good |

## Software revision

- Arduino sketch: `Arduino/7tec_python_control.ino`
- Python GUI: `Python/Module_07.py`
- Commit containing these files: `76ea07de3cc35f36b82fcfe7273b2a7fcc87452e`

## Initial observation

The supplied record was identified as a baseline in the rod:

```text
DATA,2.07,22.98,23.13,23.21,23.13,23.29,23.13,0,1,33.0,1
```

| Channel | Assignment | Baseline in rod (°C) |
|---|---|---:|
| A0 | TEC base | 22.98 |
| A1 | Rod 1 | 23.13 |
| A2 | Rod 2 | 23.21 |
| A3 | Rod 3 | 23.13 |
| A4 | Rod 4 | 23.29 |
| A5 | Rod 5 | 23.13 |

The observed spread is 0.31 °C. This is one baseline-in-rod record, not a common-bath calibration or a completed channel-isolation test. The record reports PWM 0 and safety 1.

## Phase 2 measurement-chain checks

| Check | Result |
|---|---|
| Warm one sensor and confirm only its assigned Arduino/Python channel changes | Completed |
| Compare one Arduino DATA line, GUI values, and saved CSV row | Completed |
| Disconnect one rod sensor and confirm its fault is visible while TEC-base cutoff remains active | Completed |
| Restart both programs and verify zero startup PWM and a newly created run CSV | Completed |

Do not use the cooling-bath record until these checks have been completed and the observations recorded above.
