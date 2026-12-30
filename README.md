# PX4 Flight Log Health Check: F450 Quadcopter

A small Python tool that reads PX4 `.ulg` flight logs and checks the things that decide whether a drone is reliable:
- when it was really in the air
- how well it held attitude
- vibration
- battery sag
- motor balance
- thrust margin
- whether the state estimator (EKF2) and GPS were healthy

I ran it on 5 real flights of my own quadcopter. This README reports what came out, including the things that went wrong.

Every number below was produced by `analyze_flights.py` from the logs. The full generated tables are in [`results/summary.md`](results/summary.md) and every value is in [`results/metrics.json`](results/metrics.json).

## Setup

| | |
|---|---|
| Frame | F450 quadcopter (Quad X) |
| Flight controller | Pixhawk 6C Mini, PX4 v1.16 |
| Propulsion | 2212 920KV motors, 1045 props, 30 A ESCs |
| Battery | 3S LiPo (`BAT1_CAPACITY` = 2500 mAh in the params) |
| GPS | M10 |
| Logs | 64, 71, 73, 74 (Dec 1 2026), 82 (Dec 3 2026) |

## How to run

```
pip install -r requirements.txt
python analyze_flights.py logs/*.ulg
```

This writes:
- `plots/`: 7 PNGs per flight (overview, attitude, vibration, accel FFT, battery, motors, EKF) and `compare_flights.png`
- `results/summary.md` (tables) and `results/metrics.json` (everything)

The raw `.ulg` files are **not** in this repo (`.gitignore`) because they contain the GPS coordinates of where I fly.

## How "flying" is decided

PX4's land detector (`vehicle_land_detected`) gives the airborne intervals. Checking it against altitude showed that it says "airborne" as soon as throttle comes up, while the drone is still sitting on the ground: **2.5 to 6.9 s early** in these logs. Logs 64 and 71 each have one "takeoff" where the altitude never changed at all.

So the tool takes lift-off as the first moment the altitude is **0.3 m above** where the drone was sitting, and drops detections that never climb. Landing is the land detector's landing, or the kill switch if that came first. A log counts as a flight only if it was airborne for at least 10 s and climbed at least 1 m. All 5 logs pass, so none was left out as a ground test.

## Results

### 1. Summary

| Log | Lift-off to landing [s] | Flight modes (time armed, s) | Max alt [m] | Max horiz. distance from takeoff [m] | Vertical travel [m] | How it ended |
|---|---|---|---|---|---|---|
| 64 | 28.2 | Stabilized (44.6) | 5.4 | n/a (no GPS) | 11.0 | **Kill switch 1.4 m up, descending at 1.7 m/s** |
| 71 | 66.9 | Position (80.0), Stabilized (1.5) | 2.5 | 0.4 | 7.6 | Kill switch on the ground (0.1 m) |
| 73 | 30.8 | Position (15.0), **Hold (5.0), Return (21.0)** | 5.6 | 0.2 | 16.5 | Failsafe test: transmitter off → RTL → auto-landed |
| 74 | 36.0 | Stabilized (2.9), Position (26.3), **Hold (5.0), Return (12.3)** | 2.9 | 1.0 | 8.8 | Failsafe test: transmitter off → RTL → auto-landed |
| 82 | 81.0 | Stabilized (6.2), Offboard (17.7), Position (68.2) | 38.7 | 1.2 | 75.5 | Landed normally after a manual stick takeover |

Total time in the air: 242.9 s.

These were hover and vertical tests, so horizontal distance is small. Integrating horizontal speed gives a "path" of 3.4–7.4 m per flight, but when hovering that is mostly GPS velocity noise. Max distance from the takeoff point is the more honest number.

Max altitude in logs 71/73/74 comes from a GPS-referenced height estimate that drifted by up to 6.4 m (section 7), so treat those altitudes as approximate.

**Warnings and errors logged** (text messages plus PX4 failsafe flags):
- **64:** "Low battery" at t=11.6 s, 0.2 s after lift-off, then "Emergency battery level" at 15.2 s. "Switching to Position is currently not available" (no GPS in this log). "Kill engaged" at 39.6 s while still airborne.
- **71:** "Switching to Offboard is currently not available" (x2). "Avionics Power low: 4.70 Volt" at 54.5 s. Kill switch used on the ground at 76.5 s.
- **73 and 74 (planned tests):** I switched the transmitter off in flight, on purpose, to test the failsafe. PX4 set `manual_control_signal_lost` at t=15.0 s and t=29.2 s → "Failsafe activated: entering Hold for 5 seconds" → Return. My receiver keeps sending frames after it loses the transmitter, but puts the throttle channel at a preset **901 µs**. PX4's `RC_FAILS_THR` is 950 µs, so it reads anything lower as "signal lost".
- **82:** no warnings. Position-invalid and offboard-lost flags turned on at t=92.3 s, after the drone had already landed and disarmed (91.97 s), in the last second of the log.

![log 73 overview](plots/log_73_overview.png)

### 2. Attitude tracking

**What it means:** the attitude controller is told a target roll/pitch/yaw (the setpoint), and the estimator reports the actual attitude. RMS error is the square root of the mean squared difference: one number for "how far off, on average" that weighs big misses more than small ones.

| Log | RMS roll [°] | RMS pitch [°] | RMS yaw [°] | Max roll / pitch / yaw error [°] |
|---|---|---|---|---|
| 64 | 0.28 | 0.27 | 1.06 | 1.1 / 0.88 / 2.56 |
| 71 | 0.41 | 0.53 | 1.49 | 2.34 / 6.72 / 8.88 |
| 73 | 0.35 | 0.31 | 1.45 | 2.27 / 1.91 / 4.16 |
| 74 | 0.47 | 0.72 | 0.92 | 2.88 / 5.73 / 3.38 |
| 82 | 0.75 | 0.78 | 0.90 | 5.51 / 6.6 / 4.19 |

Measured while airborne, excluding 2 s after lift-off and 2 s before landing.

Roll and pitch track to well under 1° RMS in every flight, so the rate/attitude tuning is fine for hovering. Yaw is the loosest axis in every flight, at 0.90–1.49°. That's normal, because a quad yaws using the small difference in torque between its CW and CCW props.

Limitation: attitude is logged at about 20 Hz, so fast oscillations above about 10 Hz would not show up here.

![log 82 attitude](plots/log_82_attitude.png)

### 3. Vibration

**What it means:**
- `accel_vibration_metric` is PX4's own measure of high-frequency shaking in the accelerometer, in m/s². PX4 Flight Review shades its plot green below 4.905, orange from 4.905 to 9.81, and red above 9.81 m/s² (0.5 g and 1 g; see `configured_plots.py` in the PX4/flight_review repo). The PX4 docs give no numbers but warn that high vibration can cause sensor clipping and position-estimate failures.
- *Clipping* means the accelerometer hit the end of its measuring range.

| Log | IMU0 metric, hover median [m/s²] | IMU1 hover median | IMU0 / IMU1 max airborne | Accel clipping (IMU0 x/y/z) | Strongest spectrum peak x / y / z [Hz] |
|---|---|---|---|---|---|
| 64 | 4.43 (green) | 4.74 (green) | 5.4 / 5.66 | 0 / 0 / **14** | 75.7 / 75.7 / 77.4 |
| 71 | 4.84 (green) | **5.21 (orange)** | 5.68 / 6.23 | 0 / 0 / 0 | 75.8 / 75.8 / 76.6 |
| 73 | 3.93 (green) | 4.39 (green) | 5.77 / 6.06 | 0 / 0 / 0 | 70.3 / 80.7 / 81.6 |
| 74 | 4.48 (green) | 4.84 (green) | 5.49 / 5.84 | 0 / 0 / 0 | 75.5 / 77.2 / 76.4 |
| 82 | 4.88 (green) | **5.50 (orange)** | 8.92 / **10.23 (red)** | 0 / 0 / 0 | 82.7 / 78.9 / 81.2 |

What this shows:
- **Hover vibration is acceptable but sits right on the green/orange line.** IMU0 is just under 4.905 in every flight, and IMU1 crosses into orange in logs 71 and 82.
- In log 82, vibration rose during the climb to 38.7 m and peaked at t=38 s. IMU1 briefly entered red at 10.23.
- The 14 clipping events and the log-wide maximum of 10.93 m/s² in log 64 happened at t=40.7 s. That was the impact after the kill switch, not in flight.
- The accelerometer spectrum has a clear peak at about **70–83 Hz in every flight**, and logs 64, 71 and 82 also show a smaller hump around 37–52 Hz (about half that frequency). That pattern suggests a rotating source such as a prop or motor imbalance.
- Honest limit: accel data is logged at only 198–222 Hz, so nothing above about 100 Hz is visible and higher frequencies can fold back (alias) into this range. Without ESC RPM telemetry or high-rate IMU logging I can't confirm the true frequency.

![log 82 vibration](plots/log_82_vibration.png)
![log 82 spectrum](plots/log_82_accel_fft.png)

### 4. Battery

**What it means:**
- *Sag* is how far the pack voltage drops under load compared with resting. Big sag means high internal resistance (an old or small pack) or high current.
- My power module only measures the whole pack (per-cell voltages are logged as 0), so "lowest avg cell" is pack voltage ÷ 3. One weak cell could be lower than that.
- mAh is the change in PX4's `discharged_mah` counter during the log.

| Log | Rest [V] | Min in air [V] | Sag [V] | Current at min [A] | Lowest avg cell [V] | Mean / max current [A] | mAh used | Worst PX4 warning | Min 5 V rail [V] |
|---|---|---|---|---|---|---|---|---|---|
| 64 | 11.66 | 9.83 | 1.83 | 16.8 | 3.28 | 17.6 / 25.9 | 154 | **emergency** | 4.82 |
| 71 | 12.30 | 10.66 | 1.63 | 15.9 | 3.55 | 16.7 / 22.3 | 319 | none | 4.73 |
| 73 | 11.71 | 10.16 | 1.56 | 15.6 | 3.39 | 16.6 / 22.6 | 155 | none | 4.85 |
| 74 | 11.67 | 10.02 | 1.65 | 17.2 | 3.34 | 16.9 / 21.8 | 190 | none | 4.86 |
| 82 | 12.10 | 9.40 | 2.69 | 51.3 | **3.13** | 20.0 / 54.5 | 469 | none | **4.70** |

What this shows:
- **Mean current in the air was 16.6–20.0 A.** The deepest sag was 1.56–1.83 V in the hover flights. The worst case was 9.40 V (3.13 V/cell average) at 51 A during the full-throttle climb in log 82.
- **The "Emergency battery" failsafe in log 64 looks like a sag problem, not an empty pack:**
  - The resting voltage was 11.66 V, the same as log 74 (11.67 V), where PX4 reported 66–78% remaining and gave no warning.
  - The warning fired 0.2 s after lift-off. As current rose from 12 to 24.7 A, PX4's "remaining" estimate fell from 52% to 25% (`BAT_LOW_THR`) in 1.4 s. A real battery can't lose a quarter of its charge that fast, so the estimate was reading sag as discharge.
  - Between logs 64 and 71, `BAT1_R_INTERNAL` was changed from -1 to 0.05 Ω. That tells PX4 how much sag to expect, and no battery warnings appeared after the change.
  - **0.05 was the wrong value, though.** PX4 defines this parameter *per cell*, so 0.05 on a 3-cell pack means 0.15 Ω in total. At log 71's average 16.7 A that predicts 2.5 V of sag, but the pack only dropped about 0.9 V in that hover. Too high a value makes PX4 add back too much voltage and overestimate the charge that is left, which hides a low battery instead of a full one. The right order of size is a third of the pack's resistance.
- `COM_LOW_BAT_ACT` is 0 (warn only), so PX4 kept flying on an "emergency" battery for 24 s until I hit the kill switch.
- The 5 V rail that powers the flight controller dipped to 4.70–4.73 V in logs 71 and 82. In log 71, PX4 flagged it as "Avionics Power low".

![log 82 battery](plots/log_82_battery.png)

### 5. Motor balance

**What it means:** in a steady hover, all four motors should work about equally hard. If one motor or one side works harder, the controller is compensating for something:
- **one side higher** (front or rear, left or right): the centre of gravity (CG) is offset toward that side, or there is wind
- **one diagonal spin pair higher** (CW vs CCW): a constant yaw torque, from a twisted arm, a tilted motor or mismatched props
- **one motor higher on its own:** that motor, ESC or prop is weak, or its arm is bent

"Hovering" = airborne, more than 2 s from lift-off and landing, vertical speed < 0.3 m/s, horizontal speed < 1 m/s, tilt < 10°, and yaw rate < 15°/s. I flag any motor more than 5% from the 4-motor mean (my threshold, not a PX4 one). Motor layout comes from the `CA_ROTOR*` params: M1 front-right CCW, M2 rear-left CCW, M3 front-left CW, M4 rear-right CW.

| Log | M1 | M2 | M3 | M4 | Deviation from mean [%] | Flagged | Front − rear | Right − left | CCW − CW |
|---|---|---|---|---|---|---|---|---|---|
| 64 | 0.619 | 0.640 | 0.593 | 0.608 | +0.7 / +4.0 / −3.6 / −1.2 | none | −0.017 | −0.003 | +0.029 |
| 71 | 0.555 | 0.586 | 0.571 | 0.591 | −3.5 / +1.7 / −0.9 / +2.7 | none | −0.025 | −0.005 | −0.010 |
| 73 | 0.630 | 0.645 | 0.557 | 0.552 | +5.7 / +8.3 / −6.6 / −7.4 | all 4 | −0.005 | −0.010 | **+0.083** |
| 74 | 0.600 | 0.620 | 0.604 | 0.615 | −1.5 / +1.7 / −1.0 / +0.9 | none | −0.015 | −0.004 | +0.001 |
| 82 | 0.630 | 0.616 | 0.600 | 0.657 | +0.7 / −1.5 / −4.2 / +5.0 | M4 | −0.022 | **+0.036** | −0.005 |

Values are average commands on a 0–1 scale. "Front − rear" is the front pair minus the rear pair, and so on.

What this suggests:
- **No single motor is consistently weak.** No motor is the odd one out in every flight, so I see no evidence of a failing motor or ESC.
- **The rear pair worked harder in all 5 flights** (by 0.005–0.025), so the CG is slightly behind the centre.
- **Left/right changed between days.** It was balanced on Dec 1 (−0.003 to −0.010). On Dec 3 (log 82), the right side worked 0.036 harder and M4 (rear-right) was 5% above the mean. Something on the frame moved or was added between those days.
- **Log 73 had a yaw imbalance:** the CCW pair worked 0.083 harder than the CW pair. It did not appear in log 74, flown right after with no parameter changes. A twisted arm or tilted motor would show up in every flight, so I can't explain this one from the log alone.

![log 82 motors](plots/log_82_motors.png)

### 6. Hover throttle and thrust margin

**What it means:**
- Hover thrust is the fraction of full thrust needed just to hold altitude. PX4 estimates it in flight (`hover_thrust_estimate`).
- If thrust were proportional to the motor command (what PX4 assumes when `THR_MDL_FAC` = 0, as here), then max thrust ÷ weight = 1 ÷ hover thrust.

| Log | PX4 hover thrust estimate | Commanded thrust in hover | Thrust-to-weight (linear assumption) | Extra weight to reach 70% / 80% hover (linear) |
|---|---|---|---|---|
| 64 | 0.614 | 0.615 | 1.63 | +14% / +30% |
| 71 | 0.574 | 0.576 | 1.74 | +22% / +39% |
| 73 | 0.603 | 0.596 | 1.66 | +16% / +33% |
| 74 | 0.609 | 0.609 | 1.64 | +15% / +31% |
| 82 | 0.628 | 0.626 | 1.59 | +11% / +27% |

**Measured check:** in log 82, I went to full throttle in Stabilized for 1.0 s (t=40.8–41.8 s, mean motor command 0.96). Upward acceleration averaged 3.38 m/s² and peaked at 5.08 m/s². That gives thrust-to-weight ≥ (g + a) / (g·cos tilt) = **at least 1.34 (average) and 1.52 (peak)**.

This is a lower bound for three reasons:
- the motors were still spooling up
- the drone was already climbing at 3.5–6.4 m/s, so air drag ate some thrust
- the pack was sagging to 9.9 V

It is consistent with the 1.59 from the linear model for the same flight.

What this means for payload:
- The drone hovers at **57–63% thrust**, which leaves limited headroom.
- With the linear assumption, adding about 11–22% of its current weight would push hover to 70%.
- The common hobby rule of thumb of about 2:1 thrust-to-weight is general guidance, not something from my logs. By that standard, it already has less margin than that.
- To turn percentages into grams, I need to weigh the drone. Its mass is not in the logs.
- Hover thrust was highest on Dec 3 (0.628 vs 0.574–0.614 on Dec 1). That fits the motor-balance change: something was probably added between those days.

### 7. Estimator (EKF2) and GPS health

**What it means:**
- An *innovation test ratio* compares each new sensor reading with what the EKF predicted. Below 1, the reading is accepted. Above 1, it is rejected as inconsistent (an innovation test failure).
- *eph/epv* are the GPS receiver's own horizontal/vertical accuracy estimates. *hdop* is how good the satellite geometry is (lower is better).

| Log | Max test ratio vel / pos / height / heading | Rejections (ratio > 1) | Reject/fault flags in air | GPS |
|---|---|---|---|---|
| 64 | – / – / 0.012 / 0.077 | 0 | none | **No GPS data** (GPS not detected) |
| 71 | 0.147 / 0.074 / 0.046 / 0.066 | 0 | none | 3D fix, 21–26 sats, eph ≤ 0.31 m, epv ≤ 0.47 m, hdop ≤ 0.80 |
| 73 | 0.175 / 0.15 / 0.12 / 0.086 | 0 | none | 3D fix, 21–25 sats, eph ≤ 0.26 m, epv ≤ 0.38 m, hdop ≤ 0.72 |
| 74 | 0.129 / 0.037 / 0.048 / 0.072 | 0 | none | 3D fix, 20–26 sats, eph ≤ 0.22 m, epv ≤ 0.35 m, hdop ≤ 0.71 |
| 82 | 0.215 / 0.046 / 0.078 / 0.11 | 0 | none | 3D fix, 19–25 sats, eph ≤ 0.35 m, epv ≤ 0.50 m, hdop ≤ 0.79 |

- **No innovation test failures in any flight.** The highest ratio was 0.215, far below 1. GPS quality was excellent whenever GPS was present.
- **Log 64 had no GPS at all.** The parameter diff shows `GPS_1_CONFIG` changed from 201 to 202 (the serial port the GPS is read on) before log 71, after which GPS works. This is why log 64 could only fly Stabilized and PX4 refused Position mode. Without GPS, the EKF runs on dead reckoning for horizontal position.

**Height drift, the biggest estimator finding.** Every flight with GPS stayed within 1.2 m horizontally of where it took off, so its altitude at the end should be about the same as at takeoff. Here is how far each source moved:

| Log | `EKF2_HGT_REF` | EKF [m] | Barometer [m] | GPS [m] |
|---|---|---|---|---|
| 64 | 1 (GPS) | −0.46 | −0.11 | n/a |
| 71 | 1 (GPS) | −2.91 | −0.79 | −2.98 |
| 73 | 1 (GPS) | **−6.38** | −0.92 | **−6.46** |
| 74 | 1 (GPS) | −2.96 | −0.45 | −2.76 |
| 82 | 0 (baro) | +1.53 | −1.41 | +0.94 |

On Dec 1 the EKF used GPS as its height reference. GPS altitude wandered 2.8–6.5 m within one short flight, and the EKF followed it, while the barometer stayed within 0.9 m. In log 73, the drone finished its auto-landing with the EKF believing it was 6.4 m below its takeoff point.

`EKF2_HGT_REF` was switched to 0 (baro) before log 82. The EKF still ended 1.5 m off there: the baro and GPS disagreed in opposite directions, and the EKF still fuses GPS height (`EKF2_GPS_CTRL` = 7). So height is better than before, but still uncertain at the metre level.

![log 73 EKF](plots/log_73_ekf.png)

### Across all flights

![comparison](plots/compare_flights.png)

## What I found (short version)

1. **The RC-loss failsafe works.** I tested it twice by switching the transmitter off in flight (logs 73 and 74). Both times PX4 held for 5 s, returned and landed by itself, never straying more than 0.2 m and 1.0 m from takeoff. (An earlier version of this README called these a radio-link problem. That was wrong: they were planned tests.)
2. **GPS-referenced height drifted up to 6.4 m.** The barometer drifted under 1 m on the same flights.
3. **Battery-estimate setup caused a false "emergency" failsafe** in log 64. After it, I cut the motors at 1.4 m while descending. That is why the drop shows 14 accelerometer clipping events.
4. **Vibration is borderline:** right at PX4 Flight Review's green/orange line, with a repeatable 70–83 Hz peak.
5. **The CG is slightly to the rear, and to the right since Dec 3.** No single motor is weak.
6. **Thrust margin is limited:** hover at 57–63%, and measured full-throttle thrust-to-weight of at least 1.34–1.52.
7. **Attitude tracking and EKF consistency are good:** under 1° RMS roll/pitch and zero innovation test failures.

## What I'd change on the drone

1. **RC link:** the failsafe works, but there is no early warning. `input_rc` RSSI sits at a constant 40–41, so PX4 can't see the link getting weak before it drops. Do a range test before flying further out, or move to a digital link that reports link quality.
2. **Height estimation:**
   - Keep `EKF2_HGT_REF` = 0 (baro).
   - Add a downward rangefinder so the last few metres of an auto-landing don't depend on baro or GPS height.
   - Fly more logs to confirm the drift is fixed.
3. **Battery failsafes:**
   - Set `BAT1_R_INTERNAL` to the resistance of one cell, not of the whole pack.
   - Set `COM_LOW_BAT_ACT` to Return or Land instead of warn-only.
   - Use the kill switch only on the ground.
   - Check the power module's 5 V output or add a separate 5 V BEC, since the rail dropped to 4.70 V.
4. **Vibration:**
   - Balance the props, and check prop adapters and motor bearings.
   - Soft-mount the flight controller.
   - Turn on high-rate IMU logging (`SDLOG_PROFILE`) to find the true frequency of the ~80 Hz peak. Only then consider a notch filter.
5. **CG:** move the battery slightly forward, find what changed between Dec 1 and Dec 3, and re-run this tool to confirm the rear/right bias is gone.
6. **Thrust margin:**
   - Weigh the drone and measure the thrust curve on a thrust stand to set `THR_MDL_FAC` instead of assuming linear thrust.
   - Consider `MC_BAT_SCALE_EN` so thrust stays consistent as the voltage sags.
   - Don't add payload until hover is lower.

## Limitations

- **Log rates are low:** attitude ~20 Hz, accelerometer 198–222 Hz, PX4 vibration metric 1 Hz, motor outputs 10 Hz. Anything faster is invisible or aliased.
- **Battery data:**
  - No per-cell voltage (pack only).
  - The current sensor calibration (`BAT1_A_PER_V` = 36.37) was not independently checked, so current and mAh are only as good as that setting.
- **Not decoded:** PX4's newer `event` messages need extra metadata to decode. This tool uses the text log messages and failsafe flags instead.
- **Small sample:** 5 short flights over two days, mostly hovering and vertical climbs. The motor-balance and drift conclusions need more flights to confirm.
- **Grey areas:** a few readings (log 73's yaw imbalance, log 82's height mismatch) can't be explained from the logs alone. I've said so instead of guessing.
