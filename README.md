<div align="center">

<img src="https://raw.githubusercontent.com/Prateek-elec/ardupilot-log-doctor/main/docs/banner.png" alt="ArduPilot Log Doctor" width="100%"/>

**Your drone crashed. Your log already knows why.**

Point Log Doctor at an ArduPilot DataFlash log (`.BIN`) and get a pass / warn / fail health report in seconds: vibration, clipping, EKF, power, GPS, compass, tuning and failsafes, with what to fix for every problem it finds. No MATLAB, no web upload, just Python.

[![PyPI](https://img.shields.io/pypi/v/ardupilot-log-doctor?color=3775A9&style=for-the-badge&logo=pypi&logoColor=white)](https://pypi.org/project/ardupilot-log-doctor/)
[![tests](https://img.shields.io/github/actions/workflow/status/Prateek-elec/ardupilot-log-doctor/tests.yml?branch=main&label=tests&style=for-the-badge&logo=githubactions&logoColor=white)](https://github.com/Prateek-elec/ardupilot-log-doctor/actions/workflows/tests.yml)
![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?style=for-the-badge&logo=python&logoColor=white)
![ArduPilot](https://img.shields.io/badge/ArduPilot-Copter%20%C2%B7%20Plane-0B8ED8?style=for-the-badge&logo=ardupilot&logoColor=white)
![License](https://img.shields.io/badge/license-MIT-22c55e?style=for-the-badge)

</div>

---

## Quick start

```bash
pip install ardupilot-log-doctor
log-doctor 00000042.BIN
```

You get the report in the terminal, plus a Markdown report and a one-page figure next to the log.

```text
ArduPilot Log Doctor · 2025-12-09_17-05-20.bin
ArduPlane V4.6.3 on SpeedyBeeF405WING · log length 07:25
  Flight time: 5.8 min in 1 flight(s)
  Max altitude above home: 36 m
  Distance flown: 3.89 km
  Battery: 4S, 16.50 V at start, 587 mAh used

  PASS  Vibration IMU0 (95th pct, in flight)          2.1 m/s²                 limit < 30 (warn < 60)
  PASS  Accel clipping IMU0 (in flight)               0                        limit 0
  WARN  Accel clipping IMU0 (takeoff / touchdown)     13                       limit 0
  PASS  Battery sag under load                        6.6 % (15.82 → 14.78 V)  limit < 15 % (warn < 25)
  PASS  Lowest cell voltage in flight (4S)            3.69 V                   limit > 3.5 V (warn > 3.3)
  PASS  EKF compass innovation ratio (95th pct)       0.36                     limit < 0.5 (warn < 1)
  PASS  Roll tracking error (RMS, in flight)          6.0°                     limit < 8 (warn < 12)
  ...
  PASS 20   WARN 2   FAIL 0   →  OK, with warnings to review

What to look at:
  • Accel clipping IMU0 (takeoff / touchdown): Clipping only at touchdown or launch is usually the impact itself...

Flight modes: FBWA (00:06) → LOITER (01:43) → FBWA (03:25) → AUTOTUNE (06:51)
```

<img src="https://raw.githubusercontent.com/Prateek-elec/ardupilot-log-doctor/main/docs/example_figure.png" alt="Log Doctor summary figure: altitude, vibration, attitude, track, battery and EKF" width="100%"/>
<sub>The figure for the same flight. The full Markdown report is in <a href="https://github.com/Prateek-elec/ardupilot-log-doctor/blob/main/docs/example_report.md">docs/example_report.md</a>; the log is the real flight log from my <a href="https://github.com/Prateek-elec/rc-plane-speedybee-wing405">scratch-built ArduPilot plane</a>.</sub>

## Highlights

- 🩺 **30+ checks in one command:** the things people ask about on the forums after a bad flight, graded against ArduPilot's own documentation and firmware limits.
- ⚡ **Fast:** a 78 MB log is read in under a second (about 15x faster than reading it through pymavlink), with numpy decoding every message type in one pass.
- 🧮 **MATLAB ready:** `--mat` writes the whole log (every message, every field), the parameters and the report to a `.mat` file, and the [`matlab/`](https://github.com/Prateek-elec/ardupilot-log-doctor/tree/main/src/log_doctor/matlab) functions load it in one line.
- 🔧 **Finds the cause, not just the symptom:** motor imbalance is split into yaw imbalance (twisted motors) or an off-centre CG, and dropped log data reports the longest gap.
- 🎚️ **Harmonic notch from your own log:** finds the motor-noise frequency (FFT) and writes the `INS_HNTCH_*` values to load, as a ready `.param` file.
- 🛬 **Knows a hard landing from a vibration problem.** Accelerometer clipping at takeoff or touchdown is reported separately, so one firm landing doesn't fail an otherwise healthy flight.
- 🛩️ **Copter and Plane aware:** it detects the vehicle, names the flight modes, and uses the right tracking limits for each.
- 🧰 **Tells you what to do.** Every warning and failure comes with a fix to try first.
- 🔒 **Private by default.** Everything runs locally, and the report never prints GPS coordinates or the board's serial number; the track is drawn in metres from the start.
- 🛑 **Never a false all-clear.** Empty, corrupted or non-DataFlash files are rejected, a log that stops mid-flight is flagged as a crash signature, and anything it couldn't check is listed under *Not checked* (with an INCOMPLETE verdict when too little is there).
- 🎛️ **Your airframe, your limits:** every pass / warn limit can be changed in a small JSON file.
- 🧪 **Scriptable and tested:** `--json` output, CI-friendly exit codes, and 100+ tests on synthetic logs with injected faults, including 40 deliberately damaged logs that must never crash it.

## What it checks

| Area | Check | Pass | Warn |
|---|---|---|---|
| **Vibration** | 95th percentile of the worst axis in steady flight, per IMU | < 30 m/s² | < 60 m/s² |
| **Clipping** | Accelerometer clips in flight, and separately at takeoff / touchdown | 0 | ≤ 100 |
| **Motor noise** (copters) | Gyro noise spectrum: peak and harmonic, harmonic notch enabled and set near the peak | notch on, near peak | – |
| **Motors** (copters) | Hover throttle in level flight | < 0.6 | < 0.7 |
| | Motor balance: spread of mean outputs, with yaw-vs-CG diagnosis on quads | < 75 µs | < 150 µs |
| | Motor saturation: time any motor is at full output | < 1 % | < 5 % |
| | Thrust loss and yaw imbalance reported by the firmware | none | – |
| **Power** | Board 5 V rail | 4.8 – 5.4 V | ≥ 4.6 V |
| | Board 5 V variation over the log | < 0.3 V | < 0.6 V |
| | Overcurrent flags, power source changing while armed, USB in flight (`POWR.Flags`) | none | – |
| | Battery sag under load | < 15 % | < 25 % |
| | Lowest cell voltage in flight (cell count detected) | > 3.5 V | > 3.3 V |
| | Current while disarmed (sensor offset or a hungry peripheral) | < 1 A | < 3 A |
| **EKF** | Velocity, position, height and compass innovation ratios | < 0.5 | < 1 |
| **Compass** | Field change between low and high current (motor interference) | < 30 % | < 60 % |
| **Tuning** | Roll and pitch tracking error in flight (yaw too on copters) | copter < 3°, plane < 8° | copter < 6°, plane < 12° |
| **GPS** | 3D fix time, satellites, HDOP | > 95 %, ≥ 10, < 1.5 | > 80 %, ≥ 6, < 2.5 |
| | EKF vibration compensation switched on | off | – |
| **Sensors** | Gyro noise at rest, IMU0 vs IMU1 agreement | < 0.3 °/s, < 0.75 m/s² | < 1 °/s, < 1.5 m/s² |
| **CPU** | Load and long loops | < 70 %, < 6 % | < 85 %, < 10 % |
| **Firmware** | Internal errors (`PM.InE`), watchdog reset (`WDOG`) | none | – |
| **Safety** | Pre-arm checks disabled (`ARMING_CHECK = 0`), forced arming | enabled, 0 | – |
| **Log integrity** | Log ends while flying (crash / power loss), damaged records, data dropped by the SD card (`DSF.Dp`) | lands and disarms, 0 | – |
| **Events** | ERR subsystems decoded (failsafes, crash check, EKF lane switches…) and notable messages | 0 | – |

Plus a flight summary (flight time, max altitude, speed, distance, battery used) and a flight-mode timeline.

Where ArduPilot publishes a number, the limit follows it: vibration and clipping from the [vibration guide](https://ardupilot.org/copter/docs/common-measuring-vibration.html), the IMU agreement from the arming check (`ARMING_ACCTHRESH`), compass interference from the CompassMot scale, hover throttle from the [hover throttle page](https://ardupilot.org/copter/docs/ac_throttlemid.html), and motor balance and long loops from ArduPilot's former LogAnalyzer. The others are rules of thumb that suit most small and medium multirotors and planes. A big heavy-lift frame or a racing quad may need different ones; treat a WARN as "look at this", not "this is broken", and adjust them:

```bash
log-doctor --print-limits > my_limits.json      # all defaults, edit what you need
log-doctor flight.BIN --limits my_limits.json   # a file with only the limits you change also works
```

```json
{ "_comment": "6S heavy-lift", "vibration_mss": { "pass_below": 20, "warn_below": 40 },
  "cell_min_v": { "pass_at_least": 3.6, "warn_at_least": 3.4 } }
```

## Harmonic notch from your log

Copters filter motor noise with ArduPilot's harmonic notch, which needs the noise frequency. Log Doctor measures it from high-rate gyro data and writes starting values:

```text
Suggested harmonic notch (noise peak 170 Hz; check, then load in Mission Planner):
  INS_HNTCH_ENABLE = 1
  INS_HNTCH_MODE = 1        (throttle-based; 3 = ESC RPM when ESC telemetry is logged)
  INS_HNTCH_FREQ = 170
  INS_HNTCH_BW = 85
  INS_HNTCH_ATT = 40
  INS_HNTCH_HMNCS = 1       (3 when a second harmonic is found)
  INS_HNTCH_REF = 0.587     (hover throttle)
```

<img src="https://raw.githubusercontent.com/Prateek-elec/ardupilot-log-doctor/main/docs/example_spectrum.png" alt="Gyro noise spectrum with the suggested notch" width="100%"/>
<sub>Spectrum from a real 2S quad log: motor noise around 170 Hz and the suggested notch band.</sub>

It needs gyro data logged fast enough to see motor noise. Before the flight, set **`INS_LOG_BAT_MASK = 1`** (the batch sampler; best) or enable fast IMU logging, then fly a minute of hover. Logs without it still get every other check, and the report says what to change. The values are a starting point: after loading them, log again and confirm the peak has dropped.

## Options

```text
log-doctor LOG [LOG ...]       one or more logs, wildcards work (log-doctor logs/*.BIN)
  --out DIR                    where to write the .md report and .png figure (default: next to the log)
  --no-plot                    skip the figure
  --no-files                   print the report only
  --json                       machine-readable output (several logs: one JSON array)
  --mat                        also write <log>.mat for MATLAB (needs: pip install "ardupilot-log-doctor[matlab]")
  --limits FILE                JSON file overriding some or all pass / warn limits
  --print-limits               print the default limits as JSON
  --strict                     exit code 1 if any check fails
```

It also writes `<log>_notch.param` (load it via Mission Planner's Full Parameter List) and `<log>_spectrum.png` when a spectrum was possible.

**Exit codes:** `0` analysed, `1` a check failed (only with `--strict`), `2` a log or the limits file couldn't be read.

Or from Python:

```python
from log_doctor import analyse

report = analyse("00000042.BIN")
print(report.status, report.verdict)        # PASS / WARN / FAIL / INCOMPLETE
for check in report.checks:
    print(check.status, check.name, check.measured, check.value)
```

## Use it from MATLAB

```bash
pip install "ardupilot-log-doctor[matlab]"
```

Then in MATLAB:

```matlab
[~, p] = system("python -m log_doctor.cli --matlab-path"); addpath(strtrim(p))   % once per session (or savepath)
R = logdoctor("00000042.BIN");                % analyse + load every message
R.checks(R.checks.status ~= "PASS", :)        % the report as a table
att = logdoctor_timetable(R.log.ATT);         % any message as a timetable
imu1 = logdoctor_timetable(R.log.IMU, 1);     % second IMU
R.params.INS_HNTCH_FREQ                       % parameters
logdoctor_plot(R);                            % quick-look figure with flight modes
```

The functions are in [`src/log_doctor/matlab`](https://github.com/Prateek-elec/ardupilot-log-doctor/tree/main/src/log_doctor/matlab) (installed with the package). Or skip them: `log-doctor flight.BIN --mat` writes `flight.mat`, and `load("flight.mat")` gives `log`, `params`, `report`, `modes`, `messages` and `spectrum`. Every message type and field is there (`log.ATT.Roll`, `log.RCOU.C1`...), with `t` in seconds from log start.

## Why not just Mission Planner?

Mission Planner shows you the graphs; Log Doctor tells you what they mean. It's a 10-second first look: pass / warn / fail against known limits, with what to fix, so you know where to dig before opening the graphs. It also tells a hard landing apart from a vibration problem, flags disabled safety checks, runs on Windows, Mac and Linux, and batches a whole folder of logs.

## Getting a log

- **SD card:** copy the `.BIN` files from `APM/LOGS/`.
- **Mission Planner:** DATA tab → DataFlash Logs → *Download DataFlash Log Via Mavlink*.
- **QGroundControl:** Analyze Tools → Log Download.

## Limits

- Built and tested against ArduCopter and ArduPlane 4.x logs. Rover and Sub logs load, but some checks don't apply to them yet.
- A clean report doesn't mean an aircraft is airworthy. Pre-flight checks still apply.

## Applications

- Quick health check after every test flight
- Finding vibration, clipping and EKF problems before a crash
- Setting the harmonic notch filter from your own log
- Teaching students what a good and a bad ArduPilot log looks like

## FAQ

<details><summary><b>Which logs does it read?</b></summary>

ArduPilot DataFlash .BIN logs from the SD card (ArduCopter, ArduPlane, Rover).

</details>

<details><summary><b>Do I need Mission Planner or MATLAB?</b></summary>

No. It is a stand-alone Python tool. If you do use MATLAB, `--mat` and the `matlab/` functions load the whole log there.

</details>

<details><summary><b>What does it check?</b></summary>

Vibration levels, IMU clipping, motor noise, EKF variances, battery and power (including brown-out flags), GPS quality, compass interference, attitude tracking, hover throttle, motor balance and saturation, dropped log data, and firmware errors.

</details>

## Related searches

If you were looking for any of these, you are in the right place: **ArduPilot log analysis** · **ArduPilot log to MATLAB** · **BIN to .mat** · **BIN log viewer** · **ArduPilot vibration check** · **harmonic notch ArduPilot** · **Pixhawk log analyzer** · **drone flight log analysis** · **EKF error ArduPilot** · **ArduCopter tuning**.


## Contributing

Bug reports with a log that trips it up are the most useful thing you can send. Open an issue, describe the vehicle, and attach the log (or a link) if you're happy to share it. Run the tests with:

```bash
pip install -e .[test]
pytest
```

See [CONTRIBUTING.md](https://github.com/Prateek-elec/ardupilot-log-doctor/blob/main/CONTRIBUTING.md) and the [changelog](https://github.com/Prateek-elec/ardupilot-log-doctor/blob/main/CHANGELOG.md).

## More projects

<table>
<tr>
<td width="33%" align="center"><a href="https://github.com/Prateek-elec/ardupilot-flight-test-lab"><img src="https://raw.githubusercontent.com/Prateek-elec/ardupilot-flight-test-lab/main/docs/banner.png" alt="ArduPilot Flight Test Lab"/></a><br/><sub><b><a href="https://github.com/Prateek-elec/ardupilot-flight-test-lab">ArduPilot Flight Test Lab</a></b></sub></td>
<td width="33%" align="center"><a href="https://github.com/Prateek-elec/rc-plane-speedybee-wing405"><img src="https://raw.githubusercontent.com/Prateek-elec/rc-plane-speedybee-wing405/main/docs/banner.png" alt="Scratch-built ArduPilot plane"/></a><br/><sub><b><a href="https://github.com/Prateek-elec/rc-plane-speedybee-wing405">Scratch-built ArduPilot plane</a></b></sub></td>
<td width="33%" align="center"><a href="https://github.com/Prateek-elec/single-channel-bldc-esc"><img src="https://raw.githubusercontent.com/Prateek-elec/single-channel-bldc-esc/main/docs/banner.png" alt="Single-channel BLDC ESC"/></a><br/><sub><b><a href="https://github.com/Prateek-elec/single-channel-bldc-esc">Single-channel BLDC ESC</a></b></sub></td>
</tr>
</table>

## License

[MIT](https://github.com/Prateek-elec/ardupilot-log-doctor/blob/main/LICENSE) © Prateek Sarkar

---

<div align="center">

**If Log Doctor found something in your log, give it a ⭐ so other pilots can find it too.**

[![Share on X](https://img.shields.io/badge/share%20on-X-000000?style=for-the-badge&logo=x&logoColor=white)](https://twitter.com/intent/tweet?text=ArduPilot%20Log%20Doctor%2C%20open%20source%20on%20GitHub&url=https%3A%2F%2Fgithub.com%2FPrateek-elec%2Fardupilot-log-doctor)
[![Share on LinkedIn](https://img.shields.io/badge/share%20on-LinkedIn-0A66C2?style=for-the-badge&logo=linkedin&logoColor=white)](https://www.linkedin.com/sharing/share-offsite/?url=https%3A%2F%2Fgithub.com%2FPrateek-elec%2Fardupilot-log-doctor)
[![Follow](https://img.shields.io/badge/follow-@Prateek--elec-181717?style=for-the-badge&logo=github&logoColor=white)](https://github.com/Prateek-elec)

</div>

---

<div align="center" id="support-this-project">

### ⭐ If this project helped you, give it a star

Stars help other engineers find it. Questions or ideas? Open an [issue](https://github.com/Prateek-elec/ardupilot-log-doctor/issues).

[![GitHub stars](https://img.shields.io/github/stars/Prateek-elec/ardupilot-log-doctor?style=social)](https://github.com/Prateek-elec/ardupilot-log-doctor/stargazers)
[![Share on X](https://img.shields.io/badge/Share-on%20X-000000?style=flat-square&logo=x)](https://twitter.com/intent/tweet?text=Check%20out%20ardupilot-log-doctor%20by%20%40Prateek-elec%20on%20GitHub%20&url=https%3A//github.com/Prateek-elec/ardupilot-log-doctor)
[![Share on LinkedIn](https://img.shields.io/badge/Share-on%20LinkedIn-0A66C2?style=flat-square&logo=linkedin&logoColor=white)](https://www.linkedin.com/sharing/share-offsite/?url=https%3A//github.com/Prateek-elec/ardupilot-log-doctor)

Designed by Prateek Sarkar, freelance PCB designer · [More projects](https://github.com/Prateek-elec)

</div>
