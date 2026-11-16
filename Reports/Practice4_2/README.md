# Practice 4.2 - Initial Motor Speed Control

This package records the front-left GM25-370 motor controlled by a NUCLEO-H753ZI and a DRV8871. The report is in English. All gains are provisional.

## Results and evidence

- `Practice4_2_PID_Report.pdf`: control-loop definition, connections, calculation, measured results and pending work.
- `figures/trial_b.png`: requested speed, active reference, encoder speed, error and output during the successful trial.
- `data/metrics.json`: exact metric definitions, checks and source hashes.
- `data/raw/`: original serial logs and verified firmware-flash log.
- `data/trial_b.csv`: exported measurement snapshots, approximately five per second.
- `data/firmware_ci.json`: successful checks for firmware commit `dba8d002e075c9c1355eb01c309148a3588df504`.
- `video_script.txt`: presentation script and recording requirements. No video has been recorded by this package.

The controller runs every 10 milliseconds nominally. Telemetry is slower and does not contain every controller calculation. Speed uses the existing manual calibration of 1132.1 counts per output-shaft revolution; independent absolute-speed calibration remains pending.

## Reproduce the successful bench trial

Use the wiring table in the report. Keep the wheel raised and free, and keep hands clear. The driver VM supply must never connect to a microcontroller pin. Close the hub's USB connection before using a serial script. The firmware starts disarmed.

From the repository root, preview the sequence without activating hardware:

```powershell
./tools/lf_pid_test.ps1 -Port COM8 -Rpm 200 -EncoderSign 1 -Kp 0.003 -Ki 0.005 -Kd 0.00001 -DutyLimit 1 -Seconds 8 -BoundedPidTest -Preview
```

Remove `-Preview` only when the powered bench is ready. This runs eight seconds, sends STOP, then captures one second of stopped-state telemetry. Full-range PID tests are limited to ten seconds from ARM by the LF firmware; communication loss also disables the output. Port numbers can change after reconnecting.

Build command with the installed toolchain directory:

```powershell
python tools/build_firmware.py --target drv8871-bench --toolchain-bin '<GNU Arm tools/bin directory>'
```

To regenerate the analysis and PDF, install `matplotlib` and `reportlab`, then run:

```powershell
python Reports/Practice4_2/analysis.py
python Reports/Practice4_2/build_report.py
```

## Submission

The required deliverable is one screen-sharing video named `TeamName_Practice4_2_Video`. Every team member must have their camera on, face visible and participate actively. Show the code, successful build, running control loop and measured plots. Replace `TeamName` with the team's actual name. The video and team participation remain to be completed by the team.
