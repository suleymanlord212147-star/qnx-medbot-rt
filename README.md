# QNX MedBot RT — Surgical Robotics & IEC 62304 Safety Controller

> **QNX Global Hackathon Submission (`Robotics & Medical`)**  
> 50 Hz 6-DOF surgical robotic kinematics & PID loop, deterministic tissue force-limit E-STOP (`MsgSendPulse` + `ClockCycles()`), patient vital telemetry, and IEC 62304 `/proc` RTOS watchdog running natively on **QNX Neutrino 8.0** (`x86_64` & `aarch64le`).

## Key Capabilities
- **Native QNX Resource Manager (`/dev/medbot`)**: Exposes live surgical arm & patient vital telemetry inside QNX Neutrino.
- **50 Hz 6-DOF Kinematics & PID Servo Loop**: Tracks joint angles (`J1..J6`), motor torques (`Nm`), end-effector XYZ (`mm`), and sub-millimeter PID error.
- **Sub-ms Tissue Force-Limit E-STOP**: Uses high-priority `MsgSendPulse()` + `ClockCycles()` to halt motion and cut infusion pump flow (`mL/h -> 0`) when contact force exceeds `12.0 N`.
- **IEC 62304 `/proc` Watchdog (`DCMD_PROC_INFO`)**: Monitors live QNX RTOS processes (`procnto-smp-instr`, `medbot_rt`, `io-sock`, `devb-eide`) with automatic fault-safe recovery.
- **MedBot RT Studio (`host/server.py` + `host/index.html`)**: Live SVG 6-DOF arm kinematics visualizer, patient ECG/SpO2 monitor, joint torque bars, and 1-click IEC 62304 audit JSON export.

## Build & Run (QNX SDP 8.0)
```bash
source ~/qnx800/qnxsdp-env.sh
cd target && make
# On QNX 8.0 target:
/data/bin/medbot_rt &
cat /dev/medbot
# On Host:
python3 host/server.py   # Open http://127.0.0.1:8989
```
