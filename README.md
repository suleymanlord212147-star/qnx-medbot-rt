# QNX MedBot RT v2.0 — Surgical Robotics & IEC 62304 Safety Controller for QNX 8.0

> **QNX Global Hackathon Submission — `Robotics & Medical`**  
> 50 Hz 6-DOF surgical robotic kinematics & PID loop, deterministic tissue force-limit E-STOP (`MsgSendPulse` + `ClockCycles()`), patient vital telemetry, and IEC 62304 `/proc` RTOS watchdog running natively on **QNX Neutrino 8.0** (`x86_64` & `aarch64le`).

---

## Key Capabilities

- **Native QNX Resource Manager (`/dev/medbot`):** Exposes live surgical arm & patient vital telemetry inside QNX Neutrino (`cat /dev/medbot`).
- **50 Hz 6-DOF Kinematics & PID Servo Loop:** Tracks joint angles (`J1..J6`), motor torques (`Nm`), end-effector XYZ (`mm`), and sub-millimeter PID error.
- **Sub-ms Tissue Force-Limit E-STOP:** Uses high-priority `MsgSendPulse()` + `ClockCycles()` to halt motion and cut infusion pump flow (`mL/h -> 0`) when contact force exceeds `12.0 N`.
- **IEC 62304 `/proc` Watchdog (`DCMD_PROC_INFO`):** Monitors live QNX RTOS processes (`procnto-smp-instr`, `medbot_x86_64`, `io-sock`, `devb-eide`) with automatic fault-safe recovery.
- **MedBot RT Studio (`host/server.py` + `host/index.html`):** Live SVG 6-DOF arm kinematics visualizer, patient ECG/SpO2 monitor, joint torque bars, and 1-click IEC 62304 audit JSON export.

---

## Step 1: Source QNX SDP 8.0 & Build (`qcc`)

```bash
source ~/qnx800/qnxsdp-env.sh
cd target
make clean && make
file medbot_x86_64 medbot_aarch64le
```

---

## Step 2: Boot QNX 8.0 QEMU Target & Deploy

```bash
source ~/qnx800/qnxsdp-env.sh
mkdir -p /tmp/qnx8_medbot_vm && cd /tmp/qnx8_medbot_vm
mkqnximage --type=qemu --arch=x86_64 --noprompt --build

qemu-system-x86_64 \
  -m 1024 -smp 2 --cpu max -nographic \
  -kernel output/ifs.bin \
  -drive file=output/disk-qemu.vmdk,if=ide,id=drv0 \
  -netdev user,id=net0,hostfwd=tcp::2222-:22,hostfwd=tcp::9300-:9300 \
  -device virtio-net-pci,netdev=net0 \
  -object rng-random,filename=/dev/urandom,id=rng0 \
  -device virtio-rng-pci,rng=rng0
```

Deploy and run on QNX 8.0:

```bash
scp -P 2222 target/medbot_x86_64 root@127.0.0.1:/tmp/medbot_x86_64
ssh -p 2222 root@127.0.0.1 "uname -a && chmod +x /tmp/medbot_x86_64 && /tmp/medbot_x86_64 &"
```

---

## Step 3: Verify Native `/dev/medbot` & Launch Studio UI

1. **Read the QNX Resource Manager inside QNX 8.0:**
   ```bash
   ssh -p 2222 root@127.0.0.1 "ls -l /dev/medbot && cat /dev/medbot"
   ```

2. **Query the live QNX 8.0 HTTP Telemetry endpoint (`:9300`):**
   ```bash
   curl -s http://127.0.0.1:9300/
   ```

3. **Launch the MedBot RT Studio UI (`http://127.0.0.1:8989`):**
   ```bash
   cd host
   python3 server.py
   ```
   Open `http://127.0.0.1:8989` in your browser to monitor live 6-DOF kinematics, ECG/force waveforms, and trigger waypoints or E-STOP safety tests on QNX 8.0.

---

## License

Released under the [MIT License](LICENSE).
