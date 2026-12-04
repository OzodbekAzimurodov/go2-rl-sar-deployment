# go2-rl-sar-deployment: deploying walking policies on the Go2 with low-level joint control

NewUU robotics internship, task "Go2: deploy walking policies on real Go2 with low-level joint control, following [rl_sar](https://github.com/fan-ziqi/rl_sar)". Assigned to: Sevinch Elmuradova, Ozodbek Azimurodov. 

We deployed the HIMloco walking policy on our Unitree Go2 using rl_sar's low-level joint control pipeline — first in MuJoCo on a local machine, then on the real robot via the onboard Jetson Orin:

---

## Table of Contents

1. [Overview](#overview)
2. [Hardware & Network Topology](#hardware--network-topology)
3. [Step 1 — MuJoCo Simulation on Local Machine](#step-1--mujoco-simulation-on-local-machine)
4. [Step 2 — SSH into the Go2 Jetson Orin](#step-2--ssh-into-the-go2-jetson-orin)
5. [Step 3 — Building rl_sar on the Jetson (Hardware Mode)](#step-3--building-rl_sar-on-the-jetson-hardware-mode)
6. [Step 4 — Running the Policy on the Real Go2](#step-4--running-the-policy-on-the-real-go2)
7. [Safety Procedures](#safety-procedures)
8. [Known Issues & Troubleshooting](#known-issues--troubleshooting)
9. [File Transfer to Jetson via GitHub](#file-transfer-to-jetson-via-github)

---

## Overview

This guide documents the full process of deploying a walking policy on the real Unitree Go2 robot using **rl_sar**, a framework for deploying RL-trained locomotion policies with low-level joint control. The deployment pipeline is:

1. **Simulate first** — Test the policy in MuJoCo on a local machine (Mac or Ubuntu)
2. **Build for hardware** — Compile rl_sar on the Go2's onboard Jetson Orin in hardware mode (no MuJoCo, no ROS)
3. **Deploy** — Run the compiled binary on the Jetson to control the real robot

The policy used is **himloco**, a pretrained low-level locomotion policy that ships with rl_sar. It directly commands joint torques via PD control — this is *not* the high-level Unitree SDK sport mode; it's raw joint-level control.

> **Sport mode:** When `rl_real_go2` launches, it automatically takes over low-level joint control via the Unitree SDK, bypassing the Go2's default sport mode. No manual sport mode disable is needed.

---

## Hardware & Network Topology

### Components

| Device | Role | OS | Notes |
|--------|------|----|-------|
| **Mac (Apple Silicon)** | Development, simulation | macOS | Used for MuJoCo testing, code editing |
| **Ubuntu Lab Laptop** | Bridge to Go2 network, simulation | Ubuntu 22.04 | Connected to Go2 via Ethernet |
| **Go2 Jetson Orin** | Onboard computer, runs the policy | Ubuntu 20.04 (JetPack 5.1.1, R35) | aarch64, CUDA 11.4 |
| **Go2 Robot** | The quadruped | — | Wireless remote controller included |

### Network Topology

```
Mac (Wi-Fi)  ──────────────────────  Internet / GitHub
                                          │
Ubuntu Laptop ──── Ethernet ──── Go2 (192.168.123.x subnet)
                                          │
                                    Jetson Orin (192.168.123.18)
```

**Critical:** The Mac CANNOT reach the Jetson directly — it is not on the Go2's `192.168.123.x` subnet. The Ubuntu lab laptop connects to the Go2 via Ethernet and can SSH into the Jetson. File transfers from Mac to Jetson must go through **GitHub** (or USB via the Ubuntu laptop).

---

## Step 1 — MuJoCo Simulation on Local Machine

Before touching the real robot, test the policy in simulation.

### 1.1 Clone rl_sar

```bash
git clone https://github.com/fan-ziqi/rl_sar.git
cd rl_sar
```

### 1.2 Build for MuJoCo

```bash
./build.sh -mj
```

This downloads dependencies (LibTorch, ONNX Runtime, MuJoCo) and compiles the simulation binary.

### 1.3 Run the Simulation

```bash
./cmake_build/bin/rl_sim_mujoco go2 scene
```

**Arguments:**
- `go2` — the robot type
- `scene` — the MuJoCo scene XML (loads from `src/rl_sar_zoo/go2_description/mjcf/scene.xml`)

> **Note:** The scene name is `scene`, not `flat`. Available scenes: `scene` (flat ground with obstacles) and `scene_terrain` (rough terrain).

### 1.4 Control the Robot in Simulation

In the MuJoCo viewer window:

| Key | Action |
|-----|--------|
| `0` | Stand up (GetUp state) |
| `1` | Enter RL locomotion mode |
| `W` / `S` | Forward / backward |
| `A` / `D` | Turn left / right |
| `Q` / `E` | Strafe left / right |

**Sequence:** Press `0` → wait for "Getting up completed" → press `1` → walk with W/S/A/D/Q/E.

### 1.5 Verify

The robot should stand up, enter locomotion mode, and walk stably when given velocity commands. The terminal will show:
```
[INFO]    Successfully loaded Torch model: .../policy/go2/himloco/himloco.pt
[INFO]    RL Controller [himloco] x:0.50 y:0.00 yaw:0.00
```

The `x`, `y`, `yaw` values should change as you press keys.

---

## Step 2 — SSH into the Go2 Jetson Orin

### 2.1 Connect the Ubuntu Laptop to Go2

Plug an Ethernet cable from the Ubuntu laptop to the Go2's Ethernet port. The laptop should get an IP on the `192.168.123.x` subnet.

### 2.2 SSH into the Jetson

```bash
ssh unitree@192.168.123.18
```

**Password:** `123`

### 2.3 Verify the Jetson Environment

```bash
# Check it's actually a Jetson
cat /etc/nv_tegra_release
# Expected: R35 (release), REVISION: 3.1 ...

# Check OS
cat /etc/os-release
# Expected: Ubuntu 20.04.5 LTS (Focal Fossa)

# Check architecture
uname -m
# Expected: aarch64

# Check CUDA
nvcc --version
# Expected: CUDA 11.4
```

**Jetson specs:**
- R35 (JetPack 5.1.1)
- Ubuntu 20.04.5 LTS
- CUDA 11.4
- aarch64 architecture
- Python 3.9.5

---

## Step 3 — Building rl_sar on the Jetson (Hardware Mode)

### 3.1 Clone rl_sar on the Jetson

```bash
cd ~
git clone https://github.com/fan-ziqi/rl_sar.git
cd rl_sar
```

### 3.2 Install Python Dev Headers

The build requires Python development headers, which are not installed by default:

```bash
sudo apt-get update
sudo apt-get install -y python3.9-dev
```

### 3.3 Set the IS_JETSON Flag (Critical Bug Workaround)

**This is the most important step.** The rl_sar build script has a bug: it checks for `IS_JETSON=true` to install Jetson-specific dependencies (LibTorch for aarch64), but **never sets this variable anywhere**. Without it, the build fails with:

```
ARM64 Linux detected but not identified as Jetson
```

**Fix:** Export the variable manually before building:

```bash
export IS_JETSON=true
```

> **Why this matters:** When `IS_JETSON=true`, the build script:
> - Runs `install_pytorch_jetson.sh` to install LibTorch 2.1.0 for Jetson
> - Disables ONNX Runtime (not needed on Jetson for hardware deployment)
> - Uses the correct CMake flags for the Jetson platform

### 3.4 Build for Hardware

```bash
export IS_JETSON=true
./build.sh -m
```

**The `-m` flag** builds in hardware/CMake mode — no MuJoCo, no ROS. This produces the real-robot binary.

### 3.5 Verify the Build

The build may show errors for other robot targets (e.g., A1 failing due to missing `lcm/lcm-cpp.hpp`). **Ignore these.** What matters is that the Go2 binary built successfully:

```
[95%] Built target rl_real_go2
```

Verify the binary exists:

```bash
ls -la ~/rl_sar/cmake_build/bin/rl_real_go2
```

### 3.6 About ONNX Runtime

The build may show "extraction failed" for ONNX Runtime. **This is fine.** The CMake output will say:

```
Jetson platform detected - ONNX Runtime will be disabled
```

ONNX Runtime is not needed for Jetson hardware deployment. The policy runs via LibTorch (PyTorch C++) only.

> **Background:** rl_sar's download script hardcodes ONNX Runtime v1.22.0, which doesn't exist on GitHub (versions skip from 1.21.0 to 1.23.0). Additionally, GitHub releases don't have aarch64 builds at all. This is a known issue but doesn't affect Jetson deployment.

---

## Step 4 — Running the Policy on the Real Go2

### 4.1 Pre-Flight Checks

Before running:

1. **Place the robot on flat ground** with clearance around it (at least 2m in all directions)
2. **Have someone hold the wireless remote controller** with their thumb on L2, ready to trigger the emergency stop at any moment
3. **Know the emergency stop:** L2 (long press) + B (tap) = Damping mode (all motors go limp)
4. **Clear the area** of cables, obstacles, and people's feet

### 4.2 Check the Network Interface

```bash
ip addr | grep "192.168.123"
```

Note the interface name (usually `eth0`). You'll need this for the next step.

### 4.3 Run the Policy

```bash
cd ~/rl_sar
./cmake_build/bin/rl_real_go2 eth0
```

Replace `eth0` with whatever interface name `ip addr` showed.

### 4.4 Control the Robot

<img width="640" height="360" alt="go2_deploying_RL1 MOV (1)" src="https://github.com/user-attachments/assets/599a6b6f-fba7-4183-ae6f-4191663adbb7" />

**Using the wireless remote controller** (recommended):

| Input | Action |
|-------|--------|
| Press `0` on keyboard | Robot stands up |
| Press `1` on keyboard | Enter RL locomotion mode |
| Left stick forward | Walk forward |
| Left stick backward | Walk backward |
| Left stick left/right | Turn |
| **L2 (hold) + B (tap)** | **EMERGENCY STOP** |

**Sequence:** `0` → wait for stand → `1` → use joystick to walk.

> **Important:** Keyboard W/S/A/D velocity commands do NOT work when running over SSH. The terminal's raw mode keyboard capture doesn't function properly over SSH sessions. State transitions (`0`, `1`) work because they're single-press events, but velocity commands require continuous key-hold detection which SSH can't deliver. **Use the wireless remote controller for all velocity commands on the real robot.**

### 4.5 Stopping

- **Normal stop:** Press `K` (motor disable) or `P` (passive mode) on the keyboard
- **Emergency stop:** L2 (long press) + B (tap) on the remote controller — robot enters damping mode, all motors go limp

---

## Safety Procedures

### Emergency Stop

**L2 (long press) + B (tap) on the wireless remote controller** = Damping mode (soft emergency stop, all motors go limp immediately).

Have someone designated as the safety operator holding the remote at all times during testing.

### Keyboard Safety Controls

| Key | Action |
|-----|--------|
| `K` | Motor disable |
| `P` | Passive mode |

### Pre-Run Checklist

- [ ] Robot on flat, clear ground
- [ ] At least 2m clearance in all directions
- [ ] Safety operator holding remote controller
- [ ] Safety operator knows L2+B emergency stop
- [ ] No cables or obstacles in the robot's path
- [ ] SSH session stable (check with `ping 192.168.123.18`)
- [ ] Battery sufficiently charged

### If Something Goes Wrong

1. **Robot walking erratically:** L2+B immediately
2. **Robot falling:** Let it fall, don't try to catch it — trigger L2+B
3. **SSH disconnects during run:** The policy keeps running. Use the remote controller's L2+B to stop, or power cycle the Go2
4. **Terminal hangs:** Open a new SSH session, find the process (`ps aux | grep rl_real`), kill it (`kill -9 <PID>`)

---

## Known Issues & Troubleshooting

### Issue: "ARM64 Linux detected but not identified as Jetson"

**Cause:** `IS_JETSON` variable not set in rl_sar's build scripts (bug in rl_sar).  
**Fix:** `export IS_JETSON=true` before running `./build.sh -m`.

### Issue: ONNX Runtime "extraction failed"

**Cause:** rl_sar hardcodes ONNX Runtime v1.22.0, which doesn't exist. GitHub also has no aarch64 builds.  
**Fix:** Ignore it. Jetson hardware build disables ONNX Runtime automatically. The policy runs on LibTorch only.

### Issue: "Could NOT find Python3 (missing: Python3_LIBRARIES Python3_INCLUDE_DIRS Development)"

**Cause:** Python dev headers missing on the Jetson.  
**Fix:** `sudo apt-get install -y python3.9-dev`

### Issue: A1 build target fails with "lcm/lcm-cpp.hpp not found"

**Cause:** LCM library not installed (needed for A1 robot, not Go2).  
**Fix:** Ignore it. The Go2 binary (`rl_real_go2`) builds successfully regardless.

### Issue: Keyboard W/S/A/D not working for velocity commands

**Cause:** rl_sar's keyboard reader uses terminal raw mode, which doesn't work reliably over SSH. Single-press keys (0, 1) work because they're one-shot events, but velocity commands need continuous key detection.  
**Fix:** Use the Go2's wireless remote controller for all velocity commands. The gamepad communicates through the Unitree SDK's own channel, bypassing the terminal.

### Issue: Mac cannot SCP files directly to the Jetson

**Cause:** The Mac is not on the Go2's `192.168.123.x` subnet.  
**Fix:** Transfer files via GitHub (see section below) or via USB through the Ubuntu laptop.

### Issue: `./cmake_build/bin/rl_sim_go2` not found (MuJoCo)

**Cause:** The binary is named `rl_sim_mujoco`, not `rl_sim_go2`.  
**Fix:** `./cmake_build/bin/rl_sim_mujoco go2 scene`

### Issue: "No such file or directory: flat.xml"

**Cause:** The scene file is named `scene.xml`, not `flat.xml`.  
**Fix:** Use `scene` as the scene argument: `./cmake_build/bin/rl_sim_mujoco go2 scene`

---

## File Transfer to Jetson via GitHub

Since the Mac cannot reach the Jetson directly (different subnets), we used GitHub as the transfer mechanism.

### From Mac: Push files to GitHub

```bash
# Create a repo (or use an existing one)
# Add your policy files
cd /path/to/your/policy/files
git init
git add .
git commit -m "Add policy files"
git remote add origin https://github.com/<your-username>/<repo-name>.git
git push -u origin main
```

### On Jetson: Clone from GitHub

```bash
cd ~/rl_sar/policy/go2/
git clone https://github.com/<your-username>/<repo-name>.git <policy-folder-name>
```

This method works reliably and is simpler than USB transfers, which require physically moving a drive between machines.

---

## Policy Details — himloco

The `himloco` policy is a pretrained low-level locomotion controller that ships with rl_sar.

**Config location:** `policy/go2/himloco/config.yaml`

| Parameter | Value |
|-----------|-------|
| Observations | 45 (commands, ang_vel, gravity_vec, dof_pos, dof_vel, actions) |
| Observation history | 6 frames [0, 1, 2, 3, 4, 5] |
| RL PD gains | kp=40, kd=1 |
| Fixed PD gains (stand) | kp=60, kd=5 |
| Action scale | 0.125 (hip), 0.25 (thigh/calf) |
| Torque limits | 33.5 Nm all joints |
| Inference | LibTorch (PyTorch C++ frontend) |

### Switching Policies

The active policy is **hardcoded** in `src/rl_sar/fsm_robot/fsm_go2.hpp`:

```cpp
rl.config_name = "himloco";  // in RLFSMStateRLLocomotion::Enter()
```

To switch to a different policy:

```bash
sed -i 's/config_name = "himloco"/config_name = "your_policy"/' ~/rl_sar/src/rl_sar/fsm_robot/fsm_go2.hpp
```

Then rebuild:
```bash
export IS_JETSON=true  # on Jetson only
./build.sh -m          # -m for hardware, -mj for MuJoCo
```

The new policy must have a matching `config.yaml` and `.pt` model file in `policy/go2/your_policy/`.

---

## Summary of Commands

### Quick Reference — Full Deployment Pipeline

```bash
# === On Mac/Ubuntu: MuJoCo Simulation ===
git clone https://github.com/fan-ziqi/rl_sar.git && cd rl_sar
./build.sh -mj
./cmake_build/bin/rl_sim_mujoco go2 scene
# Press: 0 → 1 → W/S/A/D

# === On Jetson: Real Robot ===
ssh unitree@192.168.123.18    # password: 123
cd ~ && git clone https://github.com/fan-ziqi/rl_sar.git && cd rl_sar
sudo apt-get install -y python3.9-dev
export IS_JETSON=true
./build.sh -m
./cmake_build/bin/rl_real_go2 eth0
# Press: 0 → 1 → use wireless remote controller to walk
# Emergency stop: L2 (hold) + B (tap) on remote
```
