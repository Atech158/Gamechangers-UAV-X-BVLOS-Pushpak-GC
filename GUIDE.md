# UAV-X Swarm Mission: Complete Setup & Execution Guide

Welcome to the **UAV-X** setup and operational guide. This document provides clear, step-by-step instructions to set up the environment, run the multi-UAV autonomous mission (both with and without display), inspect telemetry logs, and render high-definition playback videos.

---

## 1. System Requirements & Prerequisites

* **Operating System**: Ubuntu 22.04 LTS or 24.04 LTS (x86_64)
* **Python**: Python 3.10, 3.11, 3.12, or 3.14
* **Hardware Recommendation**: 4+ CPU Cores, 8 GB+ RAM
* **System Utilities**: `ffmpeg`, `libgl1`, `unzip`, `git`

---

## 2. Environment Setup (Fresh VM Installation)

Run the following commands in your terminal to set up a clean, isolated environment:

### Step 2.1: Install System Packages
```bash
sudo apt-get update -y && sudo apt-get install -y ffmpeg libgl1 python3-venv python3-pip git
```

### Step 2.2: Create and Activate Virtual Environment
```bash
python3 -m venv ~/uavx-env
source ~/uavx-env/bin/activate
```

### Step 2.3: Install Python Dependencies
```bash
pip install --upgrade pip
pip install -e .
pip install pandas numpy matplotlib scipy pyyaml pytest
```

---

## 3. Running the Swarm Mission

You can execute the 8-UAV disaster survey mission using two different operational modes depending on your evaluation setup:

---

### Mode A: Headless PX4 Autopilot SITL Simulation
* **Use Case**: Runs true hardware-in-the-loop multi-instance PX4 Autopilot SITL and Gazebo physics engine in the background without opening a GUI window.

#### 1. In Terminal 1 (Start background headless PX4 instances):
```bash
source ~/uavx-env/bin/activate
HEADLESS=1 ./scripts/launch_multi_px4_sitl.sh 8 urban_canyon
```
*(Wait ~10 seconds until the 8 PX4 instances report ready on UDP ports 14540–14547).*

#### 2. In Terminal 2 (Run the mission orchestrator):
```bash
source ~/uavx-env/bin/activate
python3 scripts/run_swarm_mission.py --sim-mode sitl --num-uavs 8 --duration 300
```

#### 3. In Terminal 1 (Stop background SITL instances after landing):
```bash
./scripts/stop_multi_px4_sitl.sh
```

---

### Mode C: Graphical 3D Gazebo Simulation (With Display GUI)
* **Use Case**: Opens the interactive 3D Gazebo simulator interface on your desktop or via X11 forwarding (`ssh -X` or `ssh -Y`) to watch the physical quadcopters and buildings live.

#### 1. In Terminal 1 (Launch 3D Gazebo Visual Window):
```bash
source ~/uavx-env/bin/activate
export DISPLAY=:0   # Points to your active graphical display
./scripts/launch_multi_px4_sitl.sh 8 urban_canyon
```

#### 2. In Terminal 2 (Start Swarm Orchestrator):
```bash
source ~/uavx-env/bin/activate
python3 scripts/run_swarm_mission.py --sim-mode sitl --num-uavs 8 --duration 300
```

#### 3. In Terminal 1 (Clean shutdown):
```bash
./scripts/stop_multi_px4_sitl.sh
```

---

## 4. Expected Terminal Output & Verification

During execution, the terminal displays real-time 10 Hz telemetry updates:
1. **Takeoff & Staging**: Fleet takes off from Base GCS at $X = -75\text{m}, Y = 500\text{m}$.
2. **Backbone Relay Climb**: `UAV_6` climbs to **85m AGL** to establish an unobstructed Line-of-Sight (LoS) umbrella relay above 35m building crests.
3. **Forward Relay Deployment**: `UAV_2` and `UAV_8` navigate to canyon choke points.
4. **Survey Inspection**: Surveyors (`UAV_1`, `UAV_3`, `UAV_4`, `UAV_5`, `UAV_7`) dwell for 3.0s at POIs, maintaining controlled speeds ($\le 4.8\text{ m/s}$) for zero safety violations.
5. **Comms Flush Window**: 8.0-second delay-tolerant buffer flush ensures **100% Packet Delivery Ratio (PDR)**.
6. **Coordinated RTH & Landing**: All 8 vehicles return to staging coordinates and disarm.

---

## 5. Generated Log Files & Telemetry Data

All mission artifacts are saved automatically into the `logs/` directory:

| File Path | Description | Key Contents |
| :--- | :--- | :--- |
| `logs/fleet_positions.csv` | **10 Hz Fleet Telemetry** | Timestamp ($T+0.0\text{s} \to T+296.6\text{s}$), UAV IDs, 3D Cartesian coords ($X, Y, Z$), velocity, altitude AGL, battery SoC |
| `logs/milestones.log` | **Mission Event Journal** | Exact timestamps for POI discovery, arrivals, survey completions, and packet delivery |
| `logs/mission_metrics.json` | **Executive Scorecard** | Final PDR ($1.000 / 100\%$), total packets ($245/245$), average hop latency ($9.9\text{ ms}$), safety infractions ($0$) |
| `logs/rf_communications.csv` | **RF Mesh Telemetry** | Pairwise SNR, RSSI values, packet delivery flags, and dynamic routing hops (1-hop, 2-hop, 3-hop) |
| `logs/battery_power.csv` | **Power & Battery Log** | Real-time voltage, current draw, and SoC discharge curves per UAV |

---

## 6. Video Generation & Playback

UAV-X provides automated, zero-parameter renderers that compile the recorded flight logs into high-definition playback videos.

### 6.1 Generate 2D Tactical Radar Video
```bash
python3 render_dynamic_2d_video.py
```
* **Output Video**: `UAVX_2D_Dynamic_Mission.mp4`
* **Features**: Dynamic RF mesh link lines ($\le 320\text{m}$), GCS uplinks, real-time altitude badges, labeled obstacle footprints, and dynamic milestone checkmarks.

### 6.2 View Playback in Web Browser
Open `mission_viewer.html` directly in any web browser, or launch the built-in HTTP server:
```bash
python3 -m http.server 8088
```
Navigate to **`http://localhost:8088/mission_viewer.html`** in your browser to view the playback with interactive controls.

### 6.3 3D Cinematic & Foxglove Telemetry (Optional)
```bash
# Render 3D Cinematic Dual-Pane Video
python3 render_final_mission_video.py

# Generate Foxglove Studio MCAP Telemetry
python3 generate_cinematic_mcap_v3.py
```

---

## 7. Command Cheat Sheet

| Command | Description |
| :--- | :--- |
| `python3 -m venv ~/uavx-env` | Creates project Python virtual environment |
| `source ~/uavx-env/bin/activate` | Activates project Python virtual environment |
| `pip install -e .` | Installs UAV-X package in editable development mode |
| `pip install pandas numpy matplotlib scipy pyyaml pytest` | Installs telemetry and visualization dependencies |
| `HEADLESS=1 ./scripts/launch_multi_px4_sitl.sh 8 urban_canyon` | Launches 8 PX4 SITL instances in background headless mode |
| `python3 scripts/run_swarm_mission.py --sim-mode sitl --num-uavs 8 --duration 300` | Executes autonomous 8-UAV mission connected to PX4 SITL |
| `export DISPLAY=:0 && ./scripts/launch_multi_px4_sitl.sh 8 urban_canyon` | Launches 3D Gazebo simulator with visual display |
| `./scripts/stop_multi_px4_sitl.sh` | Terminates all active PX4 SITL and Gazebo processes |
| `python3 render_dynamic_2d_video.py` | Generates HD 2D tactical radar video from simulation logs |
| `python3 -m http.server 8088` | Starts local web server on port 8088 for mission viewer |
