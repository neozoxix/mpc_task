# POLARIS GEM e2 - MPC Simulation with Docker

This repository contains an autonomous vehicle simulation of POLARIS GEM e2 with Model Predictive Control (MPC) using ROS Noetic and Gazebo.

## Requirements

### System
- Ubuntu 20.04 or compatible
- NVIDIA GPU with CUDA support (optional but recommended)
- Minimum 8GB RAM (16GB recommended)
- 20GB free storage

### Software Prerequisites

Before building and running the simulation, ensure you have the following installed:

1. **Visual Studio Code**
   - Download: https://code.visualstudio.com/
   - Install "Dev Containers" extension

2. **Docker Engine 20.10+**
   - Installation guide: https://docs.docker.com/engine/install/ubuntu/
   - Verify: `docker --version`

3. **Docker Post-Install** (Optional but recommended)
   - Run Docker without sudo: https://docs.docker.com/engine/install/linux-postinstall/
   ```bash
   sudo usermod -aG docker $USER
   newgrp docker
   ```

4. **NVIDIA Container Toolkit** (Required for GPU support)
   - Installation guide: https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html
   - Verify: `docker run --rm --gpus all nvidia/cuda:12.1.1-base-ubuntu20.04 nvidia-smi`

5. **Git**
   ```bash
   sudo apt-get install git
   ```

---

## Docker Configuration

The `Dockerfile` contains all dependencies required to run the simulation:

### Base Image
- **NVIDIA CUDA 12.1.1** with cuDNN 8 on Ubuntu 20.04
- GPU acceleration for PyTorch and simulation rendering

### Key Components

**ROS Ecosystem:**
- ROS Noetic Desktop Full
- Gazebo 11 with ROS integration
- Essential packages: `ackermann_msgs`, `gazebo_ros_pkgs`, `ros_control`, `velodyne_simulator`

**Python Environment:**
- PyTorch 2.1.0 with CUDA 12.1 support
- Scientific computing: NumPy, Pandas, Matplotlib, SciPy
- Optimization: CasADi (for MPC)
- Machine Learning: Scikit-learn, OpenCV
- Interactive development: Jupyter Notebook

**Build Tools:**
- `catkin_tools` for workspace management
- CMake, build-essential for compilation

### Environment Variables
```dockerfile
ENV NVIDIA_VISIBLE_DEVICES=all
ENV NVIDIA_DRIVER_CAPABILITIES=all
ENV QT_X11_NO_MITSHM=1          # Fix for GUI rendering in container
```

The container automatically sources ROS setup on startup via `entrypoint.sh`.

---

## Build and Run Simulation

1. **Enable X11 Forwarding**
   ```bash
   xhost +local:docker
   ```

2. **Open in VS Code Container**
   - Open `steerai_ws` folder in VS Code
   - Press `Ctrl+Shift+P`
   - Select **"Dev Containers: Reopen in Container"**
   - Wait for container to build (~10-15 minutes first time)

3. **Build Workspace** (Inside VS Code terminal)
   ```bash
   cd /opt/steerai_ws
   catkin build
   source devel/setup.bash
   ```

4. **Launch Simulation**

   **Terminal 1 - Gazebo:**
   ```bash
   roslaunch gem_gazebo gem_gazebo_rviz.launch gui:=true
   ```

   **Terminal 2 - MPC Controller:**
   ```bash
   roslaunch gem_mpc_sim mpc.launch
   ```

---

## Data Collection Tools

### Record Waypoints
Record vehicle waypoints for path planning:

```bash
# Terminal 1: Launch recording
roslaunch gem_gazebo record_waypoints.launch

# Terminal 2: Control vehicle
rosrun gem_gazebo gem_teleop.py
```
Output: `wps_custom.csv` (position waypoints)

### Record Ackermann Data
Record vehicle dynamics for system identification and MPC model training.

**Recorded Data:**
- **Current State**: $v_k$ (velocity), $\dot{\delta}_k$ (steering rate)
- **Previous State**: $v_{k-1}$, $\dot{\delta}_{k-1}$
- **Current Command**: $v_{k}^{cmd}$, $\dot{\delta}_{k}^{cmd}$
- **Previous Command**: $v_{k-1}^{cmd}$, $\dot{\delta}_{k-1}^{cmd}$

Where:
- $v$ = longitudinal velocity (m/s)
- $\delta$ = steering angle (rad)
- $\dot{\delta}$ = steering rate (rad/s)

**Usage:**
```bash
# Terminal 1: Launch recording
roslaunch gem_gazebo record_ackerman.launch

# Terminal 2: Control vehicle
rosrun gem_gazebo gem_teleop.py
```

**Output:** `ackerman_log/*.csv` with columns:
```
timestamp, actual_velocity, actual_steering_rate, 
prev_actual_velocity, prev_actual_steering_rate,
cmd_velocity, cmd_steering_rate,
prev_cmd_velocity, prev_cmd_steering_rate
```

---

## System Identification - Train Dynamic Model

After collecting Ackermann data, train a neural network model to learn vehicle dynamics.

### Training Process

1. **Open Jupyter Notebook** (Inside VS Code container)
   ```bash
   cd /opt/steerai_ws/dynamic_DD
   jupyter notebook train_model_fc.ipynb
   ```

2. **Run All Cells** to:
   - Load collected data from `ackerman_log/*.csv`
   - Preprocess and normalize features
   - Train fully connected neural network
   - Evaluate model performance
   - Save trained model and scalers

3. **Model Architecture**
   - Input: $[v_{k-1}, \dot{\delta}_{k-1}, v_{k-1}^{cmd}, \dot{\delta}_{k-1}^{cmd}]$
   - Output: $[v_k, \dot{\delta}_k]$
   - Network: Fully connected layers with ReLU activation

### Results Interpretation

**Training Output:**
- `train/best_model.pt` - Best trained model
- `train/loss_curve_fc.pdf` - Training/validation loss curves
- `train/predictions_fc.png` - Prediction results

**Prediction Plot:**

![Model Predictions vs Ground Truth](dynamic_DD/train/predictions_fc.png)

The plot shows model predictions vs actual measurements on test data:

- **Left Panel - Longitudinal Velocity**: 
  - Red dashed line: Actual velocity from simulation
  - Blue solid line: Model predictions
  - RMSE typically ~0.02-0.03 m/s indicates good tracking

- **Right Panel - Steering Rate**:
  - Red dashed line: Actual steering rate
  - Blue solid line: Model predictions  
  - RMSE typically ~0.4-0.5 rad/s shows model learns steering dynamics

Good model performance shows:
  - Predictions closely follow actual values
  - Low RMSE values
  - Model captures dynamic transitions and steady-state behavior

---

## Model Predictive Control (MPC) Implementation

This implementation uses data-driven MPC with iLQR (iterative Linear Quadratic Regulator) for trajectory tracking, inspired by the approach in [1].

### Neural Network Dynamic Model

The learned dynamics model predicts next state from current state and control input:

$$\mathbf{x}_{k+1} = f_\theta(\mathbf{x}_k, \mathbf{u}_k)$$

Where:
- $\mathbf{x}_k = [v_k, \dot{\delta}_k]^T$ - State vector (velocity, steering rate)
- $\mathbf{u}_k = [v_k^{cmd}, \dot{\delta}_k^{cmd}]^T$ - Control input vector
- $f_\theta$ - Neural network with parameters $\theta$ learned from data

The network is trained to minimize:

$$\mathcal{L} = \frac{1}{N}\sum_{i=1}^{N} \|\mathbf{x}_{i+1} - f_\theta(\mathbf{x}_i, \mathbf{u}_i)\|^2$$

### iLQR-based MPC Controller

The MPC optimization problem minimizes trajectory tracking error over prediction horizon $H$:

$$\min_{\mathbf{u}_{0:H-1}} \sum_{k=0}^{H-1} \left[ \|\mathbf{e}_k\|_Q^2 + \|\mathbf{u}_k\|_R^2 \right] + \|\mathbf{e}_H\|_{Q_f}^2$$

Subject to:
- $\mathbf{x}_{k+1} = f_\theta(\mathbf{x}_k, \mathbf{u}_k)$ (learned dynamics)
- $\mathbf{u}_{min} \leq \mathbf{u}_k \leq \mathbf{u}_{max}$ (control constraints)

Where:
- $\mathbf{e}_k$ - Tracking error in Frenet frame
- $Q, R, Q_f$ - Cost weight matrices
- $H$ - Prediction horizon

**iLQR Algorithm:**
1. Forward pass: Simulate trajectory using current control sequence
2. Backward pass: Compute optimal control corrections via dynamic programming
3. Line search: Find step size that reduces cost
4. Iterate until convergence

### Trajectory Tracking

The controller tracks a reference path using Frenet frame coordinates:

**Error State:**
$$\mathbf{e} = [d_e, \theta_e, v_e]^T$$

Where:
- $d_e$ - Lateral deviation from reference path
- $\theta_e$ - Heading error relative to path tangent
- $v_e$ - Velocity error from desired speed

**Coordinate Transformation:**
- Global position $(x, y, \theta)$ → Frenet frame $(s, d_e, \theta_e)$
- Find closest point on reference path
- Project vehicle state onto path-aligned coordinate system

**Control Flow:**
1. Get current vehicle state from Gazebo
2. Transform to Frenet frame relative to reference trajectory
3. Solve MPC optimization using iLQR with learned dynamics
4. Apply first control input $\mathbf{u}_0^*$
5. Repeat at next timestep (receding horizon)

---

## Project Structure

```
steerai_ws/
├── docker/
│   ├── Dockerfile              # Container configuration with ROS, Gazebo, PyTorch
│   └── entrypoint.sh           # Container startup script
├── src/
│   └── POLARIS_GEM_e2/
│       ├── polaris_gem_simulator/
│       │   └── gem_gazebo/     # Gazebo simulation environment
│       │       ├── launch/     # Launch files (gazebo, recording)
│       │       ├── scripts/    # Data loggers, teleop
│       │       └── worlds/     # Simulation worlds
│       ├── polaris_gem_drivers_sim/
│       │   ├── gem_mpc_sim/    # MPC controller implementation
│       │   ├── gem_pure_pursuit_sim/
│       │   └── gem_stanley_sim/
│       └── polaris_gem_lane_detect_sim/
│           └── gem_lanenet/    # Lane detection (optional)
├── dynamic_DD/
│   ├── train_model_fc.ipynb    # Neural network training notebook
│   ├── scaler/                 # Data normalization parameters
│   └── train/                  # Trained models and results
├── build/                      # Catkin build artifacts
└── devel/                      # Catkin development space
```

---

## Demonstration Media

This repository includes demonstration materials in the following directories:

- **`/video/`** - Simulation demonstration videos showing:

- **`/photo/`** - Result plots and images including:

These materials fulfill the demonstration video and image deliverables requirements.

---

## References

[1] Patel, M., et al. (2020). "Learning-based Model Predictive Control for Autonomous Racing." arXiv:2007.14492v1. https://arxiv.org/abs/2007.14492

---
