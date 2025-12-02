# POLARIS GEM e2 - GPU Enabled VS Code Dev Container

## Prerequisites

### 1. Install NVIDIA Container Toolkit

```bash
# Add NVIDIA Container Toolkit repository
distribution=$(. /etc/os-release;echo $ID$VERSION_ID)
curl -s -L https://nvidia.github.io/nvidia-docker/gpgkey | sudo apt-key add -
curl -s -L https://nvidia.github.io/nvidia-docker/$distribution/nvidia-docker.list | sudo tee /etc/apt/sources.list.d/nvidia-docker.list

# Install NVIDIA Container Toolkit
sudo apt-get update
sudo apt-get install -y nvidia-container-toolkit

# Restart Docker
sudo systemctl restart docker
```

### 2. Verify GPU Access

```bash
# Test NVIDIA runtime
docker run --rm --runtime=nvidia --gpus all nvidia/cuda:11.8.0-base-ubuntu20.04 nvidia-smi
```

### 3. Allow X11 Forwarding

```bash
# Allow Docker to access X server (run this before opening VS Code)
xhost +local:docker
```

### 4. Install VS Code Extension

Install **"Dev Containers"** extension in VS Code

## Usage with VS Code

1. Open folder `/home/nexio/steerai_ws` in VS Code
2. Press `Ctrl+Shift+P`
3. Select **"Dev Containers: Reopen in Container"**
4. Wait for container to build (first time only, ~10-15 minutes)
5. Container will start automatically with GPU support
6. You're ready to develop!

## Verify GPU Setup

### Check NVIDIA Driver

```bash
nvidia-smi
```

### Check PyTorch CUDA

```bash
python3 -c "import torch; print(f'CUDA Available: {torch.cuda.is_available()}'); print(f'CUDA Version: {torch.version.cuda}'); print(f'Device: {torch.cuda.get_device_name(0) if torch.cuda.is_available() else None}')"
```

### Check OpenGL Rendering

```bash
glxinfo | grep "OpenGL renderer"
```

## Running Simulations

### Launch Gazebo with RViz

```bash
roslaunch gem_gazebo gem_gazebo_rviz.launch
```

### Launch Gazebo Only

```bash
roslaunch gem_gazebo gem_gazebo.launch
```

## Rebuilding Container

If you need to rebuild the container:

1. Press `Ctrl+Shift+P`
2. Select **"Dev Containers: Rebuild Container"**
3. Wait for rebuild to complete

Or rebuild without cache:

1. Press `Ctrl+Shift+P`
2. Select **"Dev Containers: Rebuild Container Without Cache"**

## Troubleshooting

### Issue: "could not select device driver" or black screen in Gazebo/RViz

**Solution:**
```bash
# On your host machine, re-allow X11 access
xhost +local:docker

# Inside container, check DISPLAY
echo $DISPLAY
```

### Issue: PyTorch not detecting CUDA

**Solution:**
```bash
# Inside container, verify installation
python3 -c "import torch; print(torch.cuda.is_available())"

# If false, rebuild container without cache
```

### Issue: "Unknown runtime specified nvidia"

**Solution:**
Install NVIDIA Container Toolkit (see Prerequisites section)

### Issue: Container fails to start

**Solution:**
```bash
# Check Docker logs
docker logs <container_id>

# Ensure NVIDIA driver is installed
nvidia-smi

# Verify Docker daemon config includes nvidia runtime
cat /etc/docker/daemon.json
```

## Features

- ✅ NVIDIA GPU acceleration for Gazebo and RViz
- ✅ PyTorch 2.7.0 with CUDA 11.8 support
- ✅ ROS Noetic with full desktop
- ✅ VS Code Dev Container integration
- ✅ Persistent workspace volumes
- ✅ X11 forwarding for GUI applications

## Docker Image Details

- Base: `nvidia/cuda:11.8.0-cudnn8-devel-ubuntu20.04`
- ROS: Noetic Desktop Full
- Python: 3.8
- CUDA: 11.8
- cuDNN: 8
- PyTorch: 2.7.0 (CUDA 12.8 wheel compatible with CUDA 11.8+)

## Notes

- The workspace is mounted at `/opt/steerai_ws`
- Changes in `src/`, `build/`, and `devel/` are persistent
- GPU rendering is enabled by default for Gazebo and RViz
