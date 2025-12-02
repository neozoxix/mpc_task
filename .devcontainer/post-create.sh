#!/bin/bash
set -e

echo "=========================================="
echo "Setting up POLARIS_GEM_e2 Dev Container with GPU Support"
echo "=========================================="

# Verify GPU access
echo "Checking GPU availability..."
nvidia-smi || echo "Warning: nvidia-smi not available"

cd /opt/steerai_ws

# Clone repository if needed
if [ ! -d "src/POLARIS_GEM_e2" ]; then
    echo "Cloning POLARIS_GEM_e2 repository..."
    cd src
    git clone https://gitlab.engr.illinois.edu/gemillins/POLARIS_GEM_e2.git || \
    git clone https://github.com/GEM-Illinois/POLARIS_GEM_e2.git
    cd ..
fi

# Install ROS dependencies
echo "Installing ROS dependencies..."
rosdep update
rosdep install --from-paths src --ignore-src -r -y || true

# Build workspace if not already built
if [ ! -f "devel/setup.bash" ]; then
    echo "Building workspace..."
    source /opt/ros/noetic/setup.bash
    catkin_make
fi

# Configure bash environment
echo "Configuring bash environment..."
cat >> ~/.bashrc << 'EOF'

# ROS Noetic setup
source /opt/ros/noetic/setup.bash

# Workspace setup
if [ -f "/opt/steerai_ws/devel/setup.bash" ]; then
    source /opt/steerai_ws/devel/setup.bash
fi

# Useful aliases
alias cm='cd /opt/steerai_ws && catkin_make'
alias cs='cd /opt/steerai_ws/src'
alias cw='cd /opt/steerai_ws'
alias sb='source /opt/steerai_ws/devel/setup.bash'
alias rt='rostopic list'
alias rn='rosnode list'
alias ri='rospack list'

echo "========================================"
echo "POLARIS_GEM_e2 GPU Environment Ready!"
echo "Workspace: /opt/steerai_ws"
echo "========================================"
EOF

echo "=========================================="
echo "Setup completed!"
echo "GPU: $(nvidia-smi --query-gpu=name --format=csv,noheader 2>/dev/null || echo 'Check GPU manually')"
echo "PyTorch CUDA: $(python3 -c 'import torch; print(torch.cuda.is_available())' 2>/dev/null || echo 'Not yet verified')"
echo ""
echo "Run 'roslaunch gem_gazebo gem_gazebo_rviz.launch' to start simulation"
echo "=========================================="