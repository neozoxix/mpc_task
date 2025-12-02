FROM nvidia/cuda:11.8.0-cudnn8-devel-ubuntu20.04

ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=Etc/UTC
ENV NVIDIA_VISIBLE_DEVICES=all
ENV NVIDIA_DRIVER_CAPABILITIES=all

# Install ROS Noetic
RUN apt-get update && apt-get install -y \
    lsb-release \
    gnupg2 \
    curl \
    && sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list' \
    && curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add - \
    && apt-get update && apt-get install -y \
    ros-noetic-desktop-full \
    && rm -rf /var/lib/apt/lists/*

# Install essential packages
RUN apt-get update && apt-get install -y \
    git \
    build-essential \
    cmake \
    python3-pip \
    python3-rosdep \
    python3-vcstool \
    python3-catkin-tools \
    wget \
    libopencv-dev \
    mesa-utils \
    libgl1-mesa-glx \
    libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*

# Install ROS packages
RUN apt-get update && apt-get install -y \
    ros-noetic-ackermann-msgs \
    ros-noetic-geometry2 \
    ros-noetic-hector-gazebo \
    ros-noetic-hector-models \
    ros-noetic-jsk-rviz-plugins \
    ros-noetic-ros-control \
    ros-noetic-ros-controllers \
    ros-noetic-velodyne-simulator \
    ros-noetic-gazebo-ros-pkgs \
    ros-noetic-gazebo-ros-control \
    && rm -rf /var/lib/apt/lists/*

# Initialize rosdep
RUN rosdep init || true
RUN rosdep update

# Install Python packages
RUN pip3 install --no-cache-dir \
    numpy \
    pandas \
    matplotlib \
    scikit-learn \
    opencv-python \
    casadi

# Pre-install dependencies compatible with Python 3.8 (prevent auto-upgrade)
RUN pip3 install --no-cache-dir \
    sympy==1.12 \
    typing-extensions==4.7.1 \
    jinja2==3.1.2 \
    filelock \
    networkx

# Install PyTorch 2.0.1 with CUDA 11.8 support (compatible with Python 3.8)
RUN pip3 install --no-cache-dir \
    torch==2.0.1 torchvision==0.15.2 torchaudio==2.0.2 --index-url https://download.pytorch.org/whl/cu118

# Setup workspace
ENV CATKIN_WS=/opt/steerai_ws
RUN mkdir -p $CATKIN_WS/src

# Environment variables for GPU rendering
ENV QT_X11_NO_MITSHM=1
ENV LIBGL_ALWAYS_SOFTWARE=0
ENV LIBGL_ALWAYS_INDIRECT=0

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

WORKDIR $CATKIN_WS

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]