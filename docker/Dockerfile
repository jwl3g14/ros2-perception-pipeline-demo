# ROS 2 Humble + Gazebo Classic + PyTorch
FROM osrf/ros:humble-desktop

# Avoid prompts during package installation
ENV DEBIAN_FRONTEND=noninteractive

# Install system dependencies
RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-opencv \
    ros-humble-cv-bridge \
    ros-humble-vision-msgs \
    ros-humble-image-transport \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros2-control \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher-gui \
    git \
    wget \
    && rm -rf /var/lib/apt/lists/*

# Models for worlds/shelf_realistic.world (github.com/osrf/gazebo_models, CC BY 3.0)
RUN git clone -q --depth 1 --filter=blob:none --sparse \
        https://github.com/osrf/gazebo_models.git /root/.gazebo/models && \
    git -C /root/.gazebo/models sparse-checkout set beer bowl coke_can plastic_cup

# PyTorch: CPU build by default. docker-compose.gpu.yml switches to the CUDA 11.8 build.
ARG TORCH_INDEX=https://download.pytorch.org/whl/cpu
RUN pip3 install --no-cache-dir \
    torch==2.7.1 torchvision==0.22.1 --index-url ${TORCH_INDEX}

# Installed in one step so pip resolves them together. Humble's cv_bridge is built against
# OpenCV 4 and NumPy 1. OpenCV 5 renumbers the image type codes, which breaks every image
# conversion, and opencv-python 4.12+ needs NumPy 2, so 4.11 is the newest that fits.
RUN pip3 install --no-cache-dir \
    "numpy<2" \
    opencv-python==4.11.0.86 \
    ultralytics==8.4.254 \
    timm==1.0.32 \
    lap==0.5.14

# Set up workspace
WORKDIR /ros_ws

# Source ROS2 automatically
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
RUN echo "if [ -f /ros_ws/install/setup.bash ]; then source /ros_ws/install/setup.bash; fi" >> ~/.bashrc

# Default command
CMD ["bash"]
