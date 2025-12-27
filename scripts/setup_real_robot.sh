#!/bin/bash

# Setup script for LLM BT Grasp with real robot and RealSense camera

echo "Setting up LLM BT Grasp for real robot..."

# Check if running as root
if [ "$EUID" -eq 0 ]; then
    echo "Please do not run this script as root"
    exit 1
fi

# Check ROS2 installation
if ! command -v ros2 &> /dev/null; then
    echo "ROS2 is not installed. Please install ROS2 Humble first."
    exit 1
fi

# Check RealSense SDK
if ! dpkg -l | grep -q librealsense2; then
    echo "RealSense SDK not found. Installing..."
    sudo apt update
    sudo apt install -y librealsense2-dkms librealsense2-utils librealsense2-dev
fi

# Install RealSense ROS2 package
if ! dpkg -l | grep -q ros-humble-realsense2-camera; then
    echo "Installing RealSense ROS2 package..."
    sudo apt install -y ros-humble-realsense2-camera
fi

# Install additional dependencies
echo "Installing additional dependencies..."
sudo apt install -y \
    python3-opencv \
    python3-cv-bridge \
    python3-numpy \
    python3-scipy \
    portaudio19-dev \
    python3-pyaudio \
    espeak \
    espeak-data \
    libespeak1 \
    libespeak-dev

# Install Python packages
echo "Installing Python packages..."
pip3 install --user \
    py-trees \
    py-trees-ros \
    transformers \
    torch \
    opencv-python \
    speechrecognition \
    pyttsx3 \
    huggingface-hub \
    numpy \
    scipy

# Check RealSense camera
echo "Checking RealSense camera..."
if realsense-viewer --version &> /dev/null; then
    echo "RealSense camera SDK is working."
else
    echo "Warning: RealSense camera SDK may not be properly installed."
fi

# Create udev rules for RealSense (if not already present)
if [ ! -f /etc/udev/rules.d/99-realsense-libusb.rules ]; then
    echo "Creating udev rules for RealSense..."
    sudo cp /opt/ros/humble/share/realsense2_camera/scripts/99-realsense-libusb.rules /etc/udev/rules.d/
    sudo udevadm control --reload-rules && sudo udevadm trigger
fi

# Build the workspace
echo "Building workspace..."
echo "Please run from your ROS2 workspace root:"
echo "  cd <your_workspace>"
echo "  colcon build --packages-select llm_bt_grasp"
echo "  source install/setup.bash"

echo ""
echo "Setup complete!"
echo ""
echo "Next steps:"
echo "1. Connect your RealSense camera via USB"
echo "2. Connect your Doosan robot via Ethernet"
echo "3. Update the robot IP address in config/llm_bt_grasp_real_robot.yaml"
echo "4. Test the camera: ros2 run realsense2_camera realsense2_camera_node"
echo "5. Launch the system: ros2 launch llm_bt_grasp llm_bt_grasp_real_robot.launch.py"
echo ""
echo "Configuration files:"
echo "- config/llm_bt_grasp_real_robot.yaml (robot and camera settings)"
echo "- launch/llm_bt_grasp_real_robot.launch.py (launch file)"
echo ""
echo "For testing:"
echo "- Test camera: ros2 topic echo /camera/color/image_raw"
echo "- Test robot: ros2 topic echo /dsr01/joint_states"
echo "- Test detection: ros2 service call /perception/detect_objects llm_bt_grasp/srv/DetectObjects '{query: \"red cube\"}'"
