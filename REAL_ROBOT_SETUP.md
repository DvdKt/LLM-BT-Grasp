# Real Robot Setup Guide

This guide will help you set up the LLM BT Grasp system on a real Doosan robot with a RealSense camera.

## Prerequisites

### Hardware Requirements
- Doosan robot (M1013, A0509, or compatible model)
- RealSense camera (D435, D455, or compatible)
- Computer with Ubuntu 22.04 and ROS2 Humble
- Ethernet connection to robot controller
- USB connection to RealSense camera

### Software Requirements
- ROS2 Humble
- Doosan Robot ROS2 packages
- RealSense SDK and ROS2 package
- Python 3.8+

## Quick Setup

1. **Run the setup script:**
   ```bash
   cd <your_workspace>/src/llm_bt_grasp
   ./scripts/setup_real_robot.sh
   ```

2. **Configure your robot IP address:**
   Edit `config/llm_bt_grasp_real_robot.yaml`:
   ```yaml
   robot:
     host: "YOUR_ROBOT_IP_HERE"  # TODO: Change to your robot's IP address
     model: "m1013"              # Change to your robot model (m1013, a0509, etc.)
   ```
   
   **Finding your robot IP:**
   - Check robot teach pendant: Setup → Network → Ethernet
   - Or use the network scanner: `ros2 run llm_bt_grasp configure_network.py`

3. **Test the camera:**
   ```bash
   ros2 run realsense2_camera realsense2_camera_node
   ```

4. **Launch the complete system:**
   ```bash
   ros2 launch llm_bt_grasp llm_bt_grasp_real_robot.launch.py
   ```

## Manual Setup

### 1. Install RealSense SDK

```bash
# Add Intel's repository
sudo mkdir -p /etc/apt/keyrings
curl -sSf https://librealsense.intel.com/Debian/apt-repo/conf/librealsense.pgp | sudo tee /etc/apt/keyrings/librealsense.pgp > /dev/null
echo "deb [signed-by=/etc/apt/keyrings/librealsense.pgp] https://librealsense.intel.com/Debian/apt-repo $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/librealsense.list

# Install packages
sudo apt update
sudo apt install -y librealsense2-dkms librealsense2-utils librealsense2-dev
sudo apt install -y ros-humble-realsense2-camera
```

### 2. Install Python Dependencies

```bash
pip3 install --user \
    py-trees \
    py-trees-ros \
    transformers \
    torch \
    opencv-python \
    speechrecognition \
    pyttsx3 \
    huggingface-hub
```

### 3. Configure udev Rules

```bash
sudo cp /opt/ros/humble/share/realsense2_camera/scripts/99-realsense-libusb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 4. Build the Package

```bash
cd <your_workspace>
colcon build --packages-select llm_bt_grasp
source install/setup.bash
```

## Configuration

### Robot Configuration

Edit `config/llm_bt_grasp_real_robot.yaml`:

```yaml
robot:
  model: "m1013"                    # Your robot model (m1013, a0509, etc.)
  host: "YOUR_ROBOT_IP_HERE"       # TODO: Set your robot controller IP address
  port: 12345                       # Robot controller port (default: 12345)

robot_control:
  default_speed: 30.0               # Slower for safety
  default_acceleration: 30.0        # Slower for safety
  pre_grasp_offset: 0.05           # Precision offset
  place_offset: 0.02               # Precision offset
  safety_check: true               # Enable safety checks
```

### Camera Configuration

```yaml
detection:
  camera_topic: "/camera/color/image_raw"
  depth_topic: "/camera/depth/image_rect_raw"
  use_depth: true

camera:
  width: 640
  height: 480
  fps: 30
  depth_scale: 0.001
  min_depth: 0.1
  max_depth: 3.0
```

## Testing

### 1. Test Camera Connection

```bash
# Check camera topics
ros2 topic list | grep camera

# View camera feed
ros2 run rqt_image_view rqt_image_view

# Test depth
ros2 topic echo /camera/depth/image_rect_raw
```

### 2. Test Robot Connection

```bash
# Check robot topics
ros2 topic list | grep dsr

# Check joint states
ros2 topic echo /dsr01/joint_states

# Test robot control
ros2 service list | grep dsr
```

### 3. Test Object Detection

```bash
# Test detection service
ros2 service call /perception/detect_objects llm_bt_grasp/srv/DetectObjects "{query: 'red cube'}"
```

### 4. Test LLM Service

```bash
# Test behavior tree generation
ros2 service call /llm/generate_bt llm_bt_grasp/srv/GenerateBT "{command: 'pick up the red cube'}"
```

## Launch Options

### Basic Launch
```bash
ros2 launch llm_bt_grasp llm_bt_grasp_real_robot.launch.py
```

### With Custom Parameters
```bash
ros2 launch llm_bt_grasp llm_bt_grasp_real_robot.launch.py \
    host:=YOUR_ROBOT_IP \
    robot_model:=a0509 \
    use_realsense:=true
```

### Without RealSense (if using different camera)
```bash
ros2 launch llm_bt_grasp llm_bt_grasp_real_robot.launch.py \
    use_realsense:=false
```

## Safety Considerations

### Workspace Limits
The system includes workspace limits in the configuration:
```yaml
safety:
  workspace_limits:
    x_min: -1.0
    x_max: 1.0
    y_min: -1.0
    y_max: 1.0
    z_min: 0.0
    z_max: 1.5
```

### Emergency Stop
- Always have access to the robot's emergency stop button
- Monitor the robot during operation
- Start with slow speeds and gradually increase

### Camera Mounting
- Mount the RealSense camera securely
- Ensure good lighting conditions
- Position camera to have clear view of workspace

## Troubleshooting

### Camera Issues
```bash
# Check USB connection
lsusb | grep Intel

# Test camera with RealSense viewer
realsense-viewer

# Check camera topics
ros2 topic list | grep camera
```

### Robot Connection Issues
```bash
# Ping robot controller (replace with your robot IP)
ping <your_robot_ip>

# Check robot services
ros2 service list | grep dsr

# Check robot state
ros2 topic echo /dsr01/robot_state
```

### Object Detection Issues
```bash
# Check camera feed
ros2 topic echo /camera/color/image_raw

# Test detection with simple objects
ros2 service call /perception/detect_objects llm_bt_grasp/srv/DetectObjects "{query: 'red'}"
```

## Voice Commands

Once running, you can use these voice commands:
- "Hey Robbie, pick up the red cube"
- "Hey Robbie, place the blue cube on the green cube"
- "Hey Robbie, what are you doing?"
- "Hey Robbie, are you ready?"

## Advanced Configuration

### Custom Object Detection
You can modify the detection parameters in `scripts/detect_objects_server.py`:
- Color ranges for different objects
- Minimum area thresholds
- Confidence thresholds

### Custom Behavior Trees
Modify `scripts/doosan_behaviors.py` to add custom robot behaviors.

### Custom Speech Commands
Modify `scripts/speech_text_speech_node.py` to add custom voice commands.

## Support

For issues and questions:
1. Check the logs: `ros2 topic echo /rosout`
2. Check service status: `ros2 service list`
3. Verify camera and robot connections
4. Review configuration files

## License

Apache-2.0
