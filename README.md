# LLM BT Grasp

A ROS2 package that provides LLM-powered behavior tree execution for robot grasping and manipulation using Doosan robots.

## Overview

This package implements a sophisticated system that:
- Converts natural language commands into behavior trees using Large Language Models
- Executes complex manipulation tasks using py_trees behavior tree framework
- Integrates with Doosan robot control systems
- Provides speech interface for human-robot interaction
- Supports both real robot control and simulation environments

## Architecture

The system consists of several key components:

1. **Speech Interface** (`speech_text_speech_node.py`): Listens for voice commands and provides text-to-speech feedback
2. **LLM Planner** (`generate_bt_server.py`): Converts natural language to behavior tree XML using HuggingFace models
3. **Behavior Tree Executor** (`bt_executor_node.py`): Executes behavior trees and coordinates robot actions
4. **Object Detection** (`detect_objects_server.py`): Detects objects using computer vision (OWL-ViT or simple color detection)
5. **Status Query Server** (`status_query_server.py`): Provides status information and answers user queries
6. **Robot Behaviors** (`doosan_behaviors.py`): Behavior tree nodes for Doosan robot control

## Features

- **Natural Language Interface**: Say "Hey Robbie, pick up the red cube and place it on the green cube"
- **LLM-Powered Planning**: Uses HuggingFace transformers to generate behavior trees
- **Flexible Object Detection**: Supports both OWL-ViT and simple color-based detection
- **Doosan Robot Integration**: Full integration with Doosan robot control systems
- **Simulation Support**: Works with both real robots and Gazebo simulation
- **Status Monitoring**: Real-time status updates and query capabilities

## Installation

### Prerequisites

**Before building this package, ensure you have:**

1. **ROS2 Humble** installed and sourced
2. **Doosan Robot ROS2 packages** installed in your workspace (see Dependencies section)
3. **RealSense ROS2 package** (for real robot setup):
   ```bash
   sudo apt install ros-humble-realsense2-camera
   ```

**Install basic ROS2 dependencies:**
```bash
sudo apt install ros-humble-cv-bridge ros-humble-image-transport
```

**Install Python dependencies:**
```bash
pip3 install py-trees py-trees-ros transformers torch opencv-python speechrecognition pyttsx3 huggingface-hub
```

### Build the Package

```bash
# Navigate to your ROS2 workspace
cd <your_ros2_workspace>

# Build the package
colcon build --packages-select llm_bt_grasp
source install/setup.bash
```

## Configuration

**IMPORTANT: Before using LLM-BT-Grasp, you must configure it for your setup.**

### 1. Configure Robot Connection (Real Robot)

Edit `config/llm_bt_grasp_real_robot.yaml`:

```yaml
robot:
  model: "m1013"  # Change to your robot model (m1013, a0509, etc.)
  mode: "real"
  host: "YOUR_ROBOT_IP_HERE"  # TODO: Set your robot controller IP address
  port: 12345                 # Robot controller port (default: 12345)
```

**Finding your robot IP:**
- Check your robot's teach pendant (Setup → Network → Ethernet)
- Or use the network configuration script:
  ```bash
  ros2 run llm_bt_grasp configure_network.py
  ```

### 2. Configure Optional Paths (if needed)

The system will automatically find paths, but you can set environment variables if needed:

```bash
# For SAM model (if using advanced segmentation)
export SAM_MODEL_PATH=/path/to/sam/model.pth

# For Vosk speech recognition model
export VOSK_MODEL_PATH=/path/to/vosk/model

# For workspace root (if auto-detection fails)
export ROS2_WS=/path/to/your/workspace
```

### 3. Configure HuggingFace Token (for LLM)

```bash
export HF_TOKEN=your_huggingface_token_here
```

## Usage

### Launch with Simulation

```bash
# Launch complete system with Gazebo simulation
ros2 launch llm_bt_grasp llm_bt_grasp_simulation.launch.py

# Or with specific robot model
ros2 launch llm_bt_grasp llm_bt_grasp_simulation.launch.py robot_model:=a0509
```

### Launch with Real Robot

**Option 1: Using configuration file (recommended)**
```bash
# First, configure config/llm_bt_grasp_real_robot.yaml with your robot IP
ros2 launch llm_bt_grasp llm_bt_grasp_real_robot.launch.py
```

**Option 2: Using launch arguments**
```bash
ros2 launch llm_bt_grasp llm_bt_grasp_real_robot.launch.py \
    host:=192.168.1.100 \
    robot_model:=m1013 \
    port:=12345
```

**Option 3: Using the generic launch file**
```bash
ros2 launch llm_bt_grasp llm_bt_grasp.launch.py \
    mode:=real \
    host:=192.168.1.100 \
    robot_model:=m1013
```

### Manual Testing

```bash
# Test behavior tree generation
ros2 service call /llm/generate_bt llm_bt_grasp/srv/GenerateBT "{command: 'pick up the red cube'}"

# Test object detection
ros2 service call /perception/detect_objects llm_bt_grasp/srv/DetectObjects "{query: 'red cube'}"

# Test status query
ros2 service call /bt/query llm_bt_grasp/srv/Query "{question: 'what are you doing now?'}"
```

## Voice Commands

The system responds to natural language commands:

- **"Hey Robbie, pick up the red cube"** - Pick up a red object
- **"Hey Robbie, place the blue cube on the green cube"** - Pick and place operation
- **"Hey Robbie, what are you doing?"** - Status query
- **"Hey Robbie, are you ready?"** - Check if system is ready

## Configuration Files

The package uses YAML configuration files in the `config/` directory:

- **`llm_bt_grasp.yaml`**: Default configuration for simulation
- **`llm_bt_grasp_real_robot.yaml`**: Configuration for real robot (must be configured!)

### Configuration Parameters

**Robot Settings:**
- `robot.model`: Robot model (m1013, a0509, etc.)
- `robot.host`: Robot IP address (for real robot)
- `robot.port`: Robot controller port (default: 12345)
- `robot.mode`: "real" or "virtual"

**LLM Settings:**
- `llm.model`: HuggingFace model name
- `llm.max_tokens`: Maximum tokens for generation
- `llm.temperature`: Sampling temperature

**Detection Settings:**
- `detection.camera_topic`: ROS2 topic for camera images
- `detection.confidence_threshold`: Detection confidence threshold
- `detection.use_depth`: Enable depth information

**Robot Control Settings:**
- `robot_control.default_speed`: Default movement speed
- `robot_control.safety_check`: Enable safety checks (recommended for real robot)

See the configuration files for all available parameters.

## Behavior Tree Nodes

The system supports these behavior tree nodes:

- `DetectObject`: Detect objects in the environment
- `GraspObject`: Estimate grasp poses for objects
- `PickObject`: Execute pick operation
- `DetectTarget`: Detect target placement locations
- `PlaceObject`: Execute place operation
- `MoveToHome`: Move robot to home position

## Troubleshooting

### Common Issues

1. **Robot connection fails**: 
   - Verify robot IP address in `config/llm_bt_grasp_real_robot.yaml`
   - Check network connectivity: `ping <robot_ip>`
   - Ensure robot is in REMOTE mode
   - Verify port number (default: 12345)

2. **Configuration file not found**:
   - Make sure you've built the package: `colcon build --packages-select llm_bt_grasp`
   - Source the workspace: `source install/setup.bash`

3. **Speech recognition not working**: 
   - Install required audio libraries: `sudo apt install portaudio19-dev python3-pyaudio`
   - Check microphone permissions

4. **LLM model loading fails**: 
   - Check HuggingFace token: `echo $HF_TOKEN`
   - Verify internet connection
   - Check model name in configuration

5. **Object detection not working**: 
   - Check camera topic: `ros2 topic list | grep camera`
   - Verify camera is publishing: `ros2 topic echo /camera/color/image_raw`
   - Check image format compatibility

### Debug Mode

```bash
# Run with debug output
ros2 launch llm_bt_grasp llm_bt_grasp_simulation.launch.py --ros-args --log-level DEBUG
```

## Dependencies

### Required ROS2 Packages

This package requires the following external ROS2 packages (not included in this repository):

1. **Doosan Robot ROS2 Packages** (`dsr_bringup2`, `dsr_msgs2`, `common2`)
   - Required for robot control and simulation
   - These packages must be installed separately
   - Typically available from Doosan Robotics or your robot supplier
   - For simulation, `dsr_bringup2` provides Gazebo integration

2. **RealSense ROS2 Package** (`realsense2_camera`)
   - Required for RealSense camera support (real robot setup)
   - Install via apt:
     ```bash
     sudo apt install ros-humble-realsense2-camera
     ```
   - Or follow installation instructions in `REAL_ROBOT_SETUP.md`

3. **Standard ROS2 Packages**
   - `cv_bridge`, `image_transport` (install via apt)
   - `rclpy`, `std_msgs`, `sensor_msgs`, `geometry_msgs` (included with ROS2)

### Optional Dependencies

- **Dex-Net** (optional, for advanced grasp pose estimation)
  - The package includes fallback methods if Dex-Net is not available
  - If you want to use Dex-Net, place it in your workspace: `workspace/src/dex-net/`
  - The system will automatically detect and use it if available

### Python Dependencies

- Python 3.10.12 (or compatible)
- torch==2.8.0
- transformers==4.56.1
- opencv-python==4.11.0.86
- SpeechRecognition==3.14.3
- pyttsx3==2.99
- py_trees==2.3.0
- py-trees-ros==2.3.0

Install Python dependencies:

```bash
pip install torch==2.8.0 transformers==4.56.1 opencv-python==4.11.0.86 SpeechRecognition==3.14.3 pyttsx3==2.99 py_trees==2.3.0 py-trees-ros==2.3.0
```

### System Requirements

- **ROS2 Humble**
- **Ubuntu 22.04** 
- For real robot: Doosan robot controller with ROS2 support
- For simulation: Gazebo (included with `dsr_bringup2`)

## License

Apache-2.0

## Contributing

Contributions are welcome! Please feel free to submit issues and pull requests.
