# Connection Guide for Real Robot Setup

This guide helps you connect your Doosan robot and RealSense camera to LLM-BT-Grasp.

## Step-by-Step Connection Instructions

### 1. Connect Your Doosan Robot

#### Hardware Connections:
1. **Power on your Doosan robot**
2. **Connect Ethernet cable** from your computer to the robot controller
3. **Ensure robot is in REMOTE mode** (not local mode)

#### Network Configuration:
You need to ensure your computer and robot are on the same network.

**Finding your computer's IP:**
```bash
ip addr show
# Look for your Ethernet interface (not lo, docker, or veth)
```

**Option A: Configure robot IP to match your network**
- Find your computer's network (e.g., 192.168.1.x)
- Set robot IP to an available IP in the same range (e.g., 192.168.1.100)
- Subnet mask: `255.255.255.0`
- Gateway: Usually `192.168.1.1` or `192.168.1.254` (check your router)

**Option B: Configure your computer to match robot network**
- Check robot's default network (often 192.168.137.x for Doosan)
- Set your computer IP to an available IP in that range
- Subnet mask: `255.255.255.0`

### 2. Test Robot Connection

```bash
# Test if robot is reachable (replace with your robot IP)
ping <your_robot_ip>

# Test robot port
nc -zv <your_robot_ip> 12345

# Or use telnet
telnet <your_robot_ip> 12345

# Use the network configuration script to find and configure robot
ros2 run llm_bt_grasp configure_network.py
```

### 3. Configure Robot IP Address

#### Method 1: Using Robot Teach Pendant
1. Go to **Setup** → **Network** → **Ethernet**
2. Set IP address to match your network
3. Set subnet mask to `255.255.255.0`
4. Save and restart robot controller

#### Method 2: Using Robot Web Interface
1. Open web browser
2. Go to robot's current IP address
3. Login with robot credentials
4. Navigate to network settings
5. Change IP address to match your network

### 4. Update Configuration

Edit `config/llm_bt_grasp_real_robot.yaml` in the package:

```yaml
robot:
  model: "m1013"                    # Your robot model (m1013, a0509, etc.)
  host: "YOUR_ROBOT_IP_HERE"       # TODO: Set your robot IP address
  port: 12345                       # Robot port (default: 12345)
```

**Or use the automatic configuration script:**
```bash
ros2 run llm_bt_grasp configure_network.py
```
This will automatically find your robot and update the config file.

### 5. Test Camera Connection

```bash
# Test camera with simple test
ros2 run llm_bt_grasp simple_camera_test.py

# In another terminal, check camera topics
ros2 topic list | grep camera
ros2 topic echo /camera/color/image_raw
```

### 6. Launch Complete System

Once both robot and camera are connected:

```bash
# Launch the complete system
source install/setup.bash
ros2 launch llm_bt_grasp llm_bt_grasp_real_robot.launch.py
```

## Troubleshooting

### Robot Connection Issues

**Problem**: Robot not found on network
**Solutions**:
1. Check Ethernet cable connection
2. Verify robot is powered on
3. Check robot is in REMOTE mode
4. Ping robot IP address
5. Check firewall settings

**Problem**: Robot found but ROS topics not available
**Solutions**:
1. Check robot controller is running
2. Verify robot ROS2 packages are installed
3. Check robot controller logs

### Camera Connection Issues

**Problem**: Camera not detected
**Solutions**:
1. Check USB connection
2. Run `lsusb | grep Intel` to verify camera
3. Check camera permissions: `sudo chmod 666 /dev/video*`
4. Try different USB port

**Problem**: Camera detected but no image
**Solutions**:
1. Check camera is not used by another application
2. Try different camera index in the script
3. Check camera drivers

### Network Issues

**Problem**: Cannot reach robot
**Solutions**:
1. Check network configuration
2. Verify subnet mask
3. Check for IP conflicts
4. Try different network cable

## Quick Test Commands

```bash
# Test network connectivity (replace with your robot IP)
ping <your_robot_ip>

# Test robot port
nc -zv <your_robot_ip> 12345

# Test camera
lsusb | grep Intel
ls /dev/video*

# Test ROS2 topics
ros2 topic list
ros2 service list

# Test our services
ros2 service call /perception/detect_objects llm_bt_grasp/srv/DetectObjects "{query: 'red cube'}"
ros2 service call /llm/generate_bt llm_bt_grasp/srv/GenerateBT "{command: 'pick up the red cube'}"
```

## Network Configuration Examples

### Example 1: Robot on same network as computer
```bash
# Your computer: 192.168.1.50 (example)
# Robot: 192.168.1.100
# Subnet: 255.255.255.0
# Gateway: 192.168.1.1
```

### Example 2: Using robot's default network
```bash
# Your computer: 192.168.137.50 (configured to match robot)
# Robot: 192.168.137.100 (default Doosan network)
# Subnet: 255.255.255.0
```

**Tip:** Use `ros2 run llm_bt_grasp configure_network.py` to automatically detect and configure your network.

## Safety Reminders

⚠️ **IMPORTANT SAFETY NOTES**:
1. Always have access to robot emergency stop
2. Start with slow speeds
3. Monitor robot during operation
4. Test in a safe environment
5. Keep workspace clear of obstacles

## Next Steps

Once connected:
1. Test basic robot movement
2. Test camera object detection
3. Test voice commands
4. Run complete pick and place tasks

## Support

If you encounter issues:
1. Check robot controller logs
2. Check ROS2 logs: `ros2 topic echo /rosout`
3. Verify all connections
4. Test individual components
