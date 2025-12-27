#!/bin/bash

# Launch script for the complete detection system
echo "Starting Detection System..."

# Function to start a process in background
start_process() {
    echo "Starting: $1"
    if command -v gnome-terminal &> /dev/null; then
        gnome-terminal --title="$1" -- bash -c "source install/setup.bash && $2; exec bash"
    elif command -v xterm &> /dev/null; then
        xterm -title "$1" -e "source install/setup.bash && $2; exec bash" &
    else
        echo "Warning: No terminal emulator found. Running in background: $1"
        (source install/setup.bash && $2) &
    fi
    sleep 2
}

# Start RealSense camera publisher
start_process "RealSense Camera" "ros2 run llm_bt_grasp simple_realsense_publisher.py"

# Start detect objects service with lower confidence threshold
start_process "Detect Objects Service" "ros2 run llm_bt_grasp detect_objects_server.py --ros-args -p camera_topic:=/camera/color/image_raw -p depth_topic:=/camera/depth/image_rect_raw -p min_area_threshold:=200 -p confidence_threshold:=0.2"

# Wait a bit for services to start
sleep 3

# Start detection visualizer
start_process "Detection Visualizer" "ros2 run llm_bt_grasp visualize_detection_results.py"

echo "All components started!"
echo "Check the terminal windows for each component."
echo ""
echo "Available services:"
ros2 service list | grep detect
echo ""
echo "Available topics:"
ros2 topic list | grep camerato
