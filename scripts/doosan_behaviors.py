#!/usr/bin/env python3
"""
Doosan Robot Behaviors with Camera-Robot Coordinate Transformation

This module provides behavior tree nodes for Doosan robot control with integrated
camera-robot coordinate transformation capabilities. The transformation matrix and
parameters are based on the camera_robot_transformation.txt documentation.

Key Features:
- CameraRobotTransformer class for coordinate transformations
- Integrated transformation in DetectObject, LocateObject, and DetectTarget behaviors
- Automatic conversion from camera coordinates to robot coordinates
- Support for both camera and robot coordinate systems in robot movements

Transformation Matrix (from camera_robot_transformation.txt):
[[-1,  0,  0, 0.88],
 [ 0,  1,  0, 0.30],
 [ 0,  0, -1, 1.22],
 [ 0,  0,  0, 1.00]]
"""

import rclpy
from rclpy.node import Node
import py_trees
# import py_trees_ros  # Not used; package not available in this env
import re
from geometry_msgs.msg import Pose, Point, Quaternion
from std_msgs.msg import String
from llm_bt_grasp.srv import DetectObjects, EstimateGrasp
from dsr_msgs2.srv import MoveJoint, MoveLine, SetToolDigitalOutput
from dsr_msgs2.msg import RobotState
import numpy as np
import time

# Import grasp visualizer
try:
    from grasp_visualizer import GraspVisualizer
except ImportError:
    # Fallback if grasp_visualizer is not available
    GraspVisualizer = None


class CameraRobotTransformer:
    """Camera to robot coordinate transformation utilities"""
    
    def __init__(self):
        # Main transformation matrix from camera_robot_transformation.txt
        # This is the 4x4 homogeneous transformation matrix
        self.transformation_matrix = np.array([
            [-1,  0,  0, 0.88],
            [ 0,  1,  0, 0.30],
            [ 0,  0, -1, 1.22],
            [ 0,  0,  0, 1.00]
        ])
        
        # Distance constants (in meters, converted from mm)
        self.x_distance = 0.820  # 820mm
        self.y_distance = 0.270  # 270mm  
        self.z_distance = 1.250  # 1250mm
        
    def transform_camera_to_robot(self, camera_point):
        """
        Transform a point from camera coordinates to robot coordinates
        
        Args:
            camera_point: numpy array [x, y, z] in camera coordinates
            
        Returns:
            numpy array [x, y, z] in robot coordinates
        """
        # Convert to homogeneous coordinates
        if len(camera_point) == 3:
            camera_homogeneous = np.append(camera_point, 1.0)
        else:
            camera_homogeneous = camera_point
            
        # Apply transformation
        robot_homogeneous = np.dot(self.transformation_matrix, camera_homogeneous)
        
        # Return 3D coordinates (remove homogeneous coordinate)
        return robot_homogeneous[:3]
    
    def transform_pose_camera_to_robot(self, camera_pose):
        """
        Transform a pose from camera coordinates to robot coordinates
        
        Args:
            camera_pose: geometry_msgs.msg.Pose in camera coordinates
            
        Returns:
            geometry_msgs.msg.Pose in robot coordinates
        """
        # Transform position
        camera_position = np.array([camera_pose.position.x, 
                                   camera_pose.position.y, 
                                   camera_pose.position.z])
        robot_position = self.transform_camera_to_robot(camera_position)
        
        # Create new pose with transformed position
        robot_pose = Pose()
        robot_pose.position.x = robot_position[0]
        robot_pose.position.y = robot_position[1]
        robot_pose.position.z = robot_position[2]
        
        # For now, keep the same orientation (could be enhanced with rotation transformation)
        robot_pose.orientation = camera_pose.orientation
        
        return robot_pose
    
    def transform_bbox_to_robot_coords(self, bbox, depth_value=0.0):
        """
        Transform bounding box coordinates to robot coordinates
        
        Args:
            bbox: list [x1, y1, x2, y2] in camera pixel coordinates
            depth_value: depth value in camera coordinates (meters)
            
        Returns:
            dict with robot coordinates for bbox center and corners
        """
        # Calculate bbox center in camera coordinates
        center_x = (bbox[0] + bbox[2]) / 2.0
        center_y = (bbox[1] + bbox[3]) / 2.0
        
        # Note: This is a simplified transformation
        # In practice, you would need camera intrinsics to convert pixel coordinates to 3D
        # For now, we'll use the depth value and assume the bbox center represents the object center
        
        camera_center = np.array([center_x, center_y, depth_value])
        robot_center = self.transform_camera_to_robot(camera_center)
        
        return {
            'center': robot_center,
            'bbox': bbox,  # Keep original bbox for reference
            'depth': depth_value
        }
    
    def quaternion_to_euler_angles(self, quaternion):
        """
        Convert quaternion to Euler angles (roll, pitch, yaw) in degrees
        
        Args:
            quaternion: geometry_msgs.msg.Quaternion or list [x, y, z, w]
            
        Returns:
            tuple: (roll, pitch, yaw) in degrees
        """
        try:
            # Handle both geometry_msgs.msg.Quaternion and list formats
            if hasattr(quaternion, 'x'):
                x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
            else:
                x, y, z, w = quaternion[0], quaternion[1], quaternion[2], quaternion[3]
            
            # Convert to Euler angles using standard formula
            # Roll (x-axis rotation)
            sinr_cosp = 2 * (w * x + y * z)
            cosr_cosp = 1 - 2 * (x * x + y * y)
            roll = np.arctan2(sinr_cosp, cosr_cosp)
            
            # Pitch (y-axis rotation)
            sinp = 2 * (w * y - z * x)
            if abs(sinp) >= 1:
                pitch = np.copysign(np.pi / 2, sinp)  # use 90 degrees if out of range
            else:
                pitch = np.arcsin(sinp)
            
            # Yaw (z-axis rotation)
            siny_cosp = 2 * (w * z + x * y)
            cosy_cosp = 1 - 2 * (y * y + z * z)
            yaw = np.arctan2(siny_cosp, cosy_cosp)
            
            # Convert to degrees
            roll_deg = np.degrees(roll)
            pitch_deg = np.degrees(pitch)
            yaw_deg = np.degrees(yaw)
            
            return roll_deg, pitch_deg, yaw_deg
            
        except Exception as e:
            print(f"Error converting quaternion to Euler angles: {e}")
            return 0.0, 0.0, 0.0


class DoosanRobotController(Node):
    """ROS2 wrapper for Doosan robot control using DSR API"""
    
    def __init__(self):
        super().__init__('doosan_robot_controller')
        
        # Service clients for robot control
        self.move_joint_client = self.create_client(MoveJoint, '/dsr01/motion/move_joint')
        self.move_line_client = self.create_client(MoveLine, '/dsr01/motion/move_line')
        # Extended services not available in this build; use standard ones
        self.move_jointx_client = None
        self.move_linex_client = None
        
        # Gripper control
        self.gripper_client = self.create_client(SetToolDigitalOutput, '/dsr01/io/set_tool_digital_output')
        
        # Camera-robot transformation
        self.camera_transformer = CameraRobotTransformer()
        
        # Home orientation angles (from actual robot home position)
        self.home_rx = 169.0
        self.home_ry = -172.0
        self.home_rz = 170.0
        
        # Wait for services
        self.get_logger().info("Waiting for Doosan robot services...")
        self.wait_for_services()
        
    def wait_for_services(self):
        """Wait for robot services with proper error handling."""
        services = [
            (self.move_joint_client, "move_joint"),
            (self.move_line_client, "move_line"),
            (self.gripper_client, "set_tool_digital_output")
        ]
        
        for service, name in services:
            retries = 0
            while not service.wait_for_service(timeout_sec=1.0) and retries < 10:
                self.get_logger().info(f"Waiting for {name} service...")
                retries += 1
            
            if retries >= 10:
                self.get_logger().warn(f"Service {name} not available after 10 retries")
            else:
                self.get_logger().info(f"Service {name} is ready")
        
        self.get_logger().info("Service wait complete")
    
    def move_to_pose(self, x, y, z, rx=None, ry=None, rz=None, speed=50.0):
        """Move robot to a specific pose"""
        try:
            # Use home orientation as default if not specified
            if rx is None:
                rx = self.home_rx
            if ry is None:
                ry = self.home_ry
            if rz is None:
                rz = self.home_rz
                
            request = MoveLine.Request()
            # Convert position from meters to millimeters (MoveLine expects mm)
            request.pos = [x*1000, y*1000, z*1000, rx, ry, rz]
            # DSR MoveLine expects vel[2] and acc[2] arrays: [linear_vel, angular_vel]
            request.vel = [speed, 50.0]  # [mm/sec, deg/sec]
            request.acc = [50.0, 50.0]   # [mm/sec2, deg/sec2]
            request.time = 0.0
            request.radius = 0.0
            request.ref = 0  # DR_BASE
            request.mode = 0  # DR_MV_MOD_ABS
            request.blend_type = 0
            request.sync_type = 0

            future = self.move_line_client.call_async(request)
            rclpy.spin_until_future_complete(self, future)
            
            if future.result() is not None:
                result = future.result()
                if result.success:
                    self.get_logger().info(f"Successfully moved to pose: [{x:.3f}, {y:.3f}, {z:.3f}, {rx:.3f}, {ry:.3f}, {rz:.3f}]")
                else:
                    self.get_logger().error("MoveLine service call failed - robot returned failure")
                return result.success
            else:
                self.get_logger().error("MoveLine service call failed - no response")
                return False
                
        except Exception as e:
            self.get_logger().error(f"Error moving to pose: {e}")
            return False
    
    def move_to_joint_angles(self, joint_angles, speed=50.0):
        """Move robot to specific joint angles (blocking)"""
        try:
            request = MoveJoint.Request()
            request.pos = joint_angles
            request.vel = speed
            request.acc = 50.0
            request.time = 0.0
            request.radius = 0.0
            request.mode = 0
            request.blend_type = 0
            request.sync_type = 0

            future = self.move_joint_client.call_async(request)
            rclpy.spin_until_future_complete(self, future)
            
            if future.result() is not None:
                result = future.result()
                if result.success:
                    self.get_logger().info(f"Successfully moved to joint angles: {joint_angles}")
                else:
                    self.get_logger().error("MoveJoint service call failed - robot returned failure")
                return result.success
            else:
                self.get_logger().error("MoveJoint service call failed - no response")
                return False
                
        except Exception as e:
            self.get_logger().error(f"Error moving to joint angles: {e}")
            return False
    
    def _move_to_joint_angles_async(self, joint_angles, speed=50.0):
        """Move robot to specific joint angles (non-blocking, returns future)"""
        try:
            request = MoveJoint.Request()
            request.pos = joint_angles
            request.vel = speed
            request.acc = 50.0
            request.time = 0.0
            request.radius = 0.0
            request.mode = 0
            request.blend_type = 0
            request.sync_type = 0

            future = self.move_joint_client.call_async(request)
            return future
                
        except Exception as e:
            self.get_logger().error(f"Error starting async joint movement: {e}")
            return None
    
    def get_home_position(self):
        """Return home joint configuration"""
        return [0.0, 0.0, 110.0, 0.0, 60.0, 0.0]
    
    def get_ready_position(self):
        """Return ready position for manipulation"""
        return [0.0, -20.0, 110.0, 0.0, 60.0, 0.0]
    
    def control_gripper(self, action="close", index=None):
        """Control the gripper (open/close) with proper state management"""
        try:
            if action == "open":
                # Reset port 5 to neutral state first
                self.get_logger().info("🔄 Resetting port 5 to neutral state...")
                self._set_digital_output(5, 1)
                time.sleep(0.5)
                
                # Open using port 4
                self.get_logger().info(f"🔓 Opening gripper on port 4 (value=0)...")
                return self._set_digital_output(4, 0)
                
            elif action == "close":
                # Reset port 4 to neutral state first
                self.get_logger().info("🔄 Resetting port 4 to neutral state...")
                self._set_digital_output(4, 1)
                time.sleep(0.5)
                
                # Close using port 5
                self.get_logger().info(f"🔒 Closing gripper on port 5 (value=0)...")
                return self._set_digital_output(5, 0)
            else:
                self.get_logger().error(f"Unknown gripper action: {action}")
                return False
                
        except Exception as e:
            self.get_logger().error(f"Error controlling gripper: {e}")
            return False
    
    def _set_digital_output(self, index, value):
        """Helper method to set digital output with error handling"""
        try:
            request = SetToolDigitalOutput.Request()
            request.index = index
            request.value = value
            
            future = self.gripper_client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            
            if future.result() is not None:
                result = future.result()
                if result.success:
                    self.get_logger().info(f"Digital output set: port {index} = {value}")
                    return True
                else:
                    self.get_logger().warn(f"Digital output failed: port {index} = {value}")
                    return False
            else:
                self.get_logger().error(f"Digital output service call failed: port {index} = {value}")
                return False
                
        except Exception as e:
            self.get_logger().error(f"Error setting digital output: {e}")
            return False
    
    def open_gripper(self):
        """Open the gripper"""
        return self.control_gripper("open")
    
    def close_gripper(self):
        """Close the gripper"""
        return self.control_gripper("close")
    
    def transform_camera_to_robot_coords(self, camera_point):
        """
        Transform camera coordinates to robot coordinates
        
        Args:
            camera_point: numpy array [x, y, z] in camera coordinates
            
        Returns:
            numpy array [x, y, z] in robot coordinates
        """
        return self.camera_transformer.transform_camera_to_robot(camera_point)
    
    def transform_camera_pose_to_robot(self, camera_pose):
        """
        Transform camera pose to robot pose
        
        Args:
            camera_pose: geometry_msgs.msg.Pose in camera coordinates
            
        Returns:
            geometry_msgs.msg.Pose in robot coordinates
        """
        return self.camera_transformer.transform_pose_camera_to_robot(camera_pose)
    
    def move_to_camera_coords(self, camera_x, camera_y, camera_z, rx=None, ry=None, rz=None, speed=50.0):
        """
        Move robot to coordinates specified in camera frame
        
        Args:
            camera_x, camera_y, camera_z: coordinates in camera frame
            rx, ry, rz: rotation angles (default: home orientation)
            speed: movement speed (default 50.0)
            
        Returns:
            bool: success status
        """
        # Transform camera coordinates to robot coordinates
        camera_point = np.array([camera_x, camera_y, camera_z])
        robot_point = self.transform_camera_to_robot_coords(camera_point)
        
        # Move to transformed coordinates (will use home orientation if rx/ry/rz are None)
        return self.move_to_pose(robot_point[0], robot_point[1], robot_point[2], 
                               rx, ry, rz, speed)


class DetectObject(py_trees.behaviour.Behaviour):
    """Behavior tree node for object detection using OWL-ViT"""
    
    def __init__(self, name, object_name="object", repetition_id=None):
        super(DetectObject, self).__init__(name)
        self.object_name = object_name
        self.repetition_id = repetition_id or ""
        self.node = None
        self.detect_service = None
        
    def setup(self, **kwargs):
        """Setup the behavior node"""
        self.node = kwargs.get('node')
        if self.node is None:
             import time
             unique_id = int(time.time() * 1000) % 10000  # Last 4 digits of timestamp
             # Sanitize object name for node name (remove newlines and invalid characters)
             sanitized_name = re.sub(r'[^a-zA-Z0-9_]', '_', self.object_name)
             self.node = rclpy.create_node(f'detect_object_{sanitized_name}_{unique_id}')
        
        self.detect_service = self.node.create_client(
            DetectObjects, 
            '/perception/detect_objects'
        )
        
        # Wait for service
        while not self.detect_service.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info('Waiting for detect_objects service...')
    
    def update(self):
        """Execute the detection behavior"""
        try:
            blackboard = py_trees.blackboard.Blackboard()
            
            # Timing disabled: previously set /timing/detect_object_start here
            
            # Check if detection is already completed
            if hasattr(self, 'detection_completed') and self.detection_completed:
                return py_trees.common.Status.SUCCESS
            
            # Check if we already have a detection in progress
            if not hasattr(self, 'detection_started'):
                self.detection_started = True
                self.node.get_logger().info(f"🔍 Starting detection for {self.object_name}...")
                
                request = DetectObjects.Request()
                request.query = self.object_name
                
                # Use async call with timeout handling
                try:
                    self.detect_future = self.detect_service.call_async(request)
                    self.node.get_logger().info(f"🔄 Detection request sent for {self.object_name}")
                    return py_trees.common.Status.RUNNING
                    
                except Exception as service_error:
                    self.node.get_logger().error(f"❌ Failed to start detection service call: {service_error}")
                    self.detection_started = False
                    return py_trees.common.Status.FAILURE
            
            # Check if detection is complete
            if hasattr(self, 'detect_future'):
                # Manually spin the node once to process any pending callbacks
                rclpy.spin_once(self.node, timeout_sec=0.1)
                
                if self.detect_future.done():
                    try:
                        response = self.detect_future.result()
                        self.node.get_logger().info(f"📥 Received detection response for {self.object_name}")
                        
                        if response is not None and len(response.object_names) > 0:
                            # Store detection results in blackboard with repetition namespace
                            blackboard = py_trees.blackboard.Blackboard()
                            prefix = f"/{self.repetition_id}" if self.repetition_id else ""
                            blackboard.set(f"{prefix}/object_name", self.object_name)
                            blackboard.set(f"{prefix}/object_bbox", response.boxes[:4])  # First object bbox
                            blackboard.set(f"{prefix}/object_position", response.positions[0])
                            blackboard.set(f"{prefix}/detection_confidence", response.scores[0])
                            
                            # Transform object position to robot coordinates for visualization
                            camera_transformer = CameraRobotTransformer()
                            
                            # Create a Pose object from the Point
                            object_pose_camera = Pose()
                            object_pose_camera.position = response.positions[0]
                            object_pose_camera.orientation.w = 1.0  # Identity quaternion
                            
                            object_position_robot = camera_transformer.transform_pose_camera_to_robot(object_pose_camera)
                            blackboard.set(f"{prefix}/object_position_robot", object_position_robot)
                            
                            self.node.get_logger().info(f"Object position - Camera: [{response.positions[0].x:.3f}, {response.positions[0].y:.3f}, {response.positions[0].z:.3f}]")
                            self.node.get_logger().info(f"Object position - Robot: [{object_position_robot.position.x:.3f}, {object_position_robot.position.y:.3f}, {object_position_robot.position.z:.3f}]")
                            
                            # Convert pixel coordinates to 3D coordinates for logging
                            pixel_x = response.positions[0].x
                            pixel_y = response.positions[0].y
                            depth = response.positions[0].z
                            
                            # Camera intrinsics (same as grasp estimation server)
                            focal_length_x = 608.28  # pixels
                            focal_length_y = 608.73  # pixels
                            principal_point_x = 322.55  # pixels
                            principal_point_y = 242.21  # pixels
                            image_width = 640    # pixels
                            image_height = 480   # pixels
                            
                            # Convert pixel coordinates to normalized coordinates using actual principal point
                            norm_x = (pixel_x - principal_point_x) / focal_length_x
                            norm_y = (pixel_y - principal_point_y) / focal_length_y
                            
                            # Calculate 3D position (corrected formula)
                            import math
                            # The normalized coordinates already represent the angle from camera center
                            world_x = norm_x * depth
                            world_y = norm_y * depth
                            world_z = depth
                            
                            self.node.get_logger().info(f"✅ Successfully detected {self.object_name} with confidence {response.scores[0]}")
                            self.node.get_logger().info(f"📍 Camera position (3D): [{world_x:.3f}, {world_y:.3f}, {world_z:.3f}]")
                            self.node.get_logger().info(f"📍 Camera position (pixels): [{pixel_x:.1f}, {pixel_y:.1f}, {depth:.3f}]")
                            
                            # Timing disabled: previously set /timing/detect_object_end here
                            
                            # Mark as completed and clean up
                            self.detection_completed = True
                            self.detection_started = False
                            del self.detect_future
                            return py_trees.common.Status.SUCCESS
                        else:
                            self.node.get_logger().warn(f"❌ No {self.object_name} detected in response")
                            # Clean up
                            self.detection_completed = True
                            self.detection_started = False
                            del self.detect_future
                            return py_trees.common.Status.FAILURE
                            
                    except Exception as result_error:
                        self.node.get_logger().error(f"❌ Error processing detection result: {result_error}")
                        # Clean up
                        self.detection_started = False
                        del self.detect_future
                        return py_trees.common.Status.FAILURE
                else:
                    # Still waiting for response
                    self.node.get_logger().info(f"⏳ Still waiting for {self.object_name} detection response...")
                    return py_trees.common.Status.RUNNING
            else:
                # This shouldn't happen, but handle it gracefully
                self.node.get_logger().error(f"❌ Lost detection future for {self.object_name}")
                self.detection_started = False
                return py_trees.common.Status.FAILURE
                
        except Exception as e:
            self.node.get_logger().error(f"❌ DetectObject failed with exception: {e}")
            # Clean up
            if hasattr(self, 'detection_started'):
                self.detection_started = False
            if hasattr(self, 'detect_future'):
                del self.detect_future
            return py_trees.common.Status.FAILURE


class PickObject(py_trees.behaviour.Behaviour):
    """Behavior tree node for picking objects with Doosan robot (includes grasp pose estimation)"""
    
    def __init__(self, name, repetition_id=None):
        super(PickObject, self).__init__(name)
        self.repetition_id = repetition_id or ""
        self.node = None
        self.robot_controller = None
        self.grasp_service = None
        self.camera_transformer = CameraRobotTransformer()
        self.grasp_visualizer = None
        
    def setup(self, **kwargs):
        """Setup the behavior node"""
        self.node = kwargs.get('node')
        if self.node is None:
            import time
            unique_id = int(time.time() * 1000) % 10000  # Last 4 digits of timestamp
            self.node = rclpy.create_node(f'pick_object_{unique_id}')
        
        self.robot_controller = DoosanRobotController()
        
        # Setup grasp estimation service
        self.grasp_service = self.node.create_client(
            EstimateGrasp,
            '/perception/estimate_grasp'
        )
        
        # Wait for grasp service
        while not self.grasp_service.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info('Waiting for estimate_grasp service...')
        
        # Initialize grasp visualizer if available
        if GraspVisualizer is not None:
            try:
                self.grasp_visualizer = GraspVisualizer()
                self.node.get_logger().info("Grasp visualizer initialized")
            except Exception as e:
                self.node.get_logger().warn(f"Failed to initialize grasp visualizer: {e}")
                self.grasp_visualizer = None
    
    def update(self):
        """Execute the pick behavior (includes grasp pose estimation)"""
        try:
            # Debug: Check if this behavior should even be running
            self.node.get_logger().info(f"🔍 PickObject update called - Status: {self.status}")
            
            blackboard = py_trees.blackboard.Blackboard()
            
            # Step 1: Estimate grasp pose if not already available
            if not blackboard.exists('/grasp_pose_robot'):
                self.node.get_logger().info("Step 1: Estimating grasp pose...")
                
                # Timing disabled: previously set /timing/estimate_grasp_start here
                
                # Check for object detection data in blackboard with repetition namespace
                prefix = f"/{self.repetition_id}" if self.repetition_id else ""
                if not blackboard.exists(f"{prefix}/object_bbox") or not blackboard.exists(f"{prefix}/object_name"):
                    self.node.get_logger().error("No object detection data available for grasp estimation")
                    self.node.get_logger().error(f"Available blackboard keys: {blackboard.keys()}")
                    return py_trees.common.Status.FAILURE
                
                # Call grasp estimation service
                if not hasattr(self, 'grasp_future') or self.grasp_future is None:
                    request = EstimateGrasp.Request()
                    request.bbox = blackboard.get(f"{prefix}/object_bbox")
                    request.object_name = blackboard.get(f"{prefix}/object_name")
                    request.depth = blackboard.get(f"{prefix}/object_position").z  # Use actual depth from detection
                    
                    self.node.get_logger().info("Starting grasp estimation...")
                    self.grasp_future = self.grasp_service.call_async(request)
                    return py_trees.common.Status.RUNNING
                
                # Check if grasp estimation is complete
                # Manually spin the node once to process any pending callbacks
                rclpy.spin_once(self.node, timeout_sec=0.1)
                
                if self.grasp_future.done():
                    if self.grasp_future.result() is not None:
                        response = self.grasp_future.result()
                        blackboard.set(f"{prefix}/grasp_pose", response.best_grasp_pose)
                        blackboard.set(f"{prefix}/grasp_confidence", response.confidence)
                        
                        # Transform grasp pose from camera coordinates to robot coordinates
                        robot_grasp_pose = self.camera_transformer.transform_pose_camera_to_robot(response.best_grasp_pose)
                        blackboard.set(f"{prefix}/grasp_pose_robot", robot_grasp_pose)
                        
                        self.node.get_logger().info(f"Estimated grasp pose with confidence {response.confidence}")
                        self.node.get_logger().info(f"Camera grasp pose: [{response.best_grasp_pose.position.x:.3f}, {response.best_grasp_pose.position.y:.3f}, {response.best_grasp_pose.position.z:.3f}]")
                        self.node.get_logger().info(f"Robot grasp pose: [{robot_grasp_pose.position.x:.3f}, {robot_grasp_pose.position.y:.3f}, {robot_grasp_pose.position.z:.3f}]")
                        
                        # Timing disabled: previously set /timing/estimate_grasp_end here
                        
                        # Visualize grasp pose before execution
                        if self.grasp_visualizer is not None:
                            try:
                                object_name = blackboard.get(f"{prefix}/object_name") if blackboard.exists(f"{prefix}/object_name") else "object"
                                object_position = blackboard.get(f"{prefix}/object_position_robot")
                                
                                # Visualize the complete pre-grasp sequence
                                self.grasp_visualizer.visualize_pre_grasp_sequence(
                                    object_position, robot_grasp_pose, object_name
                                )
                                
                                # Also visualize candidate poses if available
                                if hasattr(response, 'candidate_poses') and len(response.candidate_poses) > 0:
                                    # Transform candidate poses to robot coordinates
                                    robot_candidate_poses = []
                                    for candidate_pose in response.candidate_poses:
                                        robot_candidate = self.camera_transformer.transform_pose_camera_to_robot(candidate_pose)
                                        robot_candidate_poses.append(robot_candidate)
                                    
                                    self.grasp_visualizer.visualize_candidate_grasps(
                                        robot_grasp_pose, robot_candidate_poses, response.confidence, object_name
                                    )
                                
                                self.node.get_logger().info("🎯 Grasp pose visualization published to RViz")
                                
                            except Exception as viz_error:
                                self.node.get_logger().warn(f"Failed to visualize grasp pose: {viz_error}")
                        
                        # Reset for next grasp estimation
                        self.grasp_future = None
                    else:
                        self.node.get_logger().error("Grasp estimation service call failed")
                        self.grasp_future = None
                        return py_trees.common.Status.FAILURE
                else:
                    # Still waiting for grasp estimation
                    return py_trees.common.Status.RUNNING
            else:
                self.node.get_logger().info("Using pre-computed grasp pose")
            
            # Step 2: Use robot coordinates for grasping
            prefix = f"/{self.repetition_id}" if self.repetition_id else ""
            grasp_pose = blackboard.get(f"{prefix}/grasp_pose_robot")
            if grasp_pose is None:
                self.node.get_logger().error("No grasp_pose_robot found in blackboard")
                return py_trees.common.Status.FAILURE
            self.node.get_logger().info("Using robot coordinates for grasping")
            
            # Calculate pre-grasp position (slightly above the object)
            pre_grasp_x = grasp_pose.position.x
            pre_grasp_y = grasp_pose.position.y
            pre_grasp_z = grasp_pose.position.z + 0.3  # 3cm above
            final_pick_z = pre_grasp_z - 0.2
            
            # Extract yaw (rz) from Dex-Net 2 grasp orientation, keep rx and ry fixed
            grasp_rx, grasp_ry, grasp_rz = self.camera_transformer.quaternion_to_euler_angles(grasp_pose.orientation)
            # Use home orientation for rx and ry, only use Dex-Net 2 yaw
            grasp_rx = self.robot_controller.home_rx  # Fixed roll
            grasp_ry = self.robot_controller.home_ry  # Fixed pitch
            self.node.get_logger().info(f"Using Dex-Net 2 yaw only: rx={grasp_rx:.1f}° (fixed), ry={grasp_ry:.1f}° (fixed), rz={grasp_rz:.1f}° (from Dex-Net 2)")
            
            # Step 3: Move to pre-grasp position
            self.node.get_logger().info("Step 3: Moving to pre-grasp position...")
            success = self.robot_controller.move_to_pose(
                pre_grasp_x, pre_grasp_y, pre_grasp_z,
                rx=grasp_rx, ry=grasp_ry, rz=grasp_rz,
                speed=40.0
            )
            
            if not success:
                self.node.get_logger().error("Failed to move to pre-grasp position")
                return py_trees.common.Status.FAILURE
            
            # Step 4: Open gripper
            self.node.get_logger().info("Step 4: Opening gripper...")
            gripper_success = self.robot_controller.open_gripper()
            
            if not gripper_success:
                self.node.get_logger().error("Failed to open gripper")
                return py_trees.common.Status.FAILURE
            
            # Wait for gripper to open
            time.sleep(1.0)
            
            # Step 5: Move to grasp position
            self.node.get_logger().info("Step 5: Moving to grasp position...")
            success = self.robot_controller.move_to_pose(
                grasp_pose.position.x,
                grasp_pose.position.y,
                final_pick_z,#grasp_pose.position.z, #final_pick_z
                rx=grasp_rx, ry=grasp_ry, rz=grasp_rz,
                speed=40.0
            )
            
            if not success:
                self.node.get_logger().error("Failed to move to grasp position")
                return py_trees.common.Status.FAILURE
            
            # Step 6: Close gripper to grasp the object
            self.node.get_logger().info("Step 6: Closing gripper...")
            gripper_success = self.robot_controller.close_gripper()
            
            if not gripper_success:
                self.node.get_logger().error("Failed to close gripper")
                return py_trees.common.Status.FAILURE
            
            # Wait for gripper to close
            time.sleep(2.0)
            
            # Step 7: Lift object (move back to pre-grasp position)
            self.node.get_logger().info("Step 7: Lifting object...")
            success = self.robot_controller.move_to_pose(
                pre_grasp_x, pre_grasp_y, pre_grasp_z,
                rx=grasp_rx, ry=grasp_ry, rz=grasp_rz,
                speed=40.0
            )
            
            if success:
                self.node.get_logger().info("Successfully picked object!")
                
                # Clear grasp visualization after successful pick
                if self.grasp_visualizer is not None:
                    try:
                        self.grasp_visualizer.clear_grasp_visualization()
                        self.node.get_logger().info("🧹 Cleared grasp visualization")
                    except Exception as viz_error:
                        self.node.get_logger().warn(f"Failed to clear grasp visualization: {viz_error}")
                
                # Reset behavior-specific blackboard keys to prevent stale data in subsequent behaviors
                self._reset_behavior_blackboard()
                
                # Mark behavior as completed
                self.feedback_message = "Pick completed successfully"
                
                return py_trees.common.Status.SUCCESS
            else:
                self.node.get_logger().error("Failed to lift object")
                return py_trees.common.Status.FAILURE
                
        except Exception as e:
            self.node.get_logger().error(f"PickObject failed: {e}")
            return py_trees.common.Status.FAILURE
    
    def _reset_behavior_blackboard(self):
        """Reset behavior-specific blackboard keys to prevent stale data"""
        try:
            blackboard = py_trees.blackboard.Blackboard()
            
            # Keys that should be reset after successful pick
            behavior_keys = [
                '/grasp_pose_robot',
                '/grasp_pose', 
                '/grasp_confidence',
                '/object_bbox',
                '/object_position',
                '/object_position_robot',
                '/object_name',
                '/detection_confidence'
            ]
            
            cleared_keys = []
            for key in behavior_keys:
                if blackboard.exists(key):
                    blackboard.unset(key)
                    cleared_keys.append(key)
            
            if cleared_keys:
                self.node.get_logger().info(f"Reset behavior-specific blackboard keys: {cleared_keys}")
            else:
                self.node.get_logger().info("No behavior-specific keys to reset")
                
        except Exception as e:
            self.node.get_logger().error(f"Error resetting behavior blackboard: {e}")


class DetectTarget(py_trees.behaviour.Behaviour):
    """Behavior tree node for detecting target placement location"""
    
    def __init__(self, name, target_name="target", repetition_id=None):
        super(DetectTarget, self).__init__(name)
        self.target_name = target_name
        self.repetition_id = repetition_id or ""
        self.node = None
        self.detect_service = None
        
    def setup(self, **kwargs):
        """Setup the behavior node"""
        self.node = kwargs.get('node')
        if self.node is None:
             import time
             unique_id = int(time.time() * 1000) % 10000  # Last 4 digits of timestamp
             # Sanitize target name for node name (remove newlines and invalid characters)
             sanitized_name = re.sub(r'[^a-zA-Z0-9_]', '_', self.target_name)
             self.node = rclpy.create_node(f'detect_target_{sanitized_name}_{unique_id}')
        
        self.detect_service = self.node.create_client(
            DetectObjects,
            '/perception/detect_objects'
        )
        
        # Wait for service
        while not self.detect_service.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info('Waiting for detect_objects service...')
    
    def update(self):
        """Execute the target detection behavior"""
        try:
            # Check if detection is already completed
            if hasattr(self, 'detection_completed') and self.detection_completed:
                return py_trees.common.Status.SUCCESS
            
            # Check if we already have a detection in progress
            if not hasattr(self, 'detection_started'):
                self.detection_started = True
                self.node.get_logger().info(f"🔍 Starting target detection for {self.target_name}...")
                
                # Timing disabled: previously set /timing/detect_target_start here
                
                request = DetectObjects.Request()
                request.query = self.target_name
                
                # Use async call with timeout handling
                try:
                    self.detect_future = self.detect_service.call_async(request)
                    self.node.get_logger().info(f"🔄 Target detection request sent for {self.target_name}")
                    return py_trees.common.Status.RUNNING
                    
                except Exception as service_error:
                    self.node.get_logger().error(f"❌ Failed to start target detection service call: {service_error}")
                    self.detection_started = False
                    return py_trees.common.Status.FAILURE
            
            # Check if detection is complete
            if hasattr(self, 'detect_future'):
                # Manually spin the node once to process any pending callbacks
                rclpy.spin_once(self.node, timeout_sec=0.1)
                
                if self.detect_future.done():
                    try:
                        response = self.detect_future.result()
                        self.node.get_logger().info(f"📥 Received target detection response for {self.target_name}")
                        
                        if response is not None and len(response.object_names) > 0:
                            # Store target information in blackboard with repetition namespace
                            blackboard = py_trees.blackboard.Blackboard()
                            prefix = f"/{self.repetition_id}" if self.repetition_id else ""
                            blackboard.set(f"{prefix}/target_name", self.target_name)
                            blackboard.set(f"{prefix}/target_bbox", response.boxes[:4])  # First target bbox
                            blackboard.set(f"{prefix}/target_confidence", response.scores[0])
                            
                            # Transform target position to robot coordinates for visualization
                            camera_transformer = CameraRobotTransformer()
                            
                            # Convert pixel coordinates to 3D coordinates 
                            pixel_x = response.positions[0].x
                            pixel_y = response.positions[0].y
                            depth = response.positions[0].z
                            
                            # Camera intrinsics (same as grasp estimation server)
                            focal_length_x = 608.28  # pixels
                            focal_length_y = 608.73  # pixels
                            principal_point_x = 322.55  # pixels
                            principal_point_y = 242.21  # pixels
                            image_width = 640    # pixels
                            image_height = 480   # pixels
                            
                            # Convert pixel coordinates to normalized coordinates using actual principal point
                            norm_x = (pixel_x - principal_point_x) / focal_length_x
                            norm_y = (pixel_y - principal_point_y) / focal_length_y
                            
                            # Calculate 3D position (corrected formula)
                            import math
                            # The normalized coordinates already represent the angle from camera center
                            world_x = norm_x * depth
                            world_y = norm_y * depth
                            world_z = depth
                            
                            # Store the calculated 3D position (not pixel coordinates)
                            target_3d_position = Point()
                            target_3d_position.x = float(world_x)
                            target_3d_position.y = float(world_y) 
                            target_3d_position.z = float(world_z)
                            blackboard.set(f"{prefix}/target_position", target_3d_position)
                            
                            # Create a Pose object from the 3D Point for robot coordinate transformation
                            target_pose_camera = Pose()
                            target_pose_camera.position = target_3d_position
                            target_pose_camera.orientation.w = 1.0  # Identity quaternion
                            
                            target_position_robot = camera_transformer.transform_pose_camera_to_robot(target_pose_camera)
                            blackboard.set(f"{prefix}/target_position_robot", target_position_robot)
                            
                            self.node.get_logger().info(f"✅ Successfully detected target {self.target_name} with confidence {response.scores[0]}")
                            self.node.get_logger().info(f"📍 Camera position (3D): [{world_x:.3f}, {world_y:.3f}, {world_z:.3f}]")
                            self.node.get_logger().info(f"📍 Camera position (pixels): [{pixel_x:.1f}, {pixel_y:.1f}, {depth:.3f}]")
                            
                            # Timing disabled: previously set /timing/detect_target_end here
                            
                            # Mark as completed and clean up
                            self.detection_completed = True
                            self.detection_started = False
                            del self.detect_future
                            return py_trees.common.Status.SUCCESS
                        else:
                            self.node.get_logger().warn(f"❌ No {self.target_name} detected in response")
                            # Timing disabled: previously set /timing/detect_target_end' here (failure case)
                            # Clean up
                            self.detection_completed = True
                            self.detection_started = False
                            del self.detect_future
                            return py_trees.common.Status.FAILURE
                            
                    except Exception as result_error:
                        self.node.get_logger().error(f"❌ Error processing target detection result: {result_error}")
                        # Timing disabled: previously set /timing/detect_target_end here (error case)
                        # Clean up
                        self.detection_started = False
                        del self.detect_future
                        return py_trees.common.Status.FAILURE
                else:
                    # Still waiting for response
                    self.node.get_logger().info(f"⏳ Still waiting for {self.target_name} target detection response...")
                    return py_trees.common.Status.RUNNING
            else:
                # This shouldn't happen, but handle it gracefully
                self.node.get_logger().error(f"❌ Lost target detection future for {self.target_name}")
                self.detection_started = False
                return py_trees.common.Status.FAILURE
                
        except Exception as e:
            self.node.get_logger().error(f"❌ DetectTarget failed with exception: {e}")
            # Clean up
            if hasattr(self, 'detection_started'):
                self.detection_started = False
            if hasattr(self, 'detect_future'):
                del self.detect_future
            return py_trees.common.Status.FAILURE


class PlaceAtTarget(py_trees.behaviour.Behaviour):
    """Behavior tree node for placing objects at detected target locations with Doosan robot"""
    
    def __init__(self, name, repetition_id=None):
        super(PlaceAtTarget, self).__init__(name)
        self.repetition_id = repetition_id or ""
        self.node = None
        self.robot_controller = None
        self.grasp_service = None
        self.camera_transformer = CameraRobotTransformer()
        self.grasp_visualizer = None
        
    def setup(self, **kwargs):
        """Setup the behavior node"""
        self.node = kwargs.get('node')
        if self.node is None:
            import time
            unique_id = int(time.time() * 1000) % 10000  # Last 4 digits of timestamp
            self.node = rclpy.create_node(f'place_at_target_{unique_id}')
        
        self.robot_controller = DoosanRobotController()
        
        # Setup grasp estimation service
        self.grasp_service = self.node.create_client(
            EstimateGrasp,
            '/perception/estimate_grasp'
        )
        
        # Wait for grasp service
        while not self.grasp_service.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info('Waiting for estimate_grasp service...')
        
        # Initialize grasp visualizer if available
        if GraspVisualizer is not None:
            try:
                self.grasp_visualizer = GraspVisualizer()
                self.node.get_logger().info("Grasp visualizer initialized")
            except Exception as e:
                self.node.get_logger().warn(f"Failed to initialize grasp visualizer: {e}")
                self.grasp_visualizer = None
    
    def update(self):
        """Execute the place at target behavior"""
        try:
            blackboard = py_trees.blackboard.Blackboard()
            
            # Check if placement is already completed
            if hasattr(self, 'placement_completed') and self.placement_completed:
                return py_trees.common.Status.SUCCESS
            
            # Step 1: Calculate placement pose from target detection data
            if not blackboard.exists('/placement_pose_robot'):
                self.node.get_logger().info("Step 1: Calculating placement pose from target detection...")
                
                # Check for target detection data in blackboard with repetition namespace
                prefix = f"/{self.repetition_id}" if self.repetition_id else ""
                if not blackboard.exists(f"{prefix}/target_bbox") or not blackboard.exists(f"{prefix}/target_position"):
                    self.node.get_logger().error("No target detection data available for placement")
                    self.node.get_logger().error(f"Available blackboard keys: {blackboard.keys()}")
                    return py_trees.common.Status.FAILURE
                
                # Get target position from detection
                target_position = blackboard.get(f"{prefix}/target_position")
                target_bbox = blackboard.get(f"{prefix}/target_bbox")
                
                # Create simple placement pose using target centroid depth with offset
                placement_pose_camera = Pose()
                placement_pose_camera.position.x = target_position.x
                placement_pose_camera.position.y = target_position.y
                placement_pose_camera.position.z = target_position.z   # 5cm above target surface
                placement_pose_camera.orientation.w = 1.0  # Identity quaternion (no rotation)
                
                # Transform placement pose from camera coordinates to robot coordinates
                robot_placement_pose = self.camera_transformer.transform_pose_camera_to_robot(placement_pose_camera)
                blackboard.set(f"{prefix}/placement_pose_robot", robot_placement_pose)
                
                self.node.get_logger().info(f"Calculated placement pose from target detection")
                self.node.get_logger().info(f"Camera placement pose: [{placement_pose_camera.position.x:.3f}, {placement_pose_camera.position.y:.3f}, {placement_pose_camera.position.z:.3f}]")
                self.node.get_logger().info(f"Robot placement pose: [{robot_placement_pose.position.x:.3f}, {robot_placement_pose.position.y:.3f}, {robot_placement_pose.position.z:.3f}]")
                
                # Visualize placement pose before execution
                if self.grasp_visualizer is not None:
                    try:
                        target_name = blackboard.get(f"{prefix}/target_name") if blackboard.exists(f"{prefix}/target_name") else "target"
                        target_position_robot = blackboard.get(f"{prefix}/target_position_robot")
                        
                        # Visualize the complete pre-placement sequence
                        self.grasp_visualizer.visualize_pre_grasp_sequence(
                            target_position_robot, robot_placement_pose, target_name
                        )
                        
                        self.node.get_logger().info("🎯 Placement pose visualization published to RViz")
                        
                    except Exception as viz_error:
                        self.node.get_logger().warn(f"Failed to visualize placement pose: {viz_error}")
            
            # Step 2: Use robot coordinates for placing
            prefix = f"/{self.repetition_id}" if self.repetition_id else ""
            placement_pose = blackboard.get(f"{prefix}/placement_pose_robot")
            if placement_pose is None:
                self.node.get_logger().error("No placement_pose_robot found in blackboard")
                return py_trees.common.Status.FAILURE
            self.node.get_logger().info("Using robot coordinates for placing at target")
            
            # Calculate positions
            pre_place_x = placement_pose.position.x
            pre_place_y = placement_pose.position.y
            pre_place_z = placement_pose.position.z + 0.3  # 3cm above target
            final_place_z = pre_place_z - 0.1
            
            # Use fixed home orientation for placement (no rotation needed)
            place_rx = self.robot_controller.home_rx  # Fixed roll
            place_ry = self.robot_controller.home_ry  # Fixed pitch
            place_rz = self.robot_controller.home_rz  # Fixed yaw
            self.node.get_logger().info(f"Using fixed home orientation for placement: rx={place_rx:.1f}°, ry={place_ry:.1f}°, rz={place_rz:.1f}°")
            
            # Step 3: Move to pre-place position
            if not hasattr(self, 'step'):
                self.step = 3
                
            if self.step == 3:
                self.node.get_logger().info("Step 3: Moving to pre-place position...")
                success = self.robot_controller.move_to_pose(
                    pre_place_x, pre_place_y, pre_place_z,
                    rx=place_rx, ry=place_ry, rz=place_rz,
                    speed=40.0
                )
                
                if success:
                    self.step = 4
                    return py_trees.common.Status.RUNNING
                else:
                    self.node.get_logger().error("Failed to move to pre-place position")
                    return py_trees.common.Status.FAILURE
            
            # Step 4: Move to place position
            elif self.step == 4:
                self.node.get_logger().info("Step 4: Moving to place position...")
                success = self.robot_controller.move_to_pose(
                    placement_pose.position.x,
                    placement_pose.position.y,
                    final_place_z,#placement_pose.position.z + 0.1,  # 1cm above target surface
                    rx=place_rx, ry=place_ry, rz=place_rz,
                    speed=40.0
                )
                
                if success:
                    self.step = 5
                    return py_trees.common.Status.RUNNING
                else:
                    self.node.get_logger().error("Failed to move to place position")
                    return py_trees.common.Status.FAILURE
            
            # Step 5: Open gripper
            elif self.step == 5:
                self.node.get_logger().info("Step 5: Opening gripper...")
                gripper_success = self.robot_controller.open_gripper()
                
                if gripper_success:
                    self.step = 6
                    time.sleep(1.0)  # Wait for gripper to open
                    return py_trees.common.Status.RUNNING
                else:
                    self.node.get_logger().error("Failed to open gripper")
                    return py_trees.common.Status.FAILURE
            
            # Step 6: Move away from target
            elif self.step == 6:
                self.node.get_logger().info("Step 6: Moving away from target...")
                success = self.robot_controller.move_to_pose(
                    pre_place_x, pre_place_y, pre_place_z,
                    rx=place_rx, ry=place_ry, rz=place_rz,
                    speed=40.0
                )
                
                if success:
                    self.node.get_logger().info("Successfully placed object at target")
                    
                    # Clear placement visualization after successful place
                    if self.grasp_visualizer is not None:
                        try:
                            self.grasp_visualizer.clear_grasp_visualization()
                            self.node.get_logger().info("🧹 Cleared placement visualization")
                        except Exception as viz_error:
                            self.node.get_logger().warn(f"Failed to clear placement visualization: {viz_error}")
                    
                    # Reset behavior-specific blackboard keys to prevent stale data in subsequent behaviors
                    self._reset_behavior_blackboard()
                    
                    # Mark as completed
                    self.placement_completed = True
                    self.step = 3  # Reset for next execution
                    
                    return py_trees.common.Status.SUCCESS
                else:
                    self.node.get_logger().error("Failed to move away from target")
                    return py_trees.common.Status.FAILURE
                    
            return py_trees.common.Status.RUNNING
                
        except Exception as e:
            self.node.get_logger().error(f"PlaceAtTarget failed: {e}")
            return py_trees.common.Status.FAILURE
    
    def _reset_behavior_blackboard(self):
        """Reset behavior-specific blackboard keys to prevent stale data"""
        try:
            blackboard = py_trees.blackboard.Blackboard()
            
            # Keys that should be reset after successful place
            behavior_keys = [
                '/placement_pose_robot',
                '/placement_pose', 
                '/placement_confidence',
                '/target_bbox',
                '/target_position', 
                '/target_position_robot',
                '/target_name',
                '/target_confidence'
            ]
            
            cleared_keys = []
            for key in behavior_keys:
                if blackboard.exists(key):
                    blackboard.unset(key)
                    cleared_keys.append(key)
            
            if cleared_keys:
                self.node.get_logger().info(f"Reset behavior-specific blackboard keys: {cleared_keys}")
            else:
                self.node.get_logger().info("No behavior-specific keys to reset")
                
        except Exception as e:
            self.node.get_logger().error(f"Error resetting behavior blackboard: {e}")


class MoveToHome(py_trees.behaviour.Behaviour):
    """Behavior tree node for moving robot to home position"""
    
    def __init__(self, name, repetition_id=None):
        super(MoveToHome, self).__init__(name)
        self.repetition_id = repetition_id or ""
        self.node = None
        self.robot_controller = None
        
    def setup(self, **kwargs):
        """Setup the behavior node"""
        self.node = kwargs.get('node')
        if self.node is None:
            import time
            unique_id = int(time.time() * 1000) % 10000  # Last 4 digits of timestamp
            self.node = rclpy.create_node(f'move_to_home_{unique_id}')
        
        self.robot_controller = DoosanRobotController()
    
    def update(self):
        """Execute the move to home behavior"""
        try:
            # Check if movement is already completed
            if hasattr(self, 'movement_completed') and self.movement_completed:
                return py_trees.common.Status.SUCCESS
            
            # Check if we already have a movement in progress
            if not hasattr(self, 'movement_started'):
                self.movement_started = True
                home_joints = self.robot_controller.get_home_position()
                
                self.node.get_logger().info("Moving to home position...")
                
                # Use blocking call but mark as completed immediately
                try:
                    success = self.robot_controller.move_to_joint_angles(home_joints, speed=50.0)
                    
                    if success:
                        self.node.get_logger().info("Successfully moved to home position")
                        self.movement_completed = True
                        self.movement_started = False
                        return py_trees.common.Status.SUCCESS
                    else:
                        self.node.get_logger().error("Failed to move to home position")
                        self.movement_completed = True
                        self.movement_started = False
                        return py_trees.common.Status.FAILURE
                        
                except Exception as service_error:
                    self.node.get_logger().error(f"❌ Failed to move to home position: {service_error}")
                    self.movement_started = False
                    return py_trees.common.Status.FAILURE
            
            # This should not be reached, but handle gracefully
            return py_trees.common.Status.RUNNING
                
        except Exception as e:
            self.node.get_logger().error(f"❌ MoveToHome failed with exception: {e}")
            # Clean up
            if hasattr(self, 'movement_started'):
                self.movement_started = False
            return py_trees.common.Status.FAILURE
