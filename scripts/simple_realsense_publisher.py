#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import numpy as np
import pyrealsense2 as rs


class SimpleRealSensePublisher(Node):
    """Simple RealSense camera publisher for ROS2"""
    
    def __init__(self):
        super().__init__('simple_realsense_publisher')
        
        # Declare parameters
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 30)
        
        # Get parameters
        self.width = self.get_parameter('width').get_parameter_value().integer_value
        self.height = self.get_parameter('height').get_parameter_value().integer_value
        self.fps = self.get_parameter('fps').get_parameter_value().integer_value
        
        # Depth temporal low-pass filter parameters
        self.declare_parameter('enable_depth_temporal_filter', True)
        self.declare_parameter('depth_alpha', 0.4)  # 0<alpha<=1, higher=more responsive
        self.enable_depth_temporal_filter = self.get_parameter('enable_depth_temporal_filter').get_parameter_value().bool_value
        self.depth_alpha = float(self.get_parameter('depth_alpha').get_parameter_value().double_value)
        
        # Image processing
        self.bridge = CvBridge()
        
        # Publishers
        self.color_pub = self.create_publisher(Image, '/camera/color/image_raw', 10)
        self.depth_pub = self.create_publisher(Image, '/camera/depth/image_rect_raw', 10)
        self.color_info_pub = self.create_publisher(CameraInfo, '/camera/color/camera_info', 10)
        self.depth_info_pub = self.create_publisher(CameraInfo, '/camera/depth/camera_info', 10)
        
        # RealSense pipeline
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        
        # Previous depth frame cache for temporal filtering (in mm, uint16)
        self._prev_depth_mm = None
        
        # Configure streams
        self.config.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
        self.config.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)
        
        # Start pipeline
        try:
            self.profile = self.pipeline.start(self.config)
            self.get_logger().info("RealSense camera started successfully!")
            
            # Get camera intrinsics
            color_stream = self.profile.get_stream(rs.stream.color)
            depth_stream = self.profile.get_stream(rs.stream.depth)
            
            self.color_intrinsics = color_stream.as_video_stream_profile().get_intrinsics()
            self.depth_intrinsics = depth_stream.as_video_stream_profile().get_intrinsics()
            
            self.get_logger().info(f"Color stream: {self.width}x{self.height} @ {self.fps}fps")
            self.get_logger().info(f"Depth stream: {self.width}x{self.height} @ {self.fps}fps")
            
        except Exception as e:
            self.get_logger().error(f"Failed to start RealSense camera: {e}")
            return
        
        # Create timer for publishing
        self.timer = self.create_timer(1.0/self.fps, self.publish_frames)
        
        self.get_logger().info("Simple RealSense publisher ready!")
    
    def publish_frames(self):
        """Publish camera frames"""
        try:
            # Wait for frames
            frames = self.pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            
            if not color_frame or not depth_frame:
                return
            
            # Convert to numpy arrays
            color_image = np.asanyarray(color_frame.get_data())
            depth_image = np.asanyarray(depth_frame.get_data())
            
            # Apply temporal low-pass filter on depth (exponential moving average)
            if self.enable_depth_temporal_filter:
                try:
                    if (self._prev_depth_mm is not None and
                        self._prev_depth_mm.shape == depth_image.shape and
                        depth_image.dtype == np.uint16):
                        # Work in float32 to avoid overflow during blending, units: mm
                        prev = self._prev_depth_mm.astype(np.float32)
                        curr = depth_image.astype(np.float32)
                        alpha = np.clip(self.depth_alpha, 0.0, 1.0)
                        # Preserve zeros (invalid depth) from current frame to avoid smearing invalids
                        valid_mask = (curr > 0)
                        blended = prev
                        blended[valid_mask] = alpha * curr[valid_mask] + (1.0 - alpha) * prev[valid_mask]
                        depth_image = blended.astype(np.uint16)
                        self._prev_depth_mm = depth_image.copy()
                    else:
                        # Initialize cache
                        self._prev_depth_mm = depth_image.copy()
                except Exception as e:
                    self.get_logger().warn(f"Depth temporal filter failed: {e}")
            
            # Convert to ROS2 messages
            color_msg = self.bridge.cv2_to_imgmsg(color_image, encoding="bgr8")
            depth_msg = self.bridge.cv2_to_imgmsg(depth_image, encoding="passthrough")
            
            # Set timestamps
            timestamp = self.get_clock().now().to_msg()
            color_msg.header.stamp = timestamp
            color_msg.header.frame_id = "camera_color_optical_frame"
            depth_msg.header.stamp = timestamp
            depth_msg.header.frame_id = "camera_depth_optical_frame"
            
            # Create camera info messages
            color_info = self.create_camera_info(self.color_intrinsics, timestamp, "camera_color_optical_frame")
            depth_info = self.create_camera_info(self.depth_intrinsics, timestamp, "camera_depth_optical_frame")
            
            # Publish
            self.color_pub.publish(color_msg)
            self.depth_pub.publish(depth_msg)
            self.color_info_pub.publish(color_info)
            self.depth_info_pub.publish(depth_info)
            
        except Exception as e:
            self.get_logger().error(f"Error publishing frames: {e}")
    
    def create_camera_info(self, intrinsics, timestamp, frame_id):
        """Create camera info message from intrinsics"""
        info = CameraInfo()
        info.header.stamp = timestamp
        info.header.frame_id = frame_id
        info.width = intrinsics.width
        info.height = intrinsics.height
        info.distortion_model = "plumb_bob"
        
        # Camera matrix (3x3)
        info.k = [
            intrinsics.fx, 0.0, intrinsics.ppx,
            0.0, intrinsics.fy, intrinsics.ppy,
            0.0, 0.0, 1.0
        ]
        
        # Distortion coefficients
        info.d = list(intrinsics.coeffs)
        
        # Rectification matrix (identity for unrectified images)
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        
        # Projection matrix (3x4)
        info.p = [
            intrinsics.fx, 0.0, intrinsics.ppx, 0.0,
            0.0, intrinsics.fy, intrinsics.ppy, 0.0,
            0.0, 0.0, 1.0, 0.0
        ]
        
        return info
    
    def destroy_node(self):
        """Clean up RealSense pipeline"""
        if hasattr(self, 'pipeline'):
            self.pipeline.stop()
        super().destroy_node()


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        publisher = SimpleRealSensePublisher()
        rclpy.spin(publisher)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

