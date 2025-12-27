#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import time


class CameraInfo(Node):
    """Get basic camera information and test the feed"""
    
    def __init__(self):
        super().__init__('camera_info')
        
        self.bridge = CvBridge()
        self.image_count = 0
        self.start_time = time.time()
        
        # Subscribe to camera topic
        self.image_sub = self.create_subscription(
            Image,
            '/camera/camera/image_raw',
            self.image_callback,
            10
        )
        
        self.get_logger().info("Camera info node started. Collecting data for 10 seconds...")
        
        # Set a timer to stop after 10 seconds
        self.timer = self.create_timer(10.0, self.stop_collection)
    
    def image_callback(self, msg):
        """Handle incoming camera images"""
        self.image_count += 1
        
        if self.image_count == 1:
            # First image - get basic info
            self.get_logger().info("=" * 50)
            self.get_logger().info("CAMERA INFORMATION")
            self.get_logger().info("=" * 50)
            self.get_logger().info(f"Image encoding: {msg.encoding}")
            self.get_logger().info(f"Image size: {msg.width} x {msg.height}")
            self.get_logger().info(f"Image step: {msg.step}")
            self.get_logger().info(f"Image data size: {len(msg.data)} bytes")
            
            # Convert to OpenCV and get more info
            try:
                cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
                self.get_logger().info(f"OpenCV image shape: {cv_image.shape}")
                self.get_logger().info(f"OpenCV image dtype: {cv_image.dtype}")
                
                # Get some basic statistics
                mean_color = np.mean(cv_image, axis=(0, 1))
                self.get_logger().info(f"Mean color (BGR): {mean_color}")
                
            except Exception as e:
                self.get_logger().error(f"Failed to convert image: {e}")
        
        # Calculate and log frame rate every 30 frames
        if self.image_count % 30 == 0:
            elapsed = time.time() - self.start_time
            fps = self.image_count / elapsed
            self.get_logger().info(f"Received {self.image_count} frames in {elapsed:.1f}s (FPS: {fps:.1f})")
    
    def stop_collection(self):
        """Stop collecting data and print summary"""
        elapsed = time.time() - self.start_time
        avg_fps = self.image_count / elapsed if elapsed > 0 else 0
        
        self.get_logger().info("=" * 50)
        self.get_logger().info("CAMERA SUMMARY")
        self.get_logger().info("=" * 50)
        self.get_logger().info(f"Total frames received: {self.image_count}")
        self.get_logger().info(f"Collection time: {elapsed:.1f} seconds")
        self.get_logger().info(f"Average FPS: {avg_fps:.1f}")
        self.get_logger().info("=" * 50)
        
        rclpy.shutdown()


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        info_node = CameraInfo()
        rclpy.spin(info_node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

