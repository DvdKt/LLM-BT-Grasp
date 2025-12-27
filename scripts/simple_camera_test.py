#!/usr/bin/env python3

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import threading
import time


class SimpleCameraTest(Node):
    """Simple camera test using OpenCV directly"""
    
    def __init__(self):
        super().__init__('simple_camera_test')
        
        self.bridge = CvBridge()
        self.cap = None
        self.running = False
        
        # Try to open RealSense camera
        self.init_camera()
        
        if self.cap is not None:
            # Create image publisher
            self.image_pub = self.create_publisher(Image, '/camera/color/image_raw', 10)
            
            # Start camera thread
            self.camera_thread = threading.Thread(target=self.camera_loop)
            self.camera_thread.daemon = True
            self.camera_thread.start()
            
            self.get_logger().info("Camera test started. Publishing to /camera/color/image_raw")
        else:
            self.get_logger().error("Failed to initialize camera")
    
    def init_camera(self):
        """Initialize camera using OpenCV"""
        try:
            # Try different camera indices
            for i in range(5):
                self.cap = cv2.VideoCapture(i)
                if self.cap.isOpened():
                    # Set resolution
                    self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    self.cap.set(cv2.CAP_PROP_FPS, 30)
                    
                    # Test if we can read a frame
                    ret, frame = self.cap.read()
                    if ret:
                        self.get_logger().info(f"Camera initialized on index {i}")
                        return
                    else:
                        self.cap.release()
                        self.cap = None
            
            self.get_logger().error("No camera found")
            
        except Exception as e:
            self.get_logger().error(f"Camera initialization failed: {e}")
    
    def camera_loop(self):
        """Camera capture loop"""
        self.running = True
        
        while self.running and self.cap is not None:
            try:
                ret, frame = self.cap.read()
                if ret:
                    # Convert BGR to RGB
                    frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    
                    # Convert to ROS message
                    msg = self.bridge.cv2_to_imgmsg(frame_rgb, encoding="rgb8")
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = "camera_link"
                    
                    # Publish
                    self.image_pub.publish(msg)
                
                time.sleep(0.033)  # ~30 FPS
                
            except Exception as e:
                self.get_logger().error(f"Camera loop error: {e}")
                break
        
        if self.cap is not None:
            self.cap.release()
    
    def destroy_node(self):
        """Cleanup"""
        self.running = False
        if self.cap is not None:
            self.cap.release()
        super().destroy_node()


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        node = SimpleCameraTest()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
