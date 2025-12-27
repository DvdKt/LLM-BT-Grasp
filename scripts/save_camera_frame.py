#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import time


class CameraFrameSaver(Node):
    """Save a single frame from the camera topic"""
    
    def __init__(self):
        super().__init__('camera_frame_saver')
        
        self.bridge = CvBridge()
        self.frame_saved = False
        
        # Subscribe to camera topic
        self.image_sub = self.create_subscription(
            Image,
            '/camera/camera/image_raw',
            self.image_callback,
            10
        )
        
        self.get_logger().info("Camera frame saver ready. Waiting for image...")
    
    def image_callback(self, msg):
        """Handle incoming camera images"""
        if self.frame_saved:
            return
            
        try:
            # Convert ROS image to OpenCV format
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            
            # Save the frame
            timestamp = int(time.time())
            filename = f"camera_frame_{timestamp}.jpg"
            cv2.imwrite(filename, cv_image)
            
            self.get_logger().info(f"Frame saved as: {filename}")
            self.get_logger().info(f"Image size: {cv_image.shape[1]}x{cv_image.shape[0]}")
            self.get_logger().info(f"Image type: {cv_image.dtype}")
            
            self.frame_saved = True
            
            # Shutdown after saving one frame
            rclpy.shutdown()
            
        except Exception as e:
            self.get_logger().error(f"Failed to save frame: {str(e)}")


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        saver = CameraFrameSaver()
        rclpy.spin(saver)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

