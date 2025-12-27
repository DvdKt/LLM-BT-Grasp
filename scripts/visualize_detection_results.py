#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from llm_bt_grasp.srv import DetectObjects
from cv_bridge import CvBridge
import cv2
import numpy as np


class DetectionVisualizer(Node):
    """Visualize camera feed with object detection results"""
    
    def __init__(self):
        super().__init__('detection_visualizer')
        
        # Declare parameters
        self.declare_parameter('camera_topic', '/camera/color/image_raw')
        self.declare_parameter('detection_service', '/perception/detect_objects')
        
        # Get parameters
        self.camera_topic = self.get_parameter('camera_topic').get_parameter_value().string_value
        self.detection_service = self.get_parameter('detection_service').get_parameter_value().string_value
        
        # Image processing
        self.bridge = CvBridge()
        self.latest_image = None
        
        # Subscribe to camera topic
        self.image_sub = self.create_subscription(
            Image,
            self.camera_topic,
            self.image_callback,
            10
        )
        
        # Service client
        self.detection_client = self.create_client(DetectObjects, self.detection_service)
        
        # Wait for service
        self.get_logger().info("Waiting for detection service...")
        while not self.detection_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Service not available, waiting...")
        
        self.get_logger().info("Detection service available!")
        
        # Create OpenCV window
        cv2.namedWindow('Object Detection', cv2.WINDOW_AUTOSIZE)
        
        # Detection queries to cycle through
        self.queries = ['red object', 'blue object', 'green object', 'yellow object', 'orange object']
        self.current_query_index = 0
        self.latest_detections = []
        self.current_query = ""
        
        self.get_logger().info("Detection visualizer ready!")
        self.get_logger().info("Controls: 'q'=quit, 'n'=next query & detect, 'd'=detect current query, 'i'=input custom query, 's'=save frame")
        
        # Auto-trigger initial detection after a short delay
        self.create_timer(2.0, self.auto_initial_detection)
    
    def auto_initial_detection(self):
        """Automatically perform initial detection with 'keyboard' query"""
        if self.latest_image is not None:
            self.get_logger().info("Auto-triggering initial detection with 'keyboard' query")
            self.perform_detection(self.latest_image, "keyboard")
    
    def image_callback(self, msg):
        """Handle incoming camera images"""
        try:
            # Convert ROS image to OpenCV format
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            self.latest_image = cv_image.copy()
            
            # Display the image with current detections
            self.display_image_with_detections(cv_image)
            
            # Handle key presses
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                self.get_logger().info("Quit requested")
                rclpy.shutdown()
            elif key == ord('n'):
                # Perform detection with next query
                self.current_query_index = (self.current_query_index + 1) % len(self.queries)
                new_query = self.queries[self.current_query_index]
                self.get_logger().info(f"Switching to query: {new_query}")
                self.perform_detection(cv_image, new_query)
            elif key == ord('d'):
                # Perform detection with current query
                current_query = self.queries[self.current_query_index]
                self.get_logger().info(f"Detecting with query: {current_query}")
                self.perform_detection(cv_image, current_query)
            elif key == ord('i'):
                # Input custom query
                self.input_custom_query(cv_image)
            elif key == ord('s'):
                # Save current frame
                timestamp = int(self.get_clock().now().nanoseconds / 1e9)
                filename = f"detection_frame_{timestamp}.jpg"
                cv2.imwrite(filename, cv_image)
                self.get_logger().info(f"Frame saved as: {filename}")
            
        except Exception as e:
            self.get_logger().error(f"Failed to process image: {str(e)}")
    
    def perform_detection(self, cv_image, query):
        """Perform object detection on the current image with given query"""
        if self.latest_image is None:
            return
        
        try:
            # Create request
            request = DetectObjects.Request()
            request.query = query
            
            # Call service
            future = self.detection_client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
            
            if future.done():
                response = future.result()
                self.latest_detections = response
                self.current_query = query
                self.get_logger().info(f"Detection completed for: {query}")
            else:
                self.get_logger().warn("Detection service call timed out")
                
        except Exception as e:
            self.get_logger().error(f"Detection failed: {e}")
    
    def display_image_with_detections(self, cv_image):
        """Display image with current detection results"""
        # Draw current detections if available
        if self.latest_detections and self.current_query:
            self.draw_detections(cv_image, self.latest_detections, self.current_query)
            # Save detection result image
            timestamp = int(self.get_clock().now().nanoseconds / 1e9)
            filename = f"detection_result_{timestamp}.jpg"
            cv2.imwrite(filename, cv_image)
            self.get_logger().info(f"Detection result saved as: {filename}")
        
        # Display the image
        cv2.imshow('Object Detection', cv_image)
    
    def input_custom_query(self, cv_image):
        """Input custom query from user"""
        try:
            # Close OpenCV window temporarily to avoid conflicts
            cv2.destroyAllWindows()
            
            # Get input from user
            custom_query = input("Enter your detection query: ").strip()
            
            if custom_query:
                self.get_logger().info(f"Custom query entered: '{custom_query}'")
                self.perform_detection(cv_image, custom_query)
            else:
                self.get_logger().info("No query entered, keeping current detection")
            
            # Recreate OpenCV window
            cv2.namedWindow('Object Detection', cv2.WINDOW_AUTOSIZE)
            
        except Exception as e:
            self.get_logger().error(f"Failed to input custom query: {e}")
            # Recreate OpenCV window in case of error
            cv2.namedWindow('Object Detection', cv2.WINDOW_AUTOSIZE)
    
    def draw_detections(self, cv_image, response, query):
        """Draw detection results on the image"""
        num_objects = len(response.object_names)
        
        # Add query info
        cv2.putText(cv_image, f"Query: {query}", (10, 30), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.putText(cv_image, f"Detected: {num_objects} objects", (10, 60), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        
        if num_objects == 0:
            return
        
        # Draw each detection
        for i in range(num_objects):
            # Extract bounding box coordinates (x1, y1, x2, y2)
            bbox_start = i * 4
            x1, y1, x2, y2 = response.boxes[bbox_start:bbox_start+4]
            x1, y1, x2, y2 = int(x1), int(y1), int(x2), int(y2)
            
            # Extract centroid coordinates
            centroid_start = i * 2
            cx, cy = response.centroids[centroid_start:centroid_start+2]
            cx, cy = int(cx), int(cy)
            
            # Draw bounding box
            cv2.rectangle(cv_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
            
            # Draw centroid
            cv2.circle(cv_image, (cx, cy), 5, (0, 0, 255), -1)
            
            # Draw label
            label = f"{response.object_names[i]} ({response.scores[i]:.2f})"
            cv2.putText(cv_image, label, (x1, y1-10), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    
    def destroy_node(self):
        """Clean up OpenCV windows"""
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        visualizer = DetectionVisualizer()
        rclpy.spin(visualizer)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
