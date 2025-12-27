#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from llm_bt_grasp.srv import DetectObjects
import time


class DetectObjectsTestClient(Node):
    """Test client for the detect objects service"""
    
    def __init__(self):
        super().__init__('detect_objects_test_client')
        
        # Create service client
        self.client = self.create_client(DetectObjects, '/perception/detect_objects')
        
        # Wait for service to be available
        self.get_logger().info("Waiting for detect objects service...")
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Service not available, waiting...")
        
        self.get_logger().info("Service is available!")
    
    def test_detection(self, query):
        """Test object detection with a given query"""
        self.get_logger().info(f"Testing detection for: '{query}'")
        
        # Create request
        request = DetectObjects.Request()
        request.query = query
        
        # Call service
        try:
            future = self.client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            
            if future.done():
                response = future.result()
                self.print_results(query, response)
                return response
            else:
                self.get_logger().error("Service call timed out")
                return None
                
        except Exception as e:
            self.get_logger().error(f"Service call failed: {e}")
            return None
    
    def print_results(self, query, response):
        """Print detection results in a readable format"""
        self.get_logger().info("=" * 50)
        self.get_logger().info(f"Detection Results for: '{query}'")
        self.get_logger().info("=" * 50)
        
        num_objects = len(response.object_names)
        self.get_logger().info(f"Number of objects detected: {num_objects}")
        
        if num_objects == 0:
            self.get_logger().info("No objects detected.")
            return
        
        for i in range(num_objects):
            self.get_logger().info(f"\nObject {i+1}:")
            self.get_logger().info(f"  Name: {response.object_names[i]}")
            self.get_logger().info(f"  Score: {response.scores[i]:.3f}")
            
            # Extract bounding box coordinates (x1, y1, x2, y2)
            bbox_start = i * 4
            x1, y1, x2, y2 = response.boxes[bbox_start:bbox_start+4]
            self.get_logger().info(f"  Bounding Box: ({x1:.1f}, {y1:.1f}) to ({x2:.1f}, {y2:.1f})")
            self.get_logger().info(f"  Box Size: {x2-x1:.1f} x {y2-y1:.1f}")
            
            # Extract centroid coordinates
            centroid_start = i * 2
            cx, cy = response.centroids[centroid_start:centroid_start+2]
            self.get_logger().info(f"  Centroid: ({cx:.1f}, {cy:.1f})")
            
            # Position in 3D space
            pos = response.positions[i]
            self.get_logger().info(f"  Position: ({pos.x:.3f}, {pos.y:.3f}, {pos.z:.3f})")
        
        self.get_logger().info("=" * 50)


def main(args=None):
    """Main function to run the test client"""
    rclpy.init(args=args)
    
    try:
        client = DetectObjectsTestClient()
        
        # Test queries
        test_queries = [
            "red object",
            "blue object", 
            "green object",
            "yellow object",
            "orange object",
            "purple object",
            "pink object",
            "black object",
            "white object",
            "cup",
            "bottle",
            "ball",
            "box"
        ]
        
        client.get_logger().info("Starting detect objects service tests...")
        client.get_logger().info("Note: The service uses simple color-based detection")
        client.get_logger().info("Make sure you have a camera running and objects in view")
        
        # Test each query
        for query in test_queries:
            client.test_detection(query)
            time.sleep(1)  # Small delay between tests
        
        # Interactive mode
        client.get_logger().info("\nEntering interactive mode...")
        client.get_logger().info("Type your queries (or 'quit' to exit):")
        
        while True:
            try:
                user_query = input("Query: ").strip()
                if user_query.lower() in ['quit', 'exit', 'q']:
                    break
                if user_query:
                    client.test_detection(user_query)
            except KeyboardInterrupt:
                break
            except EOFError:
                break
        
        client.get_logger().info("Test completed.")
        
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
