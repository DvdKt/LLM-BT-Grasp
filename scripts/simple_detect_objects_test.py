#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from llm_bt_grasp.srv import DetectObjects


def test_detect_objects_service():
    """Simple test function for the detect objects service"""
    
    # Initialize ROS2
    rclpy.init()
    
    try:
        # Create a node
        node = Node('simple_test_client')
        
        # Create service client
        client = node.create_client(DetectObjects, '/perception/detect_objects')
        
        # Wait for service
        node.get_logger().info("Waiting for detect objects service...")
        if not client.wait_for_service(timeout_sec=5.0):
            node.get_logger().error("Service not available!")
            return False
        
        node.get_logger().info("Service found! Testing...")
        
        # Test with a simple query
        request = DetectObjects.Request()
        request.query = "red object"
        
        # Call service
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        
        if future.done():
            response = future.result()
            node.get_logger().info(f"Service call successful!")
            node.get_logger().info(f"Detected {len(response.object_names)} objects")
            
            for i, name in enumerate(response.object_names):
                node.get_logger().info(f"  Object {i+1}: {name} (score: {response.scores[i]:.3f})")
            
            return True
        else:
            node.get_logger().error("Service call timed out")
            return False
            
    except Exception as e:
        node.get_logger().error(f"Test failed: {e}")
        return False
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    success = test_detect_objects_service()
    if success:
        print("✅ Detect objects service test PASSED")
    else:
        print("❌ Detect objects service test FAILED")

