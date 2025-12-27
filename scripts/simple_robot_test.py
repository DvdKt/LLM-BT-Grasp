#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from dsr_msgs2.srv import MoveJoint, MoveLine, SetToolDigitalOutput
import time


class SimpleRobotTest(Node):
    """Simple robot test for Doosan robot"""
    
    def __init__(self):
        super().__init__('simple_robot_test')
        
        # Service clients
        self.move_joint_client = self.create_client(MoveJoint, '/dsr01/motion/move_joint')
        self.move_line_client = self.create_client(MoveLine, '/dsr01/motion/move_line')
        self.gripper_client = self.create_client(SetToolDigitalOutput, '/dsr01/io/set_tool_digital_output')
        
        self.get_logger().info("Simple Robot Test Node Started")
        
    def wait_for_services(self, timeout=10.0):
        """Wait for robot services"""
        self.get_logger().info("Waiting for robot services...")
        
        services = [
            (self.move_joint_client, "move_joint"),
            (self.move_line_client, "move_line"),
            (self.gripper_client, "set_tool_digital_output")
        ]
        
        for service, name in services:
            if service.wait_for_service(timeout_sec=timeout):
                self.get_logger().info(f"✅ {name} service available")
            else:
                self.get_logger().warn(f"❌ {name} service not available")
                return False
        
        return True
    
    def test_move_joint(self):
        """Test joint movement"""
        self.get_logger().info("Testing joint movement...")
        
        # Home position
        home_joints = [0.0, -20.0, 110.0, 0.0, 60.0, 0.0]
        
        request = MoveJoint.Request()
        request.pos = home_joints
        request.vel = 20.0
        request.acc = 50.0
        request.time = 0.0
        request.radius = 0.0
        request.mode = 0
        request.blend_type = 0
        request.sync_type = 0

        future = self.move_joint_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        
        if future.result() is not None:
            result = future.result()
            if result.success:
                self.get_logger().info("✅ Joint movement successful")
                return True
            else:
                self.get_logger().error("❌ Joint movement failed")
                return False
        else:
            self.get_logger().error("❌ No response from joint service")
            return False
    
    def test_move_line(self):
        """Test linear movement"""
        self.get_logger().info("Testing linear movement...")
        
        # Safe pose
        safe_pose = [300.0, 0.0, 400.0, 0.0, 0.0, 0.0]  # mm and degrees
        
        request = MoveLine.Request()
        request.pos = safe_pose
        request.vel = [20.0, 50.0]  # [mm/sec, deg/sec]
        request.acc = [50.0, 50.0]   # [mm/sec2, deg/sec2]
        request.time = 0.0
        request.radius = 0.0
        request.ref = 0  # DR_BASE
        request.mode = 0  # DR_MV_MOD_ABS
        request.blend_type = 0
        request.sync_type = 0

        future = self.move_line_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        
        if future.result() is not None:
            result = future.result()
            if result.success:
                self.get_logger().info("✅ Linear movement successful")
                return True
            else:
                self.get_logger().error("❌ Linear movement failed")
                return False
        else:
            self.get_logger().error("❌ No response from line service")
            return False
    
    def test_gripper(self):
        """Test gripper control"""
        self.get_logger().info("Testing gripper control...")
        
        request = SetToolDigitalOutput.Request()
        request.index = 1
        request.value = 1  # Open gripper

        future = self.gripper_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        
        if future.result() is not None:
            result = future.result()
            if result.success:
                self.get_logger().info("✅ Gripper control successful")
                return True
            else:
                self.get_logger().warn("⚠️ Gripper control failed (may not be connected)")
                return False
        else:
            self.get_logger().error("❌ No response from gripper service")
            return False
    
    def run_tests(self):
        """Run all tests"""
        self.get_logger().info("🤖 Starting robot tests...")
        
        if not self.wait_for_services():
            self.get_logger().error("❌ Services not available. Make sure robot is connected.")
            return False
        
        # Test 1: Joint movement
        if self.test_move_joint():
            time.sleep(2.0)
        
        # Test 2: Linear movement
        if self.test_move_line():
            time.sleep(2.0)
        
        # Test 3: Gripper control
        self.test_gripper()
        
        self.get_logger().info("✅ Tests completed!")
        return True


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        node = SimpleRobotTest()
        node.run_tests()
        
        # Keep node alive for a moment
        rclpy.spin_once(node, timeout_sec=1.0)
        
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()

