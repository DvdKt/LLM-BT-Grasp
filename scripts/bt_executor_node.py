#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import py_trees
try:
    import py_trees_ros.trees
except ImportError:
    # Create a mock py_trees_ros module
    import types
    py_trees_ros = types.ModuleType('py_trees_ros')
    py_trees_ros.trees = types.ModuleType('trees')
    
    # Mock the create_tree_from_xml function
    def mock_create_tree_from_xml(xml_string, behavior_registry):
        # For now, just return None - we'll implement this later
        return None
    
    py_trees_ros.trees.create_tree_from_xml = mock_create_tree_from_xml
import xml.etree.ElementTree as ET
from std_msgs.msg import String
from llm_bt_grasp.srv import GenerateBT

from doosan_behaviors import (
    DetectObject, PickObject, DetectTarget, 
    PlaceAtTarget, MoveToHome
)
import time
import threading
import os
import json
from datetime import datetime


class BTExecutor(Node):
    """ROS2 Behavior Tree Executor for Doosan Robot Manipulation"""
    
    def __init__(self):
        super().__init__('bt_executor')
        
        # Blackboard to store runtime info
        self.blackboard = py_trees.blackboard.Blackboard()
        
        # Timing tracking
        self.timing_data = {}
        
        # Run logging
        self.current_run_logs = []
        self.run_counter = 0
        self.logs_dir = os.path.join(os.path.expanduser("~"), "bt_run_logs")
        
        # Create logs directory if it doesn't exist
        os.makedirs(self.logs_dir, exist_ok=True)
        
        # Publisher for logs
        self.log_pub = self.create_publisher(String, '/bt/logs', 10)
        
        # Subscriber to incoming commands
        self.command_sub = self.create_subscription(
            String, 
            '/llm/command', 
            self.command_callback, 
            10
        )
        
        # Service client to get BT XML
        self.generate_bt_client = self.create_client(GenerateBT, '/llm/generate_bt')
        
        # Wait for service
        while not self.generate_bt_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for generate_bt service...')
        
        self.get_logger().info("BTExecutor ready. Waiting for commands...")
    
    def command_callback(self, msg):
        """Handle incoming command messages"""
        self.get_logger().info(f"Received command: {msg.data}")
        
        # Start new run logging
        self.start_new_run(msg.data)
        
        # Start service call in a separate thread to avoid blocking
        thread = threading.Thread(target=self._handle_service_call, args=(msg.data,))
        thread.daemon = True
        thread.start()
    
    def _handle_service_call(self, command):
        """Handle service call in separate thread"""
        try:
            request = GenerateBT.Request()
            request.command = command
            
            self.get_logger().info("Calling generate_bt service...")
            self.add_to_run_log("SERVICE_CALL", "Calling generate_bt service", {"service": "generate_bt"})
            
            # Start timing for BT generation
            bt_gen_start = time.time()
            
            # Use synchronous call in thread
            response = self.generate_bt_client.call(request)
            
            # End timing for BT generation
            bt_gen_end = time.time()
            bt_gen_duration = bt_gen_end - bt_gen_start
            self.timing_data['bt_generation'] = bt_gen_duration
            self.get_logger().info(f"⏱️  Behavior Tree generation took: {bt_gen_duration:.3f} seconds")
            self.add_to_run_log("BT_GENERATION", f"Behavior Tree generation took: {bt_gen_duration:.3f} seconds", {
                "duration": bt_gen_duration,
                "start_time": bt_gen_start,
                "end_time": bt_gen_end
            })
            
            if response is not None:
                bt_xml = response.bt_xml
                self.get_logger().info(f"Received BT XML:\n{bt_xml}")
                print(f"🔍 Debug: Generated BT XML:\n{bt_xml}")
                self.add_to_run_log("BT_XML_RECEIVED", "Received BT XML from service", {
                    "xml_length": len(bt_xml),
                    "bt_xml": bt_xml
                })
                
                # Build the BT from XML
                try:
                    root = self.parse_bt_xml(bt_xml)
                    print(f"🔍 Debug: Successfully parsed BT XML, root node: {root}")
                    self.add_to_run_log("BT_PARSED", f"Successfully parsed BT XML, root node: {root}", {
                        "root_node_type": type(root).__name__,
                        "root_node_name": getattr(root, 'name', 'unknown')
                    })
                except Exception as e:
                    self.get_logger().error(f"Failed to parse BT XML: {e}")
                    print(f"❌ Debug: Failed to parse BT XML: {e}")
                    self.add_to_run_log("BT_PARSE_ERROR", f"Failed to parse BT XML: {e}", {"error": str(e)})
                    return
                
                tree = py_trees.trees.BehaviourTree(root)
                
                self.get_logger().info("Starting Behavior Tree execution")
                self.add_to_run_log("BT_EXECUTION_START", "Starting Behavior Tree execution", {
                    "tree_created": True
                })
                # Execute tree in main thread using a timer
                self.pending_tree = tree
                self.tree_timer = self.create_timer(0.1, self._execute_pending_tree)
            else:
                self.get_logger().error("Service call returned None result")
                self.add_to_run_log("SERVICE_ERROR", "Service call returned None result", {"service": "generate_bt"})
                
        except Exception as e:
            self.get_logger().error(f"Failed to call generate_bt service: {e}")
            self.add_to_run_log("SERVICE_EXCEPTION", f"Failed to call generate_bt service: {e}", {
                "service": "generate_bt",
                "error": str(e)
            })
    
    def _execute_pending_tree(self):
        """Execute pending tree in main thread"""
        if hasattr(self, 'pending_tree') and self.pending_tree is not None:
            tree = self.pending_tree
            self.pending_tree = None
            self.tree_timer.cancel()
            self.execute_tree(tree)
    
    def parse_bt_xml(self, xml_string):
        """Parse behavior tree XML and build tree structure"""
        xml_root = ET.fromstring(xml_string)
        
        # Find the BehaviorTree element (skip the root wrapper)
        behavior_tree = xml_root.find('.//BehaviorTree')
        if behavior_tree is None:
            raise Exception("No BehaviorTree element found in XML")
        
        return self._build_tree_from_xml(behavior_tree)
    
    def _build_tree_from_xml(self, element, repetition_id=None):
        """Recursively build behavior tree from XML elements"""
        tag = element.tag
        name = element.attrib.get("name", tag)
        
        # Handle BehaviorTree container - just process its children
        if tag == "BehaviorTree":
            # BehaviorTree is just a container, process its first child
            if len(element) > 0:
                return self._build_tree_from_xml(element[0])
            else:
                raise Exception("BehaviorTree element has no children")
        
        # Composite nodes
        elif tag in ["Sequence", "Fallback", "Selector", "Parallel", "Repeat"]:
            if tag == "Sequence":
                node = py_trees.composites.Sequence(name=name, memory=True)
            elif tag == "Fallback":
                node = py_trees.composites.Selector(name=name, memory=False)
            elif tag == "Selector":
                node = py_trees.composites.Selector(name=name, memory=False)
            elif tag == "Parallel":
                node = py_trees.composites.Parallel(name=name, policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ALL)
            elif tag == "Repeat":
                # Get the number of repetitions from num_success attribute
                num_success = int(element.attrib.get("num_success", "1"))
                node = py_trees.composites.Sequence(name=name, memory=True)  # Keep memory to progress through repetitions
                # Add the child sequence num_success times
                for i in range(num_success):
                    child_sequence = py_trees.composites.Sequence(name=f"repeat_{i+1}", memory=True)  # Keep memory within each repetition
                    repetition_id = f"repeat_{i+1}"
                    for child in element:
                        child_sequence.add_child(self._build_tree_from_xml(child, repetition_id))
                    node.add_child(child_sequence)
                return node
            
            for child in element:
                node.add_child(self._build_tree_from_xml(child, repetition_id))
            return node
        
        # Leaf nodes - map to behavior classes
        else:
            try:
                # Map XML tags to behavior classes
                behavior_map = {
                    "DetectObject": DetectObject,
                    "PickObject": PickObject,
                    "DetectTarget": DetectTarget,
                    "PlaceAtTarget": PlaceAtTarget,
                    "MoveToHome": MoveToHome
                }
                
                if tag in behavior_map:
                    behavior_class = behavior_map[tag]
                    
                    # Handle detection behaviors that take object/target names
                    if tag == "DetectObject":
                        # Extract object name from attributes
                        object_name = element.attrib.get("object_name", element.attrib.get("name", "object"))
                        return behavior_class(name=name, object_name=object_name, repetition_id=repetition_id)
                    elif tag == "DetectTarget":
                        # Extract target name from attributes
                        target_name = element.attrib.get("target_name", element.attrib.get("name", "target"))
                        return behavior_class(name=name, target_name=target_name, repetition_id=repetition_id)
                    
                    # Handle manipulation behaviors that only take name
                    else:
                        return behavior_class(name=name, repetition_id=repetition_id)
                else:
                    raise Exception(f"Unknown behavior: {tag}")
                    
            except AttributeError:
                raise Exception(f"Unknown behavior: {tag}")
    
    def execute_tree(self, tree):
        """Execute the behavior tree"""
        # Setup the tree
        tree.setup(timeout=15)
        
        # Clear any previous timing data and initialize new timing data in blackboard
        self.clear_timing_data()
        self.blackboard.set('/timing/bt_execution_start', time.time())
        # Don't initialize timing values to None - let behaviors set them when they start
        
        # Reset timing print flags
        if hasattr(self, '_detect_timing_printed'):
            delattr(self, '_detect_timing_printed')
        if hasattr(self, '_target_timing_printed'):
            delattr(self, '_target_timing_printed')
        if hasattr(self, '_grasp_timing_printed'):
            delattr(self, '_grasp_timing_printed')
        
        # Create a timer for tree execution
        self.tree = tree
        self.timer = self.create_timer(0.5, self.tick_tree)  # 2 Hz
        
        self.get_logger().info("Behavior tree execution started")
        print("🚀 Behavior Tree execution started...")
    
    def tick_tree(self):
        """Tick the behavior tree once"""
        if self.tree is not None:
            # Use the correct py_trees method for ticking
            self.tree.tick()
            status = self.tree.root.status
            
            log_msg = f"BT tick: Root status = {status}"
            self.get_logger().info(log_msg)
            
            # Add to run log
            self.add_to_run_log("BT_TICK", log_msg, {"root_status": str(status)})
            
            # Debug: Print current behavior status
            print(f"🔍 Debug: BT tick - Root status = {status}")
            if hasattr(self.tree.root, 'children'):
                for i, child in enumerate(self.tree.root.children):
                    child_log = f"Child {i}: {child.name} - {child.status}"
                    print(f"🔍 Debug: {child_log}")
                    self.add_to_run_log("CHILD_STATUS", child_log, {
                        "child_index": i,
                        "child_name": child.name,
                        "child_status": str(child.status)
                    })
            
            # Check for timing updates and print them immediately
            self.check_and_print_timing_updates()
            
            # Publish log message
            log_msg_obj = String()
            log_msg_obj.data = log_msg
            self.log_pub.publish(log_msg_obj)
            
            if status != py_trees.common.Status.RUNNING:
                self.get_logger().info(f"BT execution finished with status: {status}")
                print(f"🏁 Behavior Tree execution finished with status: {status}")
                
                # Add completion to run log
                self.add_to_run_log("BT_COMPLETED", f"BT execution finished with status: {status}", {
                    "final_status": str(status),
                    "success": status == py_trees.common.Status.SUCCESS
                })
                
                # Print timing summary before cleanup
                self.print_timing_summary()
                
                # Save run log to file
                self.save_run_log(status)
                
                self.timer.cancel()  # Stop the timer
                self.tree = None
                
                # Reset blackboard after execution to prevent stale data
                self.reset_blackboard()
    
    def check_and_print_timing_updates(self):
        """Check for timing updates and print them immediately"""
        try:
            # Check for object detection completion
            if (self.blackboard.exists('/timing/detect_object_start') and 
                self.blackboard.exists('/timing/detect_object_end') and
                not hasattr(self, '_detect_timing_printed')):
                
                detect_start = self.blackboard.get('/timing/detect_object_start')
                detect_end = self.blackboard.get('/timing/detect_object_end')
                
                # Only calculate duration if both values are not None
                if detect_start is not None and detect_end is not None:
                    detect_duration = detect_end - detect_start
                    print(f"⏱️  Object Detection completed: {detect_duration:.3f}s")
                    self._detect_timing_printed = True
            
            # Check for target detection completion
            if (self.blackboard.exists('/timing/detect_target_start') and 
                self.blackboard.exists('/timing/detect_target_end') and
                not hasattr(self, '_target_timing_printed')):
                
                target_start = self.blackboard.get('/timing/detect_target_start')
                target_end = self.blackboard.get('/timing/detect_target_end')
                
                # Only calculate duration if both values are not None
                if target_start is not None and target_end is not None:
                    target_duration = target_end - target_start
                    print(f"⏱️  Target Detection completed: {target_duration:.3f}s")
                    self._target_timing_printed = True
            
            # Check for grasp estimation completion
            if (self.blackboard.exists('/timing/estimate_grasp_start') and 
                self.blackboard.exists('/timing/estimate_grasp_end') and
                not hasattr(self, '_grasp_timing_printed')):
                
                grasp_start = self.blackboard.get('/timing/estimate_grasp_start')
                grasp_end = self.blackboard.get('/timing/estimate_grasp_end')
                
                # Only calculate duration if both values are not None
                if grasp_start is not None and grasp_end is not None:
                    grasp_duration = grasp_end - grasp_start
                    print(f"⏱️  Grasp Estimation completed: {grasp_duration:.3f}s")
                    self._grasp_timing_printed = True
                
        except Exception as e:
            self.get_logger().error(f"Error checking timing updates: {e}")
            # Print to terminal as well for immediate visibility
            print(f"❌ Error checking timing updates: {e}")
    
    def print_timing_summary(self):
        """Print a summary of all timing measurements"""
        try:
            print("\n" + "=" * 80)
            print("⏱️  BEHAVIOR TREE TIMING SUMMARY")
            print("=" * 80)
            
            # Debug: Print all blackboard keys
            all_keys = list(self.blackboard.keys())
            print(f"🔍 Debug: All blackboard keys: {all_keys}")
            
            # Debug: Check if timing keys exist
            timing_keys = ['/timing/detect_object_start', '/timing/detect_object_end', 
                          '/timing/detect_target_start', '/timing/detect_target_end',
                          '/timing/estimate_grasp_start', '/timing/estimate_grasp_end']
            for key in timing_keys:
                exists = self.blackboard.exists(key)
                value = self.blackboard.get(key) if exists else None
                print(f"🔍 Debug: {key} exists={exists}, value={value}")
            
            # BT Generation timing
            if 'bt_generation' in self.timing_data:
                bt_gen_time = self.timing_data['bt_generation']
                print(f"🧠 Behavior Tree Generation: {bt_gen_time:.3f}s")
            
            # BT Execution timing
            if self.blackboard.exists('/timing/bt_execution_start'):
                bt_exec_start = self.blackboard.get('/timing/bt_execution_start')
                bt_exec_duration = time.time() - bt_exec_start
                print(f"🚀 Total BT Execution: {bt_exec_duration:.3f}s")
            
            # Object Detection timing
            detect_start = self.blackboard.get('/timing/detect_object_start') if self.blackboard.exists('/timing/detect_object_start') else None
            detect_end = self.blackboard.get('/timing/detect_object_end') if self.blackboard.exists('/timing/detect_object_end') else None
            
            if detect_start is not None and detect_end is not None and detect_start != None:
                detect_duration = detect_end - detect_start
                print(f"👁️  Object Detection: {detect_duration:.3f}s")
                # Also log to ROS logger
                self.get_logger().info(f"👁️  Object Detection: {detect_duration:.3f}s")
            else:
                print("👁️  Object Detection: No timing data available")
            
            # Target Detection timing
            target_start = self.blackboard.get('/timing/detect_target_start') if self.blackboard.exists('/timing/detect_target_start') else None
            target_end = self.blackboard.get('/timing/detect_target_end') if self.blackboard.exists('/timing/detect_target_end') else None
            
            if target_start is not None and target_end is not None and target_start != None:
                target_duration = target_end - target_start
                print(f"🎯 Target Detection: {target_duration:.3f}s")
                # Also log to ROS logger
                self.get_logger().info(f"🎯 Target Detection: {target_duration:.3f}s")
            else:
                print("🎯 Target Detection: No timing data available")
            
            # Grasp Estimation timing
            grasp_start = self.blackboard.get('/timing/estimate_grasp_start') if self.blackboard.exists('/timing/estimate_grasp_start') else None
            grasp_end = self.blackboard.get('/timing/estimate_grasp_end') if self.blackboard.exists('/timing/estimate_grasp_end') else None
            
            if grasp_start is not None and grasp_end is not None and grasp_start != None:
                grasp_duration = grasp_end - grasp_start
                print(f"🤏 Grasp Estimation: {grasp_duration:.3f}s")
                # Also log to ROS logger
                self.get_logger().info(f"🤏 Grasp Estimation: {grasp_duration:.3f}s")
            else:
                print("🤏 Grasp Estimation: No timing data available")
            
            print("=" * 80)
            print()  # Add extra newline for better readability
            
            # Also log the summary to ROS logger
            self.get_logger().info("=" * 60)
            self.get_logger().info("⏱️  TIMING SUMMARY")
            self.get_logger().info("=" * 60)
            
            if 'bt_generation' in self.timing_data:
                bt_gen_time = self.timing_data['bt_generation']
                self.get_logger().info(f"🧠 Behavior Tree Generation: {bt_gen_time:.3f}s")
            
            if self.blackboard.exists('/timing/bt_execution_start'):
                bt_exec_start = self.blackboard.get('/timing/bt_execution_start')
                bt_exec_duration = time.time() - bt_exec_start
                self.get_logger().info(f"🚀 Total BT Execution: {bt_exec_duration:.3f}s")
            
            if detect_start is not None and detect_end is not None and detect_start != None:
                detect_duration = detect_end - detect_start
                self.get_logger().info(f"👁️  Object Detection: {detect_duration:.3f}s")
            
            if target_start is not None and target_end is not None and target_start != None:
                target_duration = target_end - target_start
                self.get_logger().info(f"🎯 Target Detection: {target_duration:.3f}s")
            
            if grasp_start is not None and grasp_end is not None and grasp_start != None:
                grasp_duration = grasp_end - grasp_start
                self.get_logger().info(f"🤏 Grasp Estimation: {grasp_duration:.3f}s")
            
            self.get_logger().info("=" * 60)
            
        except Exception as e:
            self.get_logger().error(f"Error printing timing summary: {e}")
            print(f"❌ Error printing timing summary: {e}")
            # Print a basic summary even if there's an error
            print("⏱️  Timing summary could not be generated due to error")
    
    def reset_blackboard(self):
        """Reset the blackboard to clear all stored data, but preserve timing data"""
        try:
            # Get all current keys
            current_keys = list(self.blackboard.keys())
            
            if current_keys:
                self.get_logger().info(f"Resetting blackboard with keys: {current_keys}")
                
                # Clear all keys except timing data
                for key in current_keys:
                    if not key.startswith('/timing/'):
                        self.blackboard.unset(key)
                
                self.get_logger().info("Blackboard reset completed (timing data preserved)")
            else:
                self.get_logger().info("Blackboard was already empty")
                
        except Exception as e:
            self.get_logger().error(f"Error resetting blackboard: {e}")
    
    def reset_behavior_blackboard(self):
        """Reset specific blackboard keys that should be cleared between behaviors"""
        try:
            # Keys that should be reset between individual behaviors
            behavior_keys = [
                'grasp_pose_robot',
                'grasp_pose', 
                'grasp_confidence',
                'object_bbox',
                'object_position',
                'object_position_robot',
                'object_name',
                'detection_confidence',
                'target_bbox',
                'target_position', 
                'target_position_robot',
                'target_name',
                'target_confidence'
            ]
            
            cleared_keys = []
            for key in behavior_keys:
                if self.blackboard.exists(key):
                    self.blackboard.unset(key)
                    cleared_keys.append(key)
            
            if cleared_keys:
                self.get_logger().info(f"Reset behavior-specific blackboard keys: {cleared_keys}")
            else:
                self.get_logger().info("No behavior-specific keys to reset")
                
        except Exception as e:
            self.get_logger().error(f"Error resetting behavior blackboard: {e}")
    
    def clear_timing_data(self):
        """Clear all timing data from blackboard"""
        try:
            timing_keys = [
                '/timing/bt_execution_start',
                '/timing/detect_object_start',
                '/timing/detect_object_end',
                '/timing/detect_target_start',
                '/timing/detect_target_end',
                '/timing/estimate_grasp_start',
                '/timing/estimate_grasp_end'
            ]
            
            cleared_keys = []
            for key in timing_keys:
                if self.blackboard.exists(key):
                    self.blackboard.unset(key)
                    cleared_keys.append(key)
            
            if cleared_keys:
                self.get_logger().info(f"Cleared timing data: {cleared_keys}")
            else:
                self.get_logger().info("No timing data to clear")
                
        except Exception as e:
            self.get_logger().error(f"Error clearing timing data: {e}")
    
    def start_new_run(self, command):
        """Start logging for a new BT run"""
        self.run_counter += 1
        self.current_run_logs = []
        
        # Add initial log entry
        self.add_to_run_log("RUN_STARTED", f"New BT run started with command: {command}", {
            "command": command,
            "run_id": self.run_counter,
            "start_time": datetime.now().isoformat()
        })
        
        self.get_logger().info(f"Started logging for BT run #{self.run_counter}")
    
    def add_to_run_log(self, event_type, message, metadata=None):
        """Add an entry to the current run log"""
        log_entry = {
            "timestamp": datetime.now().isoformat(),
            "event_type": event_type,
            "message": message,
            "metadata": metadata or {}
        }
        self.current_run_logs.append(log_entry)
    
    def save_run_log(self, final_status):
        """Save the current run log to a file"""
        try:
            # Create filename with timestamp and run counter
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            status_str = str(final_status).replace("Status.", "").lower()
            filename = f"bt_run_{self.run_counter:03d}_{timestamp}_{status_str}.json"
            filepath = os.path.join(self.logs_dir, filename)
            
            # Prepare run summary
            run_summary = {
                "run_id": self.run_counter,
                "start_time": self.current_run_logs[0]["timestamp"] if self.current_run_logs else None,
                "end_time": datetime.now().isoformat(),
                "final_status": str(final_status),
                "success": final_status == py_trees.common.Status.SUCCESS,
                "total_events": len(self.current_run_logs),
                "command": self.current_run_logs[0]["metadata"].get("command") if self.current_run_logs else None,
                "timing_data": self.timing_data.copy(),
                "events": self.current_run_logs
            }
            
            # Add blackboard timing data if available
            if self.blackboard.exists('/timing/bt_execution_start'):
                bt_exec_start = self.blackboard.get('/timing/bt_execution_start')
                run_summary["execution_duration"] = time.time() - bt_exec_start
            
            # Save to file
            with open(filepath, 'w') as f:
                json.dump(run_summary, f, indent=2)
            
            self.get_logger().info(f"📝 Saved BT run log to: {filepath}")
            print(f"📝 Saved BT run log to: {filepath}")
            
            # Clear current run logs
            self.current_run_logs = []
            
        except Exception as e:
            self.get_logger().error(f"Failed to save run log: {e}")
            print(f"❌ Failed to save run log: {e}")


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        bt_executor = BTExecutor()
        rclpy.spin(bt_executor)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
