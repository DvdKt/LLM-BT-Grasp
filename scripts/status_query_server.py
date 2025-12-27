#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from llm_bt_grasp.srv import Query
import time
from collections import deque


class StatusQueryServer(Node):
    """ROS2 service for querying behavior tree execution status"""
    
    def __init__(self):
        super().__init__('status_query_server')
        
        # Store recent logs
        self.recent_logs = deque(maxlen=50)  # Keep last 50 log messages
        
        # Subscriber to BT logs
        self.log_sub = self.create_subscription(
            String,
            '/bt/logs',
            self.log_callback,
            10
        )
        
        # Service for status queries
        self.query_service = self.create_service(
            Query,
            '/bt/query',
            self.handle_query
        )
        
        # Current status
        self.current_status = "Ready"
        self.last_activity = time.time()
        
        self.get_logger().info("Status query server ready.")
        self.get_logger().info("Service /bt/query is ready.")
    
    def log_callback(self, msg):
        """Handle incoming log messages"""
        self.recent_logs.append({
            'timestamp': time.time(),
            'message': msg.data
        })
        self.last_activity = time.time()
        
        # Update current status based on log content
        log_msg = msg.data.lower()
        if "detect" in log_msg:
            self.current_status = "Detecting objects"
        elif "grasp" in log_msg:
            self.current_status = "Estimating grasp pose"
        elif "pick" in log_msg:
            self.current_status = "Picking object"
        elif "place" in log_msg:
            self.current_status = "Placing object"
        elif "home" in log_msg:
            self.current_status = "Moving to home position"
        elif "success" in log_msg:
            self.current_status = "Task completed successfully"
        elif "failure" in log_msg:
            self.current_status = "Task failed"
        elif "running" in log_msg:
            self.current_status = "Executing behavior tree"
    
    def handle_query(self, request, response):
        """Handle status query requests"""
        question = request.question.lower()
        
        try:
            if "what" in question and "doing" in question:
                response.answer = f"I am currently {self.current_status.lower()}."
            
            elif "status" in question:
                response.answer = f"Current status: {self.current_status}"
            
            elif "ready" in question:
                if self.current_status == "Ready":
                    response.answer = "Yes, I am ready to receive commands."
                else:
                    response.answer = f"No, I am currently {self.current_status.lower()}."
            
            elif "finished" in question or "done" in question:
                if "success" in self.current_status.lower():
                    response.answer = "Yes, I have finished the task successfully."
                elif "failure" in self.current_status.lower():
                    response.answer = "The task failed. I am ready for new commands."
                else:
                    response.answer = f"No, I am still {self.current_status.lower()}."
            
            elif "error" in question or "problem" in question:
                if "failure" in self.current_status.lower():
                    response.answer = "Yes, there was an error during task execution."
                else:
                    response.answer = "No errors detected. Everything is running normally."
            
            elif "help" in question:
                response.answer = """I can help you with robot manipulation tasks. 
                You can ask me to pick up objects, place them in specific locations, 
                or ask about my current status. Just say 'Hey Robbie' followed by your command."""
            
            else:
                # Generate a general response based on recent activity
                if len(self.recent_logs) > 0:
                    recent_activity = self.recent_logs[-1]['message']
                    response.answer = f"Based on recent activity: {recent_activity}"
                else:
                    response.answer = "I am ready and waiting for commands."
            
            self.get_logger().info(f"Query: '{request.question}' -> Answer: '{response.answer}'")
            return response
            
        except Exception as e:
            self.get_logger().error(f"Error handling query: {e}")
            response.answer = "Sorry, I couldn't process your question."
            return response


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        server = StatusQueryServer()
        rclpy.spin(server)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
