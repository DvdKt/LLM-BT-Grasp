#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from llm_bt_grasp.srv import GenerateBT
import os
import re
import json


class GenerateBTServer(Node):
    """ROS2 service for generating behavior trees from natural language using LLM"""
    
    def __init__(self):
        super().__init__('generate_bt_server')
        
        # Create service
        self.service = self.create_service(
            GenerateBT, 
            '/llm/generate_bt', 
            self.handle_generate_bt
        )
        
        # LLM configuration - use Qwen2.5-3B model with HuggingFace token
        # Token must be provided via HUGGINGFACE_HUB_TOKEN or HF_TOKEN environment variable
        self.hf_token = os.getenv("HUGGINGFACE_HUB_TOKEN") or os.getenv("HF_TOKEN")
        if not self.hf_token:
            self.get_logger().warn("[LLM] No HuggingFace token found. Set HUGGINGFACE_HUB_TOKEN or HF_TOKEN environment variable.")
        
        # Initialize LLM with Qwen2.5-3B model
        try:
            from transformers import pipeline
            from huggingface_hub import login
            
            login(token=self.hf_token)
            self.get_logger().info("[LLM] Loading Qwen2.5-3B model...")
            self.generator = pipeline(
                "text-generation",
                model="Qwen/Qwen2.5-3B",
                device=0 if os.getenv("CUDA_VISIBLE_DEVICES") else -1,
                max_length=1024,
                do_sample=False,  # Use greedy decoding for deterministic output
                temperature=0.1,  # Low temperature for more deterministic output
                pad_token_id=151643  # Qwen2.5 pad token
            )
            self.get_logger().info("[LLM] Qwen2.5-3B model loaded successfully.")
        except Exception as e:
            self.get_logger().error(f"[LLM] Could not load Qwen model: {e}")
            self.get_logger().error("[LLM] Please check your HuggingFace token and model availability.")
            # Fallback to testing mode
            self.generator = None
            self.get_logger().warn("[LLM] Falling back to testing mode with hardcoded responses")
        
        self.get_logger().info("✅ /llm/generate_bt service is ready.")
    
    def handle_generate_bt(self, request, response):
        """Handle behavior tree generation requests"""
        try:
        
            command = request.command
            self.get_logger().info(f"Generating BT for command: '{command}'")
            
            bt_xml = self.generate_bt_with_llm(command)
            
            response.bt_xml = bt_xml
            self.get_logger().info(f"Generated BT XML:\n{bt_xml}")
            return response
            
        except Exception as e:
            self.get_logger().error(f"[Service Error] {str(e)}")
            response.bt_xml = ""
            return response
    
    def generate_bt_with_llm(self, user_command):
        """Generate behavior tree using HuggingFace LLM"""
        
        
        XML_PROMPT = """
You are a robotics AI that constructs behavior trees.
The user gives you a task. Output ONLY the XML Behavior Tree, nothing else.

Use these node types:
- DetectObject (input: name)
- PickObject
- DetectTarget (input: name)
- PlaceAtTarget
- MoveToHome
- Repeat (attribute: num_success="N")

Examples:

User command: "pick the pen and place on keyboard"
<root BTCPP_format="4" main_tree_to_execute="LLM_SubTree">
  <BehaviorTree ID="LLM_SubTree">
    <Sequence>
      <DetectObject name="pen"/>
      <PickObject/>
      <DetectTarget name="keyboard"/>
      <PlaceAtTarget/>
      <MoveToHome/>
    </Sequence>
  </BehaviorTree>
</root>

---

User command: "find 3 balls and place them on the tray"
<root BTCPP_format="4" main_tree_to_execute="LLM_SubTree">
  <BehaviorTree ID="LLM_SubTree">
    <Repeat num_success="3">
      <Sequence>
        <DetectObject name="ball"/>
        <PickObject/>
        <DetectTarget name="tray"/>
        <PlaceAtTarget/>
        <MoveToHome/>
      </Sequence>
    </Repeat>
  </BehaviorTree>
</root>

---

Now generate a behavior tree for this new instruction:

User command: "{}"

Output XML:
"""
        
        # Check if generator is available (for testing mode)
        if self.generator is None:
            self.get_logger().error("[LLM] Generator not available - returning empty XML")
            return ""
        
        prompt = XML_PROMPT.format(user_command)
        outputs = self.generator(prompt, max_new_tokens=300, do_sample=False, temperature=0.1)
        generated_text = outputs[0]["generated_text"]
        
        self.get_logger().info(f"[LLM] Raw output:\n{generated_text}")
        xml_str = self.extract_xml(generated_text)
        self.get_logger().info(f"[LLM] Extracted XML:\n{xml_str}")
        return xml_str if xml_str else ""
    
    
    def extract_xml(self, text):
        """
        Extract the first <root>...</root> block after 'Output XML:'.
        Handles both raw XML and Markdown ```xml fenced outputs.
        """
        # 1. Cut text starting from 'Output XML:'
        m = re.search(r"Output XML:\s*(.*)", text, re.DOTALL | re.IGNORECASE)
        if not m:
            # Fallback: search entire text
            snippet = text
        else:
            snippet = m.group(1)

        # 2. Remove Markdown code fences if present
        snippet = re.sub(r"```xml|```", "", snippet, flags=re.IGNORECASE).strip()

        # 3. Find <root>...</root>
        match = re.search(r"<root[\s\S]*?</root>", snippet)
        if match:
            return match.group(0).strip()
        return None


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        server = GenerateBTServer()
        rclpy.spin(server)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
