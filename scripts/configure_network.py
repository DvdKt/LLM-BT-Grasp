#!/usr/bin/env python3

import subprocess
import socket
import sys
import os


def get_current_network():
    """Get current network configuration"""
    try:
        result = subprocess.run(['ip', 'addr', 'show'], capture_output=True, text=True)
        lines = result.stdout.split('\n')
        
        for line in lines:
            if 'inet ' in line and '127.0.0.1' not in line and 'docker' not in line and 'veth' not in line:
                parts = line.strip().split()
                for i, part in enumerate(parts):
                    if part == 'inet':
                        ip_with_mask = parts[i+1]
                        ip = ip_with_mask.split('/')[0]
                        return ip
        return None
    except Exception as e:
        print(f"Error getting network info: {e}")
        return None


def test_robot_connection(ip, port=12345):
    """Test connection to robot"""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(2.0)
        result = sock.connect_ex((ip, port))
        sock.close()
        return result == 0
    except Exception:
        return False


def scan_network(base_ip):
    """Scan network for robot"""
    print(f"Scanning network {base_ip} for robot...")
    
    # Extract network base (e.g., 192.168.10 from 192.168.10.52)
    base = '.'.join(base_ip.split('.')[:-1])
    
    found_robots = []
    
    for i in range(1, 255):
        test_ip = f"{base}.{i}"
        if test_ip != base_ip:  # Don't test our own IP
            if test_robot_connection(test_ip):
                found_robots.append(test_ip)
                print(f"✅ Robot found at {test_ip}")
    
    return found_robots


def update_config_file(robot_ip):
    """Update configuration file with robot IP"""
    # Simple relative path from script location
    script_dir = os.path.dirname(os.path.abspath(__file__))
    config_file = os.path.join(script_dir, '..', 'config', 'llm_bt_grasp_real_robot.yaml')
    config_file = os.path.abspath(config_file)
    
    try:
        with open(config_file, 'r') as f:
            content = f.read()
        
        # Simple replacement: find "host:" and replace the IP value
        # This handles: host: "IP", host: 'IP', or host: IP
        import re
        pattern = r'host:\s*["\']?[^"\']+["\']?'
        replacement = f'host: "{robot_ip}"'
        new_content = re.sub(pattern, replacement, content)
        
        with open(config_file, 'w') as f:
            f.write(new_content)
        
        print(f"✅ Updated config file with robot IP: {robot_ip}")
        return True
        
    except Exception as e:
        print(f"❌ Failed to update config file: {e}")
        return False


def main():
    """Main function"""
    print("=== ROBOT NETWORK CONFIGURATION ===")
    
    # Get current network
    current_ip = get_current_network()
    if current_ip:
        print(f"Your computer IP: {current_ip}")
    else:
        print("❌ Could not determine your computer's IP address")
        return
    
    # Scan for robots
    robots = scan_network(current_ip)
    
    if robots:
        print(f"\nFound {len(robots)} robot(s):")
        for i, robot in enumerate(robots):
            print(f"{i+1}. {robot}")
        
        # Use first robot found
        robot_ip = robots[0]
        print(f"\nUsing robot at {robot_ip}")
        
        # Update config file
        if update_config_file(robot_ip):
            print("\n✅ Configuration updated successfully!")
            print("\nNext steps:")
            print("1. Test the connection:")
            print(f"   ping {robot_ip}")
            print("2. Launch the system:")
            print("   ros2 launch llm_bt_grasp llm_bt_grasp_real_robot.launch.py")
        else:
            print("\n❌ Failed to update configuration")
    else:
        print("\n❌ No robots found on network")
        print("\nPlease check:")
        print("1. Robot is powered on")
        print("2. Ethernet cable is connected")
        print("3. Robot is in REMOTE mode")
        print("4. Robot IP is in the same network range")
        print(f"\nYour network: {current_ip}")
        print("Try setting robot IP to:")
        base = '.'.join(current_ip.split('.')[:-1])
        print(f"  {base}.100")
        print(f"  {base}.101")
        print(f"  {base}.102")


if __name__ == "__main__":
    main()
