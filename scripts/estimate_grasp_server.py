#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, Point, Quaternion
from sensor_msgs.msg import Image
from llm_bt_grasp.srv import EstimateGrasp
import numpy as np
import math
import os
import sys
import cv2
import open3d as o3d
import time
try:
    from cv_bridge import CvBridge
    _CV_BRIDGE_AVAILABLE = True
except Exception:
    _CV_BRIDGE_AVAILABLE = False

# === Add Dex-Net to path ===
# Simple relative path from script location
# Structure: workspace/src/llm_bt_grasp/scripts/estimate_grasp_server.py
#            workspace/src/dex-net/
# From scripts/ go up 2 levels to src/, then into dex-net/
current_dir = os.path.dirname(os.path.abspath(__file__))  # scripts/
dexnet_root = os.path.join(current_dir, '..', '..', 'dex-net')  # src/dex-net/
dexnet_root = os.path.abspath(dexnet_root)  # Convert to absolute path
dexnet_src = os.path.join(dexnet_root, "src")  # src/dex-net/src/

# Debug: Print paths for troubleshooting
print(f"[EstimateGraspServer] Dex-Net root: {dexnet_root}")
print(f"[EstimateGraspServer] Dex-Net src: {dexnet_src}")
print(f"[EstimateGraspServer] Dex-Net root exists: {os.path.exists(dexnet_root)}")
print(f"[EstimateGraspServer] Dex-Net src exists: {os.path.exists(dexnet_src)}")

# Add paths to sys.path
if dexnet_src not in sys.path:
    sys.path.insert(0, dexnet_src)
    print(f"[EstimateGraspServer] Added Dex-Net src to path: {dexnet_src}")

print(f"[EstimateGraspServer] Current Python path:")
for i, p in enumerate(sys.path[:5]):  # Show first 5 paths
    print(f"  {i}: {p}")

try:
    # Try to import basic Dex-Net components
    import trimesh
    # For now, we'll create a simplified Dex-Net integration
    # that doesn't require all the complex dependencies
    DEXNET_AVAILABLE = True
    print("[EstimateGraspServer] Dex-Net 2 available (simplified mode)")
except ImportError as e:
    print(f"[EstimateGraspServer] Dex-Net 2 not available: {e}")
    DEXNET_AVAILABLE = False


class EstimateGraspServer(Node):
    """ROS2 service for estimating grasp poses for objects using Dex-Net 2"""
    
    def __init__(self):
        super().__init__('estimate_grasp_server')
        
        # Declare parameters
        self.declare_parameter('grasp_height_offset', 0.05)  # 5cm above object
        self.declare_parameter('grasp_depth_offset', 0.02)   # 2cm approach depth
        self.declare_parameter('camera_frame', 'camera_color_optical_frame')
        self.declare_parameter('robot_base_frame', 'base_link')
        self.declare_parameter('table_depth', 1.31)  # Table depth for point cloud filtering
        self.declare_parameter('use_contact_graspnet', True)  # Enable Contact GraspNet
        self.declare_parameter('visualize_grasps', True)  # Enable grasp visualization
        # Default matches simple_realsense_publisher.py
        self.declare_parameter('depth_topic', '/camera/depth/image_rect_raw')
        
        # Get parameters
        self.grasp_height_offset = self.get_parameter('grasp_height_offset').get_parameter_value().double_value
        self.grasp_depth_offset = self.get_parameter('grasp_depth_offset').get_parameter_value().double_value
        self.camera_frame = self.get_parameter('camera_frame').get_parameter_value().string_value
        self.robot_base_frame = self.get_parameter('robot_base_frame').get_parameter_value().string_value
        self.table_depth = self.get_parameter('table_depth').get_parameter_value().double_value
        self.use_contact_graspnet = self.get_parameter('use_contact_graspnet').get_parameter_value().bool_value
        self.visualize_grasps = self.get_parameter('visualize_grasps').get_parameter_value().bool_value
        self.depth_topic = self.get_parameter('depth_topic').get_parameter_value().string_value

        # Depth image subscription and cache
        self.bridge = CvBridge() if _CV_BRIDGE_AVAILABLE else None
        self.depth_image = None  # meters, float32
        self.depth_image_shape = None  # (h, w)
        self.depth_sub = self.create_subscription(
            Image,
            self.depth_topic,
            self._depth_image_callback,
            10,
        )
        
        # RGB image subscription and cache for visualization overlay
        self.rgb_image = None  # BGR format for OpenCV
        self.rgb_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self._rgb_image_callback,
            10,
        )
        
        # Initialize Dex-Net 2 if available
        self.gripper_config = None
        if DEXNET_AVAILABLE and self.use_contact_graspnet:
            self._initialize_dexnet()
        
        # Service
        self.service = self.create_service(
            EstimateGrasp,
            '/perception/estimate_grasp',
            self.handle_estimate_grasp
        )
        
        self.get_logger().info("Grasp estimation server ready.")
        self.get_logger().info("Service /perception/estimate_grasp is ready.")
        if self.gripper_config is not None:
            self.get_logger().info("Dex-Net 2 initialized and ready.")
        else:
            self.get_logger().info("Using simple geometric grasp estimation.")

    def _depth_image_callback(self, msg: Image):
        """Cache the latest depth image in meters as a numpy array."""
        try:
            if self.bridge is None:
                self.get_logger().warn("cv_bridge not available; cannot consume depth image")
                return
            depth = self.bridge.imgmsg_to_cv2(msg)
            # Convert to meters if needed
            if depth.dtype == np.uint16:
                depth_m = depth.astype(np.float32) * 0.001
            else:
                depth_m = depth.astype(np.float32)
            self.depth_image = depth_m
            self.depth_image_shape = depth_m.shape[:2]
        except Exception as e:
            self.get_logger().warn(f"Failed to convert depth image: {e}")

    def _rgb_image_callback(self, msg: Image):
        """Cache the latest RGB image as a numpy array."""
        try:
            if self.bridge is None:
                self.get_logger().warn("cv_bridge not available; cannot consume RGB image")
                return
            # Convert to BGR for OpenCV
            rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            self.rgb_image = rgb
        except Exception as e:
            self.get_logger().warn(f"Failed to convert RGB image: {e}")
    
    def _initialize_dexnet(self):
        """Initialize simplified Dex-Net 2 model with 2cm gripper"""
        try:
            # Create a simplified gripper configuration for 2cm max opening
            self.gripper_config = {
                'max_width': 0.02,  # 2cm max opening (your actual gripper)
                'finger_width': 0.005,  # 5mm finger width
                'finger_length': 0.03,  # 3cm finger length
                'finger_height': 0.01,  # 1cm finger height
                'max_force': 100.0,  # 100N max force
                'friction_coef': 0.5  # Friction coefficient
            }
            
            self.get_logger().info("Simplified Dex-Net 2 initialized with 2cm gripper.")
            
        except Exception as e:
            self.get_logger().error(f"Failed to initialize Dex-Net 2: {e}")
            self.gripper_config = None
    
    def depth_to_pointcloud(self, depth, intrinsics, mask=None, delta=0.05):
        """
        Convert depth image to point cloud.
        
        Args:
            depth: Depth image (numpy array)
            intrinsics: Camera intrinsics (fx, fy, cx, cy)
            mask: Optional mask to filter points
            delta: Reserved parameter (no longer used)
            
        Returns:
            o3d.geometry.PointCloud: Point cloud constructed from valid depth pixels
        """
        h, w = depth.shape
        fx, fy, cx, cy = intrinsics
        i, j = np.meshgrid(np.arange(w), np.arange(h))
        z = depth

        valid = (z > 0)

        if mask is not None:
            if mask.shape != depth.shape:
                mask = cv2.resize(mask.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0
            valid = valid & (mask > 0)
       
        # Note: No table-depth filtering; use all valid depth pixels
        
        x = (i - cx) * z / fx
        y = (j - cy) * z / fy

        pts = np.stack((x, y, z), axis=-1)
        pts_valid = pts[valid]

        pc = o3d.geometry.PointCloud()
        pc.points = o3d.utility.Vector3dVector(pts_valid)

        return pc
    
    def handle_estimate_grasp(self, request, response):
        """Handle grasp pose estimation requests using Contact GraspNet or fallback to geometric method"""
        bbox = request.bbox
        object_name = request.object_name
        depth = request.depth
        
        self.get_logger().info(f"Estimating grasp for {object_name} with bbox: {bbox}, depth: {depth:.3f}m")
        
        try:
            # Extract bounding box coordinates
            if len(bbox) < 4:
                self.get_logger().error("Invalid bounding box format")
                response.confidence = 0.0
                return response
            
            x1, y1, x2, y2 = bbox[:4]
            
            # Calculate centroid in image coordinates
            centroid_x = (x1 + x2) / 2.0
            centroid_y = (y1 + y2) / 2.0
            
            self.get_logger().info(f"Object centroid: ({centroid_x}, {centroid_y})")
            
            # Try Dex-Net 2 first if available
            if self.gripper_config is not None:
                return self._estimate_grasp_dexnet(bbox, object_name, depth, response)
            else:
                # Fallback to simple geometric method
                self.get_logger().info("Using geometric method for grasp estimation")
                return self._estimate_grasp_geometric(bbox, object_name, depth, response)
            
        except Exception as e:
            self.get_logger().error(f"Grasp estimation failed: {e}")
            response.confidence = 0.0
            return response
    
    def _estimate_grasp_dexnet(self, bbox, object_name, depth, response):
        """Estimate grasp using Dex-Net 2 with 2cm gripper constraints"""
        try:
            overall_start = time.time()
            x1, y1, x2, y2 = bbox[:4]
            centroid_x = (x1 + x2) / 2.0
            centroid_y = (y1 + y2) / 2.0
            
            # Camera intrinsics (from actual RealSense camera)
            focal_length_x = 608.28  # pixels
            focal_length_y = 608.73  # pixels
            principal_point_x = 322.55  # pixels
            principal_point_y = 242.21  # pixels
            
            # Convert pixel coordinates to 3D coordinates using camera intrinsics
            norm_x = (centroid_x - principal_point_x) / focal_length_x
            norm_y = (centroid_y - principal_point_y) / focal_length_y
            
            # Calculate 3D position using actual depth
            world_x = norm_x * depth
            world_y = norm_y * depth
            world_z = depth
            
            self.get_logger().info(f"Dex-Net 2 3D position: ({world_x:.3f}, {world_y:.3f}, {world_z:.3f})")
            
            # Use cached RealSense depth image with a bbox mask (ROI)
            if self.depth_image is None:
                self.get_logger().warn("No cached depth image available; falling back to geometric method")
                return self._estimate_grasp_geometric(bbox, object_name, depth, response)

            img_height, img_width = self.depth_image.shape[:2]
            if img_height <= 0 or img_width <= 0:
                self.get_logger().warn("Invalid cached depth image; falling back to geometric method")
                return self._estimate_grasp_geometric(bbox, object_name, depth, response)

            # Clamp bbox to image bounds and create mask
            x1_i = int(max(0, min(img_width - 1, x1)))
            y1_i = int(max(0, min(img_height - 1, y1)))
            x2_i = int(max(0, min(img_width, x2)))
            y2_i = int(max(0, min(img_height, y2)))

            if not (x2_i > x1_i and y2_i > y1_i):
                self.get_logger().warn("Empty or invalid bbox after clamping; falling back to geometric method")
                return self._estimate_grasp_geometric(bbox, object_name, depth, response)

            mask = np.zeros((img_height, img_width), dtype=np.uint8)
            mask[y1_i:y2_i, x1_i:x2_i] = 255

            # Generate point cloud from depth with ROI mask
            t_pc_start = time.time()
            pc = self.depth_to_pointcloud(
                self.depth_image,
                (focal_length_x, focal_length_y, principal_point_x, principal_point_y),
                mask=mask,
                delta=0.05,
            )
            t_pc = time.time() - t_pc_start
            
            num_points = np.asarray(pc.points).shape[0]
            self.get_logger().info(f"Generated focused point cloud with {num_points} points")
            
            if num_points < 10:
                self.get_logger().warn("Too few points in point cloud, falling back to geometric method")
                return self._estimate_grasp_geometric(bbox, object_name, depth, response)
            
            # Use simplified Dex-Net 2 approach with 2cm gripper constraints
            # Calculate target point from bounding box center
            target_point = np.array([world_x, world_y, world_z])
            
            # Sample antipodal grasps using simplified method with 2cm constraints
            t_sample_start = time.time()
            grasps = self._sample_antipodal_grasps_2cm(pc, target_point)
            t_sample = time.time() - t_sample_start
            
            if not grasps:
                self.get_logger().warn("No grasps found by Dex-Net 2, falling back to geometric method")
                return self._estimate_grasp_geometric(bbox, object_name, depth, response)
            
            # Find best grasp closest to target point
            self.get_logger().info("Starting grasp selection process...")
            t_select_start = time.time()
            best_grasp, best_score = self._select_best_grasp_2cm(grasps, target_point)
            t_select = time.time() - t_select_start
            
            if best_grasp is not None:
                self.get_logger().info("✅ Dex-Net 2 found valid grasp, using it!")
                
                # Visualize the grasps if enabled
                if self.visualize_grasps:
                    self._visualize_dexnet_grasps(pc, grasps, best_grasp, target_point, object_name)
                    # Also create RGB overlay
                    self._create_rgb_overlay_visualization(grasps, best_grasp, target_point, object_name, bbox)
                
                # Convert simplified grasp to ROS pose
                grasp_pose = self._simplified_grasp_to_pose(best_grasp)
                
                response.best_grasp_pose = grasp_pose
                response.confidence = float(best_score)
                
                # Generate candidate poses from other grasps
                response.candidate_poses = self._generate_candidate_poses_2cm(grasps, target_point)
                
                self.get_logger().info(f"Dex-Net 2 generated grasp with confidence {best_score:.3f}")
                overall_time = time.time() - overall_start
                self.get_logger().info(
                    f"Timing: total={overall_time:.3f}s, pc={t_pc:.3f}s, sample={t_sample:.3f}s, select={t_select:.3f}s, grasps={len(grasps)}"
                )
                return response
            else:
                self.get_logger().warn("❌ No valid grasps found by Dex-Net 2, falling back to geometric method")
                return self._estimate_grasp_geometric(bbox, object_name, depth, response)
                
        except Exception as e:
            self.get_logger().error(f"Dex-Net 2 estimation failed: {e}")
            self.get_logger().info("Falling back to geometric method")
            return self._estimate_grasp_geometric(bbox, object_name, depth, response)
    
    def _estimate_grasp_geometric(self, bbox, object_name, depth, response):
        """Fallback geometric grasp estimation method"""
        try:
            overall_start = time.time()
            x1, y1, x2, y2 = bbox[:4]
            centroid_x = (x1 + x2) / 2.0
            centroid_y = (y1 + y2) / 2.0
            
            # Camera intrinsics (from actual RealSense camera)
            focal_length_x = 608.28  # pixels
            focal_length_y = 608.73  # pixels
            principal_point_x = 322.55  # pixels
            principal_point_y = 242.21  # pixels
            
            # Convert pixel coordinates to normalized coordinates using actual principal point
            norm_x = (centroid_x - principal_point_x) / focal_length_x
            norm_y = (centroid_y - principal_point_y) / focal_length_y
            
            # Use actual depth from depth camera
            actual_distance = depth
            
            # Calculate 3D position using actual depth
            world_x = norm_x * actual_distance
            world_y = norm_y * actual_distance
            world_z = actual_distance
            
            # Add height offset for grasp position
            grasp_z = world_z + self.grasp_height_offset
            
            self.get_logger().info(f"Geometric 3D position: ({world_x:.3f}, {world_y:.3f}, {world_z:.3f})")
            self.get_logger().info(f"Geometric grasp position: ({world_x:.3f}, {world_y:.3f}, {grasp_z:.3f})")
            
            # Create grasp pose with downward-pointing gripper
            grasp_pose = self.create_downward_grasp_pose(world_x, world_y, grasp_z)
            
            # Set response
            response.best_grasp_pose = grasp_pose
            response.confidence = 0.8  # Lower confidence for geometric method
            
            # Generate candidate poses (variations of the main grasp)
            response.candidate_poses = self.generate_candidate_poses(world_x, world_y, grasp_z)
            
            self.get_logger().info(f"Generated geometric grasp pose")
            overall_time = time.time() - overall_start
            self.get_logger().info(f"Timing (geometric): total={overall_time:.3f}s")

            # Optional visualization for geometric method using ROI depth point cloud
            if self.visualize_grasps:
                try:
                    if self.depth_image is not None:
                        # Create mask from bbox
                        img_height, img_width = self.depth_image.shape[:2]
                        x1_i = int(max(0, min(img_width - 1, x1)))
                        y1_i = int(max(0, min(img_height - 1, y1)))
                        x2_i = int(max(0, min(img_width, x2)))
                        y2_i = int(max(0, min(img_height, y2)))
                        if x2_i > x1_i and y2_i > y1_i:
                            mask = np.zeros((img_height, img_width), dtype=np.uint8)
                            mask[y1_i:y2_i, x1_i:x2_i] = 255
                            pc = self.depth_to_pointcloud(
                                self.depth_image,
                                (focal_length_x, focal_length_y, principal_point_x, principal_point_y),
                                mask=mask,
                                delta=0.05,
                            )
                        else:
                            pc = o3d.geometry.PointCloud()
                    else:
                        pc = o3d.geometry.PointCloud()

                    # Build a simple grasp representation for visualization
                    grasp = {
                        'center': np.array([world_x, world_y, world_z + self.grasp_height_offset], dtype=float),
                        'approach_direction': np.array([0.0, 0.0, -1.0], dtype=float),
                        'gripper_axis': np.array([1.0, 0.0, 0.0], dtype=float),
                        'contact_points': [],
                        'width': 0.015,
                    }
                    target_point = np.array([world_x, world_y, world_z], dtype=float)
                    self._visualize_dexnet_grasps(pc, [grasp], grasp, target_point, object_name)
                    # Also create RGB overlay
                    self._create_rgb_overlay_visualization([grasp], grasp, target_point, object_name, bbox)
                except Exception as viz_e:
                    self.get_logger().warn(f"Geometric grasp visualization failed: {viz_e}")
            
            return response
            
        except Exception as e:
            self.get_logger().error(f"Geometric grasp estimation failed: {e}")
            response.confidence = 0.0
            return response
    
    def _create_focused_point_cloud(self, bbox, depth, fx, fy, cx, cy):
        """
        Create a focused point cloud around the detected object using camera intrinsics.
        This is more accurate than synthetic depth images as it uses proper 3D geometry.
        """
        x1, y1, x2, y2 = bbox[:4]
        centroid_x = (x1 + x2) / 2.0
        centroid_y = (y1 + y2) / 2.0
        
        # Calculate object dimensions in pixels
        bbox_width = x2 - x1
        bbox_height = y2 - y1
        
        # Estimate object size in 3D space based on depth and pixel size
        # Objects appear smaller when farther away
        object_width_3d = (bbox_width / fx) * depth
        object_height_3d = (bbox_height / fy) * depth
        
        # Create a more realistic object shape than a simple rectangle
        # Generate points in a more natural distribution
        points = []
        
        # Add points around the object center with realistic variation
        num_points = 200  # Reasonable number for Contact GraspNet
        
        for i in range(num_points):
            # Generate points in a more natural distribution (Gaussian-like)
            # Add some randomness to simulate real object surfaces
            offset_x = np.random.normal(0, object_width_3d / 4)
            offset_y = np.random.normal(0, object_height_3d / 4)
            offset_z = np.random.normal(0, 0.02)  # ±2cm depth variation
            
            # Convert back to pixel coordinates to check if within bbox
            pixel_x = centroid_x + (offset_x * fx / depth)
            pixel_y = centroid_y + (offset_y * fy / depth)
            
            # Only include points that are within the bounding box
            if x1 <= pixel_x <= x2 and y1 <= pixel_y <= y2:
                # Convert to 3D coordinates using camera intrinsics
                world_x = (pixel_x - cx) * depth / fx
                world_y = (pixel_y - cy) * depth / fy
                world_z = depth + offset_z
                
                points.append([world_x, world_y, world_z])
        
        # Add some table background points for spatial context
        table_points = 50
        table_depth = self.table_depth
        
        for i in range(table_points):
            # Generate points around the object but at table depth
            offset_x = np.random.normal(0, object_width_3d)
            offset_y = np.random.normal(0, object_height_3d)
            
            pixel_x = centroid_x + (offset_x * fx / depth)
            pixel_y = centroid_y + (offset_y * fy / depth)
            
            # Convert to 3D coordinates at table depth
            world_x = (pixel_x - cx) * table_depth / fx
            world_y = (pixel_y - cy) * table_depth / fy
            world_z = table_depth + np.random.normal(0, 0.01)
            
            points.append([world_x, world_y, world_z])
        
        # Create Open3D point cloud
        pc = o3d.geometry.PointCloud()
        if len(points) > 0:
            pc.points = o3d.utility.Vector3dVector(np.array(points))
        else:
            # Fallback: create minimal point cloud
            pc.points = o3d.utility.Vector3dVector(np.array([[0, 0, depth]]))
        
        return pc
    
    def _sample_antipodal_grasps_2cm(self, point_cloud, target_point):
        """Sample antipodal grasps optimized for 2cm gripper"""
        try:
            points = np.asarray(point_cloud.points)
            if len(points) < 10:
                self.get_logger().warn(f"Too few points for grasp sampling: {len(points)}")
                return []
            
            # Log point cloud statistics
            min_pt = np.min(points, axis=0)
            max_pt = np.max(points, axis=0)
            size = max_pt - min_pt
            self.get_logger().info(f"Point cloud stats: {len(points)} points, size={size[0]:.3f}x{size[1]:.3f}x{size[2]:.3f}m")
            
            grasps = []
            max_grasps = 100  # More attempts for small gripper
            valid_grasps = 0
            rejected_width = 0
            
            # Sample points closer to target for better grasps
            target_distances = np.linalg.norm(points - target_point, axis=1)
            # Prefer points closer to target (weighted sampling)
            weights = 1.0 / (1.0 + target_distances * 10)
            weights = weights / np.sum(weights)
            
            for i in range(max_grasps):
                # Weighted random selection favoring points closer to target
                idx = np.random.choice(len(points), p=weights)
                point = points[idx]
                
                # Find antipodal point with 2cm gripper constraints
                point_to_others = points - point
                distances = np.linalg.norm(point_to_others, axis=1)
                
                # For 2cm gripper, look for points that are close together
                # Ideal grasp width for 2cm gripper: 1-2cm
                ideal_width = 0.015  # 1.5cm ideal
                width_tolerance = 0.005  # ±5mm tolerance
                
                # Filter points by 2cm gripper constraints
                gripper_width_mask = (distances > ideal_width - width_tolerance) & (distances < ideal_width + width_tolerance)
                
                if np.any(gripper_width_mask):
                    # Among suitable width points, find the furthest
                    suitable_distances = distances[gripper_width_mask]
                    suitable_indices = np.where(gripper_width_mask)[0]
                    antipodal_idx = suitable_indices[np.argmax(suitable_distances)]
                else:
                    # Fallback: find points with reasonable width for 2cm gripper
                    reasonable_mask = (distances > 0.005) & (distances < 0.02)  # 5mm to 2cm
                    if np.any(reasonable_mask):
                        reasonable_distances = distances[reasonable_mask]
                        reasonable_indices = np.where(reasonable_mask)[0]
                        antipodal_idx = reasonable_indices[np.argmax(reasonable_distances)]
                    else:
                        # Last resort: find closest point
                        antipodal_idx = np.argmin(distances[distances > 0])
                
                antipodal_point = points[antipodal_idx]
                
                # Calculate grasp center and approach direction
                grasp_center = (point + antipodal_point) / 2.0
                approach_direction = antipodal_point - point
                approach_direction = approach_direction / np.linalg.norm(approach_direction)
                
                # Create simplified grasp representation with yaw encoded by gripper axis
                contact_vec = antipodal_point - point
                # Remove component along approach to get lateral axis (yaw around approach)
                lateral = contact_vec - np.dot(contact_vec, approach_direction) * approach_direction
                if np.linalg.norm(lateral) < 1e-6:
                    # Fallback: pick any perpendicular vector
                    arbitrary = np.array([1.0, 0.0, 0.0])
                    if abs(np.dot(arbitrary, approach_direction)) > 0.9:
                        arbitrary = np.array([0.0, 1.0, 0.0])
                    lateral = np.cross(approach_direction, arbitrary)
                gripper_axis = lateral / np.linalg.norm(lateral)

                grasp = {
                    'center': grasp_center,
                    'approach_direction': approach_direction,
                    'gripper_axis': gripper_axis,
                    'contact_points': [point, antipodal_point],
                    'width': np.linalg.norm(antipodal_point - point)
                }
                
                # Strict 2cm gripper constraints
                min_width = 0.005  # 5mm minimum
                max_width = 0.02   # 2cm maximum (your gripper limit)
                
                if min_width < grasp['width'] < max_width:
                    grasps.append(grasp)
                    valid_grasps += 1
                else:
                    rejected_width += 1
                    if i < 10:  # Log first 10 rejections
                        self.get_logger().info(f"Grasp {i} rejected: width={grasp['width']:.4f}m (min={min_width}, max={max_width})")
            
            self.get_logger().info(f"Dex-Net 2 (2cm gripper): {valid_grasps} valid grasps, {rejected_width} rejected by width")
            self.get_logger().info(f"Dex-Net 2 sampled {len(grasps)} grasps")
            return grasps
            
        except Exception as e:
            self.get_logger().error(f"Failed to sample grasps with Dex-Net 2 (2cm gripper): {e}")
            return []
    
    def _select_best_grasp_2cm(self, grasps, target_point):
        """Select the best grasp from 2cm gripper grasps"""
        try:
            if not grasps:
                return None, 0.0
            
            best_grasp = None
            best_score = 0.0
            min_dist = float("inf")
            
            for grasp in grasps:
                # Get grasp center position
                grasp_center = grasp['center']
                dist = np.linalg.norm(grasp_center - target_point)
                
                # Quality score optimized for 2cm gripper
                # Prefer grasps closer to target with good width
                ideal_width = 0.015  # 1.5cm ideal for 2cm gripper
                width_score = 1.0 - abs(grasp['width'] - ideal_width) / ideal_width
                distance_score = 1.0 / (1.0 + dist * 10)
                quality_score = (width_score + distance_score) / 2.0
                
                if quality_score > best_score:
                    best_score = quality_score
                    best_grasp = grasp
                    min_dist = dist
            
            if best_grasp is not None:
                self.get_logger().info(f"Selected best Dex-Net grasp (2cm gripper): dist={min_dist:.3f}, score={best_score:.3f}, width={best_grasp['width']:.3f}m")
            
            return best_grasp, best_score
            
        except Exception as e:
            self.get_logger().error(f"Error selecting best Dex-Net grasp (2cm gripper): {e}")
            return None, 0.0
    
    def _simplified_grasp_to_pose(self, grasp):
        """Convert simplified grasp to ROS Pose"""
        try:
            pose = Pose()
            
            # Get grasp center position
            center = grasp['center']
            pose.position.x = float(center[0])
            pose.position.y = float(center[1])
            pose.position.z = float(center[2])
            
            # Get grasp approach direction and convert to quaternion
            approach = grasp['approach_direction']
            gripper_axis = grasp['gripper_axis']
            
            # Create rotation matrix from approach and gripper axis
            z_axis = approach / np.linalg.norm(approach)
            x_axis = gripper_axis / np.linalg.norm(gripper_axis)
            y_axis = np.cross(z_axis, x_axis)
            y_axis = y_axis / np.linalg.norm(y_axis)
            x_axis = np.cross(y_axis, z_axis)
            
            rotation_matrix = np.column_stack([x_axis, y_axis, z_axis])
            quaternion = self._rotation_matrix_to_quaternion(rotation_matrix)
            
            pose.orientation.x = quaternion[0]
            pose.orientation.y = quaternion[1]
            pose.orientation.z = quaternion[2]
            pose.orientation.w = quaternion[3]
            
            return pose
            
        except Exception as e:
            self.get_logger().error(f"Error converting simplified grasp to pose: {e}")
            return self.create_downward_grasp_pose(0, 0, 0)
    
    def _generate_candidate_poses_2cm(self, grasps, target_point, max_candidates=5):
        """Generate candidate poses from 2cm gripper grasps"""
        candidates = []
        
        try:
            # Sort grasps by distance to target point
            grasp_distances = []
            for grasp in grasps:
                grasp_center = grasp['center']
                dist = np.linalg.norm(grasp_center - target_point)
                grasp_distances.append((grasp, dist))
            
            # Sort by distance (closest first)
            grasp_distances.sort(key=lambda x: x[1])
            
            # Take top candidates
            for grasp, dist in grasp_distances[:max_candidates]:
                if dist < 0.05:  # Only include grasps within 5cm of target
                    pose = self._simplified_grasp_to_pose(grasp)
                    candidates.append(pose)
            
        except Exception as e:
            self.get_logger().error(f"Error generating candidate poses from Dex-Net (2cm gripper): {e}")
        
        return candidates
    
    def _visualize_dexnet_grasps(self, point_cloud, grasps, best_grasp, target_point, object_name):
        """Visualize Dex-Net 2 grasps using Open3D"""
        try:
            import open3d.visualization as vis
            
            # Create visualizer
            vis = vis.Visualizer()
            vis.create_window(f"Dex-Net 2 Grasps for {object_name}", width=1200, height=800)
            
            # Add point cloud
            vis.add_geometry(point_cloud)
            
            # Add target point (red sphere)
            target_sphere = o3d.geometry.TriangleMesh.create_sphere(radius=0.01)
            target_sphere.translate(target_point)
            target_sphere.paint_uniform_color([1, 0, 0])  # Red
            vis.add_geometry(target_sphere)
            
            # Add all grasps (blue)
            for i, grasp in enumerate(grasps[:10]):  # Show top 10 grasps
                # Create gripper visualization
                gripper_vis = self._create_gripper_visualization(grasp, color=[0, 0, 1])  # Blue
                vis.add_geometry(gripper_vis)
                
                # Add grasp center (small sphere)
                center_sphere = o3d.geometry.TriangleMesh.create_sphere(radius=0.005)
                center_sphere.translate(grasp['center'])
                center_sphere.paint_uniform_color([0, 0, 1])  # Blue
                vis.add_geometry(center_sphere)
            
            # Highlight best grasp (green)
            if best_grasp is not None:
                best_gripper_vis = self._create_gripper_visualization(best_grasp, color=[0, 1, 0])  # Green
                vis.add_geometry(best_gripper_vis)
                
                # Add best grasp center (larger green sphere)
                best_center_sphere = o3d.geometry.TriangleMesh.create_sphere(radius=0.008)
                best_center_sphere.translate(best_grasp['center'])
                best_center_sphere.paint_uniform_color([0, 1, 0])  # Green
                vis.add_geometry(best_center_sphere)
            
            # Set up camera view
            vis.get_render_option().point_size = 3.0
            vis.get_render_option().background_color = np.array([0.1, 0.1, 0.1])
            
            # Run visualization (non-blocking)
            vis.poll_events()
            vis.update_renderer()
            
            # Keep window open for a few seconds
            import time
            time.sleep(3)
            
            # Save screenshot if possible
            try:
                screenshot_path = f"/tmp/dexnet_grasps_{object_name}_{int(time.time())}.png"
                vis.capture_screen_image(screenshot_path)
                self.get_logger().info(f"📸 Saved grasp visualization to {screenshot_path}")
            except Exception as e:
                self.get_logger().debug(f"Could not save screenshot: {e}")
            
            vis.destroy_window()
            
            self.get_logger().info(f"🎨 Visualized {len(grasps)} Dex-Net 2 grasps for {object_name}")
            
        except Exception as e:
            self.get_logger().warn(f"Failed to visualize Dex-Net 2 grasps: {e}")
    
    def _create_gripper_visualization(self, grasp, color=[0, 0, 1]):
        """Create a 3D visualization of the gripper for a grasp"""
        try:
            # Get grasp parameters
            center = grasp['center']
            approach = grasp['approach_direction']
            gripper_axis = grasp['gripper_axis']
            width = grasp['width']
            
            # Create gripper geometry
            gripper_geometry = o3d.geometry.TriangleMesh()
            
            # Create two gripper fingers
            finger_length = 0.0065  # 3cm finger length 0.03
            finger_width = 0.01  # 5mm finger width 0.005
            finger_height = 0.05  # 1cm finger height 0.01
            
            # Create left finger
            left_finger = o3d.geometry.TriangleMesh.create_box(
                width=finger_width, height=finger_height, depth=finger_length
            )
            
            # Create right finger
            right_finger = o3d.geometry.TriangleMesh.create_box(
                width=finger_width, height=finger_height, depth=finger_length
            )
            
            # Position and orient fingers according to grasp frame (encode yaw)
            finger_offset = width / 2.0 + finger_width / 2.0

            # Build rotation matrix from grasp axes
            z_axis = approach / np.linalg.norm(approach)
            x_axis = gripper_axis / np.linalg.norm(gripper_axis)
            y_axis = np.cross(z_axis, x_axis)
            y_axis = y_axis / np.linalg.norm(y_axis)
            x_axis = np.cross(y_axis, z_axis)
            R = np.column_stack([x_axis, y_axis, z_axis])

            # Create rotation for Open3D
            left_finger.rotate(R, center=[0, 0, 0])
            right_finger.rotate(R, center=[0, 0, 0])

            # Translate to positions along gripper axis
            left_pos = center - x_axis * finger_offset
            right_pos = center + x_axis * finger_offset
            left_finger.translate(left_pos)
            right_finger.translate(right_pos)
            
            # Combine fingers
            gripper_geometry += left_finger
            gripper_geometry += right_finger
            
            # Color the gripper
            gripper_geometry.paint_uniform_color(color)
            
            return gripper_geometry
            
        except Exception as e:
            self.get_logger().error(f"Error creating gripper visualization: {e}")
            # Return empty geometry as fallback
            return o3d.geometry.TriangleMesh()
    
    def _visualize_grasp_results(self, point_cloud, pred_grasps, scores, object_name):
        """Visualize point cloud and grasp results for debugging"""
        try:
            # Import grasp visualizer
            from grasp_visualizer import GraspVisualizer
            
            # Create visualizer instance
            visualizer = GraspVisualizer()
            
            # Visualize with both Open3D and RViz
            visualizer.visualize_point_cloud_and_grasps(
                point_cloud, pred_grasps, scores, object_name,
                show_open3d=True, show_rviz=True
            )
            
            self.get_logger().info(f"🎨 Visualized {len(point_cloud)} points and grasps for {object_name}")
            
        except Exception as e:
            self.get_logger().warn(f"Failed to visualize grasp results: {e}")
    
    def _select_best_grasp(self, pred_grasps, scores, target_point):
        """Select the best grasp based on proximity to target point and quality score"""
        try:
            if len(pred_grasps) == 0:
                self.get_logger().warn("No grasp predictions available")
                return None, 0.0
            
            self.get_logger().info(f"Selecting best grasp from {len(pred_grasps)} regions")
            self.get_logger().info(f"Target point: [{target_point[0]:.3f}, {target_point[1]:.3f}, {target_point[2]:.3f}]")
            
            best_grasp = None
            best_score = 0.0
            min_dist = float("inf")
            total_grasps = 0
            
            for k, grasp_list in pred_grasps.items():
                region_scores = scores.get(k, [])
                self.get_logger().info(f"Region {k}: {len(grasp_list)} grasps, {len(region_scores)} scores")
                total_grasps += len(grasp_list)
                
                for i, grasp in enumerate(grasp_list):
                    grasp_center = grasp[:3, 3]
                    dist = np.linalg.norm(grasp_center - target_point)
                    grasp_score = region_scores[i] if i < len(region_scores) else 0.0
                    
                    # Combine distance and quality score
                    # Closer grasps with higher scores are preferred
                    combined_score = grasp_score / (1.0 + dist * 10)  # Scale distance
                    
                    if combined_score > best_score:
                        best_score = combined_score
                        best_grasp = grasp
                        min_dist = dist
                        
                        self.get_logger().info(f"New best grasp: score={grasp_score:.3f}, dist={dist:.3f}, combined={combined_score:.3f}")
            
            self.get_logger().info(f"Selected best grasp from {total_grasps} total grasps")
            if best_grasp is not None:
                self.get_logger().info(f"Best grasp center: [{best_grasp[0,3]:.3f}, {best_grasp[1,3]:.3f}, {best_grasp[2,3]:.3f}]")
                self.get_logger().info(f"Best grasp score: {best_score:.3f}")
            else:
                self.get_logger().warn("No valid grasp found!")
            
            return best_grasp, best_score
            
        except Exception as e:
            self.get_logger().error(f"Error selecting best grasp: {e}")
            return None, 0.0
    
    def _grasp_transform_to_pose(self, grasp_transform):
        """Convert Contact GraspNet 4x4 transformation matrix to ROS Pose"""
        pose = Pose()
        
        # Extract position
        pose.position.x = float(grasp_transform[0, 3])
        pose.position.y = float(grasp_transform[1, 3])
        pose.position.z = float(grasp_transform[2, 3])
        
        # Extract rotation matrix and convert to quaternion
        rotation_matrix = grasp_transform[:3, :3]
        quaternion = self._rotation_matrix_to_quaternion(rotation_matrix)
        
        pose.orientation.x = quaternion[0]
        pose.orientation.y = quaternion[1]
        pose.orientation.z = quaternion[2]
        pose.orientation.w = quaternion[3]
        
        return pose
    
    def _rotation_matrix_to_quaternion(self, rotation_matrix):
        """Convert 3x3 rotation matrix to quaternion [x, y, z, w]"""
        try:
            # Use scipy.spatial.transform.Rotation for reliable conversion
            from scipy.spatial.transform import Rotation as R
            
            # Convert numpy array to scipy Rotation object
            r = R.from_matrix(rotation_matrix)
            quaternion = r.as_quat()  # Returns [x, y, z, w]
            
            return quaternion.tolist()
            
        except ImportError:
            # Fallback to manual conversion if scipy is not available
            try:
                trace = np.trace(rotation_matrix)
                if trace > 0:
                    s = np.sqrt(trace + 1.0) * 2  # s = 4 * qw
                    qw = 0.25 * s
                    qx = (rotation_matrix[2, 1] - rotation_matrix[1, 2]) / s
                    qy = (rotation_matrix[0, 2] - rotation_matrix[2, 0]) / s
                    qz = (rotation_matrix[1, 0] - rotation_matrix[0, 1]) / s
                elif rotation_matrix[0, 0] > rotation_matrix[1, 1] and rotation_matrix[0, 0] > rotation_matrix[2, 2]:
                    s = np.sqrt(1.0 + rotation_matrix[0, 0] - rotation_matrix[1, 1] - rotation_matrix[2, 2]) * 2
                    qw = (rotation_matrix[2, 1] - rotation_matrix[1, 2]) / s
                    qx = 0.25 * s
                    qy = (rotation_matrix[0, 1] + rotation_matrix[1, 0]) / s
                    qz = (rotation_matrix[0, 2] + rotation_matrix[2, 0]) / s
                elif rotation_matrix[1, 1] > rotation_matrix[2, 2]:
                    s = np.sqrt(1.0 + rotation_matrix[1, 1] - rotation_matrix[0, 0] - rotation_matrix[2, 2]) * 2
                    qw = (rotation_matrix[0, 2] - rotation_matrix[2, 0]) / s
                    qx = (rotation_matrix[0, 1] + rotation_matrix[1, 0]) / s
                    qy = 0.25 * s
                    qz = (rotation_matrix[1, 2] + rotation_matrix[2, 1]) / s
                else:
                    s = np.sqrt(1.0 + rotation_matrix[2, 2] - rotation_matrix[0, 0] - rotation_matrix[1, 1]) * 2
                    qw = (rotation_matrix[1, 0] - rotation_matrix[0, 1]) / s
                    qx = (rotation_matrix[0, 2] + rotation_matrix[2, 0]) / s
                    qy = (rotation_matrix[1, 2] + rotation_matrix[2, 1]) / s
                    qz = 0.25 * s
                
                return [qx, qy, qz, qw]
                
            except Exception as e:
                self.get_logger().error(f"Error in manual quaternion conversion: {e}")
                return [0.0, 0.0, 0.0, 1.0]
                
        except Exception as e:
            self.get_logger().error(f"Error converting rotation matrix to quaternion: {e}")
            # Return identity quaternion as fallback
            return [0.0, 0.0, 0.0, 1.0]
    
    def _generate_candidate_poses_from_grasps(self, pred_grasps, scores, target_point, max_candidates=5):
        """Generate candidate poses from Contact GraspNet predictions"""
        candidates = []
        
        try:
            # Collect all grasps with their scores
            all_grasps = []
            for k, grasp_list in pred_grasps.items():
                for i, grasp in enumerate(grasp_list):
                    grasp_center = grasp[:3, 3]
                    dist = np.linalg.norm(grasp_center - target_point)
                    grasp_score = scores[k][i]
                    combined_score = grasp_score / (1.0 + dist * 10)
                    all_grasps.append((grasp, combined_score))
            
            # Sort by combined score and take top candidates
            all_grasps.sort(key=lambda x: x[1], reverse=True)
            
            for grasp, score in all_grasps[:max_candidates]:
                if score > 0.1:  # Minimum quality threshold
                    pose = self._grasp_transform_to_pose(grasp)
                    candidates.append(pose)
            
        except Exception as e:
            self.get_logger().error(f"Error generating candidate poses: {e}")
    
        return candidates
    
    def _project_3d_to_2d(self, point_3d, fx, fy, cx, cy):
        """Project 3D point to 2D image coordinates using camera intrinsics"""
        x, y, z = point_3d
        if z <= 0:
            return None  # Point behind camera
        u = int(fx * x / z + cx)
        v = int(fy * y / z + cy)
        return (u, v)
    
    def _create_rgb_overlay_visualization(self, grasps, best_grasp, target_point, object_name, bbox):
        """Create RGB image with grasp overlays and save it"""
        try:
            if self.rgb_image is None:
                self.get_logger().warn("No RGB image available for overlay")
                return
            
            # Camera intrinsics (from actual RealSense camera)
            fx, fy = 608.28, 608.73
            cx, cy = 322.55, 242.21
            
            # Create copy of RGB image for overlay
            overlay_img = self.rgb_image.copy()
            
            # Draw bounding box
            x1, y1, x2, y2 = bbox[:4]
            cv2.rectangle(overlay_img, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
            
            # Draw target point
            target_2d = self._project_3d_to_2d(target_point, fx, fy, cx, cy)
            if target_2d:
                cv2.circle(overlay_img, target_2d, 8, (0, 0, 255), -1)  # Red circle
                cv2.putText(overlay_img, "Target", (target_2d[0] + 10, target_2d[1]), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
            
            # Draw all grasps (blue)
            for i, grasp in enumerate(grasps[:10]):  # Show top 10
                self._draw_grasp_on_image(overlay_img, grasp, (255, 0, 0), fx, fy, cx, cy)  # Blue
            
            # Draw best grasp (green)
            if best_grasp:
                self._draw_grasp_on_image(overlay_img, best_grasp, (0, 255, 0), fx, fy, cx, cy)  # Green
                
                # Add text label for best grasp
                center_2d = self._project_3d_to_2d(best_grasp['center'], fx, fy, cx, cy)
                if center_2d:
                    cv2.putText(overlay_img, "Best Grasp", (center_2d[0] + 10, center_2d[1] - 10),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            
            # Add title and info
            cv2.putText(overlay_img, f"Grasp Visualization: {object_name}", (10, 30),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            cv2.putText(overlay_img, f"Grasps: {len(grasps)}", (10, 60),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            
            # Save overlay image
            import time
            timestamp = int(time.time())
            overlay_path = f"/tmp/grasp_overlay_{object_name}_{timestamp}.png"
            cv2.imwrite(overlay_path, overlay_img)
            self.get_logger().info(f"📸 Saved grasp overlay to {overlay_path}")
            
        except Exception as e:
            self.get_logger().error(f"Failed to create RGB overlay: {e}")
    
    def _draw_grasp_on_image(self, image, grasp, color, fx, fy, cx, cy):
        """Draw a grasp visualization on the RGB image"""
        try:
            center = grasp['center']
            gripper_axis = grasp['gripper_axis']
            width = grasp['width']
            
            # Project grasp center
            center_2d = self._project_3d_to_2d(center, fx, fy, cx, cy)
            if not center_2d:
                return
            
            # Calculate finger positions in 3D
            finger_offset = width / 2.0
            left_finger_3d = center - gripper_axis * finger_offset
            right_finger_3d = center + gripper_axis * finger_offset
            
            # Project finger positions to 2D
            left_2d = self._project_3d_to_2d(left_finger_3d, fx, fy, cx, cy)
            right_2d = self._project_3d_to_2d(right_finger_3d, fx, fy, cx, cy)
            
            # Draw grasp center
            cv2.circle(image, center_2d, 4, color, -1)
            
            # Draw gripper fingers as rectangles if both projections are valid
            if left_2d and right_2d:
                # Draw line connecting fingers
                cv2.line(image, left_2d, right_2d, color, 2)
                
                # Draw finger rectangles
                finger_size = 8
                cv2.rectangle(image, 
                             (left_2d[0] - finger_size//2, left_2d[1] - finger_size//2),
                             (left_2d[0] + finger_size//2, left_2d[1] + finger_size//2),
                             color, -1)
                cv2.rectangle(image, 
                             (right_2d[0] - finger_size//2, right_2d[1] - finger_size//2),
                             (right_2d[0] + finger_size//2, right_2d[1] + finger_size//2),
                             color, -1)
            
        except Exception as e:
            self.get_logger().debug(f"Error drawing grasp on image: {e}")
    
    def create_downward_grasp_pose(self, x, y, z):
        """Create a grasp pose with gripper pointing downward"""
        pose = Pose()
        
        # Position
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(z)
        
        # Orientation: gripper pointing downward (Z-axis down)
        # This corresponds to a rotation around X-axis by 180 degrees
        # Quaternion for 180-degree rotation around X-axis: (1, 0, 0, 0)
        pose.orientation.x = 1.0
        pose.orientation.y = 0.0
        pose.orientation.z = 0.0
        pose.orientation.w = 0.0
        
        return pose
    
    def generate_candidate_poses(self, x, y, z):
        """Generate alternative grasp poses"""
        candidates = []
        
        # Main grasp pose only
        main_pose = self.create_downward_grasp_pose(x, y, z)
        candidates.append(main_pose)
        
        return candidates


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        server = EstimateGraspServer()
        rclpy.spin(server)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()