#!/usr/bin/env python3
"""
Grasp Visualization System for 3D Point Clouds and Contact GraspNet Grasps
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, Point, Quaternion
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header, ColorRGBA
import numpy as np
import open3d as o3d
import threading
from typing import List, Dict, Any


class GraspVisualizer(Node):
    """Visualization system for 3D point clouds and grasp poses"""
    
    def __init__(self):
        super().__init__('grasp_visualizer')
        
        # RViz publishers
        self.point_cloud_pub = self.create_publisher(MarkerArray, '/grasp_visualization/point_cloud', 10)
        self.grasp_poses_pub = self.create_publisher(MarkerArray, '/grasp_visualization/grasp_poses', 10)
        self.candidate_grasps_pub = self.create_publisher(MarkerArray, '/grasp_visualization/candidate_grasps', 10)
        
        self.get_logger().info("Grasp visualizer initialized")
    
    def visualize_point_cloud_and_grasps(self, point_cloud: np.ndarray, grasps: Dict[int, np.ndarray], 
                                       scores: Dict[int, np.ndarray], object_name: str = "object",
                                       show_open3d: bool = True, show_rviz: bool = True):
        """Visualize point cloud and Contact GraspNet grasps"""
        try:
            self.get_logger().info(f"🎨 Visualizing {len(point_cloud)} points and grasps for {object_name}")
            
            if show_open3d:
                self._visualize_open3d_interactive(point_cloud, grasps, scores, object_name)
            
            if show_rviz:
                self._visualize_rviz_markers(point_cloud, grasps, scores, object_name)
                
        except Exception as e:
            self.get_logger().error(f"Visualization failed: {e}")
    
    def _visualize_open3d_interactive(self, point_cloud: np.ndarray, grasps: Dict[int, np.ndarray], 
                                    scores: Dict[int, np.ndarray], object_name: str):
        """Create interactive Open3D visualization window"""
        
        def _create_visualization():
            try:
                vis = o3d.visualization.Visualizer()
                vis.create_window(window_name=f"Grasp Visualization - {object_name}", width=1200, height=800)
                
                # Add point cloud
                pcd = o3d.geometry.PointCloud()
                pcd.points = o3d.utility.Vector3dVector(point_cloud)
                pcd.paint_uniform_color([0.5, 0.5, 0.5])  # Gray color
                vis.add_geometry(pcd)
                
                # Add coordinate frame at origin
                origin_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.1)
                vis.add_geometry(origin_frame)
                
                # Add grasp poses
                grasp_count = 0
                for region_id, grasp_list in grasps.items():
                    region_scores = scores.get(region_id, [])
                    
                    for i, grasp_transform in enumerate(grasp_list):
                        # Create coordinate frame for grasp
                        grasp_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.05)
                        grasp_frame.transform(grasp_transform)
                        
                        # Color by confidence score
                        if i < len(region_scores):
                            score = region_scores[i]
                            if score > 0.7:
                                grasp_frame.paint_uniform_color([0.0, 1.0, 0.0])  # Green
                            elif score > 0.4:
                                grasp_frame.paint_uniform_color([1.0, 1.0, 0.0])  # Yellow
                            else:
                                grasp_frame.paint_uniform_color([1.0, 0.0, 0.0])  # Red
                        
                        vis.add_geometry(grasp_frame)
                        grasp_count += 1
                
                self.get_logger().info(f"🎯 Open3D visualization ready with {grasp_count} grasp poses")
                
                # Run visualization
                vis.run()
                vis.destroy_window()
                
            except Exception as e:
                self.get_logger().error(f"Open3D visualization error: {e}")
        
        # Run in separate thread to avoid blocking
        if not hasattr(self, 'visualization_thread') or not self.visualization_thread.is_alive():
            self.visualization_thread = threading.Thread(target=_create_visualization, daemon=True)
            self.visualization_thread.start()
    
    def _visualize_rviz_markers(self, point_cloud: np.ndarray, grasps: Dict[int, np.ndarray], 
                              scores: Dict[int, np.ndarray], object_name: str):
        """Publish visualization markers to RViz"""
        
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = "camera_color_optical_frame"
        
        # Publish point cloud as markers
        self._publish_point_cloud_markers(header, point_cloud, object_name)
        
        # Publish grasp poses as markers
        self._publish_grasp_pose_markers(header, grasps, scores, object_name)
    
    def _publish_point_cloud_markers(self, header: Header, point_cloud: np.ndarray, object_name: str):
        """Publish point cloud as RViz markers"""
        marker_array = MarkerArray()
        
        marker = Marker()
        marker.header = header
        marker.ns = f"point_cloud_{object_name}"
        marker.id = 0
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.scale.x = 0.005  # Point size
        marker.scale.y = 0.005
        marker.scale.z = 0.005
        
        # Add points
        for point in point_cloud:
            p = Point()
            p.x = float(point[0])
            p.y = float(point[1])
            p.z = float(point[2])
            marker.points.append(p)
            marker.colors.append(ColorRGBA(r=0.5, g=0.5, b=0.5, a=1.0))
        
        marker_array.markers.append(marker)
        self.point_cloud_pub.publish(marker_array)
    
    def _publish_grasp_pose_markers(self, header: Header, grasps: Dict[int, np.ndarray], 
                                  scores: Dict[int, np.ndarray], object_name: str):
        """Publish grasp poses as RViz markers"""
        marker_array = MarkerArray()
        
        marker_id = 0
        for region_id, grasp_list in grasps.items():
            region_scores = scores.get(region_id, [])
            
            for i, grasp_transform in enumerate(grasp_list):
                marker = Marker()
                marker.header = header
                marker.ns = f"grasp_poses_{object_name}"
                marker.id = marker_id
                marker.type = Marker.ARROW
                marker.action = Marker.ADD
                
                # Set pose
                marker.pose.position.x = float(grasp_transform[0, 3])
                marker.pose.position.y = float(grasp_transform[1, 3])
                marker.pose.position.z = float(grasp_transform[2, 3])
                
                # Convert rotation matrix to quaternion
                quat = self._rotation_matrix_to_quaternion(grasp_transform[:3, :3])
                marker.pose.orientation.x = quat[0]
                marker.pose.orientation.y = quat[1]
                marker.pose.orientation.z = quat[2]
                marker.pose.orientation.w = quat[3]
                
                # Set scale and color
                marker.scale.x = 0.05  # Arrow length
                marker.scale.y = 0.01  # Arrow width
                marker.scale.z = 0.01
                
                # Color by confidence score
                if i < len(region_scores):
                    score = region_scores[i]
                    if score > 0.7:
                        marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)  # Green
                    elif score > 0.4:
                        marker.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0)  # Yellow
                    else:
                        marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)  # Red
                else:
                    marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)  # Red default
                
                marker_array.markers.append(marker)
                marker_id += 1
        
        self.grasp_poses_pub.publish(marker_array)
    
    def _rotation_matrix_to_quaternion(self, rotation_matrix: np.ndarray) -> List[float]:
        """Convert 3x3 rotation matrix to quaternion [x, y, z, w]"""
        try:
            from scipy.spatial.transform import Rotation as R
            r = R.from_matrix(rotation_matrix)
            return r.as_quat().tolist()
        except ImportError:
            # Simple fallback - return identity quaternion
            return [0.0, 0.0, 0.0, 1.0]
    
    def visualize_pre_grasp_sequence(self, object_position: Pose, grasp_pose: Pose, object_name: str):
        """Visualize pre-grasp sequence for robot execution"""
        try:
            header = Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = "base_link"
            
            marker_array = MarkerArray()
            
            # Object position marker
            obj_marker = Marker()
            obj_marker.header = header
            obj_marker.ns = f"pre_grasp_{object_name}"
            obj_marker.id = 0
            obj_marker.type = Marker.SPHERE
            obj_marker.action = Marker.ADD
            obj_marker.pose = object_position
            obj_marker.scale.x = 0.05
            obj_marker.scale.y = 0.05
            obj_marker.scale.z = 0.05
            obj_marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
            marker_array.markers.append(obj_marker)
            
            # Grasp pose marker
            grasp_marker = Marker()
            grasp_marker.header = header
            grasp_marker.ns = f"pre_grasp_{object_name}"
            grasp_marker.id = 1
            grasp_marker.type = Marker.ARROW
            grasp_marker.action = Marker.ADD
            grasp_marker.pose = grasp_pose
            grasp_marker.scale.x = 0.1
            grasp_marker.scale.y = 0.02
            grasp_marker.scale.z = 0.02
            grasp_marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)
            marker_array.markers.append(grasp_marker)
            
            self.grasp_poses_pub.publish(marker_array)
            
        except Exception as e:
            self.get_logger().error(f"Pre-grasp visualization failed: {e}")
    
    def visualize_candidate_grasps(self, best_grasp: Pose, candidate_poses: List[Pose], 
                                 confidence: float, object_name: str):
        """Visualize candidate grasp poses"""
        try:
            header = Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = "base_link"
            
            marker_array = MarkerArray()
            
            # Best grasp (thicker arrow)
            best_marker = Marker()
            best_marker.header = header
            best_marker.ns = f"candidate_grasps_{object_name}"
            best_marker.id = 0
            best_marker.type = Marker.ARROW
            best_marker.action = Marker.ADD
            best_marker.pose = best_grasp
            best_marker.scale.x = 0.08
            best_marker.scale.y = 0.03
            best_marker.scale.z = 0.03
            best_marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)  # Green for best
            marker_array.markers.append(best_marker)
            
            # Candidate grasps (thinner arrows)
            for i, candidate_pose in enumerate(candidate_poses):
                marker = Marker()
                marker.header = header
                marker.ns = f"candidate_grasps_{object_name}"
                marker.id = i + 1
                marker.type = Marker.ARROW
                marker.action = Marker.ADD
                marker.pose = candidate_pose
                marker.scale.x = 0.05
                marker.scale.y = 0.015
                marker.scale.z = 0.015
                marker.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=0.7)  # Yellow for candidates
                marker_array.markers.append(marker)
            
            self.candidate_grasps_pub.publish(marker_array)
            
        except Exception as e:
            self.get_logger().error(f"Candidate grasp visualization failed: {e}")
    
    def clear_grasp_visualization(self):
        """Clear all grasp visualization markers"""
        try:
            empty_markers = MarkerArray()
            clear_marker = Marker()
            clear_marker.action = Marker.DELETEALL
            empty_markers.markers.append(clear_marker)
            
            self.point_cloud_pub.publish(empty_markers)
            self.grasp_poses_pub.publish(empty_markers)
            self.candidate_grasps_pub.publish(empty_markers)
            
            self.get_logger().info("🧹 Cleared grasp visualization markers")
            
        except Exception as e:
            self.get_logger().error(f"Failed to clear visualization: {e}")


def main(args=None):
    """Test the grasp visualizer"""
    rclpy.init(args=args)
    
    try:
        visualizer = GraspVisualizer()
        
        # Create test data
        test_point_cloud = np.random.rand(100, 3) * 0.5
        test_grasps = {
            -1: np.array([
                np.eye(4),
                np.array([[1, 0, 0, 0.1], [0, 1, 0, 0.1], [0, 0, 1, 0.1], [0, 0, 0, 1]])
            ])
        }
        test_scores = {
            -1: np.array([0.8, 0.6])
        }
        
        # Test visualization
        visualizer.visualize_point_cloud_and_grasps(
            test_point_cloud, test_grasps, test_scores, "test_object"
        )
        
        rclpy.spin(visualizer)
        
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()

