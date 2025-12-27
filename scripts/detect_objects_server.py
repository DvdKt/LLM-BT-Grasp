#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from llm_bt_grasp.srv import DetectObjects
from geometry_msgs.msg import Point
import cv2
import numpy as np
import time

# SAM imports
try:
    from segment_anything import SamPredictor, sam_model_registry
    import torch
    SAM_AVAILABLE = True
except ImportError:
    SAM_AVAILABLE = False
    print("[DetectObjectsServer] SAM not available. Install segment-anything for improved segmentation.")


class ObjectDetectionServer(Node):
    """ROS2 service for object detection using computer vision"""
    
    def __init__(self):
        super().__init__('detect_objects_server')
        
        # Declare parameters
        self.declare_parameter('camera_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/depth/image_rect_raw')
        self.declare_parameter('use_depth', True)
        self.declare_parameter('confidence_threshold', 0.3)
        self.declare_parameter('use_sam', True)
        # SAM model path - use environment variable or default location
        default_sam_path = os.getenv('SAM_MODEL_PATH', os.path.join(os.path.expanduser('~'), 'models', 'sam', 'sam_vit_h_4b8939.pth'))
        self.declare_parameter('sam_model_path', default_sam_path)
        
        # Get parameters
        self.camera_topic = self.get_parameter('camera_topic').get_parameter_value().string_value
        self.depth_topic = self.get_parameter('depth_topic').get_parameter_value().string_value
        self.use_depth = self.get_parameter('use_depth').get_parameter_value().bool_value
        self.confidence_threshold = self.get_parameter('confidence_threshold').get_parameter_value().double_value
        self.use_sam = self.get_parameter('use_sam').get_parameter_value().bool_value
        self.sam_model_path = self.get_parameter('sam_model_path').get_parameter_value().string_value
        
        # Image subscriber
        self.bridge = CvBridge()
        self.latest_image = None
        self.latest_depth = None
        
        # Initialize SAM if available and enabled
        self.sam_predictor = None
        if SAM_AVAILABLE and self.use_sam:
            self._initialize_sam()
        
        # Subscribe to camera topic
        self.image_sub = self.create_subscription(
            Image,
            self.camera_topic,
            self.image_callback,
            10
        )
        
        # Subscribe to depth topic if enabled
        if self.use_depth:
            self.depth_sub = self.create_subscription(
                Image,
                self.depth_topic,
                self.depth_callback,
                10
            )
        
        # Service
        self.service = self.create_service(
            DetectObjects,
            '/perception/detect_objects',
            self.handle_detect_objects
        )
        
        
        # Image publisher for bounding box visualization
        self.image_pub = self.create_publisher(
            Image,
            '/perception/detection_image',
            10
        )
        
        self.get_logger().info("Object detection server ready.")
        self.get_logger().info("Service /perception/detect_objects is ready.")
    
    def _initialize_sam(self):
        """Initialize SAM model for segmentation"""
        try:
            import os
            if not os.path.exists(self.sam_model_path):
                self.get_logger().warn(f"SAM model not found at {self.sam_model_path}, disabling SAM")
                self.use_sam = False
                return
            
            device = "cuda" if torch.cuda.is_available() else "cpu"
            self.get_logger().info(f"Loading SAM model on {device}...")
            
            sam = sam_model_registry["vit_h"](checkpoint=self.sam_model_path)
            sam.to(device)
            self.sam_predictor = SamPredictor(sam)
            
            self.get_logger().info("SAM model loaded successfully")
            
        except Exception as e:
            self.get_logger().error(f"Failed to initialize SAM: {e}")
            self.use_sam = False
            self.sam_predictor = None
    
    def image_callback(self, msg):
        """Handle incoming camera images"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            self.latest_image = cv_image
        except Exception as e:
            self.get_logger().error(f"Failed to convert image: {str(e)}")
    
    def depth_callback(self, msg):
        """Handle incoming depth images"""
        try:
            depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            self.latest_depth = depth_image
        except Exception as e:
            self.get_logger().error(f"Failed to convert depth image: {str(e)}")
    
    def handle_detect_objects(self, request, response):
        """Handle object detection requests"""
        query = request.query
        self.get_logger().info(f"Processing query: '{query}'")
        
        if self.latest_image is None:
            self.get_logger().warn("No image received yet.")
            return response
        
        try:
            # Use OWL-ViT detection (primary method)
            detections = self.detect_objects_owl_vit(query)
            
            # Populate response
            response.scores = [float(det['score']) for det in detections]
            response.boxes = [float(coord) for det in detections for coord in det['bbox']]
            response.centroids = [float(coord) for det in detections for coord in det['centroid']]
            response.object_names = [str(det['name']) for det in detections]
            response.positions = [det['position'] for det in detections]
            
            
            # Publish image with bounding boxes
            self.publish_detection_image(detections)
            
            self.get_logger().info(f"Detected {len(detections)} objects.")
            return response
            
        except Exception as e:
            self.get_logger().error(f"Detection failed: {e}")
            # Return empty response on failure
            response.scores = []
            response.boxes = []
            response.centroids = []
            response.object_names = []
            response.positions = []
            return response
    
    
    def detect_objects_owl_vit(self, query):
        """Object detection using OWL-ViT (primary method)"""
        try:
            import torch
            from transformers import OwlViTProcessor, OwlViTForObjectDetection
            
            # Start timing
            inference_start = time.time()
            
            # Load model (only once)
            if not hasattr(self, 'owl_processor'):
                self.get_logger().info("Loading OWL-ViT model...")
                self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
                self.owl_processor = OwlViTProcessor.from_pretrained("google/owlvit-base-patch32")
                self.owl_model = OwlViTForObjectDetection.from_pretrained("google/owlvit-base-patch32").to(self.device)
                self.get_logger().info("OWL-ViT model loaded.")
            
            # Convert BGR to RGB for OWL-ViT
            rgb_image = cv2.cvtColor(self.latest_image, cv2.COLOR_BGR2RGB)
            
            # Preprocess image and query
            inputs = self.owl_processor(
                text=[[query]], 
                images=rgb_image, 
                return_tensors="pt"
            ).to(self.device)
            
            # Run inference
            with torch.no_grad():
                outputs = self.owl_model(**inputs)
            
            target_sizes = torch.tensor([rgb_image.shape[:2]]).to(self.device)
            results = self.owl_processor.post_process(outputs=outputs, target_sizes=target_sizes)[0]
            
            boxes = results["boxes"]
            scores = results["scores"]
            labels = results["labels"]
            
            # Filter by confidence threshold and find the highest confidence detection
            valid_indices = (scores > self.confidence_threshold).nonzero(as_tuple=True)[0]
            
            if len(valid_indices) == 0:
                return []  # No detections above threshold
            
            # Find the detection with the highest confidence
            best_idx = valid_indices[scores[valid_indices].argmax()]
            best_score = float(scores[best_idx].cpu())
            best_box = boxes[best_idx].cpu().numpy().astype(int)
            
            x1, y1, x2, y2 = best_box
            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0
            
            # Get depth information if available
            z_depth = 0.0
            mask = None
            sam_time = 0.0
            
            if self.use_depth and self.latest_depth is not None:
                # Try SAM segmentation first for more accurate depth sampling
                if self.use_sam and self.sam_predictor is not None:
                    try:
                        sam_start = time.time()
                        # Convert BGR to RGB for SAM
                        rgb_image = cv2.cvtColor(self.latest_image, cv2.COLOR_BGR2RGB)
                        self.sam_predictor.set_image(rgb_image)
                        
                        # Use bounding box for SAM prediction
                        box_pixels = np.array([x1, y1, x2, y2])
                        masks, scores_sam, _ = self.sam_predictor.predict(box=box_pixels, multimask_output=False)
                        mask = masks[0]  # Use the first (and only) mask
                        sam_time = time.time() - sam_start
                        
                        print(f"[SAM] Segmentation successful in {sam_time:.3f}s")
                        
                    except Exception as e:
                        print(f"[SAM] Segmentation failed: {e}, falling back to region sampling")
                        mask = None
                
                valid_depths = []
                
                if mask is not None:
                    # Use SAM mask for depth sampling
                    mask_indices = np.where(mask)
                    for y, x in zip(mask_indices[0], mask_indices[1]):
                        if (0 <= x < self.latest_depth.shape[1] and 
                            0 <= y < self.latest_depth.shape[0]):
                            depth_val = float(self.latest_depth[y, x]) / 1000.0  # Convert mm to meters
                            if depth_val > 0.1:  # Valid depth (> 10cm, filter out noise)
                                valid_depths.append(depth_val)
                    
                    print(f"[Depth] SAM mask sampling: {len(valid_depths)} valid depths from {np.sum(mask)} mask pixels")
                else:
                    # Fallback to region sampling around centroid
                    region_size = 3  # ±3 pixels (7x7 region)
                    
                    for dy in range(-region_size, region_size + 1):
                        for dx in range(-region_size, region_size + 1):
                            y_sample = int(cy) + dy
                            x_sample = int(cx) + dx
                            
                            # Check bounds
                            if (0 <= x_sample < self.latest_depth.shape[1] and 
                                0 <= y_sample < self.latest_depth.shape[0]):
                                depth_val = float(self.latest_depth[y_sample, x_sample]) / 1000.0  # Convert mm to meters
                                if depth_val > 0.1:  # Valid depth (> 10cm, filter out noise)
                                    valid_depths.append(depth_val)
                    
                    print(f"[Depth] Region sampling: {len(valid_depths)} valid depths from 7x7 region")
                
                if valid_depths:
                    # Use median for robust depth estimation
                    z_depth = float(np.median(valid_depths))
                    print(f"[Depth] Final estimate: {z_depth:.3f}m (median of {len(valid_depths)} samples)")
                else:
                    z_depth = 1.0  # Default depth if no valid readings
                    print(f"[Depth] No valid readings found, using default 1.0m")
            else:
                z_depth = 1.0  # Default depth
            
            # Print detection summary
            total_time = time.time() - inference_start
            print(f"\n[Detection Summary]")
            print(f"  Object: {query}")
            print(f"  Confidence: {best_score:.3f}")
            print(f"  Bbox: [{x1}, {y1}, {x2}, {y2}]")
            print(f"  Centroid: ({cx:.1f}, {cy:.1f})")
            print(f"  Depth: {z_depth:.3f}m")
            if mask is not None:
                print(f"  Mask pixels: {np.sum(mask)}")
                print(f"  SAM time: {sam_time:.3f}s")
            print(f"  Total inference time: {total_time:.3f}s")
            print("-" * 40)
            
            # Return only the best detection
            detection = {
                'name': query,
                'score': best_score,
                'bbox': [x1, y1, x2, y2],
                'centroid': [cx, cy],
                'position': Point(x=float(cx), y=float(cy), z=z_depth),
                'mask': mask  # Include mask for visualization
            }
            
            return [detection]  # Return as list with single detection
            
        except ImportError:
            self.get_logger().error("OWL-ViT not available. Please install transformers and torch.")
            return []
        except Exception as e:
            self.get_logger().error(f"OWL-ViT detection failed: {e}")
            return []
    
    
    def publish_detection_image(self, detections):
        """Publish camera image with bounding boxes and SAM masks overlaid"""
        if self.latest_image is None:
            return
            
        # Create a copy of the image to draw on
        image_with_boxes = self.latest_image.copy()
        
        # Draw bounding boxes, masks, and labels
        for detection in detections:
            bbox = detection['bbox']
            name = detection['name']
            confidence = detection['score']
            mask = detection.get('mask', None)
            
            # Extract bounding box coordinates
            x1, y1, x2, y2 = int(bbox[0]), int(bbox[1]), int(bbox[2]), int(bbox[3])
            
            # Choose color based on confidence
            if confidence > 0.8:
                color = (0, 255, 0)  # Green for high confidence
            elif confidence > 0.5:
                color = (0, 255, 255)  # Yellow for medium confidence
            else:
                color = (0, 0, 255)  # Red for low confidence
            
            # Draw SAM mask overlay if available
            if mask is not None:
                # Create colored mask overlay
                mask_overlay = np.zeros_like(image_with_boxes, dtype=np.uint8)
                mask_overlay[mask] = color  # Use same color as bounding box
                
                # Blend mask with original image (30% transparency)
                alpha = 0.3
                image_with_boxes = cv2.addWeighted(image_with_boxes, 1-alpha, mask_overlay, alpha, 0)
                
                # Draw mask contour for better visibility
                contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(image_with_boxes, contours, -1, color, 2)
            
            # Draw bounding box
            cv2.rectangle(image_with_boxes, (x1, y1), (x2, y2), color, 2)
            
            # Create separate labels for bounding box and mask
            bbox_label = f"{name}: {confidence:.2f}"
            
            # Get text size for bounding box label
            (bbox_text_width, bbox_text_height), _ = cv2.getTextSize(bbox_label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            
            # Draw background rectangle for bounding box label
            cv2.rectangle(image_with_boxes, (x1, y1 - bbox_text_height - 10), 
                         (x1 + bbox_text_width, y1), color, -1)
            
            # Draw bounding box label
            cv2.putText(image_with_boxes, bbox_label, (x1, y1 - 5), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            
            # Add mask label if available (positioned below the bounding box label)
            if mask is not None:
                mask_pixels = np.sum(mask)
                mask_label = f"mask: {mask_pixels} px"
                
                # Get text size for mask label
                (mask_text_width, mask_text_height), _ = cv2.getTextSize(mask_label, cv2.FONT_HERSHEY_SIMPLEX, 0.4, 1)
                
                # Position mask label below bbox label
                mask_y = y1 - bbox_text_height - 15 - mask_text_height
                
                # Draw background rectangle for mask label
                cv2.rectangle(image_with_boxes, (x1, mask_y - 5), 
                             (x1 + mask_text_width, mask_y + mask_text_height), color, -1)
                
                # Draw mask label
                cv2.putText(image_with_boxes, mask_label, (x1, mask_y + mask_text_height - 2), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        
        # Convert back to ROS image message and publish
        try:
            detection_image_msg = self.bridge.cv2_to_imgmsg(image_with_boxes, encoding="bgr8")
            detection_image_msg.header.stamp = self.get_clock().now().to_msg()
            detection_image_msg.header.frame_id = "camera_link"
            self.image_pub.publish(detection_image_msg)
            self.get_logger().info(f"Published detection image with {len(detections)} bounding boxes")
        except Exception as e:
            self.get_logger().error(f"Failed to publish detection image: {e}")


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    try:
        server = ObjectDetectionServer()
        rclpy.spin(server)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
