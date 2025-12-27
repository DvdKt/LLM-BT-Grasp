#!/usr/bin/env python3
"""
Minimal workaround for py_trees_ros.trees module
This provides basic functionality needed by bt_executor_node.py
"""

import py_trees
import xml.etree.ElementTree as ET
from typing import Dict, Any


class Blackboard:
    """Simple blackboard implementation"""
    def __init__(self):
        self._data = {}
    
    def set(self, key: str, value: Any):
        self._data[key] = value
    
    def get(self, key: str, default=None):
        return self._data.get(key, default)
    
    def exists(self, key: str) -> bool:
        return key in self._data


class Tree:
    """Simple tree implementation"""
    def __init__(self, root):
        self.root = root
        self.blackboard = Blackboard()
    
    def tick(self):
        """Execute one tick of the tree"""
        return self.root.tick()


def create_tree_from_xml(xml_string: str, behavior_registry: Dict[str, Any]) -> Tree:
    """Create a behavior tree from XML string"""
    root = ET.fromstring(xml_string)
    
    # Find the main behavior tree
    bt_element = root.find(".//BehaviorTree")
    if bt_element is None:
        raise ValueError("No BehaviorTree found in XML")
    
    # Create the root node
    root_node = _create_node_from_element(bt_element[0], behavior_registry)
    
    return Tree(root_node)


def _create_node_from_element(element, behavior_registry: Dict[str, Any]):
    """Recursively create nodes from XML elements"""
    tag = element.tag
    
    if tag in behavior_registry:
        # Create behavior node
        node_class = behavior_registry[tag]
        if element.attrib:
            return node_class(**element.attrib)
        else:
            return node_class()
    elif tag == "Sequence":
        # Create sequence node
        children = [_create_node_from_element(child, behavior_registry) 
                   for child in element]
        return py_trees.composites.Sequence("Sequence", children=children)
    elif tag == "Selector":
        # Create selector node
        children = [_create_node_from_element(child, behavior_registry) 
                   for child in element]
        return py_trees.composites.Selector("Selector", children=children)
    elif tag == "Parallel":
        # Create parallel node
        children = [_create_node_from_element(child, behavior_registry) 
                   for child in element]
        return py_trees.composites.Parallel("Parallel", children=children)
    else:
        raise ValueError(f"Unknown node type: {tag}")


# Create a trees module
class trees:
    @staticmethod
    def create_tree_from_xml(xml_string: str, behavior_registry: Dict[str, Any]) -> Tree:
        return create_tree_from_xml(xml_string, behavior_registry)

