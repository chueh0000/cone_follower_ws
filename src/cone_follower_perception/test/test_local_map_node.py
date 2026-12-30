import unittest
import pytest
import rclpy
from cone_follower_msgs.msg import ConeArray, Cone
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from rclpy.node import Node
import time
import math

class TestLocalMapNode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        
    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    # Simple unit test since we don't want to spin up a full ROS 2 integration 
    # test here. We will just test the data association logic manually.
    def test_cone_merging(self):
        # This tests the core logic of local_map_node's data association
        global_cones = []
        merge_distance = 0.5
        
        # Incoming transformed point
        pt_global_x = 1.0
        pt_global_y = 2.0
        
        # Test 1: Add new cone
        is_duplicate = False
        for mapped_cone in global_cones:
            dist = math.sqrt((pt_global_x - mapped_cone['x'])**2 + (pt_global_y - mapped_cone['y'])**2)
            if dist < merge_distance:
                is_duplicate = True
                mapped_cone['x'] = (mapped_cone['x'] + pt_global_x) / 2.0
                mapped_cone['y'] = (mapped_cone['y'] + pt_global_y) / 2.0
                break
                
        if not is_duplicate:
            global_cones.append({'x': pt_global_x, 'y': pt_global_y, 'z': 0.0, 'color': 'blue'})
            
        self.assertEqual(len(global_cones), 1)
        
        # Test 2: Add duplicate cone (distance < 0.5)
        pt_global_x = 1.2
        pt_global_y = 2.0
        is_duplicate = False
        for mapped_cone in global_cones:
            dist = math.sqrt((pt_global_x - mapped_cone['x'])**2 + (pt_global_y - mapped_cone['y'])**2)
            if dist < merge_distance:
                is_duplicate = True
                mapped_cone['x'] = (mapped_cone['x'] + pt_global_x) / 2.0
                mapped_cone['y'] = (mapped_cone['y'] + pt_global_y) / 2.0
                break
                
        if not is_duplicate:
            global_cones.append({'x': pt_global_x, 'y': pt_global_y, 'z': 0.0, 'color': 'blue'})
            
        self.assertEqual(len(global_cones), 1)
        # Should be averaged: (1.0 + 1.2) / 2 = 1.1
        self.assertAlmostEqual(global_cones[0]['x'], 1.1)

    def test_range_weighted_same_color_merge(self):
        from cone_follower_perception.local_map_node import LocalMapNode
        cones = []
        # Far noisy blue observation at 16m (x=11.0, 1m off from true 10.0)
        LocalMapNode.merge_cone_observation(cones, 11.0, 2.0, 0.0, 'blue', obs_range=16.0, merge_distance=1.5)
        self.assertEqual(len(cones), 1)
        # Close accurate blue observation at 4m (x=10.0) -> 16x higher weight than 16m!
        LocalMapNode.merge_cone_observation(cones, 10.0, 2.0, 0.0, 'blue', obs_range=4.0, merge_distance=1.5)
        self.assertEqual(len(cones), 1)
        self.assertEqual(cones[0]['count'], 2)
        # Weighted avg: (11*1/256 + 10*1/16) / (1/256 + 1/16) = 171/17 = 10.0588
        self.assertAlmostEqual(cones[0]['x'], 171.0 / 17.0, places=4)
        # Nearby yellow cone beyond same_cone_radius (0.66m > 0.6m) must NOT merge with blue cone
        LocalMapNode.merge_cone_observation(cones, 10.5, 2.5, 0.0, 'yellow', obs_range=5.0, merge_distance=1.5)
        self.assertEqual(len(cones), 2)

    def test_same_cone_color_flicker_voting(self):
        from cone_follower_perception.local_map_node import LocalMapNode
        cones = []
        # Left start/finish orange gate cone observed steadily 5 times at ~6-8m
        for r in (8.0, 7.5, 7.0, 6.5, 6.0):
            LocalMapNode.merge_cone_observation(
                cones, 6.25, 1.44, 0.0, 'orange', obs_range=r, merge_distance=1.5, same_cone_radius=0.6
            )
        self.assertEqual(len(cones), 1)
        self.assertEqual(cones[0]['color'], 'orange')

        # 2-frame YOLO color flicker classifying the same physical cone as yellow (0.08m away)
        for _ in range(2):
            LocalMapNode.merge_cone_observation(
                cones, 6.20, 1.50, 0.0, 'yellow', obs_range=5.5, merge_distance=1.5, same_cone_radius=0.6
            )
        # Must NOT spawn a duplicate yellow cone, and orange keeps majority weight
        self.assertEqual(len(cones), 1)
        self.assertEqual(cones[0]['color'], 'orange')
        self.assertEqual(cones[0]['count'], 7)

        # Far initial misclassification (16m yellow) should be corrected by closer blue readings (5m)
        cones2 = []
        LocalMapNode.merge_cone_observation(
            cones2, 20.0, 2.0, 0.0, 'yellow', obs_range=16.0, merge_distance=1.5, same_cone_radius=0.6
        )
        LocalMapNode.merge_cone_observation(
            cones2, 20.1, 2.0, 0.0, 'blue', obs_range=5.0, merge_distance=1.5, same_cone_radius=0.6
        )
        self.assertEqual(len(cones2), 1)
        self.assertEqual(cones2[0]['color'], 'blue')

if __name__ == '__main__':
    unittest.main()
