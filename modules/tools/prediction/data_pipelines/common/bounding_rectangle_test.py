#!/usr/bin/env python3

###############################################################################
# Copyright 2026 The Apollo Authors. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
###############################################################################
"""Tests for BoundingRectangle and TrajectoryToSample.is_successor_lane."""

import math
import unittest
from types import SimpleNamespace

from modules.tools.prediction.data_pipelines.common.bounding_rectangle import BoundingRectangle
from modules.tools.prediction.data_pipelines.common.trajectory import TrajectoryToSample


class _Sample(TrajectoryToSample):
    def pack(self, trajectory):
        return trajectory


def _feature(current_lane_id, sequences):
    lane_graph = SimpleNamespace(
        lane_sequence=[
            SimpleNamespace(
                lane_segment=[SimpleNamespace(lane_id=lane_id)
                              for lane_id in sequence])
            for sequence in sequences
        ])
    lane = SimpleNamespace(
        lane_graph=lane_graph,
        lane_feature=SimpleNamespace(lane_id=current_lane_id),
        HasField=lambda name: name == 'lane_graph')
    return SimpleNamespace(lane=lane,
                           HasField=lambda name: name == 'lane')


class BoundingRectangleTest(unittest.TestCase):
    def test_vertices_axis_aligned(self):
        rect = BoundingRectangle(10.0, 20.0, 0.0, 4.0, 2.0)
        points = [(v.x, v.y) for v in rect.vertices]
        self.assertEqual(points,
                         [(12.0, 19.0), (12.0, 21.0), (8.0, 21.0),
                          (8.0, 19.0)])

    def test_vertices_rotated(self):
        rect = BoundingRectangle(0.0, 0.0, math.pi / 2, 4.0, 2.0)
        self.assertAlmostEqual(rect.vertices[0].x, 1.0)
        self.assertAlmostEqual(rect.vertices[0].y, 2.0)

    def test_overlap(self):
        rect = BoundingRectangle(0.0, 0.0, 0.0, 4.0, 2.0)
        near = BoundingRectangle(3.0, 0.0, 0.0, 4.0, 2.0)
        far = BoundingRectangle(10.0, 0.0, 0.0, 4.0, 2.0)
        self.assertTrue(rect.overlap(near))
        self.assertFalse(rect.overlap(far))


class IsSuccessorLaneTest(unittest.TestCase):
    def test_successor_in_second_sequence(self):
        sample = _Sample()
        feature = _feature('lane_a', [['lane_a', 'lane_b'],
                                      ['lane_a', 'lane_c']])
        self.assertTrue(sample.is_successor_lane(feature, 'lane_c'))
        self.assertFalse(sample.is_successor_lane(feature, 'lane_z'))


if __name__ == '__main__':
    unittest.main()
