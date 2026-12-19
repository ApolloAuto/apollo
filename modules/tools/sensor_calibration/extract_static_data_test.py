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
"""Tests for the timestamp helpers in extract_static_data.

Imports that need the native cyber libraries or generated protos are
stubbed so the pure timestamp logic can be tested on its own.
"""

import os
import sys
import types
import unittest

os.environ.setdefault('CYBER_PATH', '/tmp')


def _stub(name, **attrs):
    module = types.ModuleType(name)
    for key, value in attrs.items():
        setattr(module, key, value)
    sys.modules.setdefault(name, module)
    return module


_stub('cv2')
_stub('six')
_text_format = _stub('google.protobuf.text_format')
_protobuf = _stub('google.protobuf', text_format=_text_format)
_stub('google', protobuf=_protobuf)
_stub('cyber.python.cyber_py3.record', RecordReader=object)
_stub('cyber.proto')
_stub('cyber.proto.record_pb2')
_stub('modules.tools.sensor_calibration.configuration_yaml_generator',
      ConfigYaml=object)
_stub('modules.tools.sensor_calibration.data_file_object',
      TimestampFileObject=object, OdometryFileObject=object)
_stub('modules.tools.sensor_calibration.proto.extractor_config_pb2')

from modules.tools.sensor_calibration.extract_static_data import find_nearest  # noqa: E402
from modules.tools.sensor_calibration.extract_static_data import find_synchronized_timestamp_index  # noqa: E402


class FindNearestTest(unittest.TestCase):
    def test_nearest_index(self):
        array = [1.0, 3.0, 5.0]
        self.assertEqual(find_nearest(array, 0.5), 0)
        self.assertEqual(find_nearest(array, 3.4), 1)
        self.assertEqual(find_nearest(array, 4.6), 2)
        self.assertEqual(find_nearest(array, 9.0), 2)


class FindSynchronizedTimestampIndexTest(unittest.TestCase):
    def test_first_source_timestamp_can_match(self):
        result = find_synchronized_timestamp_index([10.0, 11.0],
                                                   [10.05, 11.05])
        self.assertEqual(result, {0: 0, 1: 1})

    def test_no_match_within_threshold(self):
        result = find_synchronized_timestamp_index([10.0], [20.0])
        self.assertEqual(result, {})


if __name__ == '__main__':
    unittest.main()
