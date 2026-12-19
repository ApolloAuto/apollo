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
"""Tests for gen_protocols.gen_control_value_func_impl."""

import io
import unittest
from contextlib import redirect_stdout

from modules.tools.gen_vehicle_protocol.gen_protocols import gen_control_value_func_impl


class GenControlValueFuncImplTest(unittest.TestCase):
    def test_var_wider_than_32_bits_is_reported_and_skipped(self):
        var = {'len': 64, 'name': 'steering_angle', 'type': 'double'}
        output = io.StringIO()
        with redirect_stdout(output):
            impl = gen_control_value_func_impl('Steering', var,
                                               {'name': 'steering'})
        self.assertEqual(impl, '')
        self.assertIn('Steering', output.getvalue())
        self.assertIn('steering_angle', output.getvalue())


if __name__ == '__main__':
    unittest.main()
