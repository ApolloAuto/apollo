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
"""Tests for extract_trajectory.main output handling.

The cyber and message manager imports are stubbed so this test can run
without the native cyber libraries; only main() is exercised here.
"""

import os
import sys
import tempfile
import types
import unittest
from types import SimpleNamespace
from unittest import mock


def _stub(name, **attrs):
    module = types.ModuleType(name)
    for key, value in attrs.items():
        setattr(module, key, value)
    sys.modules.setdefault(name, module)
    return module


_stub('cyber.python.cyber_py3.cyber')
_stub('cyber.python.cyber_py3.record', RecordReader=object)
_stub('modules.tools.common.message_manager',
      PbMessageManager=lambda: SimpleNamespace())

from modules.tools.rosbag import extract_trajectory  # noqa: E402


class MainTest(unittest.TestCase):
    def test_stdout_is_not_closed(self):
        args = SimpleNamespace(output=None, in_record=['a.record'])
        seen = []

        def fake_extract(record_file, out):
            seen.append((record_file, out))

        with mock.patch.object(extract_trajectory, 'extract_record',
                               fake_extract):
            extract_trajectory.main(args)
        self.assertEqual(seen, [('a.record', sys.stdout)])
        self.assertFalse(sys.stdout.closed)

    def test_output_file_is_written_and_closed(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            path = os.path.join(tmp_dir, 'out.txt')
            args = SimpleNamespace(output=path, in_record=['a.record'])

            def fake_extract(record_file, out):
                out.write('pose line\n')

            with mock.patch.object(extract_trajectory, 'extract_record',
                                   fake_extract):
                extract_trajectory.main(args)
            with open(path) as fp:
                self.assertEqual(fp.read(), 'pose line\n')


if __name__ == '__main__':
    unittest.main()
