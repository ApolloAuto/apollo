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
"""Tests for MessageType and PbMessageManager."""

import os
import tempfile
import unittest

from modules.tools.common.message_manager import MessageType
from modules.tools.common.message_manager import PbMessageManager


class MessageManagerTest(unittest.TestCase):
    def test_instance_creates_message(self):
        meta = MessageType('planning', '/apollo/planning', dict)
        self.assertEqual(meta.instance(), {})

    def test_parse_file_unparseable_returns_none_pair(self):
        manager = PbMessageManager()
        with tempfile.NamedTemporaryFile(
                'w', suffix='.txt', delete=False) as fp:
            fp.write('this is not a proto at all {{{')
            path = fp.name
        try:
            meta, message = manager.parse_file(path)
        finally:
            os.unlink(path)
        self.assertIsNone(meta)
        self.assertIsNone(message)

    def test_unknown_topic_returns_none(self):
        manager = PbMessageManager()
        self.assertIsNone(manager.get_msg_meta_by_topic('/no/such/topic'))
        self.assertIsNone(manager.parse_topic_file('/no/such/topic', 'x'))


if __name__ == '__main__':
    unittest.main()
