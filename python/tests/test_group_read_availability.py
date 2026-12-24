"""Group-read availability checks without a serial device."""

import unittest
from unittest.mock import Mock

from dynamixel_sdk.group_bulk_read import GroupBulkRead
from dynamixel_sdk.group_sync_read import GroupSyncRead
from dynamixel_sdk.robotis_def import COMM_SUCCESS


class GroupReadAvailabilityTest(unittest.TestCase):
    def test_added_id_is_unavailable_until_read(self):
        for reader, version in ((GroupSyncRead, 2.0), (GroupBulkRead, 2.0), (GroupBulkRead, 1.0)):
            with self.subTest(reader=reader.__name__, version=version):
                handler = Mock()
                handler.getProtocolVersion.return_value = version
                handler.readRx.return_value = ([0x34, 0x12], COMM_SUCCESS, 0)
                if reader is GroupSyncRead:
                    group = reader(None, handler, 30, 2)
                    params = ()
                else:
                    group = reader(None, handler)
                    params = (30, 2)

                self.assertTrue(group.addParam(1, *params))
                self.assertEqual(group.rxPacket(), COMM_SUCCESS)
                self.assertTrue(group.addParam(2, *params))
                self.assertTrue(group.isAvailable(1, 30, 2))
                self.assertFalse(group.isAvailable(2, 30, 2))
                self.assertEqual(group.getData(2, 30, 2), 0)

                self.assertEqual(group.rxPacket(), COMM_SUCCESS)
                self.assertEqual(group.getData(2, 30, 2), 0x1234)
                group.removeParam(2)
                self.assertTrue(group.addParam(2, *params))
                self.assertFalse(group.isAvailable(2, 30, 2))
