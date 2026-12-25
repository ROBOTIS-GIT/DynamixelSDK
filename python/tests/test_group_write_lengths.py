import unittest
from unittest.mock import Mock

from dynamixel_sdk import GroupBulkWrite, GroupSyncWrite, PacketHandler


class TestGroupWriteLengths(unittest.TestCase):
    def test_sync_write(self):
        for version in (1.0, 2.0):
            with self.subTest(version=version):
                handler = PacketHandler(version)
                handler.syncWriteTxOnly = Mock()
                group = GroupSyncWrite(None, handler, 30, 2)
                self.assertTrue(group.addParam(1, [10, 11]))
                for data in ([], [12], [12, 13, 14]):
                    self.assertFalse(group.addParam(2, data))
                    self.assertFalse(group.changeParam(1, data))
                self.assertTrue(group.addParam(2, [20, 21]))
                self.assertTrue(group.changeParam(2, [22, 23]))
                group.txPacket()
                handler.syncWriteTxOnly.assert_called_once_with(
                    None, 30, 2, [1, 10, 11, 2, 22, 23], 6
                )

    def test_bulk_write(self):
        handler = PacketHandler(2.0)
        handler.bulkWriteTxOnly = Mock()
        group = GroupBulkWrite(None, handler)
        self.assertTrue(group.addParam(1, 30, 2, [10, 11]))
        for data in ([], [12], [12, 13, 14]):
            self.assertFalse(group.addParam(2, 32, 2, data))
            self.assertFalse(group.changeParam(1, 32, 2, data))
        self.assertTrue(group.addParam(2, 40, 2, [20, 21]))
        self.assertTrue(group.changeParam(2, 42, 1, [22]))
        group.txPacket()
        handler.bulkWriteTxOnly.assert_called_once_with(
            None, [1, 30, 0, 2, 0, 10, 11, 2, 42, 0, 1, 0, 22], 13
        )
