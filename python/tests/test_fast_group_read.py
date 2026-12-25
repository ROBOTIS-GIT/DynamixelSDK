import unittest
from unittest.mock import Mock

from dynamixel_sdk import (
    BROADCAST_ID, COMM_RX_CORRUPT, COMM_RX_TIMEOUT, COMM_SUCCESS,
    GroupBulkRead, GroupSyncRead, PacketHandler,
)


class TestFastGroupRead(unittest.TestCase):
    def setUp(self):
        self.handler = PacketHandler(2.0)
        self.handler.rxPacket = Mock()
        self.sync = GroupSyncRead(None, self.handler, 132, 2)
        self.bulk = GroupBulkRead(None, self.handler)
        for dxl_id in (10, 11):
            self.sync.addParam(dxl_id)
            self.bulk.addParam(dxl_id, 132, 2)
        self.bulk.makeParam()

    def receive(self, groups):
        # Supply the decoded status packet at the boundary after CRC checking.
        body = [byte for group in groups for byte in group]
        packet = [0xff, 0xff, 0xfd, 0, BROADCAST_ID, len(body) + 1, 0, 0x55] + body
        self.handler.rxPacket.return_value = packet, COMM_SUCCESS

    def test_reordered_complete_reply(self):
        self.receive([[0, 11, 3, 4, 0, 0], [0, 10, 1, 2, 0, 0]])
        self.assertEqual(self.sync.fastSyncReadRxPacket(), COMM_SUCCESS)
        self.assertEqual(self.bulk.fastBulkReadRxPacket(), COMM_SUCCESS)
        for group in (self.sync, self.bulk):
            self.assertEqual(group.getData(10, 132, 2), 0x0201)
            self.assertEqual(group.getData(11, 132, 2), 0x0403)

    def test_duplicate_id_cannot_reuse_last_reading(self):
        for group, read in ((self.sync, self.sync.fastSyncReadRxPacket),
                            (self.bulk, self.bulk.fastBulkReadRxPacket)):
            with self.subTest(group=type(group).__name__):
                self.receive([[0, 10, 1, 2, 0, 0], [0, 11, 3, 4, 0, 0]])
                self.assertEqual(read(), COMM_SUCCESS)
                self.receive([[0, 10, 5, 6, 0, 0], [0, 10, 7, 8, 0, 0]])
                self.assertEqual(read(), COMM_RX_CORRUPT)
                self.assertFalse(group.isAvailable(11, 132, 2))

    def test_incomplete_reply(self):
        self.receive([[0, 10, 1, 2, 0, 0]])
        with self.subTest(mode="sync"):
            self.assertEqual(self.sync.fastSyncReadRxPacket(), COMM_RX_CORRUPT)
        with self.subTest(mode="bulk"):
            self.assertEqual(self.bulk.fastBulkReadRxPacket(), COMM_RX_CORRUPT)

    def test_transport_error_is_preserved(self):
        self.handler.rxPacket.return_value = [], COMM_RX_TIMEOUT
        self.assertEqual(self.sync.fastSyncReadRxPacket(), COMM_RX_TIMEOUT)
        self.assertEqual(self.bulk.fastBulkReadRxPacket(), COMM_RX_TIMEOUT)
