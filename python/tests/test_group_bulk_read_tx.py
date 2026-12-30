"""Exercise the real bulk-read packet handlers without a serial device."""

import unittest
from io import BytesIO
from unittest.mock import Mock

from dynamixel_sdk.group_bulk_read import GroupBulkRead
from dynamixel_sdk.packet_handler import PacketHandler
from dynamixel_sdk.robotis_def import COMM_NOT_AVAILABLE, COMM_SUCCESS, COMM_TX_FAIL


class GroupBulkReadTxTest(unittest.TestCase):
    def test_protocol_1_bulk_read(self):
        port = Mock(is_using=False)
        port.writePort.side_effect = len
        group = GroupBulkRead(port, PacketHandler(1.0))
        group.addParam(1, 36, 2)
        group.addParam(2, 46, 1)
        # Status packets for ID 1 (position 0x1234) and ID 2 (moving).
        replies = bytes.fromhex('ff ff 01 04 00 34 12 b4  ff ff 02 03 00 01 f9')
        port.readPort.side_effect = BytesIO(replies).read

        self.assertEqual(group.txRxPacket(), COMM_SUCCESS)
        port.writePort.assert_called_once_with(
            [0xFF, 0xFF, 0xFE, 9, 0x92, 0, 2, 1, 36, 1, 2, 46, 0x0E]
        )
        self.assertEqual(group.getData(1, 36, 2), 0x1234)
        self.assertEqual(group.getData(2, 46, 1), 1)

    def test_protocol_1_transmit_failure_skips_receive(self):
        port = Mock(is_using=False)
        port.writePort.return_value = 0
        group = GroupBulkRead(port, PacketHandler(1.0))
        group.addParam(1, 36, 2)

        self.assertEqual(group.txRxPacket(), COMM_TX_FAIL)
        port.readPort.assert_not_called()

    def test_protocol_1_fast_bulk_read_is_unavailable(self):
        port = Mock(is_using=False)
        group = GroupBulkRead(port, PacketHandler(1.0))
        group.addParam(1, 36, 2)

        self.assertEqual(group.fastBulkReadTxPacket(), COMM_NOT_AVAILABLE)
        port.writePort.assert_not_called()

    def test_protocol_2_bulk_read_instructions(self):
        for fast, instruction in ((False, 0x92), (True, 0x9A)):
            with self.subTest(fast=fast):
                port = Mock(is_using=False)
                port.writePort.side_effect = len
                group = GroupBulkRead(port, PacketHandler(2.0))
                group.addParam(1, 132, 4)

                result = group.fastBulkReadTxPacket() if fast else group.txPacket()
                self.assertEqual(result, COMM_SUCCESS)
                packet = port.writePort.call_args[0][0]
                self.assertEqual(packet[7:-2], [instruction, 1, 132, 0, 4, 0])
