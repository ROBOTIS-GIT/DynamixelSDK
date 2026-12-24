import unittest
from unittest.mock import Mock

from dynamixel_easy_sdk import CommandType, DxlError, DxlRuntimeError, GroupExecutor, StagedCommand
from dynamixel_sdk.robotis_def import COMM_RX_TIMEOUT


class RuntimeErrorTest(unittest.TestCase):
    def test_group_read_preserves_packet_error(self):
        connector = Mock()
        connector._packet_handler.getProtocolVersion.return_value = 2.0
        connector._packet_handler.syncReadTx.return_value = COMM_RX_TIMEOUT
        executor = GroupExecutor(connector)
        executor.addCmd(StagedCommand(CommandType.READ, 1, 132, 4, []))

        with self.assertRaises(DxlRuntimeError) as caught:
            executor.executeRead()

        self.assertIs(caught.exception.dxl_error, DxlError.SDK_COMM_RX_TIMEOUT)
        self.assertEqual(str(caught.exception), str(DxlRuntimeError(DxlError.SDK_COMM_RX_TIMEOUT)))

    def test_unknown_codes_and_text_keep_their_message(self):
        for value in (-12345, 'Invalid baudrate specified'):
            with self.subTest(value=value):
                error = DxlRuntimeError(value)
                self.assertIsNone(error.dxl_error)
                self.assertEqual(str(error), str(value))
