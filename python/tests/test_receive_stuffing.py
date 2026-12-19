import unittest

from dynamixel_sdk.protocol2_packet_handler import Protocol2PacketHandler


class TestReceiveStuffing(unittest.TestCase):
    def test_remove_stuffing(self):
        handler = Protocol2PacketHandler()
        marker = b'\xff\xff\xfd'
        for data in (b'', b'abc', marker, marker * 2,
                     marker + b'\x01\xff\xfd\xfd\x02',
                     marker + b'\x01' + marker + b'\xfd\x02',
                     (marker + b'\xfd') * 3):
            with self.subTest(data=data):
                payload = b'\x55\x00' + data
                wire = payload.replace(marker, marker + b'\xfd')
                header = [0xff, 0xff, 0xfd, 0, 1]
                packet = header + [len(wire) + 2, 0] + list(wire)
                crc = handler.updateCRC(0, packet, len(packet))
                trailer = [crc & 0xff, crc >> 8]
                packet.extend(trailer)

                handler.removeStuffing(packet)

                expected = header + [len(payload) + 2, 0] + list(payload) + trailer
                self.assertEqual(expected, packet[:len(expected)])
