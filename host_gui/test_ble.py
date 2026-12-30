import struct
import unittest
from cryptography.exceptions import InvalidTag
from ble_link import Session


class RadioTests(unittest.TestCase):
    def setUp(self):
        self.s = Session(bytes(32), bytes(16))

    def notification(self, seq, payload):
        head = struct.pack("<II", seq, 100)
        iv = b"\x01" + bytes(7) + head[:4]
        return head + self.s.cipher.encrypt(iv, payload, head)

    def test_session_and_direction(self):
        packet = self.notification(1, b"?1")
        with self.assertRaises(InvalidTag):
            Session(bytes(32), bytes(range(16))).unpack(packet)
        with self.assertRaises(InvalidTag):
            self.s.unpack(self.s.packet(b"?1")[16:])
        self.assertEqual(self.s.unpack(packet), b"?1")
        with self.assertRaises(ValueError):
            self.s.unpack(packet)

    def test_gap_and_fragment(self):
        self.assertIsNone(self.s.unpack(self.notification(1, b"[SERVO] part")))
        self.assertIsNone(self.s.unpack(self.notification(3, b"tail\n")))
        self.assertEqual(self.s.gaps, 1)
        self.s.unpack(self.notification(4, b"[SERVO] a"))
        self.assertEqual(self.s.unpack(self.notification(5, b"b\n")), b"[SERVO] ab\n")
