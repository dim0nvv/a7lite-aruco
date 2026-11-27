"""Offline tests: does not open sockets or communicate with the FPGA."""
import random
import unittest

import protocol as p


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.raw = bytes((i * 17 + 53) % 256 for i in range(p.FRAME_BYTES))
        self.packets = p.image_packets(self.raw, 735, 17)

    def test_crc_known_vector(self):
        self.assertEqual(p.crc32(b"123456789"), 0xCBF43926)

    def test_out_of_order_and_duplicates(self):
        packets = self.packets * 2
        random.Random(735).shuffle(packets)
        receiver = p.Reassembler(735)
        frames = [f for packet in packets if (f := receiver.push(packet, 0)) is not None]
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].pixels, self.raw)
        self.assertEqual(len(self.packets), 16)
        self.assertEqual(len(self.packets[0]), 1052)
        self.assertEqual(len(self.packets[-1]), 44)

    def test_loss_and_timeout(self):
        receiver = p.Reassembler(735)
        for packet in self.packets[:-1]:
            self.assertIsNone(receiver.push(packet, 0))
        for packet in self.packets:
            self.assertIsNone(receiver.push(packet, 0.101))

    def test_corrupted_header_payload_crc(self):
        for offset in (0, 8, 16, 24, 30, 1051):
            packet = bytearray(self.packets[0])
            packet[offset] ^= 1
            with self.assertRaises(ValueError):
                p.Reassembler(735).push(bytes(packet), 0)

    def test_short_and_malformed_packets(self):
        for packet in (b"", self.packets[0][:-1], self.packets[-1] + b"x",
                       p.encode(p.IMAGE, 735, 17, 16, 16, 0, b""),
                       p.encode(p.IMAGE, 735, 17, 0, 15, 0, self.raw[:1024])):
            with self.assertRaises(ValueError):
                p.decode(packet)

    def test_conflicting_duplicate_closes_frame(self):
        receiver = p.Reassembler(735)
        receiver.push(self.packets[0], 0)
        bad = p.encode(p.IMAGE, 735, 17, 0, 16, p.crc32(self.raw), b"x" * 1024)
        with self.assertRaises(ValueError):
            receiver.push(bad, 0.01)
        for packet in self.packets:
            self.assertIsNone(receiver.push(packet, 0.02))

    def test_full_frame_crc_and_metadata_conflict(self):
        receiver = p.Reassembler(735)
        for i, packet in enumerate(self.packets):
            fields = p.decode(packet)
            altered = p.encode(p.IMAGE, 735, 17, i, 16, fields[5] ^ 1, fields[6])
            if i == 15:
                with self.assertRaises(ValueError):
                    receiver.push(altered, 0)
            else:
                receiver.push(altered, 0)
        receiver = p.Reassembler(735)
        receiver.push(self.packets[0], 0)
        with self.assertRaises(ValueError):
            receiver.push(p.encode(p.IMAGE, 735, 17, 1, 16, 0, self.raw[1024:2048]), 0)

    def test_two_frames_bounded_and_session(self):
        receiver = p.Reassembler(735)
        for frame_id in (17, 18, 19):
            receiver.push(p.image_packets(self.raw, 735, frame_id)[0], 0)
        self.assertEqual(set(receiver.slots), {18, 19})
        for packet in self.packets:
            self.assertIsNone(receiver.push(packet, 0))
        with self.assertRaises(ValueError):
            receiver.push(p.image_packets(self.raw, 736, 20)[0], 0)

    def test_two_interleaved_frames(self):
        receiver = p.Reassembler(735)
        newer = p.image_packets(self.raw[::-1], 735, 18)
        packets = [item for pair in zip(self.packets, newer) for item in pair]
        frames = [f for packet in packets if (f := receiver.push(packet, 0)) is not None]
        self.assertEqual([f.pixels for f in frames], [self.raw, self.raw[::-1]])

    def test_results_and_precision(self):
        frame = p.Frame(735, 17, p.crc32(self.raw), self.raw)
        marker = {"id": 49, "corners": [[0, 0], [123, 0], [122.123, 123], [0, 122.999]]}
        for markers, status in (([], p.OK), ([marker], p.OK), ([marker] * 8, p.OUTPUT_OVERFLOW)):
            result = p.parse_result(p.result_packet(frame, markers, 123456, status))
            self.assertEqual(result["frame_id"], 17)
            self.assertEqual(result["frame_crc"], p.crc32(self.raw))
            self.assertEqual(result["processing_cycles"], 123456)
            self.assertEqual(result["status"], status)
            self.assertEqual(len(result["markers"]), len(markers))
            for expected, actual in zip(markers, result["markers"]):
                for a, b in zip(sum(expected["corners"], []), sum(actual["corners"], [])):
                    self.assertLessEqual(abs(a - b), 1/512)
        with self.assertRaises(ValueError):
            p.result_packet(frame, [marker] * 9)
        with self.assertRaises(ValueError):
            p.parse_result(p.result_packet(frame, [marker])[:-1])


if __name__ == "__main__":
    unittest.main()
