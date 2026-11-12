import random
import struct
import sys
import unittest
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from protocol import FrameParser, MAGIC, GRAY8, MONO1, encode_frame


class ProtocolTests(unittest.TestCase):
    def test_fragmentation_and_noise(self):
        pixels = bytes(range(256)) * 3
        wire = b"boot text\n" + encode_frame(12, 32, 24, pixels)
        for chunk_size in (1, 7, 31, 32, 71, 8192):
            parser, result = FrameParser(), []
            for offset in range(0, len(wire), chunk_size):
                result.extend(parser.feed(wire[offset:offset + chunk_size]))
            self.assertEqual(len(result), 1)
            self.assertEqual(result[0].pixels(), pixels)
            self.assertEqual(result[0].sequence, 12)

    def test_header_and_payload_corruption_resynchronize(self):
        wire = encode_frame(1, 188, 120, bytes([42]) * 22560)
        good = encode_frame(2, 188, 120, bytes([11]) * 22560)
        for index in (8, 12, 20, 28, 32, 144, len(wire) - 1):
            damaged = bytearray(wire)
            damaged[index] ^= 1
            parser = FrameParser()
            frames = parser.feed(damaged + good)
            self.assertEqual([f.sequence for f in frames], [2])
        parser = FrameParser()
        frames = parser.feed(wire[:100] + wire[101:] + good)
        self.assertEqual([f.sequence for f in frames], [2])
        self.assertEqual(parser.bad_frames, 1)

    def test_mono_non_byte_aligned(self):
        pixels = bytes(255 if i % 3 == 0 else 0 for i in range(39))
        frame = FrameParser().feed(encode_frame(3, 13, 3, pixels, MONO1))[0]
        self.assertEqual(len(frame.payload), 5)
        self.assertEqual(frame.pixels(), pixels)
        self.assertEqual(frame.pgm(), b"P5\n13 3\n255\n" + pixels)

    def test_embedded_magic_and_back_to_back(self):
        pixels = (MAGIC * 10)[:64]
        parser = FrameParser()
        frames = parser.feed(encode_frame(0xffffffff, 8, 8, pixels) + encode_frame(0, 8, 8, pixels))
        self.assertEqual([f.sequence for f in frames], [0xffffffff, 0])
        self.assertEqual(frames[0].pixels(), pixels)

    def test_valid_crc_with_invalid_dimensions_rejected(self):
        packet = bytearray(encode_frame(1, 8, 8, bytes(64)))
        struct.pack_into("<H", packet, 12, 0)
        struct.pack_into("<I", packet, 28, zlib.crc32(packet[:28]))
        parser = FrameParser()
        self.assertEqual(parser.feed(packet), [])
        self.assertGreater(parser.bad_headers, 0)

    def test_random_noise_bounded_and_recovers(self):
        rng = random.Random(1064)
        parser = FrameParser()
        for _ in range(2000):
            parser.feed(bytes(rng.randrange(256) for _ in range(100)))
            self.assertLessEqual(len(parser.buffer), 7)
        self.assertEqual(len(parser.feed(encode_frame(99, 1, 1, b"\xff"))), 1)


if __name__ == "__main__":
    unittest.main()
