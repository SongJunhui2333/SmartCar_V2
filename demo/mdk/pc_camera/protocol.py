"""SmartCar camera protocol v1 (little endian, CRC32, no third-party imports)."""
from dataclasses import dataclass
import struct
import zlib

MAGIC = b"SCAMIMG1"
HEADER = struct.Struct("<8sBBHHHIIII")
GRAY8, MONO1 = 1, 2
MAX_PIXELS = 752 * 480


@dataclass(frozen=True)
class Frame:
    sequence: int
    width: int
    height: int
    format: int
    payload: bytes

    def pixels(self):
        if self.format == GRAY8:
            return self.payload
        return bytes(255 if self.payload[i // 8] & (0x80 >> (i % 8)) else 0
                     for i in range(self.width * self.height))

    def pgm(self):
        return f"P5\n{self.width} {self.height}\n255\n".encode() + self.pixels()


def encode_frame(sequence, width, height, pixels, format=GRAY8):
    """Used for offline demos and protocol regression."""
    if len(pixels) != width * height or format not in (GRAY8, MONO1):
        raise ValueError("Invalid image")
    payload = bytes(pixels)
    if format == MONO1:
        packed = bytearray((len(pixels) + 7) // 8)
        for i, value in enumerate(pixels):
            if value:
                packed[i // 8] |= 0x80 >> (i % 8)
        payload = bytes(packed)
    prefix = struct.pack("<8sBBHHHIII", MAGIC, 1, format, HEADER.size,
                         width, height, sequence, len(payload), zlib.crc32(payload))
    return prefix + struct.pack("<I", zlib.crc32(prefix)) + payload


class FrameParser:
    def __init__(self):
        self.buffer = bytearray()
        self.bad_headers = 0
        self.bad_frames = 0
        self.discarded_bytes = 0

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while True:
            offset = self.buffer.find(MAGIC)
            if offset < 0:
                discard = max(0, len(self.buffer) - len(MAGIC) + 1)
                self.discarded_bytes += discard
                del self.buffer[:discard]
                break
            if offset:
                self.discarded_bytes += offset
                del self.buffer[:offset]
            if len(self.buffer) < HEADER.size:
                break
            (_, version, format, size, width, height, sequence,
             length, payload_crc, header_crc) = HEADER.unpack_from(self.buffer)
            pixels = width * height
            expected = pixels if format == GRAY8 else (pixels + 7) // 8
            if (version != 1 or format not in (GRAY8, MONO1) or size != HEADER.size
                    or not 1 <= width <= 752 or not 1 <= height <= 480
                    or pixels > MAX_PIXELS or length != expected
                    or zlib.crc32(self.buffer[:28]) != header_crc):
                self.bad_headers += 1
                del self.buffer[0]
                continue
            end = size + length
            if len(self.buffer) < end:
                break
            payload = bytes(self.buffer[size:end])
            if zlib.crc32(payload) != payload_crc:
                self.bad_frames += 1
                # Search again inside the damaged packet: a dropped byte may have
                # pulled the next frame into the assumed payload range.
                del self.buffer[0]
                continue
            del self.buffer[:end]
            frames.append(Frame(sequence, width, height, format, payload))
        return frames
