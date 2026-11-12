"""Compile the production C sender and compare its bytes to Python's receiver."""
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

APP = Path(__file__).resolve().parents[1]
MDK = APP.parent
sys.path.insert(0, str(APP))
from protocol import FrameParser, MONO1, encode_frame


class FirmwareTests(unittest.TestCase):
    def test_production_sender_wire_compatibility(self):
        compiler = shutil.which("gcc") or shutil.which("clang")
        self.assertIsNotNone(compiler, "Install GCC or Clang to run the firmware host regression")
        code = MDK.parent / "code"
        with tempfile.TemporaryDirectory(prefix="smartcar_camera_") as folder:
            exe = Path(folder) / "sender.exe"
            output = Path(folder) / "wire.bin"
            subprocess.run([compiler, "-std=c99", "-Wall", "-Wextra", "-Werror",
                            f"-I{APP / 'tests/firmware_stub'}", f"-I{code}",
                            str(APP / "tests/firmware_stream_test.c"), str(code / "camera_stream.c"),
                            "-o", str(exe)], check=True)
            subprocess.run([str(exe), str(output)], check=True)
            actual = output.read_bytes()
        original = bytes((i * 37 + i // 19) % 256 for i in range(22560))
        binary = bytes(255 if i % 3 == 0 else 0 for i in range(39))
        expected = (encode_frame(1, 188, 120, original)
                    + encode_frame(2, 188, 120, bytes([7]) * 22560)
                    + b"".join(encode_frame(i, 13, 3, binary, MONO1) for i in (3, 4, 5)))
        self.assertEqual(actual, expected)
        parser = FrameParser()
        frames = []
        for offset in range(0, len(actual), 113):
            frames.extend(parser.feed(actual[offset:offset + 113]))
        self.assertEqual([f.sequence for f in frames], [1, 2, 3, 4, 5])
        self.assertEqual(parser.bad_frames + parser.bad_headers, 0)


if __name__ == "__main__":
    unittest.main()
