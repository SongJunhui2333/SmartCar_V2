import queue
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import viewer
from protocol import encode_frame


@unittest.skipIf(viewer.serial is None, "pyserial is needed for receiver integration tests")
class ReceiverTests(unittest.TestCase):
    def test_receive_ack_and_clean_stop_without_hardware(self):
        wire = b"boot\r\n" + encode_frame(7, 8, 8, bytes(range(64)))
        frames, events = queue.Queue(maxsize=1), queue.SimpleQueue()
        worker = viewer.Receiver("FAKE", 921600, "GRAY", 2, frames, events)

        class Link:
            def __init__(self):
                self.buffer = bytearray(wire)
                self.writes = []

            def __enter__(self):
                return self

            def __exit__(self, *args):
                pass

            def reset_input_buffer(self):
                pass

            @property
            def in_waiting(self):
                return min(7, len(self.buffer))

            def read(self, size):
                result = bytes(self.buffer[:size])
                del self.buffer[:size]
                return result

            def write(self, data):
                self.writes.append(data)
                if data == b"CAM ACK=7\n":
                    worker.stop_event.set()
                return len(data)

        link = Link()
        with patch.object(viewer.serial, "Serial", return_value=link):
            worker.start()
            worker.join(timeout=2)
        self.assertFalse(worker.is_alive())
        self.assertEqual(frames.get_nowait().pixels(), bytes(range(64)))
        self.assertIn(b"CAM ACK=7\n", link.writes)
        self.assertEqual(link.writes[-1], b"CAM STOP\n")
        self.assertIn(b"CAM MODE=GRAY\nCAM FPS=2\nCAM START\n", link.writes[0])
        self.assertEqual(events.get_nowait(), ("connected", "FAKE"))
        self.assertEqual(events.get_nowait(), ("closed", None))

    def test_serial_failure_reported_to_ui(self):
        events = queue.SimpleQueue()
        worker = viewer.Receiver("FAKE", 921600, "GRAY", 2, queue.Queue(maxsize=1), events)
        with patch.object(viewer.serial, "Serial", side_effect=OSError("port unavailable")):
            worker.start()
            worker.join(timeout=2)
        self.assertEqual(events.get_nowait(), ("error", "port unavailable"))
        self.assertEqual(events.get_nowait(), ("closed", None))


if __name__ == "__main__":
    unittest.main()
