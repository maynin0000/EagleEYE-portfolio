import unittest

from eagleeye_ai.detection import DetectionFrame, DetectionFrameBuffer


def frame(timestamp_ns: int, sequence: int = 0) -> DetectionFrame:
    return DetectionFrame(timestamp_ns, sequence, 1280, 720, ())


class DetectionFrameBufferTest(unittest.TestCase):
    def test_selects_nearest_frame_and_prefers_earlier_frame_on_tie(self):
        buffer = DetectionFrameBuffer(max_frames=None)
        buffer.append(frame(100, 0))
        buffer.append(frame(200, 1))

        match = buffer.nearest(150, max_delta_ns=50)

        self.assertTrue(match.valid)
        self.assertEqual(match.frame.timestamp_ns, 100)
        self.assertEqual(match.delta_ns, -50)
        self.assertIsNone(match.reason)

    def test_returns_reason_when_nearest_frame_exceeds_tolerance(self):
        buffer = DetectionFrameBuffer(max_frames=None)
        buffer.append(frame(100))

        match = buffer.nearest(201, max_delta_ns=100)

        self.assertFalse(match.valid)
        self.assertEqual(match.delta_ns, -101)
        self.assertEqual(match.reason, "CAMERA_DETECTION_TIMESTAMP_OUT_OF_RANGE")

    def test_returns_reason_for_empty_buffer(self):
        match = DetectionFrameBuffer().nearest(100, max_delta_ns=50)

        self.assertFalse(match.valid)
        self.assertIsNone(match.delta_ns)
        self.assertEqual(match.reason, "CAMERA_DETECTION_BUFFER_EMPTY")

    def test_rejects_non_monotonic_timestamps(self):
        buffer = DetectionFrameBuffer()
        buffer.append(frame(100))

        with self.assertRaisesRegex(ValueError, "strictly increasing"):
            buffer.append(frame(100, 1))

    def test_discards_oldest_frame_at_capacity(self):
        buffer = DetectionFrameBuffer(max_frames=2)
        buffer.append(frame(100, 0))
        buffer.append(frame(200, 1))
        buffer.append(frame(300, 2))

        self.assertEqual(len(buffer), 2)
        match = buffer.nearest(100, max_delta_ns=50)
        self.assertEqual(match.reason, "CAMERA_DETECTION_TIMESTAMP_OUT_OF_RANGE")


if __name__ == "__main__":
    unittest.main()
