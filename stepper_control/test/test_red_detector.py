import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from red_detector import RedMaskConfig, detect_red
from session_logger import SessionLogger


class RedDetectorTests(unittest.TestCase):
    def test_detects_red_blob_but_not_blue(self):
        config = RedMaskConfig(minimum_area_pixels=50)
        red = np.zeros((100, 100, 3), dtype=np.uint8)
        cv2.circle(red, (50, 50), 10, (0, 0, 255), -1)
        self.assertTrue(detect_red(red, config).present)

        blue = np.zeros((100, 100, 3), dtype=np.uint8)
        cv2.circle(blue, (50, 50), 10, (255, 0, 0), -1)
        self.assertFalse(detect_red(blue, config).present)

    def test_detects_upper_red_hue_lobe(self):
        hsv = np.zeros((100, 100, 3), dtype=np.uint8)
        cv2.circle(hsv, (50, 50), 10, (179, 255, 255), -1)
        bgr = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
        self.assertTrue(detect_red(bgr, RedMaskConfig(minimum_area_pixels=50)).present)

    def test_rejects_blob_below_area_threshold(self):
        frame = np.zeros((100, 100, 3), dtype=np.uint8)
        cv2.circle(frame, (50, 50), 2, (0, 0, 255), -1)
        result = detect_red(frame, RedMaskConfig(minimum_area_pixels=50))
        self.assertFalse(result.present)
        self.assertGreater(result.red_pixels, 0)

    def test_session_capture_is_written_with_mask(self):
        frame = np.zeros((20, 20, 3), dtype=np.uint8)
        mask = np.zeros((20, 20), dtype=np.uint8)
        with tempfile.TemporaryDirectory() as temporary:
            logger = SessionLogger(Path(temporary), {"test": True})
            relative = logger.capture(1, frame, mask)
            logger.close()
            self.assertTrue((logger.directory / relative).is_file())
            self.assertTrue((logger.directory / relative).with_name(
                (logger.directory / relative).stem + "_mask.png").is_file())


if __name__ == "__main__":
    unittest.main()
