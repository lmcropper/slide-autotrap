"""Red color-mask particle detector."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class RedMaskConfig:
    hue_width: int = 10
    minimum_saturation: int = 100
    minimum_value: int = 80
    minimum_area_pixels: int = 50

    def validate(self) -> None:
        if not 1 <= self.hue_width <= 30:
            raise ValueError("Red hue width must be 1-30")
        if not 0 <= self.minimum_saturation <= 255 or not 0 <= self.minimum_value <= 255:
            raise ValueError("Saturation and value thresholds must be 0-255")
        if self.minimum_area_pixels < 1:
            raise ValueError("Minimum red area must be at least one pixel")


@dataclass
class DetectionResult:
    present: bool
    largest_area: float
    red_pixels: int
    red_fraction: float
    mask: object
    annotated_bgr: object


def detect_red(frame_bgr, config: RedMaskConfig) -> DetectionResult:
    """Detect the largest saturated red region in a BGR camera frame."""
    import cv2
    import numpy as np

    config.validate()
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    low_red = cv2.inRange(
        hsv,
        np.array((0, config.minimum_saturation, config.minimum_value), dtype=np.uint8),
        np.array((config.hue_width, 255, 255), dtype=np.uint8),
    )
    high_red = cv2.inRange(
        hsv,
        np.array((180 - config.hue_width, config.minimum_saturation, config.minimum_value), dtype=np.uint8),
        np.array((179, 255, 255), dtype=np.uint8),
    )
    mask = cv2.bitwise_or(low_red, high_red)
    kernel = np.ones((3, 3), dtype=np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    largest = max(contours, key=cv2.contourArea) if contours else None
    largest_area = float(cv2.contourArea(largest)) if largest is not None else 0.0
    present = largest_area >= config.minimum_area_pixels
    annotated = frame_bgr.copy()
    if largest is not None:
        x, y, width, height = cv2.boundingRect(largest)
        color = (0, 255, 0) if present else (0, 165, 255)
        cv2.rectangle(annotated, (x, y), (x + width, y + height), color, 2)
    label = f"red area: {largest_area:.0f} px - {'TRAP' if present else 'clear'}"
    cv2.putText(annotated, label, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                (0, 255, 0) if present else (255, 255, 255), 2, cv2.LINE_AA)
    red_pixels = int(cv2.countNonZero(mask))
    return DetectionResult(
        present=present,
        largest_area=largest_area,
        red_pixels=red_pixels,
        red_fraction=red_pixels / float(mask.size),
        mask=mask,
        annotated_bgr=annotated,
    )
