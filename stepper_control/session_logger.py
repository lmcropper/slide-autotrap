"""Lossless image and append-only event logging for trap experiments."""

from __future__ import annotations

import csv
import json
import os
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path


class SessionLogger:
    FIELDNAMES = [
        "utc_time", "elapsed_s", "state", "event", "details", "trap_number",
        "advance_number", "estimated_position_steps", "frame_number",
        "red_present", "largest_red_area_px", "red_pixels", "red_fraction", "image_path",
    ]

    def __init__(self, output_root: Path, configuration: dict) -> None:
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
        self.directory = output_root.expanduser().resolve() / f"session_{stamp}_{uuid.uuid4().hex[:8]}"
        self.images = self.directory / "images"
        self.images.mkdir(parents=True, exist_ok=False)
        self.started = time.monotonic()
        self._file = (self.directory / "events.csv").open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._file, fieldnames=self.FIELDNAMES)
        self._writer.writeheader()
        with (self.directory / "config.json").open("w", encoding="utf-8") as config_file:
            json.dump(configuration, config_file, indent=2, sort_keys=True)

    def log(
        self,
        state: str,
        event: str,
        details: str = "",
        trap_number: int = 0,
        advance_number: int = 0,
        position_steps: int | None = None,
        frame_number: int | None = None,
        detection=None,
        image_path: str = "",
    ) -> None:
        self._writer.writerow({
            "utc_time": datetime.now(timezone.utc).isoformat(),
            "elapsed_s": f"{time.monotonic() - self.started:.6f}",
            "state": state,
            "event": event,
            "details": details,
            "trap_number": trap_number,
            "advance_number": advance_number,
            "estimated_position_steps": "" if position_steps is None else position_steps,
            "frame_number": "" if frame_number is None else frame_number,
            "red_present": "" if detection is None else int(detection.present),
            "largest_red_area_px": "" if detection is None else f"{detection.largest_area:.3f}",
            "red_pixels": "" if detection is None else detection.red_pixels,
            "red_fraction": "" if detection is None else f"{detection.red_fraction:.9f}",
            "image_path": image_path,
        })
        self._file.flush()

    def capture(self, trap_number: int, frame_bgr, mask) -> Path:
        import cv2

        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
        relative = Path("images") / f"trap_{trap_number:03d}_{stamp}.png"
        destination = self.directory / relative
        temporary = destination.with_name(destination.stem + ".tmp.png")
        mask_destination = destination.with_name(destination.stem + "_mask.png")
        mask_temporary = mask_destination.with_name(mask_destination.stem + ".tmp.png")
        if not cv2.imwrite(str(temporary), frame_bgr):
            raise OSError(f"Could not write image {temporary}")
        if not cv2.imwrite(str(mask_temporary), mask):
            temporary.unlink(missing_ok=True)
            raise OSError(f"Could not write mask {mask_temporary}")
        os.replace(temporary, destination)
        os.replace(mask_temporary, mask_destination)
        return relative

    def close(self) -> None:
        if not self._file.closed:
            self._file.flush()
            self._file.close()
