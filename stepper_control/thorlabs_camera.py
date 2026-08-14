"""Threaded adapter for a Thorlabs CS165CU using the official TSI SDK."""

from __future__ import annotations

import os
import queue
import struct
import threading
import time
from dataclasses import dataclass
from pathlib import Path


_DLL_DIRECTORY_HANDLES = []


class CameraError(RuntimeError):
    pass


@dataclass
class CameraFrame:
    bgr: object
    frame_count: int
    captured_at: float


def configure_dll_search_path() -> None:
    """Add the official SDK native-DLL directory on Python 3.8+ Windows."""
    if os.name != "nt" or not hasattr(os, "add_dll_directory"):
        return
    bits = struct.calcsize("P") * 8
    local_dir = Path(__file__).resolve().parent / "dlls" / ("64_lib" if bits == 64 else "32_lib")
    configured = os.environ.get("THORLABS_TSI_DLL_PATH")
    candidates = [Path(configured)] if configured else []
    candidates.append(local_dir)
    for candidate in candidates:
        if candidate.is_dir():
            # Thorlabs' top-level DLL uses LoadLibrary internally for camera
            # plug-ins. Keep the directory on process PATH as their official
            # windows_setup.py does; add_dll_directory alone is insufficient.
            current_path = os.environ.get("PATH", "")
            path_entries = current_path.split(os.pathsep)
            if str(candidate) not in path_entries:
                os.environ["PATH"] = str(candidate) + os.pathsep + current_path
            _DLL_DIRECTORY_HANDLES.append(os.add_dll_directory(str(candidate)))


class ThorlabsCamera:
    """Owns SDK resources and returns copied OpenCV BGR frames."""

    def __init__(self) -> None:
        self.sdk = self.camera = None
        self.color_sdk = self.color_processor = None
        self.serial_number = ""
        self.model = ""
        self.warnings: list[str] = []
        self.width = self.height = self.bit_depth = 0

    def open(self, requested_serial: str = "", exposure_us: int = 10_000, frame_rate: float = 20.0) -> str:
        configure_dll_search_path()
        try:
            from thorlabs_tsi_sdk.tl_camera import TLCameraSDK
            from thorlabs_tsi_sdk.tl_camera_enums import SENSOR_TYPE
            from thorlabs_tsi_sdk.tl_color_enums import FORMAT
            from thorlabs_tsi_sdk.tl_mono_to_color_processor import MonoToColorProcessorSDK
        except (ImportError, OSError) as exc:
            raise CameraError(
                "Thorlabs TSI SDK could not be loaded. Install the Python toolkit and native DLLs from ThorCam."
            ) from exc

        try:
            self.sdk = TLCameraSDK()
            available = list(self.sdk.discover_available_cameras())
            if not available:
                raise CameraError("No Thorlabs scientific camera was detected")
            serial_number = requested_serial.strip() or available[0]
            if serial_number not in available:
                raise CameraError(f"Camera {serial_number!r} was not found; available: {', '.join(available)}")
            self.camera = self.sdk.open_camera(serial_number)
            self.serial_number = serial_number
            self.model = str(getattr(self.camera, "model", ""))
            if self.model and "CS165CU" not in self.model.upper():
                raise CameraError(f"Expected a CS165CU color camera, but opened {self.model}")
            self.camera.exposure_time_us = int(exposure_us)
            self.camera.frames_per_trigger_zero_for_unlimited = 0
            self.camera.image_poll_timeout_ms = 250
            try:
                self.camera.frame_rate_control_value = float(frame_rate)
                self.camera.is_frame_rate_control_enabled = True
            except Exception:
                # Older SDK/camera firmware may not expose frame-rate control.
                self.warnings.append("Camera frame-rate control is unavailable; using the camera's actual rate")
            self.width = int(self.camera.image_width_pixels)
            self.height = int(self.camera.image_height_pixels)
            self.bit_depth = int(self.camera.bit_depth)
            if self.camera.camera_sensor_type == SENSOR_TYPE.BAYER:
                self.color_sdk = MonoToColorProcessorSDK()
                self.color_processor = self.color_sdk.create_mono_to_color_processor(
                    self.camera.camera_sensor_type,
                    self.camera.color_filter_array_phase,
                    self.camera.get_color_correction_matrix(),
                    self.camera.get_default_white_balance_matrix(),
                    self.bit_depth,
                )
                self.color_processor.output_format = FORMAT.BGR_PIXEL
            else:
                raise CameraError("The selected camera is not a Bayer color camera; red detection requires CS165CU color data")
            self.camera.arm(2)
            self.camera.issue_software_trigger()
            return serial_number
        except Exception:
            self.close()
            raise

    def read(self) -> CameraFrame | None:
        import numpy as np

        frame = self.camera.get_pending_frame_or_null()
        if frame is None:
            return None
        raw = np.copy(frame.image_buffer)
        if self.color_processor is not None:
            color = self.color_processor.transform_to_24(raw, self.width, self.height)
            bgr = np.copy(color).reshape((self.height, self.width, 3))
        else:
            raw = raw.reshape((self.height, self.width))
            maximum = max(1, (1 << self.bit_depth) - 1)
            mono = np.clip(raw.astype(np.float32) * (255.0 / maximum), 0, 255).astype(np.uint8)
            bgr = np.repeat(mono[:, :, None], 3, axis=2)
        return CameraFrame(
            bgr=bgr,
            frame_count=int(frame.frame_count),
            captured_at=time.monotonic(),
        )

    def close(self) -> None:
        if self.camera is not None:
            try:
                self.camera.disarm()
            except Exception:
                pass
        for resource in (self.color_processor, self.color_sdk, self.camera, self.sdk):
            if resource is not None:
                try:
                    resource.dispose()
                except Exception:
                    pass
        self.color_processor = self.color_sdk = self.camera = self.sdk = None


class CameraWorker(threading.Thread):
    """Camera thread with a short bounded history for transient detection."""

    def __init__(self, serial_number: str, exposure_us: int, frame_rate: float) -> None:
        super().__init__(daemon=True)
        self.requested_serial = serial_number
        self.exposure_us = exposure_us
        self.frame_rate = frame_rate
        # Preserve brief clear frames during re-arming. The bounded queue still
        # prevents an unresponsive GUI from accumulating unlimited image data.
        self.frames: queue.Queue[CameraFrame] = queue.Queue(maxsize=8)
        self.events: queue.Queue[tuple[str, str]] = queue.Queue()
        self.stop_requested = threading.Event()

    def run(self) -> None:
        camera = ThorlabsCamera()
        try:
            serial_number = camera.open(self.requested_serial, self.exposure_us, self.frame_rate)
            self.events.put(("connected", serial_number))
            for warning in camera.warnings:
                self.events.put(("warning", warning))
            while not self.stop_requested.is_set():
                frame = camera.read()
                if frame is None:
                    continue
                try:
                    self.frames.put_nowait(frame)
                except queue.Full:
                    try:
                        self.frames.get_nowait()
                    except queue.Empty:
                        pass
                    self.frames.put_nowait(frame)
        except Exception as exc:
            self.events.put(("error", str(exc)))
        finally:
            camera.close()
            self.events.put(("disconnected", ""))

    def stop(self) -> None:
        self.stop_requested.set()
