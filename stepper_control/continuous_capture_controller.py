"""
Simplified automated particle-trap controller.
Rotates a stepper motor and captures an image at a specific position along its path.
"""

from __future__ import annotations

import csv
import json
import os
import queue
import re
import struct
import threading
import time
import tkinter as tk
from dataclasses import dataclass
from datetime import datetime, timezone
from enum import Enum, auto
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Callable

import cv2
import numpy as np
import serial
from PIL import Image, ImageTk
from serial.tools import list_ports


_DLL_DIRECTORY_HANDLES = []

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
            current_path = os.environ.get("PATH", "")
            path_entries = current_path.split(os.pathsep)
            if str(candidate) not in path_entries:
                os.environ["PATH"] = str(candidate) + os.pathsep + current_path
            _DLL_DIRECTORY_HANDLES.append(os.add_dll_directory(str(candidate)))


class CameraError(RuntimeError):
    pass

@dataclass
class CameraFrame:
    bgr: np.ndarray
    frame_count: int
    captured_at: float


class ThorlabsCamera:
    """Owns SDK resources and returns copied OpenCV BGR frames."""

    def __init__(self) -> None:
        self.sdk = self.camera = None
        self.color_sdk = self.color_processor = None
        self.serial_number = ""
        self.model = ""
        self.warnings: list[str] = []
        self.width = self.height = self.bit_depth = 0

    def open(self, requested_serial: str = "", exposure_us: int = 200, frame_rate: float = 20.0) -> str:
        configure_dll_search_path()
        try:
            from thorlabs_tsi_sdk.tl_camera import TLCameraSDK
            from thorlabs_tsi_sdk.tl_camera_enums import SENSOR_TYPE
            from thorlabs_tsi_sdk.tl_color_enums import FORMAT
            from thorlabs_tsi_sdk.tl_mono_to_color_processor import MonoToColorProcessorSDK
        except (ImportError, OSError) as exc:
            raise CameraError("Thorlabs TSI SDK could not be loaded.") from exc

        try:
            self.sdk = TLCameraSDK()
            available = list(self.sdk.discover_available_cameras())
            if not available:
                raise CameraError("No Thorlabs scientific camera was detected")
            serial_number = requested_serial.strip() or available[0]
            if serial_number not in available:
                raise CameraError(f"Camera {serial_number!r} not found; available: {', '.join(available)}")
            
            self.camera = self.sdk.open_camera(serial_number)
            self.serial_number = serial_number
            self.model = str(getattr(self.camera, "model", ""))
            
            self.camera.exposure_time_us = int(exposure_us)
            self.camera.frames_per_trigger_zero_for_unlimited = 0
            self.camera.image_poll_timeout_ms = 250
            
            try:
                self.camera.frame_rate_control_value = float(frame_rate)
                self.camera.is_frame_rate_control_enabled = True
            except Exception:
                self.warnings.append("Camera frame-rate control is unavailable")
                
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
                raise CameraError("The selected camera is not a Bayer color camera.")
                
            self.camera.arm(2)
            self.camera.issue_software_trigger()
            return serial_number
            
        except Exception:
            self.close()
            raise


    def read(self) -> CameraFrame | None:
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
    """Camera thread with a short bounded history."""

    def __init__(self, serial_number: str, exposure_us: int, frame_rate: float) -> None:
        super().__init__(daemon=True)
        self.requested_serial = serial_number
        self.exposure_us = exposure_us
        self.frame_rate = frame_rate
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


class SessionLogger:
    """Saves session metadata, sequential images, and an event log."""
    FIELDNAMES = [
        "utc_time", "elapsed_s", "state", "event", "details", 
        "capture_number", "estimated_position_steps", "frame_number", "image_path",
    ]

    def __init__(self, output_root: Path, configuration: dict) -> None:
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S")
        self.directory = output_root.expanduser().resolve() / f"session_{stamp}"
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
        capture_number: int = 0,
        position_steps: int | None = None,
        frame_number: int | None = None,
        image_path: str = "",
    ) -> None:
        self._writer.writerow({
            "utc_time": datetime.now(timezone.utc).isoformat(),
            "elapsed_s": f"{time.monotonic() - self.started:.6f}",
            "state": state,
            "event": event,
            "details": details,
            "capture_number": capture_number,
            "estimated_position_steps": "" if position_steps is None else position_steps,
            "frame_number": "" if frame_number is None else frame_number,
            "image_path": image_path,
        })
        self._file.flush()


    def capture(self, capture_number: int, frame_bgr: np.ndarray) -> Path:
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
        relative = Path("images") / f"capture_{capture_number:03d}_{stamp}.png"
        destination = self.directory / relative
        temporary = destination.with_name(destination.stem + ".tmp.png")
        
        if not cv2.imwrite(str(temporary), frame_bgr):
            raise OSError(f"Could not write image {temporary}")
        os.replace(temporary, destination)
        return relative

    def close(self) -> None:
        if not self._file.closed:
            self._file.flush()
            self._file.close()


class ExperimentState(Enum):
    IDLE = auto()
    MOVING = auto()
    WAITING_CONFIRMATION = auto()
    HOMING = auto()
    COMPLETE = auto()
    ABORTED = auto()

class ExperimentController:
    """Coordinates simple automated capture runs.
    Uses sequential bounded moves to ensure captures happen exactly on the offset.
    """

    def __init__(
        self,
        steps_per_rotation: int,
        capture_offset: int,
        max_rotations: int,
        move_relative: Callable[[int], None],
        stop_motor: Callable[[], None],
        return_home: Callable[[], None],
        capture_frame: Callable[[int], None],
        log_event: Callable[[str, str], None],
        request_confirmation: Callable[[], None],
    ) -> None:
        self.steps_per_rotation = steps_per_rotation
        self.capture_offset = capture_offset
        self.max_rotations = max_rotations
        
        self._move_relative = move_relative
        self._stop_motor = stop_motor
        self._return_home = return_home
        self._capture_frame = capture_frame
        self._log_event = log_event
        self._request_confirmation = request_confirmation
        
        self.state = ExperimentState.IDLE
        self.capture_count = 0

    @property
    def is_active(self) -> bool:
        return self.state not in {
            ExperimentState.IDLE,
            ExperimentState.COMPLETE,
            ExperimentState.ABORTED,
        }


    def start(self) -> None:
        if self.is_active:
            raise RuntimeError("An experiment is already active")
        self.capture_count = 0
        self._log_event("experiment_started", f"Capturing at offset {self.capture_offset}")
        self._advance()

    def _advance(self) -> None:
        """Calculate the next move to position the slide perfectly for capture."""
        if self.capture_count >= self.max_rotations:
            self.state = ExperimentState.WAITING_CONFIRMATION
            self._stop_motor()
            self._log_event("awaiting_rehome_confirmation", "Target captures reached")
            self._request_confirmation()
            return

        # First move targets the offset. Subsequent moves target exactly 1 full rotation.
        steps_to_move = self.capture_offset if self.capture_count == 0 else self.steps_per_rotation

        if steps_to_move == 0:
            self._perform_capture()
        else:
            self.state = ExperimentState.MOVING
            self._log_event("moving_to_capture", f"moving {steps_to_move} steps")
            try:
                self._move_relative(steps_to_move)
            except Exception as exc:
                self.abort(f"could not start move: {exc}")

    def _perform_capture(self) -> None:
        self.capture_count += 1
        try:
            self._capture_frame(self.capture_count)
            self._log_event("frame_captured", f"Capture {self.capture_count}/{self.max_rotations}")
        except Exception as exc:
            self.abort(f"capture failed: {exc}")
            return
        
        # Continue the rotation after capture
        self._advance()


    def on_motor_line(self, line: str, now: float | None = None) -> None:
        if line.startswith("ERR") and self.is_active:
            self.abort(f"motor error: {line}")
            
        elif line == "OK move complete" and self.state == ExperimentState.MOVING:
            self._perform_capture()
            
        elif line in {"OK home reached", "OK already home"} and self.state == ExperimentState.HOMING:
            self.state = ExperimentState.COMPLETE
            self._log_event("experiment_complete", f"Total captures: {self.capture_count}")

    def confirm_rehome(self) -> None:
        if self.state != ExperimentState.WAITING_CONFIRMATION:
            return
        self.state = ExperimentState.HOMING
        self._log_event("rehome_confirmed", "")
        self._return_home()

    def abort(self, reason: str = "user") -> None:
        if self.state in {ExperimentState.IDLE, ExperimentState.COMPLETE, ExperimentState.ABORTED}:
            return
        self._stop_motor()
        self.state = ExperimentState.ABORTED
        self._log_event("experiment_aborted", reason)


class StepperGUI:
    BAUD_RATE = 115200

    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.serial_port: serial.Serial | None = None
        self.arduino_ready = False
        self.serial_generation = 0
        self.serial_stop = threading.Event()
        self.serial_lines: queue.Queue[tuple[int, str]] = queue.Queue()
        
        self.camera_worker: CameraWorker | None = None
        self.camera_connected = False
        self.latest_frame = None
        self.latest_frame_number: int | None = None
        self.latest_frame_time = 0.0
        self.camera_stale_timeout = 1.5
        self.preview_photo = None
        
        self.experiment: ExperimentController | None = None
        self.session: SessionLogger | None = None
        self.pending_start = False
        self.arming_deadline: float | None = None
        self.home_deadline: float | None = None
        self.move_deadline: float | None = None
        self.closing = False
        self.estimated_position: int | None = None
        self._last_terminal_state: ExperimentState | None = None

        root.title("Continuous Capture Controller")
        root.geometry("1280x820")
        root.minsize(1050, 700)
        root.columnconfigure(0, weight=1)
        root.rowconfigure(1, weight=1)

        self._build_connections()
        self._build_main_area()
        self._build_log()
        self.refresh_ports()
        
        root.after(50, self._poll)
        root.protocol("WM_DELETE_WINDOW", self.close)

    def _build_connections(self) -> None:
        bar = ttk.Frame(self.root, padding=(10, 10, 10, 4))
        bar.grid(row=0, column=0, sticky="ew")
        bar.columnconfigure(1, weight=1)
        bar.columnconfigure(6, weight=1)
        
        ttk.Label(bar, text="Arduino").grid(row=0, column=0, sticky="w")
        self.port = ttk.Combobox(bar, state="readonly", width=20)
        self.port.grid(row=0, column=1, sticky="ew", padx=5)
        ttk.Button(bar, text="Refresh", command=self.refresh_ports).grid(row=0, column=2)
        
        self.serial_button = ttk.Button(bar, text="Connect", command=self.toggle_serial)
        self.serial_button.grid(row=0, column=3, padx=(5, 18))

        ttk.Label(bar, text="CS165CU serial (blank = first)").grid(row=0, column=4, sticky="w")
        self.camera_serial = tk.StringVar()
        ttk.Entry(bar, textvariable=self.camera_serial, width=18).grid(row=0, column=5, padx=5)
        
        self.camera_status = tk.StringVar(value="Camera disconnected")
        ttk.Label(bar, textvariable=self.camera_status).grid(row=0, column=6, sticky="w", padx=5)
        self.camera_button = ttk.Button(bar, text="Connect camera", command=self.toggle_camera)
        self.camera_button.grid(row=0, column=7)


    def _build_main_area(self) -> None:
        main = ttk.Panedwindow(self.root, orient="horizontal")
        main.grid(row=1, column=0, sticky="nsew", padx=10, pady=4)

        preview_frame = ttk.LabelFrame(main, text="Live Preview", padding=6)
        preview_frame.columnconfigure(0, weight=1)
        preview_frame.rowconfigure(0, weight=1)
        self.preview = ttk.Label(preview_frame, text="Connect the CS165CU camera", anchor="center")
        self.preview.grid(row=0, column=0, sticky="nsew")
        
        self.preview_status = tk.StringVar(value="No frame")
        ttk.Label(preview_frame, textvariable=self.preview_status).grid(row=1, column=0, sticky="w", pady=(5, 0))
        main.add(preview_frame, weight=3)

        controls_pane = ttk.Frame(main)
        controls_pane.columnconfigure(0, weight=1)
        controls_pane.rowconfigure(0, weight=1)
        frame_background = ttk.Style().lookup("TFrame", "background") or self.root.cget("background")
        
        self.controls_canvas = tk.Canvas(controls_pane, background=frame_background, borderwidth=0, highlightthickness=0)
        controls_scrollbar = ttk.Scrollbar(controls_pane, orient="vertical", command=self.controls_canvas.yview)
        self.controls_canvas.configure(yscrollcommand=controls_scrollbar.set)
        
        self.controls_canvas.grid(row=0, column=0, sticky="nsew")
        controls_scrollbar.grid(row=0, column=1, sticky="ns")

        controls = ttk.Frame(self.controls_canvas, padding=(8, 0, 8, 0))
        controls.columnconfigure(0, weight=1)
        controls_window = self.controls_canvas.create_window((0, 0), window=controls, anchor="nw")
        
        controls.bind("<Configure>", lambda _event: self.controls_canvas.configure(scrollregion=self.controls_canvas.bbox("all")))
        self.controls_canvas.bind("<Configure>", lambda event: self.controls_canvas.itemconfigure(controls_window, width=event.width))
        
        self._build_run_controls(controls)
        self._build_manual_controls(controls)
        self._build_camera_settings(controls)
        self._build_experiment_settings(controls)
        main.add(controls_pane, weight=2)


    def _build_manual_controls(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="Manual motor control", padding=8)
        box.grid(row=1, column=0, sticky="ew", pady=6)
        for column in range(5):
            box.columnconfigure(column, weight=1)
            
        definitions = [
            ("Set Home", "SET_HOME"), ("Forward", "FORWARD"), ("STOP", "STOP"),
            ("Backward", "BACKWARD"), ("Return Home", "RETURN_HOME"),
        ]
        self.manual_buttons = []
        for column, (label, command) in enumerate(definitions):
            button = ttk.Button(box, text=label, command=lambda c=command: self.send(c))
            button.grid(row=0, column=column, padx=2, sticky="ew")
            self.manual_buttons.append(button)
            
        self.forward_speed = tk.IntVar(value=300)
        self.reverse_speed = tk.IntVar(value=450)
        self.speed_scales = []
        self._add_speed(box, 1, "Forward", self.forward_speed, "SPEED_FWD")
        self._add_speed(box, 2, "Reverse", self.reverse_speed, "SPEED_REV")

    def _add_speed(self, parent, row: int, label: str, variable: tk.IntVar, command: str) -> None:
        ttk.Label(parent, text=f"{label} speed").grid(row=row, column=0, sticky="w", pady=(6, 0))
        scale = ttk.Scale(parent, from_=1, to=700, variable=variable)
        self.speed_scales.append(scale)
        scale.grid(row=row, column=1, columnspan=3, sticky="ew", padx=5, pady=(6, 0))
        ttk.Label(parent, textvariable=variable, width=5).grid(row=row, column=4, pady=(6, 0))
        scale.bind("<ButtonRelease-1>", lambda _event: self.send(f"{command} {variable.get()}"))

    def _build_camera_settings(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="Camera Settings", padding=8)
        box.grid(row=2, column=0, sticky="ew", pady=6)
        box.columnconfigure(1, weight=1)
        self.exposure_us = tk.IntVar(value=200)
        self.camera_fps = tk.DoubleVar(value=20.0)
        self._entry_row(box, 0, "Exposure (us)", self.exposure_us)
        self._entry_row(box, 1, "Frame rate (Hz)", self.camera_fps)
        ttk.Label(box, text="Reconnect the camera to apply changes.", foreground="#666666").grid(row=2, column=0, columnspan=2, sticky="w")


    def _build_experiment_settings(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="Automation Profile", padding=8)
        box.grid(row=3, column=0, sticky="ew", pady=6)
        box.columnconfigure(1, weight=1)
        
        self.advance_steps = tk.IntVar(value=2048)
        self.capture_offset = tk.IntVar(value=1024)
        self.max_rotations = tk.IntVar(value=25)
        
        self._entry_row(box, 0, "Steps per rotation", self.advance_steps)
        self._entry_row(box, 1, "Capture offset (steps)", self.capture_offset)
        self._entry_row(box, 2, "Max rotations to capture", self.max_rotations)
        
        ttk.Label(box, text="Output directory").grid(row=3, column=0, sticky="w", pady=(4, 0))
        self.output_directory = tk.StringVar(value=str(Path.cwd() / "captures"))
        self.out_dir_entry = ttk.Entry(box, textvariable=self.output_directory)
        self.out_dir_entry.grid(row=3, column=1, sticky="ew", padx=5, pady=(4, 0))
        self.out_dir_btn = ttk.Button(box, text="Browse", command=self.choose_output)
        self.out_dir_btn.grid(row=3, column=2, pady=(4, 0))

    @staticmethod
    def _entry_row(parent, row: int, label: str, variable) -> None:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", pady=2)
        ttk.Entry(parent, textvariable=variable, width=12).grid(row=row, column=1, sticky="ew", padx=5, pady=2)


    def _build_run_controls(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="Capture Sequence", padding=8)
        box.grid(row=0, column=0, sticky="ew", pady=(0, 6))
        box.columnconfigure(0, weight=1)
        box.columnconfigure(1, weight=1)
        
        ttk.Label(
            box,
            text="Move the motor to the desired start position, then start. The motor will move to the capture offset, snap a picture, and complete the rotation continuously.",
            wraplength=420,
        ).grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 6))
        
        self.start_button = ttk.Button(box, text="Set Home & Start Sequence", command=self.start_experiment)
        self.start_button.grid(row=1, column=0, columnspan=2, sticky="ew")
        
        self.abort_button = ttk.Button(box, text="Stop Sequence", command=self.abort_experiment, state="disabled")
        self.abort_button.grid(row=2, column=0, sticky="ew", pady=(5, 0), padx=(0, 2))
        
        self.confirm_button = ttk.Button(box, text="Confirm Return Home", command=self.confirm_rehome, state="disabled")
        self.confirm_button.grid(row=2, column=1, sticky="ew", pady=(5, 0), padx=(2, 0))
        
        self.run_status = tk.StringVar(value="Idle")
        ttk.Label(box, textvariable=self.run_status, wraplength=420).grid(row=3, column=0, columnspan=2, sticky="w", pady=(6, 0))

    def _build_log(self) -> None:
        frame = ttk.LabelFrame(self.root, text="Event log", padding=5)
        frame.grid(row=2, column=0, sticky="ew", padx=10, pady=(4, 10))
        frame.columnconfigure(0, weight=1)
        
        self.log = tk.Text(frame, height=7, state="disabled", wrap="word")
        self.log.grid(row=0, column=0, sticky="ew")
        
        scrollbar = ttk.Scrollbar(frame, orient="vertical", command=self.log.yview)
        scrollbar.grid(row=0, column=1, sticky="ns")
        self.log.configure(yscrollcommand=scrollbar.set)

    def choose_output(self) -> None:
        selected = filedialog.askdirectory(initialdir=self.output_directory.get())
        if selected:
            self.output_directory.set(selected)


    def refresh_ports(self) -> None:
        ports = [item.device for item in list_ports.comports()]
        self.port["values"] = ports
        if ports and self.port.get() not in ports:
            self.port.current(0)

    def toggle_serial(self) -> None:
        if self.serial_port and self.serial_port.is_open:
            if self.pending_start:
                self._cancel_pending_start("serial disconnected by user")
            elif self.experiment and self.experiment.is_active:
                self.abort_experiment("serial disconnected by user")
            self.disconnect_serial()
            return
            
        if not self.port.get():
            messagebox.showwarning("No port", "Select an Arduino serial port first.")
            return
            
        try:
            self.serial_port = serial.Serial(self.port.get(), self.BAUD_RATE, timeout=0.2, write_timeout=0.5)
        except serial.SerialException as exc:
            messagebox.showerror("Connection failed", str(exc))
            return
            
        self.arduino_ready = False
        self.serial_generation += 1
        
        while not self.serial_lines.empty():
            try: self.serial_lines.get_nowait()
            except queue.Empty: break
                
        self.serial_stop.clear()
        threading.Thread(target=self._read_serial, args=(self.serial_port, self.serial_generation), daemon=True).start()
        self.serial_button.configure(text="Disconnect")
        self.append_log(f"Connected to {self.port.get()} at {self.BAUD_RATE} baud")

    def disconnect_serial(self) -> None:
        self.serial_stop.set()
        self.arduino_ready = False
        self.serial_generation += 1
        port = self.serial_port
        self.serial_port = None
        if port:
            try: port.close()
            except serial.SerialException: pass
        self.serial_button.configure(text="Connect")

    def _read_serial(self, port: serial.Serial, generation: int) -> None:
        while not self.serial_stop.is_set() and port and port.is_open:
            try:
                line = port.readline().decode("utf-8", errors="replace").strip()
                if line:
                    self.serial_lines.put((generation, line))
            except (serial.SerialException, OSError) as exc:
                self.serial_lines.put((generation, f"SERIAL_ERROR {exc}"))
                break

    def send(self, command: str, warn: bool = True) -> bool:
        port = self.serial_port
        if not port or not port.is_open:
            if warn: messagebox.showwarning("Not connected", "Connect to the Arduino first.")
            return False
        try:
            port.write((command + "\n").encode("ascii"))
            self.append_log(f"> {command}")
            return True
        except (serial.SerialException, OSError) as exc:
            self.append_log(f"Serial write failed: {exc}")
            return False


    def toggle_camera(self) -> None:
        if self.camera_worker and self.camera_worker.is_alive():
            if self.pending_start:
                self._cancel_pending_start("camera disconnected by user")
            elif self.experiment and self.experiment.state == ExperimentState.MOVING:
                self.abort_experiment("camera disconnected by user")
            self.camera_worker.stop()
            self.camera_button.configure(state="disabled")
            return
            
        try:
            exposure = int(self.exposure_us.get())
            fps = float(self.camera_fps.get())
            if exposure <= 0 or fps <= 0: raise ValueError
        except (ValueError, tk.TclError):
            messagebox.showerror("Invalid camera settings", "Exposure and frame rate must be positive numbers.")
            return
            
        self.camera_worker = CameraWorker(self.camera_serial.get(), exposure, fps)
        self.camera_stale_timeout = max(1.5, 3.0 * exposure / 1_000_000.0 + 0.5, 3.0 / fps + 0.5)
        self.camera_connected = False
        self.latest_frame = None
        self.latest_frame_number = None
        self.latest_frame_time = 0.0
        
        self.camera_worker.start()
        self.camera_status.set("Connecting...")
        self.camera_button.configure(text="Disconnect camera")

    def start_experiment(self) -> None:
        if not self.serial_port or not self.serial_port.is_open:
            messagebox.showerror("Arduino required", "Connect the Arduino before starting.")
            return
        if not self.arduino_ready:
            messagebox.showerror("Arduino not ready", "Wait for the Arduino READY message after connecting.")
            return
        if not self.camera_connected or self.latest_frame is None or (time.monotonic() - self.latest_frame_time > self.camera_stale_timeout):
            messagebox.showerror("Camera required", "Connect the CS165CU and wait for a current frame.")
            return

        try:
            steps_rot = int(self.advance_steps.get())
            offset = int(self.capture_offset.get())
            max_rot = int(self.max_rotations.get())
            
            if offset < 0 or offset >= steps_rot:
                raise ValueError("Capture offset must be >= 0 and less than steps per rotation.")
            if max_rot < 1:
                raise ValueError("Max rotations must be at least 1.")

            if self.session is None:
                metadata = {
                    "schema_version": 2,
                    "camera_model": "Thorlabs CS165CU",
                    "camera_serial": self.camera_serial.get() or "first detected",
                    "exposure_us": int(self.exposure_us.get()),
                    "arduino_port": self.port.get(),
                    "forward_speed_steps_s": self.forward_speed.get(),
                    "steps_per_rotation": steps_rot,
                    "capture_offset": offset,
                    "max_rotations": max_rot,
                }
                self.session = SessionLogger(Path(self.output_directory.get()), metadata)
                self.out_dir_entry.configure(state="disabled")
                self.out_dir_btn.configure(state="disabled")
                self.append_log(f"Session directory: {self.session.directory}")
            else:
                self.session.log(state="STARTING", event="sequence_restarted", details="New sequence in same session")
            
        except (ValueError, OSError, tk.TclError) as exc:
            messagebox.showerror("Cannot start sequence", str(exc))
            return

        self.experiment = ExperimentController(
            steps_per_rotation=steps_rot,
            capture_offset=offset,
            max_rotations=max_rot,
            move_relative=self._move_relative,
            stop_motor=lambda: self.send("STOP", warn=False),
            return_home=self._return_home,
            capture_frame=self._capture_frame,
            log_event=self._log_experiment_event,
            request_confirmation=self._request_rehome_confirmation,
        )
        
        self._last_terminal_state = None
        self.pending_start = True
        self.arming_deadline = time.monotonic() + 3.0
        self._set_running_controls(True)
        self.append_log("Arming Arduino and moving to home...")
        
        commands = [
            f"SPEED_FWD {self.forward_speed.get()}",
            f"SPEED_REV {self.reverse_speed.get()}",
            "STOP",
            "SET_HOME",
        ]
        if not all(self.send(command, warn=False) for command in commands):
            self._cancel_pending_start("could not send Arduino arming commands")


    def _move_relative(self, steps: int) -> None:
        speed = self.forward_speed.get() if steps > 0 else self.reverse_speed.get()
        if not self.send(f"MOVE_REL {steps}", warn=False):
            raise RuntimeError("serial write failed")
        self.move_deadline = time.monotonic() + abs(steps) / max(1, speed) + 5.0

    def _cancel_pending_start(self, reason: str) -> None:
        if not self.pending_start: return
        self.pending_start = False
        self.arming_deadline = None
        self.send("STOP", warn=False)
        
        if self.session:
            self.session.log(state="ARMING", event="experiment_aborted", details=reason)
            
        self.experiment = None
        self.run_status.set(f"ABORTED - {reason}")
        self._set_running_controls(False)

    def _return_home(self) -> None:
        position = self.estimated_position or 0
        speed = self.reverse_speed.get() if position > 0 else self.forward_speed.get()
        self.home_deadline = time.monotonic() + max(10.0, abs(position) / max(1, speed) + 10.0)
        self.move_deadline = None
        
        if not self.send("RETURN_HOME", warn=False) and self.experiment:
            self.experiment.abort("could not send RETURN_HOME")

    def _capture_frame(self, capture_number: int) -> None:
        if self.session is None or self.latest_frame is None:
            raise RuntimeError("No current frame is available")
            
        relative = self.session.capture(capture_number, self.latest_frame)
        self.session.log(
            state="CAPTURING", 
            event="image_captured", 
            capture_number=capture_number,
            position_steps=self.estimated_position, 
            frame_number=self.latest_frame_number,
            image_path=str(relative),
        )
        self.append_log(f"Saved capture {capture_number}: {relative}")

    def _log_experiment_event(self, event: str, details: str) -> None:
        state = self.experiment.state.name if self.experiment else "STARTING"
        if self.session:
            self.session.log(
                state=state, 
                event=event, 
                details=details,
                capture_number=self.experiment.capture_count if self.experiment else 0,
                position_steps=self.estimated_position, 
                frame_number=self.latest_frame_number
            )
        self.append_log(f"{event}: {details}" if details else event)


    def _request_rehome_confirmation(self) -> None:
        self.confirm_button.configure(state="normal")
        self.root.after_idle(self._show_rehome_prompt)

    def _show_rehome_prompt(self) -> None:
        if not self.experiment or self.experiment.state != ExperimentState.WAITING_CONFIRMATION:
            return
        answer = messagebox.askyesno(
            "Sequence complete",
            f"The sequence finished with {self.experiment.capture_count} captures. Return to the estimated start position now?",
        )
        if answer:
            self.confirm_rehome()

    def confirm_rehome(self) -> None:
        if self.experiment:
            self.experiment.confirm_rehome()
            self.confirm_button.configure(state="disabled")

    def abort_experiment(self, reason: str = "user emergency stop") -> None:
        self.send("STOP", warn=False)
        self.move_deadline = self.home_deadline = None
        if self.pending_start:
            self._cancel_pending_start(reason)
            return
        if self.experiment:
            self.experiment.abort(reason)
        self._finish_session_if_terminal()

    def _set_running_controls(self, running: bool) -> None:
        self.start_button.configure(state="disabled" if running else "normal")
        self.abort_button.configure(state="normal" if running else "disabled")
        for scale in self.speed_scales:
            scale.configure(state="disabled" if running else "normal")
        for button in self.manual_buttons:
            button.configure(state="disabled" if running else "normal")

    def _finish_session_if_terminal(self) -> None:
        if not self.experiment or self.experiment.state not in {ExperimentState.COMPLETE, ExperimentState.ABORTED}:
            return
        if self._last_terminal_state == self.experiment.state: return
        
        self._last_terminal_state = self.experiment.state
        self.run_status.set(self.experiment.state.name)
            
        self._set_running_controls(False)
        self.confirm_button.configure(state="disabled")

    def _process_serial(self) -> None:
        while True:
            try: generation, line = self.serial_lines.get_nowait()
            except queue.Empty: break
            
            if generation != self.serial_generation: continue
            self.append_log(line)
            
            if line.startswith("SERIAL_ERROR"):
                if self.pending_start: self._cancel_pending_start(line)
                elif self.experiment and self.experiment.is_active: self.abort_experiment(line)
                self.disconnect_serial()
                continue
                
            match = re.search(r"\bposition=(-?\d+)", line)
            if match:
                self.estimated_position = int(match.group(1))
                
            if line.startswith("READY"):
                if self.pending_start: self._cancel_pending_start("Arduino reset while arming")
                elif self.experiment and self.experiment.is_active: self.abort_experiment("Arduino reset during sequence")
                self.arduino_ready = True
                
            if line == "OK home set" and self.pending_start:
                if not self.camera_connected or time.monotonic() - self.latest_frame_time > self.camera_stale_timeout:
                    self._cancel_pending_start("camera was not ready when Arduino arming completed")
                    continue
                self.pending_start = False
                self.arming_deadline = None
                self.estimated_position = 0
                self.experiment.start()
                
            if line == "OK move complete":
                self.move_deadline = None
            if line in {"OK home reached", "OK already home"}:
                self.home_deadline = None
            if line.startswith("ERR") and self.pending_start:
                self._cancel_pending_start(f"Arduino rejected arming command: {line}")
                continue
                
            if self.experiment:
                self.experiment.on_motor_line(line, time.monotonic())

    def _process_camera(self) -> None:
        worker = self.camera_worker
        if worker is None: return
        
        while True:
            try: event, detail = worker.events.get_nowait()
            except queue.Empty: break
            
            if event == "connected":
                self.camera_connected = True
                self.camera_serial.set(detail)
                self.camera_status.set(f"Connected: {detail}")
                self.camera_button.configure(text="Disconnect camera", state="normal")
                self.append_log(f"Camera connected: {detail}")
            elif event == "error":
                self.append_log(f"Camera error: {detail}")
                if self.pending_start: self._cancel_pending_start(f"camera error: {detail}")
                elif self.experiment and self.experiment.state == ExperimentState.MOVING: self.abort_experiment(f"camera error: {detail}")
                messagebox.showerror("Camera error", detail)
            elif event == "disconnected":
                self.camera_connected = False
                self.latest_frame = None
                self.latest_frame_number = None
                self.latest_frame_time = 0.0
                self.camera_status.set("Camera disconnected")
                self.camera_button.configure(text="Connect camera", state="normal")
                if self.pending_start: self._cancel_pending_start("camera disconnected while arming")

        pending_frames = []
        while True:
            try: pending_frames.append(worker.frames.get_nowait())
            except queue.Empty: break
            
        if not pending_frames: return
        
        newest = pending_frames[-1]
        self.latest_frame = newest.bgr
        self.latest_frame_number = newest.frame_count
        self.latest_frame_time = newest.captured_at
        
        self.preview_status.set(f"Frame {newest.frame_count}")
        self._show_preview(newest.bgr)

    def _show_preview(self, bgr: np.ndarray) -> None:
        rgb = bgr[:, :, ::-1]
        image = Image.fromarray(rgb)
        width = max(320, self.preview.winfo_width())
        height = max(240, self.preview.winfo_height())
        image.thumbnail((width, height), Image.Resampling.LANCZOS)
        self.preview_photo = ImageTk.PhotoImage(image)
        self.preview.configure(image=self.preview_photo, text="")


    def _update_experiment(self) -> None:
        now = time.monotonic()
        if self.pending_start:
            self.run_status.set("ARMING - waiting for SET_HOME acknowledgement")
            if self.arming_deadline is not None and now >= self.arming_deadline:
                self._cancel_pending_start("timed out waiting for SET_HOME acknowledgement")
            elif not self.camera_connected or now - self.latest_frame_time > self.camera_stale_timeout:
                self._cancel_pending_start("camera stream failed while arming")
            return
            
        if not self.experiment: return
        
        if self.experiment.state == ExperimentState.MOVING and (not self.camera_connected or now - self.latest_frame_time > self.camera_stale_timeout):
            self.abort_experiment(f"camera disconnected or frame stream stalled for more than {self.camera_stale_timeout:.1f} s")
            return
            
        if self.experiment.state == ExperimentState.MOVING and self.move_deadline is not None and now >= self.move_deadline:
            self.abort_experiment("bounded motor move timed out")
            return
            
        if self.experiment.state == ExperimentState.HOMING and self.home_deadline is not None and now >= self.home_deadline:
            self.abort_experiment("return-home motion timed out")
            return
            
        self.run_status.set(
            f"{self.experiment.state.name} — captures {self.experiment.capture_count}/"
            f"{self.experiment.max_rotations}, estimated position {self.estimated_position}"
        )
        self.confirm_button.configure(state="normal" if self.experiment.state == ExperimentState.WAITING_CONFIRMATION else "disabled")
        self._finish_session_if_terminal()

    def _poll(self) -> None:
        try:
            self._process_camera()
            self._process_serial()
            self._update_experiment()
        except Exception as exc:
            try:
                self.append_log(f"Fatal control-loop error: {exc}")
                self.abort_experiment(f"control-loop error: {exc}")
            except Exception: pass
        finally:
            if not self.closing:
                self.root.after(50, self._poll)

    def append_log(self, line: str) -> None:
        timestamp = time.strftime("%H:%M:%S")
        self.log.configure(state="normal")
        self.log.insert("end", f"[{timestamp}] {line}\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def close(self) -> None:
        self.closing = True
        self.send("STOP", warn=False)
        if self.experiment and self.experiment.is_active:
            self.experiment.abort("application closed")
        if self.session:
            self.session.close()
        if self.camera_worker:
            self.camera_worker.stop()
        self.disconnect_serial()
        self.root.destroy()


if __name__ == "__main__":
    application = tk.Tk()
    StepperGUI(application)
    application.mainloop()