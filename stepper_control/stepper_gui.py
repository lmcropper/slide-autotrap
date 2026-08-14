"""Operator GUI for automated soot-particle trapping experiments."""

from __future__ import annotations

import queue
import re
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import serial
from PIL import Image, ImageTk
from serial.tools import list_ports

from experiment_controller import ExperimentConfig, ExperimentController, ExperimentState
from red_detector import RedMaskConfig, detect_red
from session_logger import SessionLogger
from thorlabs_camera import CameraWorker


class StepperGUI:
    BAUD_RATE = 115200
    CAMERA_REQUIRED_STATES = {
        ExperimentState.ADVANCING,
        ExperimentState.CLEARING_GLARE,
        ExperimentState.VERIFYING,
        ExperimentState.HOLDING,
        ExperimentState.REARMING,
        ExperimentState.REARM_WAITING_CLEAR,
    }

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
        self.latest_detection = None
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
        self.hold_deadline: float | None = None
        self.active_red_config: RedMaskConfig | None = None
        self.closing = False
        self.estimated_position: int | None = None
        self._last_terminal_state: ExperimentState | None = None

        root.title("Particle Trap Experiment Controller")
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

        preview_frame = ttk.LabelFrame(main, text="Live trap-region preview", padding=6)
        preview_frame.columnconfigure(0, weight=1)
        preview_frame.rowconfigure(0, weight=1)
        self.preview = ttk.Label(preview_frame, text="Connect the CS165CU camera", anchor="center")
        self.preview.grid(row=0, column=0, sticky="nsew")
        self.detection_status = tk.StringVar(value="Detector: no frame")
        ttk.Label(preview_frame, textvariable=self.detection_status).grid(row=1, column=0, sticky="w", pady=(5, 0))
        main.add(preview_frame, weight=3)

        controls_pane = ttk.Frame(main)
        controls_pane.columnconfigure(0, weight=1)
        controls_pane.rowconfigure(0, weight=1)
        frame_background = ttk.Style().lookup("TFrame", "background") or self.root.cget("background")
        self.controls_canvas = tk.Canvas(
            controls_pane,
            background=frame_background,
            borderwidth=0,
            highlightthickness=0,
        )
        controls_scrollbar = ttk.Scrollbar(
            controls_pane,
            orient="vertical",
            command=self.controls_canvas.yview,
        )
        self.controls_canvas.configure(yscrollcommand=controls_scrollbar.set)
        self.controls_canvas.grid(row=0, column=0, sticky="nsew")
        controls_scrollbar.grid(row=0, column=1, sticky="ns")

        controls = ttk.Frame(self.controls_canvas, padding=(8, 0, 8, 0))
        controls.columnconfigure(0, weight=1)
        controls_window = self.controls_canvas.create_window(
            (0, 0), window=controls, anchor="nw"
        )
        controls.bind(
            "<Configure>",
            lambda _event: self.controls_canvas.configure(
                scrollregion=self.controls_canvas.bbox("all")
            ),
        )
        self.controls_canvas.bind(
            "<Configure>",
            lambda event: self.controls_canvas.itemconfigure(
                controls_window, width=event.width
            ),
        )
        self._build_run_controls(controls)
        self._build_manual_controls(controls)
        self._build_camera_settings(controls)
        self._build_detection_settings(controls)
        self._build_experiment_settings(controls)
        self._bind_control_mousewheel(controls_pane)
        main.add(controls_pane, weight=2)

    def _bind_control_mousewheel(self, widget) -> None:
        """Let the wheel scroll the control pane from any child control."""
        widget.bind("<MouseWheel>", self._scroll_controls, add="+")
        widget.bind("<Button-4>", self._scroll_controls, add="+")
        widget.bind("<Button-5>", self._scroll_controls, add="+")
        for child in widget.winfo_children():
            self._bind_control_mousewheel(child)

    def _scroll_controls(self, event):
        if getattr(event, "num", None) == 4:
            units = -1
        elif getattr(event, "num", None) == 5:
            units = 1
        else:
            delta = getattr(event, "delta", 0)
            if not delta:
                return None
            units = -int(delta / 120)
            if units == 0:
                units = -1 if delta > 0 else 1
        self.controls_canvas.yview_scroll(units, "units")
        return "break"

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
        self.reverse_speed = tk.IntVar(value=300)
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
        box = ttk.LabelFrame(parent, text="Camera", padding=8)
        box.grid(row=2, column=0, sticky="ew", pady=6)
        box.columnconfigure(1, weight=1)
        self.exposure_us = tk.IntVar(value=10_000)
        self.camera_fps = tk.DoubleVar(value=20.0)
        self._entry_row(box, 0, "Exposure (us)", self.exposure_us)
        self._entry_row(box, 1, "Frame rate (Hz)", self.camera_fps)
        ttk.Label(box, text="Reconnect the camera to apply these settings.", foreground="#666666").grid(
            row=2, column=0, columnspan=2, sticky="w")

    def _build_detection_settings(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="Red-mask detection", padding=8)
        box.grid(row=3, column=0, sticky="ew", pady=6)
        box.columnconfigure(1, weight=1)
        self.hue_width = tk.IntVar(value=10)
        self.minimum_saturation = tk.IntVar(value=100)
        self.minimum_value = tk.IntVar(value=80)
        self.minimum_area = tk.IntVar(value=50)
        self._entry_row(box, 0, "Red hue width (1-30)", self.hue_width)
        self._entry_row(box, 1, "Minimum saturation", self.minimum_saturation)
        self._entry_row(box, 2, "Minimum brightness", self.minimum_value)
        self._entry_row(box, 3, "Minimum blob area (px)", self.minimum_area)

    def _build_experiment_settings(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="Automation", padding=8)
        box.grid(row=4, column=0, sticky="ew", pady=6)
        box.columnconfigure(1, weight=1)
        self.advance_steps = tk.IntVar(value=2048)
        self.batch_limit = tk.IntVar(value=25)
        self.stable_ms = tk.IntVar(value=500)
        self.loss_ms = tk.IntVar(value=250)
        self.max_hold_s = tk.DoubleVar(value=30.0)
        self.post_detection_turns = tk.DoubleVar(value=0.25)
        self._entry_row(box, 0, "Steps per search rotation", self.advance_steps)
        self._entry_row(box, 1, "Batch limit (rotations/traps)", self.batch_limit)
        self._entry_row(box, 2, "Stable detection (ms)", self.stable_ms)
        self._entry_row(box, 3, "Stable loss (ms)", self.loss_ms)
        self._entry_row(box, 4, "Maximum hold (s)", self.max_hold_s)
        self._entry_row(box, 5, "Travel after detection (turns)", self.post_detection_turns)
        ttk.Label(box, text="Output directory").grid(row=6, column=0, sticky="w", pady=(4, 0))
        self.output_directory = tk.StringVar(value=str(Path.cwd() / "captures"))
        ttk.Entry(box, textvariable=self.output_directory).grid(row=6, column=1, sticky="ew", padx=5, pady=(4, 0))
        ttk.Button(box, text="Browse", command=self.choose_output).grid(row=6, column=2, pady=(4, 0))

    @staticmethod
    def _entry_row(parent, row: int, label: str, variable) -> None:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", pady=2)
        ttk.Entry(parent, textvariable=variable, width=12).grid(row=row, column=1, sticky="ew", padx=5, pady=2)

    def _build_run_controls(self, parent) -> None:
        box = ttk.LabelFrame(parent, text="Detection / trapping loop", padding=8)
        box.grid(row=0, column=0, sticky="ew", pady=(0, 6))
        box.columnconfigure(0, weight=1)
        box.columnconfigure(1, weight=1)
        ttk.Label(
            box,
            text="Move the motor to the desired starting position, then start. "
                 "That position becomes software home for this run.",
            wraplength=420,
        ).grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 6))
        self.start_button = ttk.Button(
            box,
            text="Set Home & Start Detection / Trapping",
            command=self.start_experiment,
        )
        self.start_button.grid(row=1, column=0, columnspan=2, sticky="ew")
        self.abort_button = ttk.Button(
            box,
            text="Stop Detection / Trapping",
            command=self.abort_experiment,
            state="disabled",
        )
        self.abort_button.grid(row=2, column=0, sticky="ew", pady=(5, 0), padx=(0, 2))
        self.confirm_button = ttk.Button(box, text="Confirm re-home", command=self.confirm_rehome, state="disabled")
        self.confirm_button.grid(row=2, column=1, sticky="ew", pady=(5, 0), padx=(2, 0))
        self.run_status = tk.StringVar(value="Idle")
        ttk.Label(box, textvariable=self.run_status, wraplength=420).grid(
            row=3, column=0, columnspan=2, sticky="w", pady=(6, 0)
        )

    def _build_log(self) -> None:
        frame = ttk.LabelFrame(self.root, text="Event log", padding=5)
        frame.grid(row=2, column=0, sticky="ew", padx=10, pady=(4, 10))
        frame.columnconfigure(0, weight=1)
        self.log = tk.Text(frame, height=9, state="disabled", wrap="word")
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
            self.serial_port = serial.Serial(
                self.port.get(), self.BAUD_RATE, timeout=0.2, write_timeout=0.5)
        except serial.SerialException as exc:
            messagebox.showerror("Connection failed", str(exc))
            return
        self.arduino_ready = False
        self.serial_generation += 1
        while not self.serial_lines.empty():
            try:
                self.serial_lines.get_nowait()
            except queue.Empty:
                break
        self.serial_stop.clear()
        generation = self.serial_generation
        threading.Thread(
            target=self._read_serial, args=(self.serial_port, generation), daemon=True
        ).start()
        self.serial_button.configure(text="Disconnect")
        self.append_log(f"Connected to {self.port.get()} at {self.BAUD_RATE} baud")

    def disconnect_serial(self) -> None:
        self.serial_stop.set()
        self.arduino_ready = False
        self.serial_generation += 1
        while not self.serial_lines.empty():
            try:
                self.serial_lines.get_nowait()
            except queue.Empty:
                break
        port = self.serial_port
        self.serial_port = None
        if port:
            try:
                port.close()
            except serial.SerialException:
                pass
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
            if warn:
                messagebox.showwarning("Not connected", "Connect to the Arduino first.")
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
            elif self.experiment and self.experiment.state in self.CAMERA_REQUIRED_STATES:
                self.abort_experiment("camera disconnected by user")
            self.camera_worker.stop()
            self.camera_button.configure(state="disabled")
            return
        try:
            exposure = int(self.exposure_us.get())
            fps = float(self.camera_fps.get())
            if exposure <= 0 or fps <= 0:
                raise ValueError
        except (ValueError, tk.TclError):
            messagebox.showerror("Invalid camera settings", "Exposure and frame rate must be positive numbers.")
            return
        self.camera_worker = CameraWorker(self.camera_serial.get(), exposure, fps)
        self.camera_stale_timeout = max(
            1.5, 3.0 * exposure / 1_000_000.0 + 0.5, 3.0 / fps + 0.5
        )
        self.camera_connected = False
        self.latest_frame = None
        self.latest_detection = None
        self.latest_frame_number = None
        self.latest_frame_time = 0.0
        self.camera_worker.start()
        self.camera_status.set("Connecting...")
        self.camera_button.configure(text="Disconnect camera")

    def _red_config(self) -> RedMaskConfig:
        return RedMaskConfig(
            hue_width=int(self.hue_width.get()),
            minimum_saturation=int(self.minimum_saturation.get()),
            minimum_value=int(self.minimum_value.get()),
            minimum_area_pixels=int(self.minimum_area.get()),
        )

    def start_experiment(self) -> None:
        if not self.serial_port or not self.serial_port.is_open:
            messagebox.showerror("Arduino required", "Connect the Arduino before starting.")
            return
        if not self.arduino_ready:
            messagebox.showerror(
                "Arduino not ready",
                "Wait for the Arduino READY message after connecting, then start the batch.",
            )
            return
        if (not self.camera_connected or self.latest_frame is None or
                time.monotonic() - self.latest_frame_time > self.camera_stale_timeout):
            messagebox.showerror("Camera required", "Connect the CS165CU and wait for a current frame.")
            return
        try:
            red_config = self._red_config()
            red_config.validate()
            batch = int(self.batch_limit.get())
            config = ExperimentConfig(
                advance_steps=int(self.advance_steps.get()),
                target_traps=batch,
                max_advances=batch,
                stable_seconds=int(self.stable_ms.get()) / 1000.0,
                loss_stable_seconds=int(self.loss_ms.get()) / 1000.0,
                max_hold_seconds=float(self.max_hold_s.get()),
                post_detection_turns=float(self.post_detection_turns.get()),
            )
            config.validate()
            maximum_travel = (
                abs(config.advance_steps) + abs(config.post_detection_steps)
            ) * config.max_advances
            if maximum_travel > 2_000_000_000:
                raise ValueError("Batch travel exceeds the Arduino's signed position range")
            metadata = {
                "schema_version": 1,
                "camera_model": "Thorlabs CS165CU",
                "camera_serial": self.camera_serial.get() or "first detected",
                "exposure_us": int(self.exposure_us.get()),
                "requested_frame_rate_hz": float(self.camera_fps.get()),
                "arduino_port": self.port.get(),
                "forward_speed_steps_s": self.forward_speed.get(),
                "reverse_speed_steps_s": self.reverse_speed.get(),
                "advance_steps": config.advance_steps,
                "batch_limit": batch,
                "stable_ms": self.stable_ms.get(),
                "loss_stable_ms": self.loss_ms.get(),
                "max_hold_s": config.max_hold_seconds,
                "post_detection_turns": config.post_detection_turns,
                "post_detection_steps": config.post_detection_steps,
                "red_mask": red_config.__dict__,
                "position_is_open_loop_estimate": True,
            }
            self.session = SessionLogger(Path(self.output_directory.get()), metadata)
        except (ValueError, OSError, tk.TclError) as exc:
            messagebox.showerror("Cannot start experiment", str(exc))
            return

        self.experiment = ExperimentController(
            config=config,
            move_relative=self._move_relative,
            hold_motor=self._hold_motor,
            stop_motor=lambda: self.send("STOP", warn=False),
            return_home=self._return_home,
            capture_trap=self._capture_trap,
            log_event=self._log_experiment_event,
            request_confirmation=self._request_rehome_confirmation,
        )
        self._last_terminal_state = None
        self.active_red_config = red_config
        self.pending_start = True
        self.arming_deadline = time.monotonic() + 3.0
        self._set_running_controls(True)
        self.append_log(f"Session: {self.session.directory}")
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
        self.hold_deadline = None

    def _hold_motor(self) -> None:
        if not self.send("HOLD", warn=False):
            raise RuntimeError("serial write failed")
        self.move_deadline = None
        self.hold_deadline = time.monotonic() + 2.0

    def _cancel_pending_start(self, reason: str) -> None:
        if not self.pending_start:
            return
        self.pending_start = False
        self.arming_deadline = None
        self.active_red_config = None
        self.send("STOP", warn=False)
        if self.session:
            self.session.log(state="ARMING", event="experiment_aborted", details=reason)
            self.session.close()
            self.append_log(f"Session saved to {self.session.directory}")
            self.session = None
        self.experiment = None
        self.run_status.set(f"ABORTED - {reason}")
        self._set_running_controls(False)

    def _return_home(self) -> None:
        position = self.estimated_position or 0
        speed = self.reverse_speed.get() if position > 0 else self.forward_speed.get()
        self.home_deadline = time.monotonic() + max(10.0, abs(position) / max(1, speed) + 10.0)
        self.move_deadline = None
        self.hold_deadline = None
        if not self.send("RETURN_HOME", warn=False) and self.experiment:
            self.experiment.abort("could not send RETURN_HOME")

    def _capture_trap(self, trap_number: int) -> None:
        if self.session is None or self.latest_frame is None or self.latest_detection is None:
            raise RuntimeError("No current frame is available")
        relative = self.session.capture(trap_number, self.latest_frame, self.latest_detection.mask)
        self.session.log(
            state="VERIFYING", event="image_captured", trap_number=trap_number,
            advance_number=self.experiment.advance_count if self.experiment else 0,
            position_steps=self.estimated_position, frame_number=self.latest_frame_number,
            detection=self.latest_detection, image_path=str(relative),
        )
        self.append_log(f"Captured trap {trap_number}: {relative}")

    def _log_experiment_event(self, event: str, details: str) -> None:
        state = self.experiment.state.name if self.experiment else "STARTING"
        if self.session:
            self.session.log(
                state=state, event=event, details=details,
                trap_number=self.experiment.trap_count if self.experiment else 0,
                advance_number=self.experiment.advance_count if self.experiment else 0,
                position_steps=self.estimated_position, frame_number=self.latest_frame_number,
                detection=self.latest_detection,
            )
        self.append_log(f"{event}: {details}" if details else event)

    def _request_rehome_confirmation(self) -> None:
        self.confirm_button.configure(state="normal")
        self.root.after_idle(self._show_rehome_prompt)

    def _show_rehome_prompt(self) -> None:
        if not self.experiment or self.experiment.state != ExperimentState.WAITING_FOR_CONFIRMATION:
            return
        answer = messagebox.askyesno(
            "Batch complete",
            f"The batch stopped after {self.experiment.advance_count} rotations and "
            f"{self.experiment.trap_count} confirmed traps. Return to the estimated start position now?",
        )
        if answer:
            self.confirm_rehome()

    def confirm_rehome(self) -> None:
        if self.experiment:
            self.experiment.confirm_rehome()
            self.confirm_button.configure(state="disabled")

    def abort_experiment(self, reason: str = "user emergency stop") -> None:
        self.send("STOP", warn=False)
        self.move_deadline = self.hold_deadline = self.home_deadline = None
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
            # STOP remains available even though the dedicated abort is preferred.
            button.configure(state="disabled" if running else "normal")

    def _finish_session_if_terminal(self) -> None:
        if not self.experiment or self.experiment.state not in {ExperimentState.COMPLETE, ExperimentState.ABORTED}:
            return
        if self._last_terminal_state == self.experiment.state:
            return
        self._last_terminal_state = self.experiment.state
        self.run_status.set(self.experiment.state.name)
        if self.session:
            self.session.close()
            self.append_log(f"Session saved to {self.session.directory}")
            self.session = None
        self.active_red_config = None
        self._set_running_controls(False)
        self.confirm_button.configure(state="disabled")

    def _process_serial(self) -> None:
        while True:
            try:
                generation, line = self.serial_lines.get_nowait()
            except queue.Empty:
                break
            if generation != self.serial_generation:
                continue
            self.append_log(line)
            if line.startswith("SERIAL_ERROR"):
                if self.pending_start:
                    self._cancel_pending_start(line)
                elif self.experiment and self.experiment.is_active:
                    self.abort_experiment(line)
                self.disconnect_serial()
                continue
            match = re.search(r"\bposition=(-?\d+)", line)
            if match:
                self.estimated_position = int(match.group(1))
            if line.startswith("READY"):
                if self.pending_start:
                    self._cancel_pending_start("Arduino reset while arming")
                elif self.experiment and self.experiment.is_active:
                    self.abort_experiment("Arduino reset during experiment; home estimate is invalid")
                self.arduino_ready = True
            if line == "OK home set" and self.pending_start:
                if (not self.camera_connected or
                        time.monotonic() - self.latest_frame_time > self.camera_stale_timeout):
                    self._cancel_pending_start("camera was not ready when Arduino arming completed")
                    continue
                self.pending_start = False
                self.arming_deadline = None
                self.estimated_position = 0
                self.experiment.start()
            if line == "OK move complete":
                self.move_deadline = None
            if line == "OK holding":
                self.hold_deadline = None
            if line in {"OK home reached", "OK already home"}:
                self.home_deadline = None
            if line.startswith("ERR") and self.pending_start:
                self._cancel_pending_start(f"Arduino rejected arming command: {line}")
                continue
            if self.experiment:
                self.experiment.on_motor_line(line, time.monotonic())

    def _process_camera(self) -> None:
        worker = self.camera_worker
        if worker is None:
            return
        while True:
            try:
                event, detail = worker.events.get_nowait()
            except queue.Empty:
                break
            if event == "connected":
                self.camera_connected = True
                self.camera_serial.set(detail)
                self.camera_status.set(f"Connected: {detail}")
                self.camera_button.configure(text="Disconnect camera", state="normal")
                self.append_log(f"Camera connected: {detail}")
            elif event == "error":
                self.append_log(f"Camera error: {detail}")
                if self.pending_start:
                    self._cancel_pending_start(f"camera error: {detail}")
                elif self.experiment and self.experiment.state in self.CAMERA_REQUIRED_STATES:
                    self.abort_experiment(f"camera error: {detail}")
                messagebox.showerror("Camera error", detail)
            elif event == "warning":
                self.append_log(f"Camera warning: {detail}")
            elif event == "disconnected":
                self.camera_connected = False
                self.latest_frame = None
                self.latest_detection = None
                self.latest_frame_number = None
                self.latest_frame_time = 0.0
                self.camera_status.set("Camera disconnected")
                self.camera_button.configure(text="Connect camera", state="normal")
                if self.pending_start:
                    self._cancel_pending_start("camera disconnected while arming")
        pending_frames = []
        while True:
            try:
                pending_frames.append(worker.frames.get_nowait())
            except queue.Empty:
                break
        if not pending_frames:
            return
        try:
            red_config = self.active_red_config or self._red_config()
            red_config.validate()
        except (ValueError, tk.TclError) as exc:
            self.detection_status.set(f"Detector setting error: {exc}")
            return

        for frame in pending_frames:
            detection = detect_red(frame.bgr, red_config)
            self.latest_frame = frame.bgr
            self.latest_detection = detection
            self.latest_frame_number = frame.frame_count
            self.latest_frame_time = frame.captured_at
            if self.experiment and self.experiment.is_active:
                self.experiment.on_detection(frame.captured_at, detection.present)

        newest = pending_frames[-1]
        self.detection_status.set(
            f"Detector: {'RED PRESENT' if detection.present else 'clear'} | "
            f"largest blob {detection.largest_area:.0f} px | frame {newest.frame_count}"
        )
        self._show_preview(detection.annotated_bgr)

    def _show_preview(self, bgr) -> None:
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
            elif (not self.camera_connected or
                  now - self.latest_frame_time > self.camera_stale_timeout):
                self._cancel_pending_start("camera stream failed while arming")
            return
        if not self.experiment:
            return
        if self.experiment.state in self.CAMERA_REQUIRED_STATES and (
            not self.camera_connected or now - self.latest_frame_time > self.camera_stale_timeout
        ):
            self.abort_experiment(
                f"camera disconnected or frame stream stalled for more than {self.camera_stale_timeout:.1f} s"
            )
            return
        if (
            self.experiment.state in {
                ExperimentState.ADVANCING,
                ExperimentState.CLEARING_GLARE,
                ExperimentState.REARMING,
            }
            and self.move_deadline is not None
            and now >= self.move_deadline
        ):
            self.abort_experiment("bounded motor move timed out")
            return
        if self.hold_deadline is not None and now >= self.hold_deadline:
            self.abort_experiment("motor HOLD acknowledgement timed out")
            return
        if (
            self.experiment.state == ExperimentState.HOMING
            and self.home_deadline is not None
            and now >= self.home_deadline
        ):
            self.abort_experiment("return-home motion timed out")
            return
        self.experiment.tick(now)
        self.run_status.set(
            f"{self.experiment.state.name} — traps {self.experiment.trap_count}/"
            f"{self.experiment.config.target_traps}, rotations {self.experiment.advance_count}/"
            f"{self.experiment.config.max_advances}, estimated position {self.estimated_position}"
        )
        self.confirm_button.configure(
            state="normal" if self.experiment.state == ExperimentState.WAITING_FOR_CONFIRMATION else "disabled")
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
            except Exception:
                pass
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
