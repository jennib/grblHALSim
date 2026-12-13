"""Desktop controls for the virtual grblHAL controller."""

from datetime import datetime
import json
import math
import re
from time import monotonic
import tkinter as tk
from tkinter import ttk

from machine_view import MachineView
from simulator_session import DATA_DIR, DEFAULT_PORT, ROOT, SimulatorInput, SimulatorSession
from virtual_controller import WORKSPACES


BG = "#10161f"
PANEL = "#17212e"
FIELD = "#101923"
BORDER = "#304154"
TEXT = "#edf4fb"
MUTED = "#a0b1c3"
ACCENT = "#7ce6cd"
ACCENT_HOVER = "#a0f3df"
WARN = "#ffb68e"
FONT = "Segoe UI"
MONO = "Consolas"
SETTINGS = DATA_DIR / "desktop.json"
WINDOW_POSITION = re.compile(r"(?:[+-]-?\d{1,6}){2}")
APP_VERSION = "2026.12.13.2"
INPUT_LABELS = {
    SimulatorInput.PROBE: "Probe",
    SimulatorInput.X_LIMIT: "X limit",
    SimulatorInput.Y_LIMIT: "Y limit",
    SimulatorInput.Z_LIMIT: "Z limit",
    SimulatorInput.ESTOP: "E-stop",
    SimulatorInput.FEED_HOLD: "Feed hold",
    SimulatorInput.CYCLE_START: "Cycle start",
    SimulatorInput.SAFETY_DOOR: "Safety door",
}
LATCHED_INPUTS = (*tuple(control for control in SimulatorInput if control <= SimulatorInput.ESTOP), SimulatorInput.SAFETY_DOOR)
PLATE_CORNERS = {"Bottom left": (1, 1), "Bottom right": (-1, 1),
                 "Top left": (1, -1), "Top right": (-1, -1)}
PLATE_REFERENCES = ("Under tool", "Spoilboard")
PLAYBACK_MIN = 1
PLAYBACK_MAX = 12


def load_settings():
    try:
        settings = json.loads(SETTINGS.read_text(encoding="utf-8"))
        return settings if isinstance(settings, dict) else {}
    except (OSError, ValueError):
        return {}


class SimulatorApp:
    def __init__(self, root):
        self.root = root
        self.session = None
        self.machine_view = None
        self.always_on_top = tk.BooleanVar(master=root, value=False)
        self.peer = None
        self.active_inputs = set()
        self.settings = load_settings()
        self.port = tk.StringVar(value=self.settings.get("port", DEFAULT_PORT))
        rate = self.settings.get("playback_rate", PLAYBACK_MIN)
        if type(rate) is not int or not PLAYBACK_MIN <= rate <= PLAYBACK_MAX:
            rate = PLAYBACK_MIN
        self.playback = tk.IntVar(value=rate)
        self.playback_label = tk.StringVar(value=f"{rate}×")
        self.endpoint = tk.StringVar()
        self.corner = tk.StringVar(value="Bottom left")
        self.plate_xy = tk.StringVar(value="10")
        self.plate_z = tk.StringVar(value="15")
        self.tool_diameter = tk.StringVar(value="6.35")
        reference = self.settings.get("plate_reference")
        self.plate_reference = tk.StringVar(value=reference if reference in PLATE_REFERENCES else PLATE_REFERENCES[0])
        self.spoilboard_z = tk.StringVar(value=self.settings.get("spoilboard_z", "Auto"))
        self.plate_offset = tk.StringVar(value=self.settings.get("plate_offset", 0))
        self.last_limits = -1
        self.next_readout = 0.0
        self.port.trace_add("write", self.update_endpoint)
        self.update_endpoint()

        root.title(f"grblHAL Simulator · {APP_VERSION}")
        root.configure(bg=BG)
        root.protocol("WM_DELETE_WINDOW", self.close)
        layout = self.build_ui()
        self.start()
        root.update_idletasks()
        minimum_width = max(740, layout.winfo_reqwidth())
        minimum_height = max(430, layout.winfo_reqheight())
        root.minsize(minimum_width, minimum_height)
        root.geometry(f"{max(900, minimum_width)}x{max(490, minimum_height)}")
        self.restore_window_position(root, "main_window_position")
        self.poll_timer = root.after(10 if self.session else 100, self.poll)

    @staticmethod
    def label(parent, value="", *, color=TEXT, bg=PANEL, size=11, bold=False, font=FONT, anchor="w",
              **kwargs):
        return tk.Label(parent, text=value, bg=bg, fg=color, anchor=anchor, justify="left",
                        font=(font, size, "bold" if bold else "normal"), **kwargs)

    @staticmethod
    def button(parent, text, command, *, primary=False):
        return tk.Button(
            parent, text=text, command=command, font=(FONT, 10, "bold"),
            background=ACCENT if primary else BORDER, foreground=BG if primary else TEXT,
            activebackground=ACCENT_HOVER if primary else "#455b72",
            activeforeground=BG if primary else TEXT, disabledforeground="#7e93a9",
            relief="flat", bd=0, padx=8, pady=4, cursor="hand2",
            highlightthickness=1, highlightbackground=PANEL, highlightcolor=ACCENT,
        )

    @staticmethod
    def entry(parent, variable, *, width=25):
        return tk.Entry(parent, textvariable=variable, font=(MONO, 11), width=width,
                        bg=FIELD, fg=TEXT, insertbackground=TEXT, relief="flat", bd=3,
                        disabledbackground=FIELD, disabledforeground=MUTED,
                        highlightthickness=1, highlightbackground=BORDER,
                        highlightcolor=ACCENT)

    @staticmethod
    def panel(parent):
        return tk.Frame(parent, bg=PANEL, padx=10, pady=8,
                        highlightthickness=1, highlightbackground=BORDER)

    def build_ui(self):
        layout = tk.Frame(self.root, bg=BG, padx=12, pady=10)
        layout.pack(fill="both", expand=True)
        layout.columnconfigure(0, weight=1)
        layout.rowconfigure(2, weight=1)

        toolbar = self.panel(layout)
        toolbar.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        toolbar.columnconfigure(1, weight=1)
        self.label(toolbar, "grblHAL Simulator", size=16, bold=True).grid(row=0, column=0, sticky="w")
        self.status = self.label(toolbar, size=10, bold=True)
        self.status.grid(row=0, column=1, sticky="w", padx=(10, 8))
        self.label(toolbar, textvariable=self.endpoint, font=MONO, color=ACCENT, size=10,
                   width=15).grid(row=0, column=2, sticky="e")
        self.button(toolbar, "Copy", self.copy_endpoint).grid(row=0, column=3, padx=(3, 10))
        self.label(toolbar, "Port", color=MUTED, size=9).grid(row=0, column=4, padx=(0, 4))
        self.port_entry = self.entry(toolbar, self.port, width=6)
        self.port_entry.grid(row=0, column=5)
        self.port_entry.bind("<Return>", lambda _event: self.toggle())
        self.action = self.button(toolbar, "Start", self.toggle, primary=True)
        self.action.configure(width=5)
        self.action.grid(row=0, column=6, padx=(7, 6))
        self.button(toolbar, "3D View", self.show_machine_view).grid(row=0, column=7, padx=(0, 6))
        self.button(toolbar, "Licenses", self.show_licenses).grid(row=0, column=8)

        playback_row = tk.Frame(toolbar, bg=PANEL)
        playback_row.grid(row=1, column=0, columnspan=9, sticky="ew", pady=(8, 0))
        self.label(playback_row, "Playback speed", bold=True).pack(side="left")
        self.label(playback_row, textvariable=self.playback_label, color=ACCENT,
                   size=14, bold=True, width=4).pack(side="right")
        tk.Checkbutton(playback_row, text="Always on top", variable=self.always_on_top,
                       command=self.update_topmost, bg=PANEL, fg=TEXT,
                       activebackground=PANEL, activeforeground=TEXT,
                       selectcolor=FIELD).pack(side="right", padx=(4, 0))
        tk.Scale(
            playback_row, from_=PLAYBACK_MIN, to=PLAYBACK_MAX, orient="horizontal",
            resolution=1, showvalue=False, variable=self.playback, command=self.update_playback,
            bg=PANEL, troughcolor=FIELD, activebackground=ACCENT, relief="flat", bd=0,
            width=14, sliderlength=24, highlightthickness=1, highlightbackground=PANEL,
            highlightcolor=ACCENT,
        ).pack(side="left", fill="x", expand=True, padx=12)

        self.build_readout(layout)

        body = tk.Frame(layout, bg=BG)
        body.grid(row=2, column=0, sticky="nsew")
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)
        controls = tk.Frame(body, bg=BG)
        controls.grid(row=0, column=0, sticky="new", padx=(0, 8))
        self.build_controls(controls)
        self.build_activity(body)
        return layout

    def build_readout(self, layout):
        panel = self.panel(layout)
        panel.grid(row=1, column=0, sticky="ew", pady=(0, 8))
        self.label(panel, "DRO (mm)", size=11, bold=True).grid(row=0, column=0, sticky="w")
        self.label(panel, "Machine", color=MUTED, size=10).grid(row=1, column=0, sticky="w")
        self.work_label = self.label(panel, "Work", color=MUTED, size=10, width=13)
        self.work_label.grid(row=2, column=0, sticky="w")
        self.coordinates = [[tk.StringVar(value="—") for _ in "XYZ"] for _ in range(2)]
        for column, axis in enumerate("XYZ", 1):
            panel.columnconfigure(column, weight=1, uniform="axis")
            self.label(panel, axis, color=ACCENT, size=10, bold=True).grid(row=0, column=column, sticky="e", padx=10)
            for row, variables in enumerate(self.coordinates, 1):
                value = self.label(panel, textvariable=variables[column - 1], font=MONO, size=16,
                                   bold=row == 2, color=TEXT if row == 2 else MUTED, anchor="e", width=11)
                value.grid(row=row, column=column, sticky="ew", padx=10)

        tk.Frame(panel, bg=BORDER, width=1).grid(row=0, column=4, rowspan=3, sticky="ns", padx=(8, 12))
        self.label(panel, "Limit switches", size=11, bold=True).grid(row=0, column=5, sticky="w")
        lamps = tk.Frame(panel, bg=PANEL)
        lamps.grid(row=1, column=5, sticky="w")
        self.lamps = []
        for axis in "XYZ":
            lamp = tk.Canvas(lamps, width=15, height=16, bg=PANEL, highlightthickness=0)
            lamp.pack(side="left", padx=(0, 2))
            dot = lamp.create_oval(2, 3, 12, 13, fill=FIELD, outline=MUTED)
            self.lamps.append((lamp, dot))
            self.label(lamps, axis, size=11, bold=True).pack(side="left", padx=(0, 9))
        self.limit_summary = self.label(panel, "", color=MUTED, size=9, width=17)
        self.limit_summary.grid(row=2, column=5, sticky="w")

    def build_controls(self, controls):
        inputs = self.panel(controls)
        inputs.pack(fill="x", pady=(0, 8))
        self.label(inputs, "Simulated inputs", size=11, bold=True).pack(anchor="w", pady=(0, 5))
        input_rows = (
            (SimulatorInput.X_LIMIT, SimulatorInput.Y_LIMIT, SimulatorInput.Z_LIMIT, SimulatorInput.PROBE),
            (SimulatorInput.ESTOP, SimulatorInput.FEED_HOLD, SimulatorInput.CYCLE_START, SimulatorInput.SAFETY_DOOR),
        )
        self.input_buttons = {}
        for row in input_rows:
            buttons = tk.Frame(inputs, bg=PANEL)
            buttons.pack(fill="x", pady=(0, 4))
            for column, control in enumerate(row):
                button = self.button(buttons, INPUT_LABELS[control], lambda control=control: self.send_input(control))
                button.grid(row=0, column=column, sticky="ew", padx=(0, 4 if column < len(row) - 1 else 0))
                buttons.columnconfigure(column, weight=1, uniform="buttons")
                self.input_buttons[control] = button

        plate = self.panel(controls)
        plate.pack(fill="x")
        self.label(plate, "XYZ touch plate", size=11, bold=True).grid(row=0, column=0, columnspan=2, sticky="w")
        self.plate_status = self.label(plate, "", color=MUTED, size=9, anchor="e")
        self.plate_status.grid(row=0, column=2, columnspan=2, sticky="e")
        fields = (("Corner", None), ("XY wall", self.plate_xy), ("Z thickness", self.plate_z), ("Tool Ø", self.tool_diameter))
        for column, (label, variable) in enumerate(fields):
            self.label(plate, label, size=9, color=MUTED).grid(row=1, column=column, sticky="w", pady=(5, 1))
            if variable is None:
                field = ttk.Combobox(plate, textvariable=self.corner, values=tuple(PLATE_CORNERS),
                                     state="readonly", width=11)
            else:
                field = self.entry(plate, variable, width=6)
            field.grid(row=2, column=column, sticky="ew", padx=(0, 4 if column < 3 else 0))
            plate.columnconfigure(column, weight=1)
        placement = tk.Frame(plate, bg=PANEL)
        placement.grid(row=3, column=0, columnspan=4, sticky="ew", pady=(5, 0))
        self.label(placement, "Reference", size=9, color=MUTED).grid(row=0, column=0, sticky="w")
        self.label(placement, "Board Z (machine)", size=9, color=MUTED).grid(row=0, column=1, sticky="w")
        self.label(placement, "Above board", size=9, color=MUTED).grid(row=0, column=2, sticky="w")
        reference = ttk.Combobox(placement, textvariable=self.plate_reference, values=PLATE_REFERENCES,
                                 state="readonly", width=11)
        self.spoilboard_entry = self.entry(placement, self.spoilboard_z, width=7)
        self.plate_offset_entry = self.entry(placement, self.plate_offset, width=7)
        for column, field in enumerate((reference, self.spoilboard_entry, self.plate_offset_entry)):
            field.grid(row=1, column=column, sticky="ew", padx=(0, 4 if column < 2 else 0))
            placement.columnconfigure(column, weight=1)
        self.plate_reference.trace_add("write", self.update_plate_reference)
        self.update_plate_reference()

        actions = tk.Frame(plate, bg=PANEL)
        actions.grid(row=4, column=0, columnspan=4, sticky="ew", pady=(7, 0))
        self.label(actions, "Dimensions in mm", size=9, color=MUTED).pack(side="left")
        self.remove_plate_button = self.button(actions, "Remove", self.remove_plate)
        self.remove_plate_button.pack(side="right")
        self.place_plate_button = self.button(actions, "Place plate", self.place_plate)
        self.place_plate_button.pack(side="right", padx=(0, 4))

    def build_activity(self, body):
        activity = self.panel(body)
        activity.grid(row=0, column=1, sticky="nsew")
        activity_header = tk.Frame(activity, bg=PANEL)
        activity_header.pack(fill="x", pady=(0, 5))
        self.label(activity_header, "Activity", size=11, bold=True).pack(side="left")
        self.button(activity_header, "Clear", self.clear_activity).pack(side="right")
        console = tk.Frame(activity, bg=FIELD, highlightbackground=BORDER, highlightthickness=1)
        console.pack(fill="both", expand=True)
        scroll = ttk.Scrollbar(console)
        scroll.pack(side="right", fill="y")
        self.console = tk.Text(console, width=34, height=8, bg=FIELD, fg=TEXT, relief="flat", bd=0,
                               padx=8, pady=6, wrap="word", font=(MONO, 10),
                               state="disabled", yscrollcommand=scroll.set,
                               selectbackground="#375972", selectforeground=TEXT)
        self.console.pack(side="left", fill="both", expand=True)
        self.console.tag_configure("time", foreground=MUTED)
        self.console.tag_configure("error", foreground=WARN)
        scroll.configure(command=self.console.yview)

    def update_endpoint(self, *_args):
        try:
            port = int(self.port.get())
            if 1 <= port <= 65535:
                self.endpoint.set(f"127.0.0.1:{port}")
                return
        except ValueError:
            pass
        self.endpoint.set("Invalid port")

    def copy_endpoint(self):
        endpoint = self.endpoint.get()
        if endpoint.startswith("127."):
            self.root.clipboard_clear()
            self.root.clipboard_append(endpoint)
            self.log(f"Copied {endpoint} to the clipboard.")

    def render_state(self, title, color=MUTED):
        self.status.configure(text=title, fg=color)
        running = self.session is not None
        state = "disabled" if running else "normal"
        self.port_entry.configure(state=state)
        self.action.configure(text="Stop" if running else "Start")
        if not running:
            self.active_inputs.clear()
        self.render_inputs()
        self.render_machine()

    def render_inputs(self):
        enabled = self.session is not None
        for control, button in self.input_buttons.items():
            active = control in self.active_inputs
            on_color = ACCENT if control == SimulatorInput.PROBE else WARN
            button.configure(state="normal" if enabled else "disabled",
                             bg=on_color if active else BORDER, fg=BG if active else TEXT,
                             activebackground=on_color if active else "#455b72",
                             activeforeground=BG if active else TEXT)

    def send_input(self, control):
        if self.session is None:
            return
        active = control not in self.active_inputs
        caption = INPUT_LABELS[control]
        self.session.engine.set_input(control, active)
        if control in LATCHED_INPUTS:
            if active:
                self.active_inputs.add(control)
            else:
                self.active_inputs.discard(control)
            self.render_inputs()
            self.render_machine()
            self.log(f"{caption} {'engaged' if active else 'released'}.")
        else:
            self.log(f"{caption} pressed.")

    def render_machine(self):
        engine = self.session.engine if self.session else None
        if self.machine_view is not None and self.machine_view.winfo_exists():
            self.machine_view.update_scene(engine, self.spoilboard_z.get())
        stopped = engine is not None and engine.motion is None
        placed = engine is not None and engine.plate is not None
        self.place_plate_button.configure(state="normal" if stopped else "disabled")
        self.remove_plate_button.configure(state="normal" if stopped and placed else "disabled")
        self.plate_status.configure(text=f"Top Z {engine.plate.upper[2]:.3f} mm" if placed else "Plate removed",
                                    fg=ACCENT if placed else MUTED)

        if engine:
            workspace = engine.modal.workspace
            offset = engine.work_offset(workspace)
            machine = engine.position
            work = tuple(value - shift for value, shift in zip(machine, offset))
            rows = [tuple(f"{value:.3f}" for value in coordinates) for coordinates in (machine, work)]
            self.work_label.configure(text=f"Work · G{WORKSPACES[workspace]:g}")
            mask = engine.limit_mask()
        else:
            rows = [("—", "—", "—")] * 2
            self.work_label.configure(text="Work")
            mask = None
        for variables, values in zip(self.coordinates, rows):
            for variable, value in zip(variables, values):
                if variable.get() != value:
                    variable.set(value)

        if mask != self.last_limits:
            axes = []
            for index, (lamp, dot) in enumerate(self.lamps):
                active = mask is not None and bool(mask & (1 << index))
                if active:
                    axes.append("XYZ"[index])
                lamp.itemconfigure(dot, fill=WARN if active else FIELD,
                                   outline=WARN if active else MUTED if mask is None else ACCENT)
            summary = f"Triggered: {', '.join(axes)}" if axes else "Stopped" if mask is None else "All clear"
            self.limit_summary.configure(text=summary, fg=WARN if axes else MUTED)
            self.last_limits = mask

    def update_plate_reference(self, *_args):
        state = "normal" if self.plate_reference.get() == "Spoilboard" else "disabled"
        self.spoilboard_entry.configure(state=state)
        self.plate_offset_entry.configure(state=state)

    def place_plate(self):
        engine = self.session.engine
        reference = self.plate_reference.get()
        preferences = {"plate_reference": reference}
        base_z = None
        try:
            xy, z, diameter = (float(field.get()) for field in (self.plate_xy, self.plate_z, self.tool_diameter))
            if not all(0 < value <= 100 for value in (xy, z, diameter)):
                raise ValueError("Use plate dimensions and a tool diameter between 0 and 100 mm.")
            if reference == "Spoilboard":
                board_text = self.spoilboard_z.get().strip() or "Auto"
                try:
                    board_z = engine.bounds()[2][0] if board_text.casefold() == "auto" else float(board_text)
                    offset = float(self.plate_offset.get())
                except ValueError as error:
                    raise ValueError("Enter a machine Z or Auto for the board and a height in mm above it.") from error
                if not math.isfinite(board_z) or not math.isfinite(offset) or offset < 0:
                    raise ValueError("Use a finite board Z and a height of 0 mm or more above it.")
                base_z = board_z + offset
                preferences.update(spoilboard_z=board_text, plate_offset=offset)
            engine.place_plate(PLATE_CORNERS[self.corner.get()], xy, z, diameter, base_z=base_z)
        except ValueError as error:
            self.log(str(error), error=True)
            return
        self.log(f"Placed plate for the {self.corner.get().lower()} corner at machine Z {engine.plate.lower[2]:.3f} mm.")
        self.save_settings(**preferences)
        self.render_machine()

    def remove_plate(self):
        self.session.engine.plate = None
        self.log("Removed touch plate.")
        self.render_machine()

    def log(self, message, error=False):
        follow = self.console.yview()[1] >= 0.999
        self.console.configure(state="normal")
        self.console.insert("end", f"{datetime.now():%H:%M:%S}  ", "time")
        self.console.insert("end", f"{message}\n", "error" if error else "")
        lines = int(self.console.index("end-1c").split(".")[0])
        if lines > 1000:
            self.console.delete("1.0", f"{lines - 999}.0")
        if follow:
            self.console.see("end")
        self.console.configure(state="disabled")

    def clear_activity(self):
        self.console.configure(state="normal")
        self.console.delete("1.0", "end")
        self.console.configure(state="disabled")

    def update_topmost(self):
        self.root.attributes("-topmost", self.always_on_top.get())

    def show_machine_view(self):
        if self.machine_view is None or not self.machine_view.winfo_exists():
            self.machine_view = MachineView(self.root, on_close=self.save_preview_position)
            self.restore_window_position(self.machine_view, "preview_window_position")
            self.render_machine()
        else:
            self.machine_view.deiconify()
        self.machine_view.lift()

    def restore_window_position(self, window, setting):
        position = self.settings.get(setting)
        if isinstance(position, str) and WINDOW_POSITION.fullmatch(position):
            window.geometry(position)

    def save_window_position(self, window, setting):
        if window.state() != "normal":
            return
        position = WINDOW_POSITION.search(window.geometry())
        if position and position.group() != self.settings.get(setting):
            self.save_settings(**{setting: position.group()})

    def save_preview_position(self, window):
        self.save_window_position(window, "preview_window_position")

    def show_licenses(self):
        dialog = tk.Toplevel(self.root, bg=PANEL)
        dialog.title("grblHAL Simulator Licenses")
        dialog.geometry("720x520")
        dialog.transient(self.root)
        text = tk.Text(dialog, wrap="word", bg=FIELD, fg=TEXT, font=(MONO, 10), padx=12, pady=12)
        scroll = ttk.Scrollbar(dialog, command=text.yview)
        scroll.pack(side="right", fill="y")
        text.configure(yscrollcommand=scroll.set)
        text.pack(fill="both", expand=True)
        notices = (ROOT / "LICENSE", *sorted((ROOT / "licenses").glob("*")))
        for notice in notices:
            if notice.is_file():
                text.insert("end", notice.read_text(encoding="utf-8", errors="replace") + "\n\n")
        text.configure(state="disabled")

    def toggle(self):
        if self.session:
            self.stop()
        else:
            self.start()

    def update_playback(self, _value):
        rate = self.playback.get()
        self.playback_label.set(f"{rate}×")
        if self.session:
            self.session.engine.set_playback_rate(rate)
        self.save_settings(playback_rate=rate)

    def start(self):
        try:
            port = int(self.port.get())
            if not 1 <= port <= 65535:
                raise ValueError
        except ValueError:
            self.show_error("Enter a TCP port from 1 to 65535.")
            return

        try:
            self.session = SimulatorSession(port, on_activity=self.log,
                                            playback_rate=self.playback.get(), alarm_on_overtravel=True)
        except OSError as error:
            self.show_error(f"Could not start the simulator. {error}")
            return

        self.peer = None
        self.render_state("Listening", ACCENT)
        self.log(f"Virtual controller listening on TCP port {port}.")
        self.save_settings(port=port)

    def save_settings(self, **updates):
        self.settings.update(updates)
        try:
            SETTINGS.parent.mkdir(parents=True, exist_ok=True)
            SETTINGS.write_text(json.dumps(self.settings), encoding="utf-8")
        except OSError as error:
            self.log(f"Could not save desktop settings. {error}", error=True)

    def show_error(self, message):
        self.render_state("Error", WARN)
        self.log(message, error=True)

    def stop(self):
        self.session.close()
        self.session = self.peer = None
        self.log("Simulator stopped.")
        self.render_state("Stopped")

    def close(self):
        self.root.after_cancel(self.poll_timer)
        self.save_window_position(self.root, "main_window_position")
        if self.machine_view is not None and self.machine_view.winfo_exists():
            self.machine_view.destroy()
        if self.session is not None:
            self.session.close()
        self.root.destroy()

    def update_connection(self):
        try:
            peer = self.session.poll()
        except OSError as error:
            self.stop()
            self.show_error(f"TCP listener failed. {error}")
            return
        if peer == self.peer:
            return
        if self.peer:
            host, port = self.peer
            self.log(f"TCP client disconnected from {host}:{port}.")
        if peer:
            host, port = peer
            self.log(f"TCP client connected from {host}:{port}.")
            self.render_state("Connected", ACCENT)
        else:
            self.render_state("Listening", ACCENT)
        self.peer = peer

    def poll(self):
        if self.session:
            self.update_connection()
            now = monotonic()
            if now >= self.next_readout:
                self.render_machine()
                self.next_readout = now + 0.025
        self.poll_timer = self.root.after(10 if self.session else 100, self.poll)


def main():
    root = tk.Tk()
    SimulatorApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
