"""A three-axis grblHAL-compatible controller for sender workflow testing."""

from collections import deque
from copy import copy
from dataclasses import dataclass, field, replace
from enum import IntEnum
import math
import re
from time import monotonic

from firmware_settings import (GROUPS, HOMING_GROUP_SETTINGS, SETTINGS, STARTUP_LINE_LIMIT,
                               TOOL_TABLE_SIZE, Tool, read_state, write_state)
from gcode import (ARC_PLANES, PARAMETER_ASSIGNMENT, Arc, CommandError, NUMBER, Spline, compile_macro, expand, literal,
                   parameter_key, parameter_value, strip_comments, words)


AXES = "XYZ"
XYZ_MASK = (1 << len(AXES)) - 1
ZERO = (0.0, 0.0, 0.0)
UNSCALED = (1.0, 1.0, 1.0)
WORKSPACES = (54, 55, 56, 57, 58, 59, 59.1, 59.2, 59.3)
PROBE_MODES = (38.2, 38.3, 38.4, 38.5)
CANNED_CYCLES = {73, 81, 82, 83, 85, 86, 89}
SYNCHRONIZED_MODES = {33, 33.1, 76}
LASER_CUT_MODES = {1, 2, 3, 5, 5.1}
PLANNER_MOTION = {0, 1, 2, 3, 5, 5.1, 80}
NON_MODAL_CODES = {4, 10, 28, 28.1, 30, 30.1, 53, 92, 92.1, 92.2, 92.3}
BANNER = "GrblHAL 1.1f ['$' or '$HELP' for help]"
BUILD_INFO = (
    "[VER:1.1f.20261212:Python simulator r6]", f"[OPT:VL,15,128,3,{TOOL_TABLE_SIZE}]",
    "[NEWOPT:ENUMS,RT+,HOME,PROBE,ES,EXPR,TC]", "[FIRMWARE:grblHAL]",
    "[DRIVER:Python simulator]", "[BOARD:Virtual CNC]", "[AXS:3:XYZ]",
)
ALARMS = {1: "Hard limit", 2: "Soft limit", 4: "Probe already in contact",
          5: "Probe did not contact", 6: "Homing reset", 7: "Safety door opened during homing", 8: "Homing pull-off failed",
          9: "Homing switch not found", 10: "Emergency stop", 11: "Homing required"}
ERRORS = {1: "Expected command letter", 2: "Invalid number", 3: "Unsupported system command",
          5: "Homing disabled", 7: "Settings write failed", 9: "Controller locked",
          11: "Line too long", 20: "Unsupported G-code", 45: "Limit or stop input active",
          21: "Modal group conflict", 22: "Feed rate required", 25: "Duplicate word",
          8: "Command requires idle state", 15: "Travel exceeded", 26: "Axis words required", 28: "Value word missing",
          30: "Invalid G53 motion mode", 33: "Invalid motion target", 34: "Invalid arc radius", 35: "Arc offset required",
          36: "Unused word", 38: "Illegal tool table entry", 40: "Tool change pending", 42: "Illegal plane",
          46: "Homing required", 52: "Setting out of range", 54: "Invalid retract position"}
SETTING_COMMAND = re.compile(rf"\$(\d{{1,5}})(?:\s*=\s*({NUMBER}))?\Z")
MOTION_CODES = PLANNER_MOTION | set(PROBE_MODES) | CANNED_CYCLES | SYNCHRONIZED_MODES
MODAL_GROUPS = (MOTION_CODES, {17, 18, 19}, {20, 21}, {40}, {61}, WORKSPACES,
                {90, 91}, {91.1}, {93, 94, 95}, {96, 97}, {7, 8}, {98, 99}, {43, 43.1, 43.2, 49}, {50, 51}, NON_MODAL_CODES)
OVERRIDE_ADJUSTMENTS = (0, 10, -10, 1, -1)
PLANNER_CAPACITY = 15
PLANNED_CODES = PLANNER_MOTION | {17, 18, 19, 20, 21, 40, 53, 61, 90, 91, 91.1, 93, 94, 95, *WORKSPACES}
LEGACY_REALTIME = {ord("?"), ord("!"), ord("~")}
REALTIME = {0x05, 0x18, 0x19, *range(0x80, 0x86), 0x87, 0x88, 0x89, 0x8C,
            *range(0x90, 0xA0), 0xA0, 0xA1, 0xA3}
OVERRIDE_CODES = {48, 49, 50, 51, 53, 56}
AUXILIARY_CODES = set(range(62, 69))
MODAL_STATE_CODES = {70, 71, 72, 73}
AUXILIARY_PORTS = 4
# RS274 parameters are keyed by word, rather than by the position of a word in the command.
MACRO_ARGUMENTS = dict(zip("ABCIJKDEFHQRSTXYZ", (1, 2, 3, 4, 5, 6, 7, 8, 9, 11, 17, 18, 19, 20, 24, 25, 26)))
FLOOD = 1
MIST = 2


class SimulatorInput(IntEnum):
    PROBE = 0
    X_LIMIT = 1
    Y_LIMIT = 2
    Z_LIMIT = 3
    ESTOP = 4
    FEED_HOLD = 5
    CYCLE_START = 6
    SAFETY_DOOR = 7


class PlannerBarrier(Exception):
    """A command needs the current motion to finish before it can execute."""


def offset_point(start, end, fraction):
    return tuple(origin + (target - origin) * fraction for origin, target in zip(start, end))


def box_intersection(start, target, low, high):
    """Return the interval of a segment that intersects a box."""
    entry, leave = 0.0, 1.0
    for origin, end, minimum, maximum in zip(start, target, low, high):
        if end == origin:
            if not minimum <= origin <= maximum:
                return None
            continue
        near, far = sorted(((minimum - origin) / (end - origin), (maximum - origin) / (end - origin)))
        entry, leave = max(entry, near), min(leave, far)
        if entry > leave:
            return None
    return entry, leave


@dataclass(frozen=True)
class TouchPlate:
    lower: tuple
    upper: tuple

    @classmethod
    def at_corner(cls, position, base_z, corner, xy_thickness, z_thickness, tool_diameter):
        x, y = position
        radius = tool_diameter / 2
        x_direction, y_direction = corner
        width = max(40.0, xy_thickness + tool_diameter + 15.0)
        x_face = x - x_direction * (xy_thickness + radius)
        y_face = y - y_direction * (xy_thickness + radius)
        x_low, x_high = sorted((x_face, x_face + x_direction * (width + tool_diameter)))
        y_low, y_high = sorted((y_face, y_face + y_direction * (width + tool_diameter)))
        return cls((x_low, y_low, base_z), (x_high, y_high, base_z + z_thickness))

    def contact(self, start, target):
        interval = box_intersection(start, target, self.lower, self.upper)
        return interval[0] if interval is not None else None

    def release(self, start, target):
        interval = box_intersection(start, target, self.lower, self.upper)
        if interval is not None and self.contact(target, target) is None:
            return interval[1]
        return None


@dataclass
class Modal:
    motion: float = 0
    workspace: int = 0
    metric: bool = True
    absolute: bool = True
    plane: int = 17
    feed: float = 0.0
    inverse_feed: float = 0.0
    feed_per_revolution: float = 0.0
    pitch: float = 0.0
    feed_mode: int = 94
    speed: float = 0.0
    css: bool = False
    css_speed: float = 0.0
    css_limit: float = 0.0
    diameter_mode: bool = False
    spindle: int = 5
    coolant: int = 0
    tool: int = 0
    selected_tool: int = 0
    retract_mode: int = 98
    factors: tuple = UNSCALED
    scale_origin: tuple = ZERO
    feed_override: bool = True
    spindle_override: bool = True
    feed_hold: bool = True
    tool_offset_active: bool = False
    tool_offset: tuple = ZERO
    parking_enabled: bool = True


    @property
    def scale(self):
        return 1.0 if self.metric else 25.4


@dataclass(frozen=True)
class DrillCycle:
    retract: float
    depth: float
    dwell: float
    peck: float
    lateral: tuple


@dataclass(frozen=True)
class MotionPhase:
    target: tuple
    feed: float = math.inf
    dwell: float = 0.0
    spindle_off: bool = False
    spindle_multiplier: float | None = None


@dataclass(frozen=True)
class ParkingLeg:
    target: tuple
    feed: float
    delay: float = 0.0
    powered: bool = False


@dataclass(frozen=True)
class HomingLeg:
    axes: int
    stage: str
    feed: float = 0.0


@dataclass(frozen=True)
class LaserBlock:
    mode: int
    power: float
    programmed_feed: float


@dataclass(frozen=True)
class AuxiliaryOutput:
    analog: bool
    port: int
    value: float


@dataclass
class AuxiliaryWait:
    port: int
    mode: int
    deadline: float
    previous: bool


@dataclass
class MacroFrame:
    body: tuple
    repeats: int
    locals_before: dict
    arguments: dict
    previous_snapshot: tuple | None
    auto_restore: bool = False
    tool_after: int | None = None
    index: int = 0
    branches_taken: set = field(default_factory=set)
    repeat_counts: dict = field(default_factory=dict)
    return_value: float | None = None


@dataclass(frozen=True)
class SpeedProfile:
    entry: float
    peak: float
    exit: float
    acceleration: float
    accelerating: float
    cruising: float
    braking: float

    @classmethod
    def plan(cls, distance, entry, exit, maximum, acceleration):
        peak = min(maximum, math.sqrt(acceleration * distance + (entry**2 + exit**2) / 2))
        rising = max(0.0, (peak - entry) / acceleration)
        falling = max(0.0, (peak - exit) / acceleration)
        cruise_distance = distance - (entry + peak) * rising / 2 - (exit + peak) * falling / 2
        return cls(entry, peak, exit, acceleration, rising, max(0.0, cruise_distance) / peak, falling)

    @property
    def duration(self):
        return self.accelerating + self.cruising + self.braking

    def sample(self, elapsed):
        rising = min(elapsed, self.accelerating)
        cruise = min(elapsed - rising, self.cruising)
        falling = max(0.0, elapsed - rising - cruise)
        speed = self.entry + rising * self.acceleration if elapsed < self.accelerating else self.peak - falling * self.acceleration
        distance = rising * (self.entry + rising * self.acceleration / 2)
        distance += self.peak * cruise + falling * (self.peak - falling * self.acceleration / 2)
        return distance, max(0.0, speed)


@dataclass
class Motion:
    origin: tuple
    target: tuple
    start: float
    duration: float
    peak_feed: float
    kind: str
    event: str = ""
    elapsed: float = 0.0
    path: Arc | Spline | None = None
    path_fraction: float = 1.0
    probe_away: bool = False
    override_kind: str = ""
    rate_limit: float = math.inf
    program_flow: int | None = None
    spindle_off: bool = False
    spindle_multiplier: float | None = None
    profile: SpeedProfile | None = None
    profile_origin: float = 0.0
    length: float = 0.0
    acceleration: float = 0.0
    top_speed: float = 0.0
    outputs: tuple = ()
    last_update: float = 0.0
    line_number: int = 0
    laser: LaserBlock | None = None

    @property
    def feed(self):
        return self.profile.sample(self.elapsed)[1] * 60 if self.profile else self.peak_feed

    def progress(self):
        if self.profile:
            return min(1.0, self.profile_origin + self.profile.sample(self.elapsed)[0] / self.length)
        return self.elapsed / self.duration

    def direction(self, end=False):
        if self.path:
            return self.path.direction(self.path_fraction if end else 0.0)
        return tuple((b - a) / self.length for a, b in zip(self.origin, self.target))

    def set_profile(self, now, progress, entry, exit):
        self.profile_origin = progress
        self.profile = SpeedProfile.plan(self.length * (1 - progress), entry, exit, self.top_speed, self.acceleration)
        self.duration = self.profile.duration
        self.elapsed = 0.0
        self.start = now


class VirtualController:
    def __init__(self, state_path, emit, on_command=None, *, playback_rate=1, alarm_on_overtravel=False):
        self.state_path = state_path
        self.emit = emit
        self.on_command = on_command
        self.playback_rate = playback_rate
        self.alarm_on_overtravel = alarm_on_overtravel
        try:
            self.settings, self.offsets, self.references, self.startup, self.tools = read_state(state_path)
        except (ValueError, KeyError, TypeError) as error:
            raise OSError(f"Could not read controller settings in {state_path.name}. {error}") from error
        self.position = tuple((lo + hi) / 2 for lo, hi in self.bounds())
        self.inputs = set()
        self.digital_inputs = [False] * AUXILIARY_PORTS
        self.analog_inputs = [0.0] * AUXILIARY_PORTS
        self.plate = None
        self.homed_mask = 0
        self.line = bytearray()
        self.line_overflow = False
        self.commands = deque()
        self.startup_commands = deque()
        self.macro_frames = []
        self.planner = deque()
        self.planning = False
        self.home_phases = deque()
        self.home_switch_missing = 0
        self.home_leg = None
        self.home_contacts = {}
        self.home_search_end = {}
        self.motion_phases = deque()
        self.parking_legs = deque()
        self.motion = None
        self.held_at = None
        self.auto_status_interval = 0
        self.next_status = 0.0
        self.check_position = None
        self.reset()

    def reset(self):
        if self.check_position is not None:
            self.offsets, self.references, self.tools = self.check_coordinates
        self.check_position = None
        if self.motion and self.motion.kind == "Home":
            self.homed_mask = 0
        self.cancel_commands()
        self.overrides = [100, 100, 100]
        self.spindle_stopped = False
        self.modal = Modal(parking_enabled=int(self.settings[41]) & 6 != 6)
        self.drill_cycle = None
        self.modal_snapshot = None
        self.modal_macro = None
        self.phase_program_flow = None
        self.sequence_line_number = 0
        self.temporary_offset = ZERO if self.settings[384] else self.references[92]
        self.probe_contacts = deque(maxlen=32)
        self.probe_position = ZERO
        self.probe_workspace = 0
        self.probe_success = False
        self.tool_reference = None
        self.parameters = {}
        self.macro_value = 0.0
        self.macro_value_returned = False
        self.digital_outputs = [False] * AUXILIARY_PORTS
        self.analog_outputs = [0.0] * AUXILIARY_PORTS
        self.input_result = None
        self.alarm = (10 if SimulatorInput.ESTOP in self.inputs else
                      1 if self.hard_limits_enabled and self.limit_mask() else
                      11 if self.homing_required and not self.homed else 0)
        self.start_sender_reports()
        self.optional_stop = False
        self.single_block = False
        if not self.alarm:
            if self.door_open and not int(self.settings[61]) & 1:
                self.start_door_hold(monotonic())
            self.schedule_startup()

    def cancel_commands(self):
        self.macro_block = False
        self.macro_after_motion = None
        while self.macro_frames:
            self.pop_macro()
        self.line.clear()
        self.line_overflow = False
        self.line_ending = 0
        self.stream_program = False
        self.commands.clear()
        self.startup_commands.clear()
        self.startup_block = None
        self.planner.clear()
        self.home_phases.clear()
        self.home_leg = None
        self.home_contacts.clear()
        self.home_search_end.clear()
        self.motion_phases.clear()
        self.phase_program_flow = None
        self.pending_tool = None
        self.suspended_stream = None
        self.tool_change_phase = None
        self.tool_return_position = None
        self.tool_probe_ready = False
        self.waiting_input = None
        self.next_outputs = ()
        self.motion = None
        self.held_at = None
        self.door_active = False
        self.door_stage = ""
        self.door_powered = False
        self.door_suspended_motion = None
        self.parking_origin = self.parking_waypoint = self.parking_destination = None
        self.parking_legs.clear()

    def disconnect(self):
        # A sender session owns the pending input stream, but settings and offsets
        # belong to the controller and are available to the next connection.
        if self.motion and self.motion.kind == "Home":
            self.homed_mask = 0
            self.alarm = 11 if self.homing_required else 0
        if self.check_position is not None:
            self.reset()
        self.cancel_commands()
        self.auto_status_interval = 0
        self.native_auto_reporting = False

    def start_sender_reports(self, now=None):
        self.last_reported_modal = None
        self.configure_auto_report(self.settings[481], monotonic() if now is None else now, native=True)

    def configure_auto_report(self, interval, now, *, native):
        self.native_auto_reporting = native and interval > 0
        self.auto_status_interval = interval / 1000
        self.next_status = now + self.auto_status_interval

    @property
    def homing_enabled(self):
        return bool(int(self.settings[22]) & 1)

    @property
    def homing_required(self):
        return (int(self.settings[22]) & 5) == 5

    @property
    def hard_limits_enabled(self):
        return bool(int(self.settings[21]) & 1)

    @property
    def home_groups(self):
        return tuple(int(self.settings[number]) & XYZ_MASK for number in HOMING_GROUP_SETTINGS)

    @property
    def homed(self):
        axes = 0
        for group in self.home_groups:
            axes |= group
        return axes != 0 and self.homed_mask & axes == axes

    def bounds(self):
        direction = int(self.settings[23])
        force_origin = bool(int(self.settings[22]) & 8)
        return tuple((0.0, self.settings[130 + axis]) if force_origin and direction & (1 << axis)
                     else (-self.settings[130 + axis], 0.0) for axis in range(3))

    def motion_limit_bounds(self):
        if self.hard_limits_enabled:
            return self.bounds()
        if self.alarm_on_overtravel:
            # With simulated crash protection alone, an exact endpoint on the limit is valid.
            return tuple((low - 1e-8, high + 1e-8) for low, high in self.bounds())
        return ()

    def limit_mask(self):
        # Buttons and geometry model contact on correctly wired switches, so
        # changing the saved electrical polarity does not change contact state.
        physical = 0
        for i, (low, high) in enumerate(self.bounds()):
            geometric = self.position[i] <= low or self.position[i] >= high
            if self.home_leg is not None and self.home_switch_missing & (1 << i):
                geometric = False
            if SimulatorInput(i + 1) in self.inputs or geometric:
                physical |= 1 << i
        return physical

    def probe_pin(self):
        return SimulatorInput.PROBE in self.inputs or (
            self.plate is not None and self.plate.contact(self.position, self.position) is not None)

    @property
    def door_open(self):
        return SimulatorInput.SAFETY_DOOR in self.inputs

    def set_input(self, control, active=True):
        now = monotonic()
        self.tick(now)
        if control == SimulatorInput.FEED_HOLD:
            self.realtime(ord("!"), now)
        elif control == SimulatorInput.CYCLE_START:
            self.realtime(ord("~"), now)
        else:
            if active:
                self.inputs.add(control)
            else:
                self.inputs.discard(control)
            if control == SimulatorInput.ESTOP and active:
                self.raise_alarm(10)
            elif control == SimulatorInput.SAFETY_DOOR:
                idle_ignored = int(self.settings[61]) & 1 and self.motion is None and self.held_at is None
                if active and not idle_ignored:
                    self.start_door_hold(now)
            elif control in (SimulatorInput.X_LIMIT, SimulatorInput.Y_LIMIT, SimulatorInput.Z_LIMIT):
                if self.is_homing() and active and self.home_leg.stage in ("seek", "locate"):
                    axis = int(control) - 1
                    if self.home_leg.axes & (1 << axis) and axis not in self.home_contacts:
                        self.move_homing_axes(now)
                elif self.hard_limits_enabled and self.limit_mask() and not self.is_homing():
                    self.raise_alarm(1)
            elif (self.motion and self.motion.kind == "Probe"
                  and self.probe_pin() != self.motion.probe_away):
                self.finish_probe(True, now)

    def set_homing_switch_available(self, axis, available):
        """Enable or suppress the automatic homing contact on one virtual axis."""
        if not isinstance(axis, str) or len(axis) != 1 or axis not in AXES:
            raise ValueError("Homing switch axis must be X, Y, or Z.")
        bit = 1 << AXES.index(axis)
        if available:
            self.home_switch_missing &= ~bit
        else:
            self.home_switch_missing |= bit

    def set_auxiliary_input(self, port, value, *, analog=False):
        port = self.auxiliary_port(port)
        if not math.isfinite(value):
            raise ValueError("Auxiliary input must be finite.")
        if analog:
            self.analog_inputs[port] = float(value)
        else:
            self.digital_inputs[port] = bool(value)
            self.poll_auxiliary_input(monotonic())

    def place_plate(self, corner, xy_thickness, z_thickness, tool_diameter, *, base_z=None):
        if self.motion is not None:
            raise ValueError("Wait for the machine to stop before placing the plate.")
        if base_z is None:
            base_z = self.position[2] - 5.0 - z_thickness
        else:
            low, high = self.bounds()[2]
            if not low < base_z + z_thickness < high:
                raise ValueError(f"The plate top must be within Z travel ({low:g} to {high:g} mm machine Z).")
        self.plate = TouchPlate.at_corner(self.position[:2], base_z, corner, xy_thickness, z_thickness, tool_diameter)
        self.probe_contacts.clear()

    def is_homing(self):
        return self.motion is not None and self.motion.kind == "Home"

    def receive(self, data, now):
        for byte in data:
            if byte in REALTIME or byte in LEGACY_REALTIME and (self.settings[39] or not self.legacy_character_is_text()):
                self.realtime(byte, now)
            elif byte in (10, 13):
                if not self.line and not self.line_overflow and self.line_ending and byte != self.line_ending:
                    self.line_ending = 0
                    continue
                self.line_ending = byte
                self.commands.append(None if self.line_overflow else self.line.decode("ascii"))
                self.line.clear()
                self.line_overflow = False
                self.tick(now)
                self.line_ending = byte
            elif byte in (8, 127):
                if self.line and not self.line_overflow:
                    self.line.pop()
            elif 32 <= byte < 127 or byte == 9:
                if len(self.line) >= 256:
                    self.line_overflow = True
                else:
                    self.line.append(byte)

    def legacy_character_is_text(self):
        line = self.line.lstrip()
        if line.startswith((b"$", b"[")):
            return True
        in_comment = False
        for byte in line:
            if byte == ord(";") and not in_comment:
                return False
            if byte == ord("("):
                in_comment = True
            elif byte == ord(")"):
                in_comment = False
        return in_comment

    def realtime(self, byte, now):
        self.advance(now)
        if byte in (ord("?"), 0x05, 0x80, 0x87):
            if byte in (ord("?"), 0x87) or not self.native_auto_reporting:
                self.emit_status(full=byte == 0x87)
        elif byte == 0x83:
            self.emit(self.modal_report())
        elif byte == 0x84 and not self.alarm and self.check_position is None and self.pending_tool is None:
            self.start_door_hold(now)
        elif byte == 0x88:
            self.optional_stop = not self.optional_stop
        elif byte == 0x89:
            self.single_block = not self.single_block
        elif byte == 0x8C and self.settings[481]:
            interval = 0 if self.native_auto_reporting else self.settings[481]
            self.configure_auto_report(interval, now, native=True)
        elif byte == 0x18:
            homing = self.is_homing()
            self.reset()
            self.emit(BANNER)
            if homing:
                self.raise_alarm(6)
        elif byte == 0x19 and not self.is_homing():
            self.cancel_commands()
            self.modal = Modal(workspace=self.modal.workspace, tool=self.modal.tool, selected_tool=self.modal.tool,
                               tool_offset_active=self.modal.tool_offset_active, tool_offset=self.modal.tool_offset)
            self.drill_cycle = None
            self.spindle_stopped = False
            self.emit("[MSG:Stop]")
        elif byte in (ord("!"), 0x82):
            if (self.held_at is None and self.motion and not self.is_homing() and self.modal.feed_hold
                    and self.motion.spindle_multiplier is None):
                self.held_at = now
        elif byte in (ord("~"), 0x81):
            if self.door_active:
                if not self.door_open and self.door_stage == "parked":
                    self.begin_door_restore(now)
            elif self.door_open:
                return
            elif self.tool_change_phase == "waiting" and self.suspended_stream is not None and self.motion is None:
                mode = self.settings[341]
                if mode == 3:
                    self.begin_tool_sequence(self.toolsetter_approach(), "approach", now)
                elif mode == 2 and not self.tool_probe_ready:
                    self.emit("[MSG:Perform a probe with $TPW first!]")
                else:
                    self.restore_after_tool_change(now)
            elif self.held_at is not None:
                self.resume_held_motion(now)
        elif byte == 0x85:
            self.cancel_jog()
        elif 0x90 <= byte < 0x9E:
            if byte < 0x95:
                self.set_override(0, byte - 0x90, now)
            elif byte < 0x99:
                self.overrides[1] = (100, 50, 25, 5)[byte - 0x95]
                self.update_override_timing(now)
            else:
                self.set_override(2, byte - 0x99, now)
        elif byte == 0x9E and self.held_at is not None and self.modal.spindle != 5:
            self.spindle_stopped = not self.spindle_stopped
        elif byte == 0x9F:
            self.reset()
            self.raise_alarm(10)
        elif byte in (0xA0, 0xA1) and not self.alarm and self.pending_tool is None and not self.is_homing() and not self.door_active:
            if self.motion is None or self.motion.kind != "Jog":
                self.modal.coolant ^= FLOOD if byte == 0xA0 else MIST
        elif byte == 0xA3 and self.tool_change_phase == "waiting" and self.suspended_stream is None:
            self.suspended_stream = (self.commands, self.line, self.line_overflow, self.line_ending)
            self.commands, self.line, self.line_overflow, self.line_ending = deque(), bytearray(), False, 0

    def resume_held_motion(self, now):
        self.held_at = None
        self.rebase_motion_clock(now)
        if self.motion:
            self.apply_auxiliary_outputs(self.motion.outputs)
            self.motion.outputs = ()
        self.spindle_stopped = False

    def cancel_jog(self):
        if self.motion and self.motion.kind == "Jog":
            self.motion = None
            self.held_at = None
        self.commands = deque(line for line in self.commands if line is None or not strip_comments(line).startswith("$J="))
        partial = self.line.lstrip().upper()
        if partial and (b"$J=".startswith(partial) or partial.startswith(b"$J=")):
            self.line.clear()
            self.line_overflow = False

    def start_door_hold(self, now):
        if self.alarm or self.check_position is not None:
            return
        if self.is_homing():
            self.raise_alarm(7)
            return
        if self.door_active:
            if self.door_stage == "restore":
                self.motion = None
                self.parking_legs.clear()
                self.begin_door_retract(now)
            return
        self.door_active = True
        self.held_at = now if self.held_at is None else self.held_at
        self.door_suspended_motion, self.motion = self.motion, None
        if self.door_suspended_motion and self.door_suspended_motion.kind == "Jog":
            self.door_suspended_motion = None
        self.parking_origin = self.position
        axis = int(self.settings[42])
        target = self.settings[58]
        low, high = self.bounds()[axis]
        if (int(self.settings[41]) & 1 and self.modal.parking_enabled and self.settings[32] != 1
                and self.homed_mask & (1 << axis) and low < target < high and self.position[axis] < target):
            coordinates = list(self.position)
            coordinates[axis] = min(target, coordinates[axis] + self.settings[56])
            self.parking_waypoint = tuple(coordinates)
            coordinates[axis] = target
            self.parking_destination = tuple(coordinates)
        self.begin_door_retract(now, powered=True)

    def begin_door_retract(self, now, powered=False):
        self.door_stage = "retract"
        self.door_powered = False
        if self.parking_destination is not None:
            axis = int(self.settings[42])
            if self.position[axis] < self.parking_waypoint[axis]:
                self.parking_legs.append(ParkingLeg(self.parking_waypoint, self.settings[57], powered=powered))
            self.parking_legs.append(ParkingLeg(self.parking_destination, self.settings[59]))
        self.next_parking_leg(now)

    def begin_door_restore(self, now):
        self.door_stage = "restore"
        if self.parking_waypoint is not None:
            self.parking_legs.append(ParkingLeg(self.parking_waypoint, self.settings[59]))
        spindle_delay = self.settings[392] if self.modal.spindle != 5 else 0
        coolant_delay = self.settings[393] if self.modal.coolant and not int(self.settings[61]) & 2 else 0
        if spindle_delay or coolant_delay:
            self.parking_legs.append(ParkingLeg(self.parking_waypoint or self.position, 0,
                                                delay=spindle_delay + coolant_delay, powered=True))
        if self.parking_waypoint is not None:
            self.parking_legs.append(ParkingLeg(self.parking_origin, self.settings[57], powered=True))
        self.next_parking_leg(now)

    def next_parking_leg(self, now):
        while self.parking_legs:
            leg = self.parking_legs.popleft()
            self.door_powered = leg.powered
            if leg.delay:
                self.start_motion(self.position, 0, "Parking", now, duration=leg.delay)
                return
            if leg.target != self.position:
                axis = int(self.settings[42])
                self.start_motion(leg.target, min(leg.feed, self.settings[110 + axis]), "Parking", now,
                                  acceleration=self.settings[120 + axis])
                return
        if self.door_stage == "retract":
            self.door_stage = "parked"
            self.door_powered = False
        else:
            self.door_stage = ""
            self.door_active = self.door_powered = False
            self.motion, self.door_suspended_motion = self.door_suspended_motion, None
            self.parking_origin = self.parking_waypoint = self.parking_destination = None
            self.resume_held_motion(now)

    def complete_tool_change(self):
        saved, line, overflow, ending = self.suspended_stream
        saved.extend(self.commands)
        self.commands = saved
        if line:
            self.line = line + self.line
        self.line_overflow |= overflow
        self.line_ending = ending if not self.line else 0
        self.modal.tool = self.pending_tool
        self.pending_tool = self.suspended_stream = None
        self.tool_change_phase = self.tool_return_position = None
        self.respond()

    def start_tool_change(self, now, work_z):
        self.pending_tool = self.modal.selected_tool
        self.tool_probe_ready = False
        x, y, _ = self.position
        self.tool_return_position = x, y, work_z
        phases = [MotionPhase((x, y, self.home_release(2)))]
        if self.settings[341] == 2:
            phases.extend(self.toolsetter_approach())
        self.begin_tool_sequence(phases, "retract", now)

    def toolsetter_approach(self):
        x, y, z = self.offsets[8]
        return [MotionPhase((x, y, self.home_release(2))), MotionPhase((x, y, z))]

    def begin_tool_sequence(self, phases, stage, now):
        self.tool_change_phase = stage
        self.begin_motion_sequence(phases, now)
        if self.motion is None and self.pending_tool is not None:
            self.finish_tool_sequence(now)

    def finish_tool_sequence(self, now):
        stage = self.tool_change_phase
        if stage == "retract":
            self.tool_change_phase = "waiting"
        elif stage == "approach":
            self.begin_tool_probe("seek", now)
        elif stage == "pull-off":
            self.begin_tool_probe("locate", now)
        elif stage == "manual-clearance":
            self.tool_change_phase = "waiting"
            self.tool_probe_ready = True
            message = ("Press cycle start to continue." if self.settings[341] == 2 else
                       "Remove any touch plate and press cycle start to continue.")
            self.emit(f"[MSG:{message}]")
            self.respond()
        elif stage == "restore":
            self.complete_tool_change()

    def begin_tool_probe(self, stage, now):
        self.tool_change_phase = stage
        offset = min(self.settings[342], 4.0) if stage == "locate" else self.settings[342]
        feed = self.settings[343 if stage == "locate" else 344]
        modal = replace(self.modal, motion=38.2, absolute=False, feed_mode=94, feed=feed)
        try:
            self.begin_gcode_motion(modal, {2: -offset}, {}, (), now, False)
        except CommandError:
            self.raise_alarm(5)

    def finish_tool_probe(self, success, now):
        if not success:
            self.raise_alarm(5)
            return
        stage = self.tool_change_phase
        x, y, z = self.position
        clearance = self.home_release(2)
        if stage == "seek":
            lift = MotionPhase((x, y, min(clearance, z + 2.0)), feed=self.settings[345])
            self.begin_tool_sequence([lift], "pull-off", now)
            return
        if self.tool_reference is None:
            self.tool_reference = z
            self.emit("[MSG:Reference tool length offset established]")
        else:
            self.modal.tool_offset = (*self.modal.tool_offset[:2], z - self.tool_reference)
            self.modal.tool_offset_active = True
        if self.settings[341] == 3:
            self.restore_after_tool_change(now)
        else:
            lift = MotionPhase((x, y, min(clearance, z + 4.0)), feed=self.settings[344])
            self.begin_tool_sequence([lift], "manual-clearance", now)

    def restore_after_tool_change(self, now):
        x, y, work_z = self.tool_return_position
        clearance = self.home_release(2)
        target_z = work_z + self.work_offset(self.modal.workspace)[2]
        phases = [MotionPhase((*self.position[:2], clearance)), MotionPhase((x, y, clearance)),
                  MotionPhase((x, y, target_z))]
        self.begin_tool_sequence(phases, "restore", now)

    def set_override(self, index, adjustment, now):
        if self.motion and self.motion.spindle_multiplier is not None:
            return
        if not (self.modal.feed_override if index == 0 else self.modal.spindle_override):
            return
        value = self.overrides[index] + OVERRIDE_ADJUSTMENTS[adjustment] if adjustment else 100
        self.overrides[index] = max(10, min(200, value))
        self.update_override_timing(now)

    def update_override_timing(self, now):
        self.rebase_motion_clock(now)
        if self.motion and self.motion.kind == "Move" and self.planner:
            self.replan_moves(self.held_at if self.held_at is not None else now)

    def coordinates(self, position):
        scale = 25.4 if self.settings[13] else 1.0
        precision = 4 if self.settings[13] else 3
        return ",".join(f"{(value / scale):.{precision}f}" for value in position)

    def work_offset(self, workspace, tool_offset=None):
        if tool_offset is None:
            tool_offset = self.modal.tool_offset
        return tuple(first + second + third for first, second, third in
                     zip(self.offsets[workspace], self.temporary_offset, tool_offset))

    def spindle_rpm(self, modal):
        if not modal.css:
            return modal.speed
        if not modal.css_speed:
            return 0.0
        radius = abs(self.position[0] - self.work_offset(modal.workspace, modal.tool_offset)[0])
        limit = min(modal.css_limit, self.settings[30])
        return min(limit, modal.css_speed / (math.tau * radius)) if radius else limit

    def laser_output(self):
        """Return the simulated spindle mode and power currently delivered by the laser."""
        modal = self.modal
        if (self.alarm or self.held_at is not None or self.door_active or self.check_position is not None
                or self.pending_tool is not None or self.spindle_stopped):
            return modal.spindle, 0.0
        if self.motion and self.motion.kind != "Dwell":
            block = self.motion.laser
            if block is None:
                return modal.spindle, 0.0
            mode, power = block.mode, block.power
            if mode == 4:
                power *= self.motion.feed * self.motion_override() / block.programmed_feed
        elif modal.motion in LASER_CUT_MODES and modal.spindle == 3:
            mode, power = 3, modal.speed
        else:
            return modal.spindle, 0.0
        if mode == 5 or power <= 0:
            return mode, 0.0
        power *= self.overrides[2] / 100
        return mode, min(self.settings[30], max(self.settings[31], power))

    def expression_parameters(self):
        modal = self.modal
        offset = self.work_offset(modal.workspace)
        work = tuple((value - origin) / modal.scale for value, origin in zip(self.position, offset))
        probe = tuple((value - origin) / modal.scale for value, origin in
                      zip(self.probe_position, self.offsets[self.probe_workspace]))
        parameters = {**self.parameters,
                      "_METRIC": modal.metric, "_IMPERIAL": not modal.metric, "_ABSOLUTE": modal.absolute,
                      "_INCREMENTAL": not modal.absolute, "_TOOL_OFFSET": modal.tool_offset_active,
                      "_PLANE": modal.plane * 10, "_MOTION_MODE": round(modal.motion * 10),
                      "_COORD_SYSTEM": round(WORKSPACES[modal.workspace] * 10), "_FEED": modal.feed,
                      "_RPM": self.spindle_rpm(modal), "_INVERSE_TIME": modal.feed_mode == 93,
                      "_SPINDLE_CSS_MODE": modal.css, "_SPINDLE_RPM_MODE": not modal.css,
                      "_LATHE_DIAMETER_MODE": modal.diameter_mode, "_LATHE_RADIUS_MODE": not modal.diameter_mode,
                      "_UNITS_PER_MINUTE": modal.feed_mode == 94, "_UNITS_PER_REV": modal.feed_mode == 95,
                      "_CURRENT_TOOL": modal.tool,
                      "_SELECTED_TOOL": modal.selected_tool if modal.selected_tool != modal.tool else -1,
                      "_SPINDLE_ON": modal.spindle != 5, "_SPINDLE_CW": modal.spindle != 4,
                      "_MIST": bool(modal.coolant & MIST), "_FLOOD": bool(modal.coolant & FLOOD),
                      "_FEED_OVERRIDE": modal.feed_override, "_SPEED_OVERRIDE": modal.spindle_override,
                      "_FEED_HOLD": modal.feed_hold, "_TOOL_TABLE_SIZE": TOOL_TABLE_SIZE}
        parameters.update({"_CALL_LEVEL": len(self.macro_frames), "_VALUE": self.macro_value,
                           "_VALUE_RETURNED": self.macro_value_returned})
        parameters.update({5070: int(self.probe_success), 5210: int(any(self.temporary_offset)),
                           5399: self.input_result if self.input_result is not None else -2,
                           5220: modal.workspace + 1, 5400: modal.tool, 5410: self.tools.get(modal.tool, Tool()).radius * 2})
        vectors = {5061: probe, 5161: self.references[28], 5181: self.references[30], 5191: modal.factors,
                   5211: self.temporary_offset, 5401: modal.tool_offset, 5420: work}
        vectors.update({5221 + 20 * index: values for index, values in enumerate(self.offsets)})
        for identifier, values in vectors.items():
            for i, value in enumerate(values):
                parameters[identifier + i] = value
        for i, axis in enumerate(AXES):
            parameters[f"_{axis}"] = work[i]
            parameters[f"_ABS_{axis}"] = self.position[i] / modal.scale
        return parameters

    def status(self, full=False):
        mode = "Alarm" if self.alarm else "Hold:0" if self.held_at is not None else "Idle"
        if self.check_position is not None and not self.alarm:
            mode = "Check"
        if self.motion and not self.alarm and self.held_at is None:
            mode = {"Home": "Home", "Jog": "Jog"}.get(self.motion.kind, "Run")
        if self.tool_change_phase == "waiting" and not self.alarm:
            mode = "Tool"
        if self.door_active:
            substate = {"retract": 2, "restore": 3}.get(self.door_stage, int(self.door_open))
            mode = f"Door:{substate}"
        report_mask = int(self.settings[10])
        if mode == "Alarm" and (full or report_mask & 1024):
            mode = f"Alarm:{self.alarm}"
        elif mode == "Run" and report_mask & 2048 and self.motion.kind == "Probe":
            mode = "Run:2"
        limits = self.limit_mask()
        pins = "".join(axis for index, axis in enumerate(AXES) if limits & (1 << index))
        if self.probe_pin():
            pins += "P"
        if SimulatorInput.ESTOP in self.inputs:
            pins += "E"
        if self.door_open:
            pins += "D"
        scale = 25.4 if self.settings[13] else 1.0
        running = self.motion and (self.held_at is None or self.motion.kind == "Parking")
        feed = self.motion.feed * self.motion_override() / scale if running else 0.0
        spindle_active = (self.modal.spindle != 5 and self.pending_tool is None and not self.spindle_stopped
                          and (not self.door_active or self.door_powered)
                          and not (self.motion and self.motion.spindle_off))
        multiplier = self.motion.spindle_multiplier if self.motion else None
        spindle_mode = self.modal.spindle
        speed = self.spindle_rpm(self.modal) * (abs(multiplier) if multiplier is not None else self.overrides[2] / 100) if spindle_active else 0
        if self.modal.css:
            speed = min(speed, self.modal.css_limit, self.settings[30])
        if self.settings[32] == 1:
            spindle_mode, speed = self.laser_output()
            spindle_active = speed > 0
        options = report_mask | 511 if full else report_mask
        work = self.work_offset(self.modal.workspace)
        position = f"MPos:{self.coordinates(self.position)}" if options & 1 else (
            f"WPos:{self.coordinates(tuple(value - offset for value, offset in zip(self.position, work)))}")
        fields = [mode, position, f"WCS:G{WORKSPACES[self.modal.workspace]:g}",
                  f"H:{int(self.homed)},{self.homed_mask}", f"T:{self.modal.tool}"]
        if options & 2:
            active_block = self.motion is not None and self.motion.kind == "Move"
            rx_used = len(self.line) + sum(len(line) + 1 if line is not None else 257 for line in self.commands)
            fields.append(f"Bf:{PLANNER_CAPACITY - len(self.planner) - active_block},{max(0, 128 - rx_used)}")
        if options & 4 and self.motion and self.motion.line_number:
            fields.append(f"Ln:{self.motion.line_number}")
        if options & 8192 and self.motion:
            delta = tuple(end - current for end, current in zip(self.motion.target, self.position))
            fields.append(f"DTG:{self.coordinates(delta)}")
        if options & 8:
            fields.append(f"FS:{feed:.0f},{speed:.0f}")
        if pins and options & 16:
            fields.append(f"Pn:{pins}")
        if options & 32:
            fields.append(f"WCO:{self.coordinates(work)}")
        if options & 64:
            fields.append("Ov:" + ",".join(map(str, self.overrides)))
            coolant_on = not self.door_active or self.door_powered or int(self.settings[61]) & 2
            coolant = self.modal.coolant if self.pending_tool is None and coolant_on else 0
            clockwise = (spindle_mode == 3) != (multiplier is not None and multiplier < 0)
            accessory = ("S" if clockwise else "C") if spindle_active else ""
            accessory += ("F" if coolant & FLOOD else "") + ("M" if coolant & MIST else "")
            if accessory:
                fields.append("A:" + accessory)
        if self.modal.factors != UNSCALED:
            fields.append("Sc:" + "".join(axis for axis, factor in zip(AXES, self.modal.factors) if factor != 1))
        if self.input_result is not None:
            fields.append(f"In:{self.input_result:g}")
        if full:
            fields.append("FW:grblHAL")
            if self.settings[481]:
                fields.append(f"AR:{self.settings[481]:g}" if self.native_auto_reporting else "AR")
            fields.append(f"TLR:{int(self.tool_reference is not None)}")
        if self.settings[32] == 2 and (full or options & 16384):
            fields.append(f"D:{int(self.modal.diameter_mode)}")
        return "<" + "|".join(fields) + ">"

    def emit_status(self, full=False):
        self.emit(self.status(full=full))
        if int(self.settings[10]) & 512:
            modal = self.modal_report()
            if modal != self.last_reported_modal:
                self.last_reported_modal = modal
                self.emit(modal)

    def tick(self, now, *, allow_auto_report=True):
        self.advance(now)
        self.poll_auxiliary_input(now)
        for _ in range(64):
            if self.held_at is not None or self.waiting_input is not None or self.macro_block:
                break
            if self.pending_tool is not None and self.suspended_stream is None:
                break
            macro = self.macro_frames[-1] if self.macro_frames else None
            if self.startup_block is not None and macro is None:
                break
            startup = macro is None and bool(self.startup_commands)
            queue = self.startup_commands if startup else self.commands
            active = self.motion
            if (startup or macro) and active:
                break
            if macro:
                if macro.index >= len(macro.body):
                    self.finish_macro()
                    continue
                instruction = macro.body[macro.index]
                macro.index += 1
                command = instruction.text
            elif not queue:
                break
            else:
                command = queue[0]
            if active and command is not None and strip_comments(command) == "$G":
                self.system_command("$G", now)
                queue.popleft()
                continue
            if active and (self.single_block or self.macro_after_motion or active.kind != "Move"
                           or len(self.planner) >= PLANNER_CAPACITY - 1):
                break
            actual_position = self.position
            if active:
                tail = self.planner[-1] if self.planner else active
                if tail.event or tail.program_flow is not None:
                    break
                self.position = tail.target
                self.planning = True
            try:
                if command is None:
                    raise CommandError(11)
                line = strip_comments(command)
                if active and (line.startswith(("$", "#")) or line == "%"):
                    raise PlannerBarrier
                if startup:
                    self.startup_block = line
                self.macro_block = macro is not None
                if macro and instruction.action:
                    self.run_macro_flow(macro, instruction)
                    self.respond()
                else:
                    self.execute(line, now)
            except PlannerBarrier:
                break
            except CommandError as error:
                self.respond(f"error:{error.code}")
            except OSError:
                self.respond("error:7")
            finally:
                if active:
                    self.position = actual_position
                    self.planning = False
            if not macro and queue:
                queue.popleft()
            if command and self.on_command:
                self.on_command(strip_comments(command))
        if self.auto_status_interval and now >= self.next_status:
            if allow_auto_report and (not self.native_auto_reporting or not self.is_homing() or int(self.settings[10]) & 4096):
                self.emit_status()
            self.next_status = now + self.auto_status_interval

    def respond(self, status="ok"):
        if self.macro_block:
            self.macro_block = False
            if status == "ok":
                return
            while self.macro_frames:
                self.pop_macro()
        if self.startup_block is not None:
            status = f">{self.startup_block}:{status}"
            self.startup_block = None
        self.emit(status)

    def schedule_startup(self):
        self.startup_commands.extend(block for line in self.startup for block in line.split("|") if block)

    def raise_alarm(self, number):
        self.cancel_commands()
        self.alarm = number
        if number in (1, 6, 10):
            self.homed_mask = 0
        self.modal.spindle, self.modal.coolant = 5, 0
        self.spindle_stopped = False
        self.emit(f"ALARM:{number}")

    def set_playback_rate(self, rate):
        now = monotonic()
        self.advance(now)
        self.playback_rate = rate
        self.rebase_motion_clock(now)

    def motion_override(self, motion=None):
        motion = self.motion if motion is None else motion
        if motion.override_kind:
            index = 1 if motion.override_kind == "rapid" else 0
            factor = self.overrides[index] / 100
            if motion.override_kind == "feed_per_revolution":
                factor *= self.overrides[2] / 100
            elif motion.override_kind == "css_feed":
                rpm = min(self.spindle_rpm(self.modal) * self.overrides[2] / 100, self.modal.css_limit, self.settings[30])
                return min(factor * rpm * self.modal.feed_per_revolution, motion.rate_limit) / motion.peak_feed
            # Use the block's programmed rate to keep override changes continuous when replanning.
            return min(factor, motion.rate_limit / motion.peak_feed)
        return 1.0

    def rebase_motion_clock(self, now):
        if self.motion is not None:
            if self.motion.override_kind == "css_feed":
                self.motion.last_update = now
                return
            reference = self.held_at if self.held_at is not None else now
            self.motion.start = reference - self.motion.elapsed / (self.playback_rate * self.motion_override())

    def start_motion(self, target, feed, kind, now, event="", duration=None, acceleration=None,
                     path=None, fraction=1.0, probe_away=False, override_kind="", rate_limit=math.inf,
                     outputs=(), laser=None):
        if self.check_position is not None:
            self.position = target
            return
        length = 0.0
        if duration is None:
            length = path.length * fraction if path else math.dist(self.position, target)
            duration = length / (feed / 60)
        motion = Motion(self.position, target, now, max(1e-9, duration), feed, kind, event,
                        path=path, path_fraction=fraction, probe_away=probe_away,
                        override_kind=override_kind, rate_limit=rate_limit, length=length,
                        acceleration=acceleration or 0.0, top_speed=feed / 60, last_update=now, laser=laser)
        if kind == "Move":
            motion.outputs = (*self.next_outputs, *outputs)
            self.next_outputs = ()
        if motion.acceleration and motion.length:
            motion.set_profile(now, 0.0, 0.0, 0.0)
        if self.planning:
            self.planner.append(motion)
            self.replan_moves(now)
        else:
            self.motion = motion
            self.apply_auxiliary_outputs(motion.outputs)
            motion.outputs = ()

    def junction_speed(self, incoming, outgoing, incoming_rate, outgoing_rate):
        if incoming.event or outgoing.event:
            return 0.0
        first, second = incoming.direction(end=True), outgoing.direction()
        cosine = max(-1.0, min(1.0, sum(a * b for a, b in zip(first, second))))
        sine = math.sqrt((1 + cosine) / 2)
        speed = min(incoming.top_speed * incoming_rate, outgoing.top_speed * outgoing_rate)
        if sine >= 1 - 1e-9:
            return speed
        acceleration = min(incoming.acceleration * incoming_rate**2, outgoing.acceleration * outgoing_rate**2)
        return min(speed, math.sqrt(acceleration * self.settings[11] * sine / (1 - sine)))

    def replan_moves(self, now):
        active = self.motion
        moves = [active, *self.planner]
        if any(move.profile is None for move in moves):
            return
        progress = active.progress()
        if progress >= 1.0:
            return
        # Compare junction speeds in machine time, then convert back to each block's profile time.
        rates = [self.motion_override(move) for move in moves]
        entry = active.profile.sample(active.elapsed)[1] * rates[0]
        speeds = [entry, *(self.junction_speed(a, b, first, second)
                           for a, b, first, second in zip(moves, moves[1:], rates, rates[1:])), 0.0]
        distances = [active.length * (1 - progress), *(move.length for move in self.planner)]
        for index in range(len(moves) - 1, 0, -1):
            reachable = math.sqrt(speeds[index + 1]**2 + 2 * moves[index].acceleration * rates[index]**2 * distances[index])
            speeds[index] = min(speeds[index], reachable)
        # An override can arrive too late to fit a new deceleration into the active block.
        if speeds[0]**2 - speeds[1]**2 > 2 * active.acceleration * rates[0]**2 * distances[0] + 1e-9:
            return
        for index, move in enumerate(moves):
            rate = rates[index]
            reachable = math.sqrt(speeds[index]**2 + 2 * move.acceleration * rate**2 * distances[index])
            speeds[index + 1] = min(speeds[index + 1], reachable)
            exit_speed = speeds[index + 1] / rate
            if index or not math.isclose(move.profile.exit, exit_speed, abs_tol=1e-12):
                move.set_profile(now, 0.0 if index else progress, speeds[index] / rate, exit_speed)

    def advance(self, now):
        motion = self.motion
        if motion is None or self.held_at is not None and motion.kind != "Parking":
            return
        rate = self.playback_rate * self.motion_override()
        if motion.override_kind == "css_feed":
            self.advance_css_feed(motion, now)
        else:
            motion.elapsed = min(motion.duration, max(0.0, (now - motion.start) * rate))
        if motion.elapsed < motion.duration:
            self.update_motion_position(motion)
            return
        self.position = motion.target
        self.motion = None
        if motion.kind == "Home":
            self.finish_homing_move(now)
        elif motion.kind == "Parking":
            self.next_parking_leg(now)
        elif motion.event == "hard limit":
            self.raise_alarm(1)
        elif motion.kind == "Sequence":
            self.next_motion_phase(now)
        elif motion.kind == "Probe":
            self.finish_probe(motion.event == "contact", now, motion.event == "miss allowed", motion.program_flow)
        elif motion.kind == "Move" and motion.program_flow is not None:
            self.finish_program_block(motion.program_flow, now)
            self.respond()
        elif motion.kind == "Move":
            if self.macro_after_motion:
                self.run_modal_macro()
                return
            single_step = self.single_block and not self.macro_frames and self.startup_block is None
            if self.planner:
                elapsed = now - motion.start - motion.duration / rate
                self.motion = self.planner.popleft()
                self.motion.start = now if single_step else now - max(0, elapsed)
                if not single_step:
                    self.apply_auxiliary_outputs(self.motion.outputs)
                    self.motion.outputs = ()
                    self.advance(now)
            if single_step:
                self.held_at = now
        elif motion.kind != "Jog":
            if motion.program_flow is not None:
                self.finish_program_block(motion.program_flow, now)
            self.respond()

    def advance_css_feed(self, motion, now):
        elapsed = max(0.0, now - motion.last_update) * self.playback_rate
        motion.last_update = now
        if not elapsed:
            return
        count = min(512, math.ceil(elapsed / 0.01))
        interval = elapsed / count
        for _ in range(count):
            motion.elapsed = min(motion.duration, motion.elapsed + interval * self.motion_override())
            self.update_motion_position(motion)
            if motion.elapsed >= motion.duration:
                break

    def update_motion_position(self, motion):
        progress = motion.progress()
        self.position = (motion.path.point(progress * motion.path_fraction) if motion.path else
                         offset_point(motion.origin, motion.target, progress))

    def finish_program_block(self, program_flow, now):
        if program_flow in (0, 1, 60):
            if self.check_position is None:
                self.held_at = now
            return
        actions = int(self.settings[60])
        self.modal = replace(self.modal, motion=1, plane=17, absolute=True, feed_mode=94,
                             workspace=0 if actions & 2 else self.modal.workspace, spindle=5, coolant=0,
                             speed=self.spindle_rpm(self.modal), css=False, feed_override=True, spindle_override=True,
                             feed_hold=True, parking_enabled=int(self.settings[41]) & 6 != 6)
        self.modal_macro = None
        self.stream_program = False
        if self.check_position is None:
            if actions & 1:
                self.overrides[:] = (100, 100, 100)
            self.emit("[MSG:Pgm End]")

    def finish_probe(self, success, now, miss_allowed=False, program_flow=None):
        if self.motion is not None:
            program_flow = self.motion.program_flow
        self.motion = None
        self.held_at = None
        self.probe_success = success
        self.probe_position = self.position
        if success:
            self.probe_contacts.append(self.position)
        self.probe_workspace = self.modal.workspace
        if int(self.settings[10]) & 128:
            self.emit(self.probe_report())
        if self.tool_change_phase in ("seek", "locate"):
            self.finish_tool_probe(success, now)
            return
        if success or miss_allowed:
            if self.macro_after_motion:
                self.run_modal_macro()
                return
            if program_flow is not None:
                self.finish_program_block(program_flow, now)
            self.respond()
        else:
            self.raise_alarm(5)

    def probe_report(self):
        return f"[PRB:{self.coordinates(self.probe_position)}:{int(self.probe_success)}]"

    def begin_homing(self, command, now):
        if self.door_open:
            self.start_door_hold(now)
            raise CommandError(13)
        if not self.homing_enabled:
            raise CommandError(5)
        if SimulatorInput.ESTOP in self.inputs:
            raise CommandError(45)
        masks = [mask for mask in self.home_groups if mask]
        self.homing_all = command == "$H"
        if len(command) == 3:
            if not int(self.settings[22]) & 2:
                raise CommandError(5)
            masks = [1 << AXES.index(command[2])]
        self.homing_mask = 0
        for mask in masks:
            self.homing_mask |= mask
        self.homed_mask &= ~self.homing_mask
        if not self.homing_mask:
            self.raise_alarm(9)
            return
        limits = self.bounds()
        if any(mask & (1 << axis) and self.settings[27] >= high - low
               for mask in masks for axis, (low, high) in enumerate(limits)):
            self.raise_alarm(8)
            return
        for mask in masks:
            first_axis = (mask & -mask).bit_length() - 1
            per_axis = int(self.settings[22]) & 512
            seek = self.settings[190 + first_axis if per_axis else 25]
            feed = self.settings[180 + first_axis if per_axis else 24]
            self.home_phases.extend((HomingLeg(mask, "seek", seek), HomingLeg(mask, "debounce"),
                                     HomingLeg(mask, "pull-off", seek)))
            locate = (HomingLeg(mask, "locate", feed), HomingLeg(mask, "debounce"), HomingLeg(mask, "pull-off", seek))
            self.home_phases.extend(locate * int(self.settings[43]))
            self.home_phases.append(HomingLeg(mask, "calibrate"))
        self.alarm = 0
        self.next_home_phase(now)

    def home_release(self, axis):
        low, high = self.bounds()[axis]
        return low + self.settings[27] if int(self.settings[23]) & (1 << axis) else high - self.settings[27]

    def next_home_phase(self, now):
        while self.home_phases:
            leg = self.home_phases.popleft()
            self.home_leg = leg
            axes = [axis for axis in range(3) if leg.axes & (1 << axis)]
            if leg.stage == "calibrate":
                self.position = tuple(self.home_release(axis) if axis in axes else value
                                      for axis, value in enumerate(self.position))
                self.homed_mask |= leg.axes
                continue
            if leg.stage == "debounce":
                self.start_motion(self.position, 0, "Home", now, duration=self.settings[26] / 1000)
            elif leg.stage == "pull-off":
                target = list(self.position)
                for axis in axes:
                    direction = -self.home_direction(axis)
                    target[axis] = self.home_contacts[axis] + direction * self.settings[27]
                    low, high = self.bounds()[axis]
                    if not low < target[axis] < high:
                        self.raise_alarm(8)
                        return
                self.start_motion(tuple(target), leg.feed * math.sqrt(len(axes)), "Home", now)
            else:
                self.home_contacts.clear()
                self.home_search_end = {}
                for axis in axes:
                    direction = self.home_direction(axis)
                    edge = self.bounds()[axis][int(direction > 0)]
                    delta = edge - self.position[axis]
                    if leg.stage == "locate" and abs(delta) > self.settings[27] * 10:
                        edge = self.position[axis] + math.copysign(self.settings[27] * 10, delta)
                    self.home_search_end[axis] = edge
                self.move_homing_axes(now)
            return
        self.home_leg = None
        self.respond()
        if self.homing_all:
            self.schedule_startup()

    def home_direction(self, axis):
        return -1 if int(self.settings[23]) & (1 << axis) else 1

    def homing_contact(self, axis):
        if SimulatorInput(axis + 1) in self.inputs:
            return True
        if self.home_switch_missing & (1 << axis):
            return False
        direction = self.home_direction(axis)
        edge = self.bounds()[axis][int(direction > 0)]
        return abs(edge - self.position[axis]) <= 1e-9

    def move_homing_axes(self, now):
        self.motion = None
        for axis in self.home_search_end:
            if axis not in self.home_contacts and self.homing_contact(axis):
                self.home_contacts[axis] = self.position[axis]
        remaining = {axis: abs(end - self.position[axis]) for axis, end in self.home_search_end.items()
                     if axis not in self.home_contacts}
        if not remaining:
            self.next_home_phase(now)
            return
        distance = min(remaining.values())
        if distance <= 1e-9:
            self.raise_alarm(9)
            return
        target = list(self.position)
        for axis, travel in remaining.items():
            end = self.home_search_end[axis]
            target[axis] = end if travel == distance else target[axis] + math.copysign(distance, end - target[axis])
        self.start_motion(tuple(target), self.home_leg.feed * math.sqrt(len(remaining)), "Home", now)

    def finish_homing_move(self, now):
        leg = self.home_leg
        if leg.stage in ("seek", "locate"):
            self.move_homing_axes(now)
        elif leg.stage == "pull-off" and any(self.homing_contact(axis) for axis in self.home_contacts):
            self.raise_alarm(8)
        else:
            self.next_home_phase(now)

    def execute(self, command, now):
        if not command:
            self.respond()
        elif command == "%":
            self.stream_program = not self.stream_program
            self.respond()
        elif command.startswith("$J="):
            if self.check_position is not None:
                raise CommandError(8)
            self.execute_gcode(command[3:], now, jog=True)
        elif command.startswith("$"):
            self.system_command(command, now)
        elif self.check_position is not None:
            actual_position, self.position = self.position, self.check_position
            try:
                self.execute_gcode(command, now)
            finally:
                self.check_position, self.position = self.position, actual_position
        else:
            self.execute_gcode(command, now)

    def system_command(self, command, now):
        if command in ("$H", "$HX", "$HY", "$HZ"):
            if self.pending_tool is not None:
                raise CommandError(40)
            if self.check_position is not None:
                raise CommandError(8)
            self.begin_homing(command, now)
            return
        if command == "$C":
            if self.check_position is None:
                if self.alarm:
                    raise CommandError(8)
                self.check_position = self.position
                self.check_coordinates = self.offsets, self.references, self.tools
                self.emit("[MSG:Enabled]")
            else:
                self.emit("[MSG:Disabled]")
                self.reset()
                self.emit(BANNER)
        elif command in ("$I", "$I+"):
            self.emit(*BUILD_INFO)
        elif command in ("$$", "$+"):
            self.emit(*(f"${number}={value:g}" for number, value in sorted(self.settings.items())))
        elif command in ("$ES", "$ESH"):
            for number, setting in sorted(SETTINGS.items()):
                self.emit(f"[SETTING:{setting.describe(number)}]" if command == "$ES" else setting.hal_details(number))
        elif command == "$EG":
            self.emit(*(f"[SETTINGGROUP:{number}|{parent}|{name}]"
                        for number, (parent, name) in GROUPS.items()))
        elif command in ("$EA", "$EE"):
            entries, key = (ALARMS, "ALARMCODE") if command == "$EA" else (ERRORS, "ERRORCODE")
            self.emit(*(f"[{key}:{number}||{name}]" for number, name in entries.items()))
        elif command == "$G":
            self.emit(self.modal_report())
        elif command == "$#":
            for index, offset in enumerate(self.offsets):
                self.emit(f"[G{WORKSPACES[index]:g}:{self.coordinates(offset)}]")
            for key, point in (("G28", self.references[28]), ("G30", self.references[30]), ("G92", self.temporary_offset),
                               ("TLO", self.modal.tool_offset)):
                self.emit(f"[{key}:{self.coordinates(point)}]")
            for number, tool in sorted(self.tools.items()):
                radius = self.coordinates((tool.radius,))
                self.emit(f"[T:{number}|{self.coordinates(tool.offset)}|{radius}|6,0,0|]")
            self.emit(self.probe_report())
        elif command.startswith("$#="):
            name = command[3:]
            key = int(name) if name.isdecimal() else name
            try:
                value = literal(parameter_value(key, self.expression_parameters()))
            except KeyError:
                value = "N/A"
            label = str(key).lower()
            self.emit(f"[PARAM:{label}={value}]")
        elif command == "$PINSTATE":
            self.emit("[PINSTATE:]")
        elif command == "$TPW":
            if (self.tool_change_phase != "waiting" or self.suspended_stream is None
                    or self.settings[341] not in (1, 2)):
                raise CommandError(3)
            self.begin_tool_probe("seek", now)
            return
        elif command in ("$", "$HELP"):
            self.emit("[HLP:$$ $# $G $I $J= $C $H $X $EG $ES $RST=$ ~ ! ? Ctrl-X]")
        elif command == "$N":
            self.emit(*(f"$N{index}={line}" for index, line in enumerate(self.startup)))
        elif re.match(r"\$N[01]=", command):
            self.set_startup_line(int(command[2]), command[4:], now)
        elif command == "$X":
            if SimulatorInput.ESTOP in self.inputs or (self.hard_limits_enabled and self.limit_mask()):
                raise CommandError(45)
            if self.alarm == 11 and not int(self.settings[22]) & 64:
                raise CommandError(9)
            self.alarm = 0
            self.emit("[MSG:Caution: Unlocked]")
            if self.door_open and not int(self.settings[61]) & 1:
                self.start_door_hold(now)
        elif command in ("$RST=$", "$RST=#", "$RST=*"):
            if self.check_position is not None:
                raise CommandError(8)
            settings = {n: setting.default for n, setting in SETTINGS.items()} if command != "$RST=#" else self.settings
            offsets = [list(ZERO) for _ in self.offsets] if command != "$RST=$" else self.offsets
            references = dict.fromkeys(self.references, ZERO) if command != "$RST=$" else self.references
            startup = ("", "") if command == "$RST=*" else self.startup
            tools = {} if command == "$RST=*" else self.tools
            write_state(self.state_path, settings, offsets, references, startup, tools)
            self.settings, self.offsets, self.references, self.startup, self.tools = settings, offsets, references, startup, tools
            self.homed_mask = 0
            self.reset()
        elif match := SETTING_COMMAND.fullmatch(command):
            self.setting_command(int(match[1]), match[2], now)
        elif command.startswith("$AUTO="):
            try:
                interval = int(command[6:])
            except ValueError as error:
                raise CommandError(2) from error
            if not 0 <= interval <= 60000:
                raise CommandError(52)
            self.configure_auto_report(max(50, interval) if interval else 0, now, native=False)
        else:
            raise CommandError(3)
        self.respond()

    def set_startup_line(self, index, line, now):
        if self.check_position is not None or self.pending_tool is not None:
            raise CommandError(8)
        line = "".join(line.split())
        if len(line) > STARTUP_LINE_LIMIT:
            raise CommandError(11)
        if line and any(not block for block in line.split("|")):
            raise CommandError(3)
        if line:
            validator = copy(self)
            validator.alarm = 0
            validator.check_position = self.position
            validator.parameters = self.parameters.copy()
            validator.macro_frames = []
            validator.emit = lambda *lines: None
            for block in line.split("|"):
                validator.execute_gcode(block, now)
        startup = list(self.startup)
        startup[index] = line
        write_state(self.state_path, self.settings, self.offsets, self.references, startup, self.tools)
        self.startup = tuple(startup)

    def setting_command(self, number, value, now=None):
        setting = SETTINGS.get(number)
        if setting is None:
            raise CommandError(3)
        if value is None:
            self.emit(f"${number}={self.settings[number]:g}")
            return
        if self.check_position is not None:
            raise CommandError(8)
        if number in (24, 25) and int(self.settings[22]) & 512:
            raise CommandError(53)
        value = float(value)
        if not setting.validate(value) or number == 481 and 0 < value < 100:
            raise CommandError(52)
        if self.settings[number] == value:
            return
        settings = {**self.settings, number: value}
        if number in (24, 25):
            first = 180 if number == 24 else 190
            settings.update(dict.fromkeys(range(first, first + 3), value))
        write_state(self.state_path, settings, self.offsets, self.references, self.startup, self.tools)
        self.settings = settings
        if number == 10:
            self.last_reported_modal = None
        if number == 481 and (self.native_auto_reporting or value == 0):
            self.configure_auto_report(value, monotonic() if now is None else now, native=True)
        if number == 32 and value != 2:
            if self.modal.css:
                self.modal.speed = self.spindle_rpm(self.modal)
            self.modal.css = self.modal.diameter_mode = False
        if number in (22, 23, 130, 131, 132) or number in HOMING_GROUP_SETTINGS:
            self.homed_mask = 0
            if self.alarm in (0, 11):
                self.alarm = 11 if self.homing_required else 0

    def modal_report(self):
        modal = self.modal
        feed = {93: modal.inverse_feed, 94: modal.feed / modal.scale,
                95: modal.feed_per_revolution / modal.scale}[modal.feed_mode]
        coolant = " ".join(code for bit, code in ((MIST, "M7"), (FLOOD, "M8")) if modal.coolant & bit) or "M9"
        lathe = f"G{7 if modal.diameter_mode else 8} G{96 if modal.css else 97} " if self.settings[32] == 2 else ""
        speed = modal.css_speed / (1000 if modal.metric else 304.8) if modal.css else modal.speed
        return (f"[GC:G{modal.motion:g} G{WORKSPACES[modal.workspace]:g} G{modal.plane} "
                f"G{21 if modal.metric else 20} G{90 if modal.absolute else 91} G{modal.feed_mode} "
                f"{lathe}M{modal.spindle} {coolant} T{modal.tool} "
                f"F{feed:g} S{speed:g}]")

    def laser_sync_required(self, g_codes, values):
        if self.settings[32] != 1 or self.modal.spindle == 5 or set(values).intersection(AXES):
            return False
        motion = next((code for code in g_codes if code in MOTION_CODES), self.modal.motion)
        if motion in (2, 3) and set(values).intersection("IJKR"):
            return False
        cutting = motion in LASER_CUT_MODES
        previous_cutting = self.modal.motion in LASER_CUT_MODES
        return ("S" in values and values["S"] != self.modal.speed
                or self.modal.spindle == 3 and cutting != previous_cutting)

    def execute_gcode(self, command, now, jog=False):
        if self.alarm:
            raise CommandError(9)
        parameters = self.expression_parameters() if "#" in command else {}
        if match := PARAMETER_ASSIGNMENT.fullmatch(command):
            key = parameter_key(match)
            number_is_read_only = isinstance(key, int) and not 1 <= key <= 5060
            name_is_read_only = isinstance(key, str) and key.startswith("_") and key in parameters and key not in self.parameters
            if jog or number_is_read_only or name_is_read_only:
                raise CommandError(20)
            value = expand(match[3], parameters)
            if not re.fullmatch(NUMBER, value):
                raise CommandError(2)
            number = float(value)
            if not math.isfinite(number):
                raise CommandError(76)
            self.parameters[key] = number
            self.respond()
            return
        g_codes, m_codes, values = words(expand(command, parameters))
        planning_codes = {62, 63, 64, 65, 67, 68}
        if self.planning and (self.modal.css or not planning_codes.issuperset(m_codes) or not PLANNED_CODES.issuperset(g_codes)
                              or "S" in values and self.modal.feed_mode == 95
                              or self.laser_sync_required(g_codes, values)
                              or self.modal.motion not in PLANNER_MOTION and not PLANNER_MOTION.intersection(g_codes)):
            raise PlannerBarrier
        if set(g_codes).intersection((65, 66, 67)) or 98 in m_codes or 99 in m_codes:
            if jog or self.pending_tool is not None:
                raise CommandError(20)
            self.macro_command(g_codes, m_codes, values)
            return
        if any(letter not in "XYZFSTNLPIJKRQHED" for letter in values):
            raise CommandError(36)
        line_number = values.get("N", 0)
        if line_number != int(line_number) or not 0 <= line_number <= 10_000_000:
            raise CommandError(27)
        if (any(not any(code in group for group in MODAL_GROUPS) for code in g_codes)
                or any(code not in ({0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 30, 60, 61}
                                    | OVERRIDE_CODES | AUXILIARY_CODES | MODAL_STATE_CODES)
                       for code in m_codes)):
            raise CommandError(20)
        if jog and (m_codes or not set(g_codes) <= {20, 21, 53, 90, 91} or not set(values) <= set("XYZF")):
            raise CommandError(20)
        if any(sum(code in group for code in g_codes) > 1 for group in MODAL_GROUPS):
            raise CommandError(21)
        if any(sum(code in group for code in m_codes) > 1
               for group in ({0, 1, 2, 30, 60}, {3, 4, 5}, {6, 61}, {7, 8, 9}, OVERRIDE_CODES,
                             AUXILIARY_CODES, MODAL_STATE_CODES)):
            raise CommandError(21)

        if state_action := MODAL_STATE_CODES.intersection(m_codes):
            if g_codes or len(m_codes) != 1 or set(values) - {"N"}:
                raise CommandError(24)
            self.modal_state_action(int(next(iter(state_action))))
            self.respond()
            return

        io_code = next((int(code) for code in m_codes if code in AUXILIARY_CODES), None)
        output = None
        deferred_outputs = ()
        input_action = None
        if io_code is not None:
            if io_code == 66:
                if g_codes or len(m_codes) != 1 or not set(values).issubset("PELQN"):
                    raise CommandError(24)
                input_action = self.parse_auxiliary_wait(values, now)
            else:
                output = self.parse_auxiliary_output(io_code, values)
                if io_code in (62, 63, 67):
                    deferred_outputs = (output,)
        if "E" in values and 76 not in g_codes and self.modal.motion != 76:
            raise CommandError(36)

        modal = replace(self.modal, feed_mode=94) if jog else replace(self.modal)
        if self.settings[32] == 1 and set(g_codes).intersection(SYNCHRONIZED_MODES | {95}):
            raise CommandError(20)
        if set(g_codes).intersection((7, 8, 76, 96, 97)) and self.settings[32] != 2:
            raise CommandError(20)
        if "D" in values and 96 not in g_codes:
            raise CommandError(36)
        for code in g_codes:
            if code in MOTION_CODES:
                modal.motion = code
            elif code in (20, 21):
                modal.metric = code == 21
            elif code in (90, 91):
                modal.absolute = code == 90
            elif code in WORKSPACES:
                modal.workspace = WORKSPACES.index(code)
            elif code in (17, 18, 19):
                modal.plane = int(code)
            elif code in (93, 94, 95):
                modal.feed_mode = int(code)
            elif code in (98, 99):
                modal.retract_mode = int(code)
            elif code in (7, 8):
                modal.diameter_mode = code == 7
        if 96 in g_codes:
            if "S" not in values:
                raise CommandError(28)
            modal.css_limit = values["D"] if "D" in values else self.settings[30]
            if modal.css_limit <= 0:
                raise CommandError(39)
            modal.css = True
        elif 97 in g_codes:
            modal.speed = self.spindle_rpm(self.modal)
            modal.css = False
        if "F" in values:
            if values["F"] < 0:
                raise CommandError(4)
            if modal.feed_mode == 93:
                modal.inverse_feed = values["F"]
            elif modal.feed_mode == 95:
                modal.feed_per_revolution = values["F"] * modal.scale
            else:
                modal.feed = values["F"] * modal.scale
        if "S" in values:
            if values["S"] < 0:
                raise CommandError(2)
            if modal.css and 50 in g_codes:
                if values["S"] <= 0:
                    raise CommandError(39)
                modal.css_limit = values["S"]
            elif modal.css:
                modal.css_speed = values["S"] * (1000 if modal.metric else 304.8)
            else:
                modal.speed = values["S"]
        if "T" in values:
            modal.selected_tool = self.tool_number(values["T"])
        if 61 in m_codes:
            tool = values.pop("Q", None)
            if tool is None:
                raise CommandError(28)
            modal.tool = modal.selected_tool = self.tool_number(tool)
        if override := OVERRIDE_CODES.intersection(m_codes):
            setting = next(iter(override))
            enabled = values.pop("P", 1)
            if enabled < 0:
                raise CommandError(4)
            if setting in (48, 49):
                modal.feed_override = modal.spindle_override = setting == 48
            elif setting == 50:
                modal.feed_override = enabled != 0
            elif setting == 51:
                modal.spindle_override = enabled != 0
            elif setting == 53:
                modal.feed_hold = enabled != 0
            elif setting == 56 and int(self.settings[41]) & 2:
                modal.parking_enabled = enabled != 0
        for code in m_codes:
            if code in (3, 4, 5):
                modal.spindle = int(code)
            elif code == 7:
                modal.coolant |= MIST
            elif code == 8:
                modal.coolant |= FLOOD
            elif code == 9:
                modal.coolant = 0

        axes = {i: values[axis] * modal.scale for i, axis in enumerate(AXES) if axis in values}
        scaling = {50, 51}.intersection(g_codes)
        if scaling:
            if set(g_codes).intersection(NON_MODAL_CODES | MOTION_CODES | {43, 43.1, 43.2, 49}):
                raise CommandError(24)
            if 51 in scaling:
                factors = {word: values.pop(word) for word in "PIJK" if word in values}
                if not factors or "P" in factors and len(factors) > 1:
                    raise CommandError(28)
                modal.factors = (factors["P"],) * 3 if "P" in factors else tuple(
                    factors.get(word, modal.factors[i]) for i, word in enumerate("IJK"))
                if any(factor == 0 for factor in modal.factors):
                    raise CommandError(39)
                modal.scale_origin = tuple(axes.get(i, self.position[i]) for i in range(3))
            elif axes:
                raise CommandError(36)
            else:
                modal.factors, modal.scale_origin = UNSCALED, ZERO
            axes = {}
        elif not jog and modal.factors != UNSCALED:
            axes = {i: (value - modal.scale_origin[i]) * modal.factors[i] + modal.scale_origin[i]
                    if modal.absolute else value * modal.factors[i] for i, value in axes.items()}
        if modal.diameter_mode and 0 in axes:
            axes[0] /= 2
        standalone = (NON_MODAL_CODES - {53} | {43.1}).intersection(g_codes)
        arc_move = modal.motion in (2, 3) and not standalone
        spline_move = modal.motion in (5, 5.1) and not standalone
        drill_move = modal.motion in CANNED_CYCLES and not standalone and not jog and not scaling
        synchronized = modal.motion in SYNCHRONIZED_MODES and not standalone and not jog and not scaling
        threading = synchronized and modal.motion == 76
        arc_words = set(values).intersection("IJK")
        tool_table_write = 10 in g_codes and values.get("L") in (1, 10, 11)
        if ("L" in values and not (drill_move or threading) and 10 not in g_codes
                or arc_words and not (arc_move or spline_move or synchronized)
                or "R" in values and not (arc_move or drill_move or tool_table_write or threading)
                or "H" in values and not threading and not {43, 43.2}.intersection(g_codes)
                or "Q" in values and not (drill_move or spline_move or threading)
                or "E" in values and not threading
                or "P" in values and not (arc_move or drill_move or spline_move or threading) and not {4, 10}.intersection(g_codes)):
            raise CommandError(36)
        tool_change = 6 in m_codes and modal.selected_tool != modal.tool and self.settings[341] != 4
        automatic_change = tool_change and (self.state_path.parent / "macros" / "tc.macro").is_file()
        if tool_change and (not (self.settings[341] or automatic_change) or standalone or axes or len(m_codes) > 1):
            raise CommandError(20)
        if self.pending_tool is not None and not jog and (
                axes and not standalone or drill_move or arc_words or m_codes or {28, 30}.intersection(g_codes)):
            raise CommandError(40)
        if {43, 43.2}.intersection(g_codes):
            additional = 43.2 in g_codes
            if additional and "H" not in values:
                raise CommandError(28)
            default = modal.selected_tool if "T" in values or tool_change else modal.tool
            number = self.tool_number(values.get("H", default))
            if additional and not number:
                raise CommandError(38)
            offset = self.tools.get(number or default, Tool()).offset
            modal.tool_offset = tuple(a + b for a, b in zip(modal.tool_offset, offset)) if additional else offset
            modal.tool_offset_active = True
        elif 49 in g_codes:
            modal.tool_offset = ZERO
            modal.tool_offset_active = False
        if tool_change:
            if self.door_open and self.check_position is None:
                self.start_door_hold(now)
                raise CommandError(13)
            if self.check_position is not None:
                modal.tool = modal.selected_tool
            elif automatic_change:
                self.load_macro("tc.macro", 1, {}, tool_after=modal.selected_tool)
                self.modal = modal
                return
            else:
                required_axes = (1 << 2) if self.settings[341] == 1 else XYZ_MASK
                if self.homed_mask & required_axes != required_axes:
                    raise CommandError(46)
                work_z = self.position[2] - self.work_offset(modal.workspace)[2]
                self.modal = modal
                self.start_tool_change(now, work_z)
                return
        moved = False
        previous_motion = self.motion
        queued_before = len(self.planner)
        if 10 in g_codes:
            if tool_table_write:
                self.set_tool(modal, axes, values)
            else:
                self.set_workspace(modal, axes, values)
        elif reference := next((int(code) for code in g_codes if code in (28, 28.1, 30, 30.1)), None):
            if reference in g_codes:
                self.go_to_reference(reference, modal, axes, now)
                if self.alarm:
                    return
                modal.factors, modal.scale_origin = UNSCALED, ZERO
            else:
                if axes:
                    raise CommandError(36)
                references = {**self.references, reference: self.position}
                if self.check_position is None:
                    write_state(self.state_path, self.settings, self.offsets, references, self.startup, self.tools)
                self.references = references
        elif 92 in g_codes:
            if not axes:
                raise CommandError(26)
            offset = tuple(
                self.position[i] - self.offsets[modal.workspace][i] - axes[i] - modal.tool_offset[i]
                if i in axes else self.temporary_offset[i] for i in range(3))
            self.save_g92(offset)
            self.temporary_offset = offset
        elif 92.1 in g_codes or 92.2 in g_codes:
            if axes:
                raise CommandError(36)
            if 92.1 in g_codes:
                self.save_g92(ZERO)
            self.temporary_offset = ZERO
        elif 92.3 in g_codes:
            if axes:
                raise CommandError(36)
            self.temporary_offset = ZERO if self.settings[384] else self.references[92]
        elif 43.1 in g_codes:
            if set(axes) != {2}:
                raise CommandError(37)
            modal.tool_offset = (*modal.tool_offset[:2], axes[2])
            modal.tool_offset_active = True
            if self.pending_tool is not None:
                self.tool_probe_ready = True
        elif 4 in g_codes:
            if "P" not in values or values["P"] < 0 or axes:
                raise CommandError(36)
            self.start_motion(self.position, 0, "Dwell", now, duration=values["P"])
        elif drill_move and (axes or modal.motion in g_codes or set(values).intersection("LRPQ")):
            moved = True
            self.begin_drill_cycle(modal, axes, values, now, 53 in g_codes)
            if self.alarm:
                return
        elif (jog or axes or any(code in PROBE_MODES or code in SYNCHRONIZED_MODES for code in g_codes) or (arc_move or spline_move)
              and (arc_words or modal.motion in g_codes or set(values).intersection("RPQ"))):
            moved = not jog
            if self.begin_gcode_motion(modal, axes, values, g_codes, now, jog, deferred_outputs):
                deferred_outputs = ()
            if self.alarm:
                return
        if len(self.planner) > queued_before:
            self.planner[-1].line_number = int(line_number)
        elif self.motion is not None and self.motion is not previous_motion:
            self.motion.line_number = int(line_number)
            if self.motion.kind == "Sequence":
                self.sequence_line_number = int(line_number)
        if not jog:
            self.modal = modal
            if override and self.check_position is None:
                if not modal.feed_override:
                    self.overrides[0] = 100
                if not modal.spindle_override:
                    self.overrides[2] = 100
            if modal.motion not in CANNED_CYCLES:
                self.drill_cycle = None
        if self.check_position is None:
            if input_action is not None:
                if isinstance(input_action, AuxiliaryWait):
                    self.waiting_input = input_action
                    return
                self.input_result = input_action
            if deferred_outputs:
                output = deferred_outputs[0]
                self.next_outputs = tuple(previous for previous in self.next_outputs
                                          if (previous.analog, previous.port) != (output.analog, output.port)) + deferred_outputs
            elif output is not None and io_code in (64, 65, 68):
                self.apply_auxiliary_outputs((output,))
        if moved and self.modal_macro and not m_codes and not self.macro_frames:
            self.macro_after_motion = self.modal_macro
            if self.motion is None:
                self.run_modal_macro()
            return
        flow_codes = (0, 1, 2, 30, 60) if self.optional_stop else (0, 2, 30, 60)
        program_flow = next((code for code in m_codes if code in flow_codes), None)
        if (program_flow is None and self.single_block and not jog and self.pending_tool is None and not self.macro_frames
                and self.check_position is None and self.startup_block is None):
            program_flow = 0
        if program_flow is not None:
            if self.motion is not None:
                if self.motion.kind == "Sequence":
                    self.phase_program_flow = int(program_flow)
                else:
                    self.motion.program_flow = int(program_flow)
                return
            self.finish_program_block(program_flow, now)
        # Synchronizing commands acknowledge after completing their action.
        if jog or self.motion is None or self.motion.kind == "Move":
            self.respond()

    def set_workspace(self, modal, axes, values):
        index = values.get("P", 0)
        if index != int(index) or not 0 <= index <= len(WORKSPACES) or values.get("L") not in (2, 20) or not axes:
            raise CommandError(39)
        workspace = int(index) - 1 if index else modal.workspace
        new_offset = self.offsets[workspace].copy()
        for axis, value in axes.items():
            if values["L"] == 20:
                value = self.position[axis] - self.temporary_offset[axis] - modal.tool_offset[axis] - value
            new_offset[axis] = value
        offsets = self.offsets.copy()
        offsets[workspace] = new_offset
        if self.check_position is None:
            write_state(self.state_path, self.settings, offsets, self.references, self.startup, self.tools)
        self.offsets = offsets

    @staticmethod
    def auxiliary_port(value):
        if value != int(value) or not 0 <= value < AUXILIARY_PORTS:
            raise CommandError(58)
        return int(value)

    def modal_state_action(self, action):
        if action in (70, 73):
            self.modal_snapshot = (replace(self.modal), tuple(self.overrides), self.drill_cycle)
            if self.macro_frames:
                self.macro_frames[-1].auto_restore = action == 73
        elif action == 71:
            self.modal_snapshot = None
        elif self.modal_snapshot is not None:
            saved, overrides, drill = self.modal_snapshot
            self.modal = replace(saved, tool=self.modal.tool, selected_tool=self.modal.selected_tool)
            self.drill_cycle = drill
            if self.check_position is None:
                self.overrides = list(overrides)

    def macro_command(self, g_codes, m_codes, values):
        if m_codes == [99] and not g_codes and not set(values) - {"N"}:
            if not self.macro_frames:
                raise CommandError(80)
            frame = self.macro_frames[-1]
            frame.index = len(frame.body)
            self.macro_block = False
            return
        if g_codes == [67] and not m_codes and not set(values) - {"N"}:
            self.modal_macro = None
            self.respond()
            return
        arguments = g_codes in ([65], [66]) and not m_codes
        if not arguments and (g_codes or m_codes != [98]):
            raise CommandError(24)
        if "P" not in values:
            raise CommandError(28)
        identifier = values.pop("P")
        repeats = values.pop("L", 1)
        values.pop("N", None)
        if identifier != int(identifier) or not 1 <= identifier <= 65535 or repeats != int(repeats) or not 1 <= repeats <= 1000:
            raise CommandError(39)
        if set(values) - (MACRO_ARGUMENTS.keys() if arguments else set()):
            raise CommandError(36)
        arguments_by_number = {MACRO_ARGUMENTS[word]: value for word, value in values.items()}
        if g_codes == [65] and identifier in (1, 2, 3):
            self.execute_builtin_macro(int(identifier), values)
            self.respond()
            return
        if identifier < 100:
            raise CommandError(39)
        if g_codes == [66]:
            self.modal_macro = (self.read_macro(f"P{int(identifier)}.macro"), int(repeats), arguments_by_number)
            self.respond()
        else:
            self.load_macro(f"P{int(identifier)}.macro", int(repeats), arguments_by_number)

    def execute_builtin_macro(self, number, values):
        result = None
        if number == 1:
            if "Q" not in values:
                raise CommandError(28)
            setting = values["Q"]
            if setting not in self.settings:
                raise CommandError(39)
            if "S" in values and self.check_position is None:
                self.setting_command(int(setting), str(values["S"]))
            result = self.settings[int(setting)]
        elif number == 2:
            if not {"Q", "R"}.issubset(values):
                raise CommandError(28)
            tool = self.tool_number(values["Q"])
            axis = values["R"]
            if axis not in (0, 1, 2):
                raise CommandError(38)
            result = self.tools.get(tool, Tool()).offset[int(axis)]
        else:
            if "I" not in values:
                raise CommandError(28)
            index = values["I"]
            if index != int(index):
                raise CommandError(23)
            index = int(index)
            if "Q" in values:
                if not 1 <= index <= 5060:
                    raise CommandError(39)
                self.parameters[index] = values["Q"]
            else:
                try:
                    result = parameter_value(index, self.expression_parameters())
                except KeyError as error:
                    raise CommandError(39) from error
        self.macro_value_returned = result is not None
        self.macro_value = result if result is not None else 0.0

    def run_modal_macro(self):
        invocation = self.macro_after_motion
        self.macro_after_motion = None
        self.push_macro(*invocation)

    @staticmethod
    def macro_local(key):
        return key <= 30 if isinstance(key, int) else not key.startswith("_")

    def load_macro(self, file, repeats, arguments, *, tool_after=None):
        self.push_macro(self.read_macro(file), repeats, arguments, tool_after=tool_after)

    def read_macro(self, file):
        root = (self.state_path.parent / "macros").resolve()
        path = (root / file).resolve()
        if not path.is_relative_to(root):
            raise CommandError(84)
        try:
            with path.open("rb") as stream:
                content = stream.read(65537)
            if len(content) > 65536:
                raise CommandError(11)
            body = tuple(line for line in content.decode("ascii").splitlines() if line.strip() not in ("", "%"))
        except OSError as error:
            raise CommandError(84) from error
        except UnicodeDecodeError as error:
            raise CommandError(61) from error
        if any(len(line) > 256 for line in body):
            raise CommandError(11)
        return compile_macro(body)

    def push_macro(self, program, repeats, arguments, *, tool_after=None):
        if len(self.macro_frames) >= 8:
            raise CommandError(82)
        local_values = {key: value for key, value in self.parameters.items() if self.macro_local(key)}
        self.parameters = {key: value for key, value in self.parameters.items() if not self.macro_local(key)}
        self.parameters.update(arguments)
        self.macro_frames.append(MacroFrame(program, repeats, local_values, arguments, self.modal_snapshot,
                                            tool_after=tool_after))
        self.modal_snapshot = None
        self.macro_block = False
        self.macro_value, self.macro_value_returned = 0.0, False

    def finish_macro(self):
        frame = self.macro_frames[-1]
        if frame.repeats > 1:
            if frame.auto_restore:
                self.modal_state_action(72)
            self.modal_snapshot = None
            frame.auto_restore = False
            frame.repeats -= 1
            frame.index = 0
            frame.branches_taken.clear()
            frame.repeat_counts.clear()
            frame.return_value = None
            self.parameters = {key: value for key, value in self.parameters.items() if not self.macro_local(key)}
            self.parameters.update(frame.arguments)
            return
        self.pop_macro()
        self.macro_value_returned = frame.return_value is not None
        self.macro_value = frame.return_value if frame.return_value is not None else 0.0
        if frame.tool_after is not None:
            self.modal.tool = self.modal.selected_tool = frame.tool_after
        if not self.macro_frames:
            self.respond()

    def pop_macro(self):
        frame = self.macro_frames.pop()
        if frame.auto_restore:
            self.modal_state_action(72)
        self.modal_snapshot = frame.previous_snapshot
        self.parameters = {key: value for key, value in self.parameters.items() if not self.macro_local(key)}
        self.parameters.update(frame.locals_before)

    def run_macro_flow(self, frame, instruction):
        action = instruction.action
        start = instruction.start
        if action in ("ELSE", "ELSEIF") and start in frame.branches_taken:
            frame.branches_taken.discard(start)
            frame.index = instruction.end
            return
        value = None
        if instruction.argument:
            expanded = expand(instruction.argument, self.expression_parameters())
            if not re.fullmatch(NUMBER, expanded):
                raise CommandError(81)
            value = float(expanded)
        if action in ("IF", "ELSEIF", "ELSE"):
            if action == "IF":
                frame.branches_taken.discard(start)
            if value or action == "ELSE":
                frame.branches_taken.add(start)
            else:
                frame.index = instruction.jump
        elif action == "ENDIF":
            frame.branches_taken.discard(start)
        elif action == "WHILE" and not value:
            frame.index = instruction.jump
        elif action == "ENDWHILE":
            frame.index = instruction.jump
        elif action == "REPEAT":
            if value != int(value) or value < 0:
                raise CommandError(39)
            if value:
                frame.repeat_counts[start] = int(value)
            else:
                frame.index = instruction.jump
        elif action == "ENDREPEAT":
            remaining = frame.repeat_counts[start] - 1
            if remaining:
                frame.repeat_counts[start] = remaining
                frame.index = start + 1
            else:
                del frame.repeat_counts[start]
        elif action in ("BREAK", "CONTINUE"):
            if action == "BREAK":
                frame.repeat_counts.pop(start, None)
            frame.index = instruction.jump
        elif action in ("RETURN", "ENDSUB"):
            frame.return_value = value
            frame.index = len(frame.body)

    def parse_auxiliary_output(self, code, values):
        analog = code in (67, 68)
        key = "E" if analog else "P"
        if key not in values or analog and "Q" not in values:
            raise CommandError(28)
        port = self.auxiliary_port(values.pop(key))
        value = values.pop("Q") if analog else code in (62, 64)
        return AuxiliaryOutput(analog, port, value)

    def parse_auxiliary_wait(self, values, now):
        ports = {"P", "E"}.intersection(values)
        if len(ports) != 1:
            raise CommandError(28 if not ports else 48)
        key = ports.pop()
        port = self.auxiliary_port(values.pop(key))
        mode = values.pop("L", 0)
        seconds = values.pop("Q", 0)
        if mode not in (0, 1, 2, 3, 4) or mode and (seconds <= 0 or key == "E"):
            raise CommandError(39)
        if mode == 0:
            return self.analog_inputs[port] if key == "E" else int(self.digital_inputs[port])
        value = self.digital_inputs[port]
        if mode == 3 and value or mode == 4 and not value:
            return int(value)
        return AuxiliaryWait(port, int(mode), now + seconds, value)

    def poll_auxiliary_input(self, now):
        wait = self.waiting_input
        if wait is None:
            return
        value = self.digital_inputs[wait.port]
        match = ((value and not wait.previous, not value and wait.previous, value, not value)[wait.mode - 1])
        wait.previous = value
        if match or now >= wait.deadline:
            self.waiting_input = None
            self.input_result = int(value) if match else -1
            self.respond()

    def apply_auxiliary_outputs(self, outputs):
        for output in outputs:
            ports = self.analog_outputs if output.analog else self.digital_outputs
            ports[output.port] = output.value

    @staticmethod
    def tool_number(value):
        if value != int(value):
            raise CommandError(23)
        if not 0 <= value <= TOOL_TABLE_SIZE:
            raise CommandError(38)
        return int(value)

    def set_tool(self, modal, axes, values):
        if not axes and "R" not in values:
            raise CommandError(26)
        if "P" not in values:
            raise CommandError(28)
        number = self.tool_number(values["P"]) or modal.tool
        if not number:
            raise CommandError(38)
        entry = self.tools.get(number, Tool())
        mode = values["L"]
        radius = values["R"] * modal.scale if "R" in values else entry.radius
        if radius < 0:
            raise CommandError(4)
        if mode == 1:
            offset = tuple(axes.get(i, value) for i, value in enumerate(entry.offset))
        else:
            base = (tuple(position - work - shift for position, work, shift in
                          zip(self.position, self.offsets[modal.workspace], self.temporary_offset))
                    if mode == 10 else self.offsets[8])
            offset = tuple(base[i] - axes[i] if i in axes else modal.tool_offset[i] for i in range(3))
        tools = {**self.tools, number: Tool(offset, radius)}
        if self.check_position is None:
            write_state(self.state_path, self.settings, self.offsets, self.references, self.startup, tools)
        self.tools = tools

    def save_g92(self, offset):
        if self.settings[384]:
            return
        references = {**self.references, 92: offset}
        if self.check_position is None:
            write_state(self.state_path, self.settings, self.offsets, references, self.startup, self.tools)
        self.references = references

    def go_to_reference(self, reference, modal, axes, now):
        phases = []
        target = list(self.position)
        if axes:
            offset = self.work_offset(modal.workspace, modal.tool_offset) if modal.absolute else self.position
            for axis, value in axes.items():
                target[axis] = value + offset[axis]
            phases.append(MotionPhase(tuple(target)))
        for axis in axes or range(3):
            target[axis] = self.references[reference][axis]
        phases.append(MotionPhase(tuple(target)))
        self.begin_motion_sequence(phases, now)

    def begin_drill_cycle(self, modal, axes, values, now, machine_coordinates):
        if machine_coordinates or modal.feed_mode != 94 or modal.feed <= 0:
            raise CommandError(22)
        a, b, axial = ARC_PLANES[modal.plane]
        previous = self.drill_cycle if (modal.motion, modal.plane) == (self.modal.motion, self.modal.plane) else None
        current = self.position[axial]
        offset = self.work_offset(modal.workspace, modal.tool_offset)
        pecking = modal.motion in (73, 83)
        dwelling = modal.motion in (82, 86, 89)
        required = {"R", AXES[axial]} | ({"Q"} if pecking else set()) | ({"P"} if dwelling else set())
        if previous is None and not required.issubset(values):
            raise CommandError(28)
        if ("P" in values and not dwelling) or ("Q" in values and not pecking):
            raise CommandError(36)
        repeats = values.get("L", 1)
        if not 1 <= repeats <= 10000 or repeats != int(repeats):
            raise CommandError(39)
        retract = (values["R"] * modal.scale + (offset[axial] if modal.absolute else current)
                   if "R" in values else previous.retract)
        depth = (axes[axial] + (offset[axial] if modal.absolute else retract)
                 if axial in axes else previous.depth)
        dwell = values.get("P", previous.dwell if previous else 0.0) if dwelling else 0.25 if pecking else 0.0
        peck = (values["Q"] * modal.scale if "Q" in values else previous.peck) if pecking else retract - depth
        if depth > retract:
            raise CommandError(54)
        if dwell < 0 or pecking and peck <= 0:
            raise CommandError(4)
        count = math.ceil((retract - depth) / peck) if peck else 0
        if repeats * max(1, count) > 16384:
            raise CommandError(39)
        lateral = tuple(axes.get(axis, previous.lateral[i] if previous and not modal.absolute else 0)
                        for i, axis in enumerate((a, b)))
        cycle = DrillCycle(retract, depth, dwell, peck, lateral)
        clearance = max(current, retract)
        return_height = retract if modal.retract_mode == 99 else clearance
        point = list(self.position)
        phases = []
        point[axial] = clearance
        phases.append(MotionPhase(tuple(point)))
        if modal.absolute:
            for axis in (a, b):
                if axis in axes:
                    point[axis] = axes[axis] + offset[axis]
        for _ in range(int(repeats)):
            if not modal.absolute:
                point[a] += lateral[0]
                point[b] += lateral[1]
            phases.append(MotionPhase(tuple(point)))
            point[axial] = retract
            phases.append(MotionPhase(tuple(point)))
            for step in range(1, count + 1):
                cut = depth if step == count else retract - step * peck
                point[axial] = cut
                phases.append(MotionPhase(tuple(point), modal.feed))
                if dwell:
                    phases.append(MotionPhase(tuple(point), dwell=dwell))
                point[axial] = (min(retract, cut + self.settings[28])
                                if modal.motion == 73 and step != count else return_height)
                phases.append(MotionPhase(tuple(point), math.inf if modal.motion not in (85, 89) else modal.feed,
                                         spindle_off=modal.motion == 86))
        self.begin_motion_sequence(phases, now)
        if not self.alarm:
            self.drill_cycle = cycle

    def begin_motion_sequence(self, phases, now):
        if self.door_open and self.check_position is None:
            self.start_door_hold(now)
            raise CommandError(13)
        if self.settings[20] and self.homed and any(
                not low <= value <= high for phase in phases for value, (low, high) in zip(phase.target, self.bounds())):
            if self.check_position is not None:
                raise CommandError(15)
            self.raise_alarm(2)
            return
        if self.check_position is not None:
            self.position = phases[-1].target
            return
        self.motion_phases.extend(phases)
        self.sequence_line_number = 0
        self.next_motion_phase(now, starting=True)

    def next_motion_phase(self, now, starting=False):
        while self.motion_phases:
            phase = self.motion_phases.popleft()
            distance = math.dist(self.position, phase.target)
            if phase.dwell:
                self.start_motion(self.position, 0, "Sequence", now, duration=phase.dwell)
                self.motion.line_number = self.sequence_line_number
                return
            if not distance:
                continue
            ratios = [(i, distance / abs(end - start)) for i, (start, end) in enumerate(zip(self.position, phase.target))
                      if start != end]
            rate = min(self.settings[110 + i] * ratio for i, ratio in ratios)
            acceleration = min(self.settings[120 + i] * ratio for i, ratio in ratios)
            fraction = 1.0
            event = ""
            if self.hard_limits_enabled and self.limit_mask():
                self.raise_alarm(1)
                return
            for start, end, (low, high) in zip(self.position, phase.target, self.motion_limit_bounds()):
                if end != start and not low < end < high:
                    hit = (min(high, max(low, end)) - start) / (end - start)
                    if 0 <= hit <= fraction:
                        fraction, event = hit, "hard limit"
            override = "" if phase.spindle_multiplier is not None else "rapid" if math.isinf(phase.feed) else "feed"
            self.start_motion(offset_point(self.position, phase.target, fraction), min(phase.feed, rate), "Sequence", now,
                              event, acceleration=acceleration, override_kind=override,
                              rate_limit=rate)
            self.motion.spindle_off = phase.spindle_off
            self.motion.spindle_multiplier = phase.spindle_multiplier
            self.motion.line_number = self.sequence_line_number
            return
        if self.phase_program_flow is not None:
            self.finish_program_block(self.phase_program_flow, now)
            self.phase_program_flow = None
        if starting:
            return
        if self.tool_change_phase:
            self.finish_tool_sequence(now)
        elif self.macro_after_motion:
            self.run_modal_macro()
        else:
            self.respond()

    def begin_gcode_motion(self, modal, axes, values, g_codes, now, jog, outputs=()):
        if self.door_open and self.check_position is None and not (jog and int(self.settings[61]) & 1):
            if self.planning:
                raise PlannerBarrier
            self.start_door_hold(now)
            raise CommandError(13)
        mode = 1 if jog else modal.motion
        if self.settings[32] == 1 and (mode in SYNCHRONIZED_MODES or mode != 0 and modal.feed_mode == 95):
            raise CommandError(20)
        if (mode in PROBE_MODES or mode in SYNCHRONIZED_MODES) and not axes:
            raise CommandError(26)
        if (not axes and mode not in (2, 3)) or (jog and "F" not in values) or mode == 80:
            raise CommandError(33)
        machine_coordinates = 53 in g_codes
        if machine_coordinates and (not modal.absolute or mode not in (0, 1)):
            raise CommandError(30)
        if mode != 0 and mode not in SYNCHRONIZED_MODES:
            if modal.feed_mode == 95 and (modal.spindle == 5 or self.spindle_rpm(modal) <= 0):
                raise CommandError(41)
            feed_is_defined = {93: values.get("F", 0) > 0, 94: modal.feed > 0, 95: modal.feed_per_revolution > 0}
            if not feed_is_defined[modal.feed_mode]:
                raise CommandError(22)
        if self.check_position is None and self.hard_limits_enabled and self.limit_mask():
            if self.planning:
                raise PlannerBarrier
            self.raise_alarm(1)
            return
        work_offset = self.work_offset(modal.workspace, modal.tool_offset)
        origin = self.position
        end = list(origin)
        for index, value in axes.items():
            end[index] = (value if machine_coordinates else
                          value + work_offset[index] if modal.absolute else value + origin[index])
        target = tuple(end)
        if mode == 76:
            self.begin_thread_cycle(modal, axes, target[2], values, now)
            return False
        if mode in SYNCHRONIZED_MODES:
            self.begin_spindle_sequence(modal, target, values, now)
            return False
        path = None
        if mode in (2, 3):
            a, b, _ = ARC_PLANES[modal.plane]
            first_factor, second_factor = modal.factors[a], modal.factors[b]
            if abs(first_factor) != abs(second_factor):
                raise CommandError(33)
            controls = {**values}
            for i, word in enumerate("IJK"):
                if word in controls:
                    controls[word] *= modal.factors[i]
            if "R" in controls:
                controls["R"] *= abs(first_factor)
            clockwise = (mode == 2) != (first_factor * second_factor < 0)
            path = Arc.from_words(origin, target, modal.plane, clockwise, controls, modal.scale)
        elif mode in (5, 5.1):
            path = self.spline_path(modal, axes, origin, target, values)
        checkpoints = path.checkpoints() if path else None
        path_points = [path.point(fraction) for fraction in checkpoints] if path else [target]
        probe = mode in PROBE_MODES
        probe_away = mode in (38.4, 38.5)
        requested_target = target
        if jog and self.settings[40] and self.homed_mask:
            margin = self.settings[27]
            target = tuple(min(max(value, low + min(margin, (high - low) / 2)),
                               high - min(margin, (high - low) / 2))
                           if i in axes and self.homed_mask & (1 << i) else value
                           for i, (value, (low, high)) in enumerate(zip(target, self.bounds())))
        elif self.settings[20] and self.homed and (not probe or int(self.settings[65]) & 2) and any(
                value < low - 1e-8 or value > high + 1e-8
                for point in path_points for value, (low, high) in zip(point, self.bounds())):
            if jog:
                raise CommandError(33)
            if self.check_position is not None:
                raise CommandError(15)
            if self.planning:
                raise PlannerBarrier
            self.raise_alarm(2)
            return

        if probe and self.check_position is None and self.probe_pin() != probe_away:
            self.raise_alarm(4)
            return
        distance = path.length if path else math.dist(origin, target)
        if distance < 1e-9:
            if probe or jog and requested_target == target:
                raise CommandError(33)
            return

        event = "miss allowed" if mode in (38.3, 38.5) else ""
        fraction = 1.0
        if probe and self.check_position is None and self.plate is not None and SimulatorInput.PROBE not in self.inputs:
            contact = self.plate.release(origin, target) if probe_away else self.plate.contact(origin, target)
            if contact is not None:
                if probe_away:
                    contact = min(1.0, contact + 1e-8 / distance)
                fraction, event = contact, "contact"
        motion_bounds = self.motion_limit_bounds() if self.check_position is None else ()
        if motion_bounds and path:
            for index, end in enumerate(path_points[1:]):
                if all(low < value < high for value, (low, high) in zip(end, motion_bounds)):
                    continue
                left, right = checkpoints[index:index + 2]
                for _ in range(45):
                    middle = (left + right) / 2
                    if all(low < value < high for value, (low, high) in zip(path.point(middle), motion_bounds)):
                        left = middle
                    else:
                        right = middle
                if right <= fraction:
                    fraction, event = right, "hard limit"
                break
        elif motion_bounds:
            for i, (low, high) in enumerate(motion_bounds):
                end, start = target[i], origin[i]
                if end == start or low < end < high:
                    continue
                hit = (min(max(end, low), high) - start) / (end - start)
                if 0 <= hit <= fraction:
                    fraction, event = hit, "hard limit"
        # Project each moving axis's limits onto the commanded path.
        components = [(i, distance / abs(end - start))
                      for i, (start, end) in enumerate(zip(origin, target)) if end != start]
        if path:
            components = path.axis_factors()
        rate_limit = min(self.settings[110 + i] * factor for i, factor in components)
        acceleration = min(self.settings[120 + i] * factor for i, factor in components)
        rpm = min(modal.css_limit, self.settings[30]) if modal.css else modal.speed
        commanded_feed = {93: modal.inverse_feed * distance, 94: modal.feed,
                          95: modal.feed_per_revolution * rpm}[modal.feed_mode]
        feed = min(commanded_feed, rate_limit) if mode else rate_limit
        kind = "Probe" if probe else "Jog" if jog else "Move"
        destination = path.point(fraction) if path else offset_point(origin, target, fraction)
        if mode == 0:
            override = "rapid"
        elif modal.feed_mode == 95:
            override = "css_feed" if modal.css else "feed_per_revolution"
        else:
            override = "feed"
        laser = (LaserBlock(modal.spindle, modal.speed, commanded_feed)
                 if self.settings[32] == 1 and mode in LASER_CUT_MODES and kind == "Move" else None)
        self.start_motion(destination, feed, kind, now, event, acceleration=acceleration, path=path, fraction=fraction,
                          probe_away=probe_away, override_kind=override if kind == "Move" else "",
                          rate_limit=rate_limit, outputs=outputs, laser=laser)
        return kind == "Move"

    def begin_spindle_sequence(self, modal, target, values, now):
        if modal.css or modal.spindle == 5 or modal.speed <= 0:
            raise CommandError(41)
        if "J" in values or "I" in values and modal.motion != 33.1:
            raise CommandError(36)
        pitch = values["K"] * modal.scale if "K" in values else modal.pitch
        multiplier = values.get("I", 1.0)
        if pitch <= 0 or multiplier <= 0:
            raise CommandError(39)
        distance = math.dist(self.position, target)
        if not distance:
            raise CommandError(33)
        rate = min(self.settings[110 + i] * distance / abs(stop - start)
                   for i, (start, stop) in enumerate(zip(self.position, target)) if start != stop)
        feed = modal.speed * pitch
        if feed * max(1.0, multiplier) > rate:
            raise CommandError(43)
        modal.pitch = pitch
        phases = [MotionPhase(target, feed, spindle_multiplier=1.0)]
        if modal.motion == 33.1:
            phases.append(MotionPhase(self.position, feed * multiplier, spindle_multiplier=-multiplier))
        self.begin_motion_sequence(phases, now)

    def begin_thread_cycle(self, modal, axes, final_z, values, now):
        if self.settings[32] != 2:
            raise CommandError(20)
        if modal.plane != 18:
            raise CommandError(42)
        if modal.css or modal.spindle == 5 or modal.speed <= 0:
            raise CommandError(41)
        if not self.settings[31] <= modal.speed <= self.settings[30]:
            raise CommandError(44)
        if 1 in axes:
            raise CommandError(36)
        if 2 not in axes or not {"P", "I", "J", "K"}.issubset(values):
            raise CommandError(28)
        pitch = values["P"] * modal.scale
        radial_scale = modal.scale / (2 if modal.diameter_mode else 1)
        peak, first, depth = (values[letter] * radial_scale for letter in "IJK")
        degression, infeed, spring_passes, taper = (values.get(letter, default) for letter, default in
                                                   (("R", 1), ("Q", 0), ("H", 0), ("L", 0)))
        chamfer = values.get("E", 0) * modal.scale
        x, y, z = self.position
        travel = abs(final_z - z)
        if (not pitch > 0 or not peak or not 0 < first < depth or degression < 1 or abs(infeed) >= 90
                or spring_passes != int(spring_passes) or not 0 <= spring_passes <= 1000
                or taper not in (0, 1, 2, 3) or not travel or chamfer < 0 or taper and chamfer > travel / 2):
            raise CommandError(39)
        log_pass_count = degression * (math.log(depth) - math.log(first))
        if log_pass_count > math.log(4096 - spring_passes):
            raise CommandError(39)
        pass_count = math.exp(log_pass_count)
        cut_depths = [min(depth, first * i ** (1 / degression)) for i in range(1, math.ceil(pass_count) + 1)]
        cut_depths.extend([depth] * int(spring_passes))
        cut_direction = math.copysign(1, peak)
        direction = math.copysign(1, final_z - z)
        entry = direction * chamfer if int(taper) & 1 else 0.0
        exit_taper = direction * chamfer if int(taper) & 2 else 0.0
        main_taper = axes.get(0, 0.0)
        tangent = math.tan(math.radians(infeed))
        phases = []
        for amount in cut_depths:
            start_z = z + (depth - amount) * tangent
            end_z = start_z + final_z - z
            cut_x = x + peak + amount * cut_direction
            relief = depth * cut_direction
            start = (cut_x - relief if entry else cut_x, y, start_z)
            cuts = []
            if entry:
                cuts.append((cut_x, y, start_z + entry))
            cuts.append((cut_x + main_taper, y, end_z - exit_taper))
            if exit_taper:
                cuts.append((cut_x + main_taper - relief, y, end_z))
            phases.extend((MotionPhase((x, y, start_z)), MotionPhase(start)))
            previous = start
            for point in cuts:
                axial = abs(point[2] - previous[2])
                if not axial:
                    if point == previous:
                        continue
                    raise CommandError(39)
                axial_feed = modal.speed * pitch
                if axial_feed > self.settings[112] or abs(point[0] - previous[0]) * axial_feed > self.settings[110] * axial:
                    raise CommandError(43)
                feed = axial_feed * math.dist(previous, point) / axial
                phases.append(MotionPhase(point, feed, spindle_multiplier=1.0))
                previous = point
            phases.append(MotionPhase((x, y, end_z)))
        self.begin_motion_sequence(phases, now)

    def spline_path(self, modal, axes, origin, target, values):
        if modal.plane != 17:
            raise CommandError(42)
        if 2 in axes or "K" in values:
            raise CommandError(24)
        first_words = {"I", "J"}.intersection(values)
        cubic = modal.motion == 5
        if (cubic and not {"P", "Q"}.issubset(values) or len(first_words) == 1
                or not first_words and (not cubic or self.modal.motion != 5)):
            raise CommandError(28)
        if not cubic and {"P", "Q"}.intersection(values):
            raise CommandError(36)
        scale_x, scale_y = (factor * modal.scale for factor in modal.factors[:2])
        first = (values["I"] * scale_x, values["J"] * scale_y) if first_words else (
            -values["P"] * scale_x, -values["Q"] * scale_y)
        if not cubic and first == (0, 0):
            raise CommandError(39)
        controls = [origin, (origin[0] + first[0], origin[1] + first[1], origin[2])]
        if cubic:
            controls.append((target[0] + values["P"] * scale_x, target[1] + values["Q"] * scale_y, target[2]))
        controls.append(target)
        return Spline.from_controls(controls)
