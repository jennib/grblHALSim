"""The virtual controller's writable settings and grblHAL metadata."""

from dataclasses import dataclass
import json
import math


HAL_TYPES = {0: "bool", 1: "bitfield", 2: "xbitfield", 4: "bitfield", 5: "integer", 6: "float"}
PROFILE_AXIS_MASK = 0b1111
HOMING_GROUP_SETTINGS = range(44, 50)
STARTUP_LINE_LIMIT = 68
TOOL_TABLE_SIZE = 32


@dataclass(frozen=True)
class Tool:
    offset: tuple = (0.0, 0.0, 0.0)
    radius: float = 0.0


@dataclass(frozen=True)
class Setting:
    default: float
    name: str
    kind: int
    group: int
    unit: str = ""
    format: str = ""
    minimum: float = 0
    maximum: float = 65535

    def validate(self, value):
        return (math.isfinite(value) and self.minimum <= value <= self.maximum
                and (self.kind == 6 or value == int(value)))

    def describe(self, number):
        return "|".join(map(str, (number, self.group, self.name, self.unit, self.kind,
                                  self.format, self.minimum, self.maximum, 0, 0)))

    def hal_details(self, number):
        unit = self.unit or ("mask" if self.kind in (1, 2, 4) else "boolean" if self.kind == 0 else "")
        description = DESCRIPTIONS.get(number, "")
        return "\t".join(map(str, (number, self.name, unit, HAL_TYPES[self.kind],
                                   "axes" if self.kind == 4 else self.format, description,
                                   self.minimum, self.maximum, 0, 0)))


GROUPS = {1: (0, "General"), 3: (0, "Limits"), 11: (0, "Homing"), 12: (0, "Probing"), 13: (0, "Safety door"),
          14: (0, "Jogging"), 35: (0, "Stepper"), 43: (0, "Axes"),
          44: (43, "X-axis"), 45: (43, "Y-axis"), 46: (43, "Z-axis")}
DESCRIPTIONS = {
    5: "Limit wiring inversion mask. An optional fourth bit is saved for profile compatibility. Virtual switches report physical contact.",
    6: "Probe wiring inversion mask. The virtual probe reports physical contact.",
    20: "Reject moves outside configured travel after homing.",
    21: "Trigger an alarm when a virtual limit switch makes contact.",
    22: "Enable homing and configure its options.",
    23: "Select axes that home toward the negative end of travel. An optional fourth bit is saved for profile compatibility.",
    27: "Distance the tool backs off from a homing switch.",
    40: "Constrain jog moves to the homed machine workspace.",
    65: "Apply soft limits to probe targets when enabled.",
    **dict.fromkeys((130, 131, 132), "Travel from one end of the virtual axis to the other."),
}

SETTINGS = {
    0: Setting(10, "Step pulse time", 6, 35, "microseconds", "#0.0", 2, 100),
    1: Setting(255, "Step idle delay", 5, 35, "milliseconds", "##0", 0, 255),
    2: Setting(0, "Step pulse invert", 4, 35, maximum=PROFILE_AXIS_MASK),
    3: Setting(6, "Step direction invert", 4, 35, maximum=PROFILE_AXIS_MASK),
    4: Setting(0, "Invert stepper enable output(s)", 4, 35, maximum=PROFILE_AXIS_MASK),
    5: Setting(0, "Invert limit inputs", 4, 3, maximum=PROFILE_AXIS_MASK),
    6: Setting(0, "Invert probe inputs", 1, 12, format="Probe,N/A", maximum=3),
    10: Setting(511, "Status report options", 1, 1,
                format=("Machine position,Buffer state,Line number,Feed and speed,Pin state,Work offsets,Overrides,"
                        "Probe coordinates,Sync on WCO change,Parser state,Alarm substate,Run substate,"
                        "Report while homing,Distance to go,Extended"), maximum=32767),
    11: Setting(0.01, "Junction deviation", 6, 1, "mm", "#0.000", 0, 10),
    13: Setting(0, "Report in inches", 0, 1, maximum=1),
    20: Setting(1, "Soft limits", 0, 3, maximum=1),
    21: Setting(1, "Hard limits", 2, 3, format="Enable,Strict mode", maximum=3),
    22: Setting(75, "Homing cycle", 2, 11,
                format=("Enable,Enable single axis commands,Require homing on startup,Set machine origin to 0,"
                        "Shared switches,Allow manual,Override locks,Keep homed status on reset,"
                        "Use limit switches,Per-axis feed rates,Startup blocks after homing"), maximum=2047),
    23: Setting(3, "Homing direction invert", 4, 11, maximum=PROFILE_AXIS_MASK),
    24: Setting(150, "Homing locate feed rate", 6, 11, "mm/min", "###0.0", 1),
    25: Setting(4300, "Homing search seek rate", 6, 11, "mm/min", "###0.0", 1),
    26: Setting(25, "Homing switch debounce delay", 5, 11, "milliseconds", "###0", 0, 10000),
    27: Setting(1.5, "Homing switch pull-off distance", 6, 11, "mm", "##0.000", 0.001, 1000),
    28: Setting(0.5, "G73 retract distance", 6, 1, "mm", "#####0.000", 0.001, 1000),
    30: Setting(24000, "Maximum spindle speed", 6, 1, "RPM", "#####0.0"),
    31: Setting(0, "Minimum spindle speed", 6, 1, "RPM", "#####0.0"),
    32: Setting(0, "Mode of operation", 5, 1, format="Normal,Laser mode,Lathe mode", maximum=2),
    39: Setting(1, "Enable legacy RT commands", 0, 1, maximum=1),
    40: Setting(1, "Limit jog commands", 0, 14, maximum=1),
    41: Setting(0, "Parking cycle", 2, 13, format="Enable,Enable parking override control,Deactivate on init", maximum=7),
    42: Setting(2, "Parking axis", 5, 13, format="X,Y,Z", maximum=2),
    43: Setting(1, "Homing passes", 5, 11, format="##0", minimum=1, maximum=128),
    44: Setting(4, "Axes homing, first phase", 4, 11, maximum=PROFILE_AXIS_MASK),
    45: Setting(3, "Axes homing, second phase", 4, 11, maximum=PROFILE_AXIS_MASK),
    46: Setting(0, "Axes homing, third phase", 4, 11, maximum=PROFILE_AXIS_MASK),
    47: Setting(0, "Axes homing, fourth phase", 4, 11, maximum=PROFILE_AXIS_MASK),
    48: Setting(0, "Axes homing, fifth phase", 4, 11, maximum=PROFILE_AXIS_MASK),
    49: Setting(0, "Axes homing, sixth phase", 4, 11, maximum=PROFILE_AXIS_MASK),
    56: Setting(5, "Parking pull-out distance", 6, 13, "mm", "###0.0", 0, 1000),
    57: Setting(100, "Parking pull-out rate", 6, 13, "mm/min", "####0.0", 0.001),
    58: Setting(-5, "Parking target", 6, 13, "mm", "-###0.0", -100000, 100000),
    59: Setting(500, "Parking fast rate", 6, 13, "mm/min", "####0.0", 0.001),
    60: Setting(2, "Program end actions", 1, 1, format="Reset overrides,Select G54", maximum=3),
    61: Setting(0, "Safety door options", 1, 13, format="Ignore when idle,Keep coolant on", maximum=3),
    65: Setting(0, "Probing options", 1, 12, format="N/A,Apply soft limits", maximum=3),
    341: Setting(1, "Tool change mode", 5, 1, format="##0", maximum=4),
    342: Setting(30, "Tool change probing distance", 6, 1, "mm", "##0.000", 0.001, 1000),
    343: Setting(25, "Tool change probe feed rate", 6, 1, "mm/min", "###0.0", 0.001),
    344: Setting(200, "Tool change probe seek rate", 6, 1, "mm/min", "###0.0", 0.001),
    345: Setting(200, "Tool change probe pull-off rate", 6, 1, "mm/min", "###0.0", 0.001),
    384: Setting(0, "Disable G92 persistence", 0, 1, maximum=1),
    392: Setting(4, "Safety door spindle on delay", 6, 13, "seconds", "###0.0", 0, 120),
    393: Setting(1, "Safety door coolant on delay", 6, 13, "seconds", "###0.0", 0, 120),
    481: Setting(0, "Automatic status report interval", 5, 1, "ms", "###0", 0, 1000),
}

for index, axis in enumerate("XYZ"):
    group = 44 + index
    SETTINGS[100 + index] = Setting(800, f"{axis} steps per mm", 6, group, "step/mm", "####0.000", 0.001, 100000)
    SETTINGS[110 + index] = Setting(4000, f"{axis} maximum rate", 6, group, "mm/min", "#####0.0", 0.001, 100000)
    SETTINGS[120 + index] = Setting(750, f"{axis} acceleration", 6, group, "mm/sec^2", "####0.000", 0.001, 100000)
    SETTINGS[130 + index] = Setting((810, 855, 120)[index], f"{axis} maximum travel", 6, group,
                                    "mm", "####0.000", 0.001, 100000)
    SETTINGS[180 + index] = Setting(150, f"{axis} homing locate feed rate", 6, group, "mm/min", "###0.0", 1)
    SETTINGS[190 + index] = Setting(4300, f"{axis} homing seek rate", 6, group, "mm/min", "###0.0", 1)


def read_state(path):
    defaults = {number: setting.default for number, setting in SETTINGS.items()}
    offsets = [[0.0, 0.0, 0.0] for _ in range(9)]
    references = dict.fromkeys((28, 30, 92), (0.0, 0.0, 0.0))
    startup = ("", "")
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return defaults, offsets, references, startup, {}
    stored = data["settings"]
    coordinates = data["offsets"]
    if not isinstance(stored, dict) or not isinstance(coordinates, list) or len(coordinates) not in (6, 9):
        raise ValueError("Invalid saved controller state.")
    for number, setting in SETTINGS.items():
        value = stored.get(str(number), setting.default)
        if type(value) not in (float, int) or not setting.validate(value):
            raise ValueError(f"Invalid saved value for ${number}.")
        defaults[number] = value
    for first, shared in ((180, 24), (190, 25)):
        for number in range(first, first + 3):
            if str(number) not in stored:
                defaults[number] = defaults[shared]
    for index, offset in enumerate(coordinates):
        if (not isinstance(offset, list) or len(offset) != 3
                or any(type(value) not in (float, int) or not math.isfinite(value) for value in offset)):
            raise ValueError(f"Invalid saved work offset at index {index + 1}.")
        offsets[index] = offset
    stored_references = data.get("references", {})
    if not isinstance(stored_references, dict):
        raise ValueError("Invalid saved reference points.")
    for code in references:
        point = stored_references.get(str(code), references[code])
        if (not isinstance(point, (list, tuple)) or len(point) != 3
                or any(type(value) not in (float, int) or not math.isfinite(value) for value in point)):
            raise ValueError(f"Invalid saved G{code} reference point.")
        references[code] = tuple(point)
    startup = data.get("startup", startup)
    if (not isinstance(startup, (list, tuple)) or len(startup) != 2
            or any(not isinstance(line, str) or len(line) > STARTUP_LINE_LIMIT or not line.isascii()
                   or line and not line.isprintable() for line in startup)):
        raise ValueError("Invalid saved startup lines.")
    tools = {}
    stored_tools = data.get("tools", {})
    if not isinstance(stored_tools, dict):
        raise ValueError("Invalid saved tool table.")
    for key, entry in stored_tools.items():
        if not key.isdecimal() or not 1 <= int(key) <= TOOL_TABLE_SIZE or not isinstance(entry, dict):
            raise ValueError("Invalid saved tool number.")
        offset, radius = entry.get("offset"), entry.get("radius")
        if (not isinstance(offset, list) or len(offset) != 3 or type(radius) not in (int, float) or radius < 0
                or any(type(value) not in (int, float) or not math.isfinite(value) for value in (*offset, radius))):
            raise ValueError(f"Invalid saved tool {key}.")
        tools[int(key)] = Tool(tuple(offset), radius)
    return defaults, offsets, references, tuple(startup), tools


def write_state(path, settings, offsets, references, startup, tools):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(".tmp")
    data = {"settings": settings, "offsets": offsets, "references": references, "startup": startup,
            "tools": {number: {"offset": entry.offset, "radius": entry.radius} for number, entry in tools.items()}}
    temporary.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)
