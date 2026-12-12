"""Parse the G-code words and numeric expressions used by sender routines."""

import ast
from bisect import bisect_right
from dataclasses import dataclass
import math
import operator
import re


NUMBER = r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)"
WORD = re.compile(rf"([A-Z])({NUMBER})")
PARAMETER_NAME = r"(?:<([A-Z0-9_]+)>|(\d+))"
PARAMETER = re.compile(rf"#{PARAMETER_NAME}")
PARAMETER_ASSIGNMENT = re.compile(rf"#{PARAMETER_NAME}\s*=\s*(.+)\Z")
EXPRESSION = re.compile(r"(?:(ABS|ACOS|ASIN|COS|EXP|FIX|FUP|LN|ROUND|SIN|SQRT|TAN)\s*)?\[([^\[\]]*)\]")
COMMENT = re.compile(r"\([^()]*\)")
ARITHMETIC = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
              ast.Div: operator.truediv, ast.Mod: math.fmod, ast.Pow: math.pow,
              ast.UAdd: operator.pos, ast.USub: operator.neg}
COMPARISONS = {ast.Eq: operator.eq, ast.NotEq: operator.ne, ast.Lt: operator.lt,
               ast.LtE: operator.le, ast.Gt: operator.gt, ast.GtE: operator.ge}
OPERATORS = {"MOD": "%", "EQ": "==", "NE": "!=", "LT": "<", "LE": "<=",
             "GT": ">", "GE": ">=", "AND": "and", "OR": "or"}
OPERATOR_WORD = re.compile("|".join(OPERATORS))
FUNCTIONS = {"ABS": abs, "ACOS": lambda value: math.degrees(math.acos(value)),
             "ASIN": lambda value: math.degrees(math.asin(value)), "COS": lambda value: math.cos(math.radians(value)),
             "EXP": math.exp, "FIX": math.floor, "FUP": math.ceil, "LN": math.log,
             "ROUND": lambda value: math.copysign(math.floor(abs(value) + 0.5), value),
             "SIN": lambda value: math.sin(math.radians(value)), "SQRT": math.sqrt,
             "TAN": lambda value: math.tan(math.radians(value))}
FLOW_LINE = re.compile(r"O(?P<label>\d+|<[A-Z0-9_]+>)?\s*(?P<action>[A-Z]+)(?P<argument>.*)\Z")


class CommandError(ValueError):
    def __init__(self, code):
        self.code = code


def strip_comments(line):
    return COMMENT.sub("", line).split(";", 1)[0].strip().upper()


def calculate(node):
    if isinstance(node, ast.Constant) and type(node.value) in (float, int):
        return float(node.value)
    if isinstance(node, ast.BinOp) and type(node.op) in ARITHMETIC:
        return ARITHMETIC[type(node.op)](calculate(node.left), calculate(node.right))
    if isinstance(node, ast.UnaryOp) and type(node.op) in ARITHMETIC:
        return ARITHMETIC[type(node.op)](calculate(node.operand))
    if isinstance(node, ast.Compare) and len(node.ops) == 1:
        comparison = COMPARISONS.get(type(node.ops[0]))
        if comparison:
            return float(comparison(calculate(node.left), calculate(node.comparators[0])))
    if isinstance(node, ast.BoolOp):
        values = [bool(calculate(value)) for value in node.values]
        return float(all(values) if isinstance(node.op, ast.And) else any(values))
    raise CommandError(2)


def parameter_key(match):
    return match[1] if match[1] is not None else int(match[2])


def literal(value):
    if not math.isfinite(value):
        raise CommandError(76)
    return f"{value:.12f}".rstrip("0").rstrip(".")


def substitute_parameter(match, parameters):
    return literal(parameter_value(parameter_key(match), parameters))


def parameter_value(key, parameters):
    if isinstance(key, int) and 1 <= key <= 5060:
        return parameters.get(key, 0)
    return parameters[key]


def expand(text, parameters):
    try:
        text = PARAMETER.sub(lambda match: substitute_parameter(match, parameters), text)
        while match := EXPRESSION.search(text):
            function, expression = match.groups()
            expression = OPERATOR_WORD.sub(lambda operator: f" {OPERATORS[operator[0]]} ", expression)
            value = calculate(ast.parse(expression.strip(), mode="eval").body)
            if function:
                value = FUNCTIONS[function](value)
            text = text[:match.start()] + literal(value) + text[match.end():]
    except ZeroDivisionError as error:
        raise CommandError(72) from error
    except CommandError:
        raise
    except (ValueError, OverflowError) as error:
        raise CommandError(73) from error
    except (KeyError, SyntaxError, RecursionError) as error:
        raise CommandError(2) from error
    return text


def words(line):
    line = "".join(line.split())
    codes = {"G": [], "M": []}
    values = {}
    offset = 0
    while offset < len(line):
        match = WORD.match(line, offset)
        if match is None:
            raise CommandError(1 if not line[offset].isalpha() else 2)
        letter, number = match.groups()
        value = float(number)
        if not math.isfinite(value) or abs(value) > 1e9:
            raise CommandError(2)
        if letter in codes:
            codes[letter].append(value)
        elif letter in values:
            raise CommandError(25)
        else:
            values[letter] = value
        offset = match.end()
    return codes["G"], codes["M"], values


@dataclass
class MacroInstruction:
    text: str
    action: str = ""
    argument: str = ""
    start: int = 0
    jump: int = 0
    end: int = 0


def compile_macro(lines):
    instructions = []
    stack = []
    loop_transfers = {}
    for line in lines:
        line = strip_comments(line)
        if line in ("", "%"):
            continue
        index = len(instructions)
        if not line.startswith("O"):
            instructions.append(MacroInstruction(line))
            continue
        match = FLOW_LINE.fullmatch(line)
        if match is None:
            raise CommandError(81)
        label, action, argument = match.groups()
        argument = argument.strip()
        instruction = MacroInstruction(line, action, argument, index)
        if action in ("IF", "ELSEIF", "WHILE", "REPEAT") or (action == "RETURN" and argument):
            if not (argument.startswith("[") and argument.endswith("]")):
                raise CommandError(81)
        elif argument:
            raise CommandError(81)

        if action in ("SUB", "IF", "WHILE", "REPEAT"):
            stack.append((label, action, index, [index]))
        elif action in ("ELSE", "ELSEIF", "ENDIF", "ENDWHILE", "ENDREPEAT", "ENDSUB"):
            parent = {"ELSE": "IF", "ELSEIF": "IF", "ENDIF": "IF", "ENDWHILE": "WHILE",
                      "ENDREPEAT": "REPEAT", "ENDSUB": "SUB"}[action]
            if not stack or stack[-1][:2] != (label, parent) and not (action == "ENDSUB" and label is None and stack[-1][1] == parent):
                raise CommandError(81)
            _, _, start, branches = stack[-1]
            instruction.start = start
            if action in ("ELSE", "ELSEIF"):
                previous = instructions[branches[-1]]
                if previous.action == "ELSE":
                    raise CommandError(81)
                previous.jump = index
                branches.append(index)
            else:
                stack.pop()
                for branch in branches:
                    instructions[branch].end = index + 1
                instructions[branches[-1]].jump = index if action == "ENDIF" else index + 1
                instruction.jump = start
                for transfer in loop_transfers.pop(start, ()):
                    target = instructions[transfer]
                    target.jump = index + (target.action == "BREAK")
        elif action in ("BREAK", "CONTINUE"):
            loop = next((item for item in reversed(stack) if item[1] in ("WHILE", "REPEAT") and item[0] == label), None)
            if loop is None:
                raise CommandError(81)
            instruction.start = loop[2]
            loop_transfers.setdefault(loop[2], []).append(index)
        elif action not in ("RETURN",):
            raise CommandError(81)
        instructions.append(instruction)
    if stack:
        raise CommandError(81)
    return tuple(instructions)


ARC_PLANES = {17: (0, 1, 2), 18: (2, 0, 1), 19: (1, 2, 0)}


@dataclass(frozen=True)
class Arc:
    origin: tuple
    target: tuple
    plane: tuple
    center: tuple
    radius: float
    angle: float
    sweep: float

    @classmethod
    def from_words(cls, origin, target, plane, clockwise, values, scale):
        a, b, axial = ARC_PLANES[plane]
        letters = "IJK"
        if letters[axial] in values:
            raise CommandError(36)
        dx, dy = target[a] - origin[a], target[b] - origin[b]
        chord = math.hypot(dx, dy)
        offsets = [values.get(letters[i], 0) * scale for i in (a, b)]
        direction = -1 if clockwise else 1
        if "R" in values:
            if any(letter in values for letter in letters):
                raise CommandError(36)
            signed_radius = values["R"] * scale
            radius = abs(signed_radius)
            if not 0 < chord <= 2 * radius:
                raise CommandError(34)
            height = math.sqrt(max(0, radius**2 - (chord / 2)**2))
            side = direction * math.copysign(1, signed_radius)
            offsets = [dx / 2 - side * height * dy / chord, dy / 2 + side * height * dx / chord]
        radius = math.hypot(*offsets)
        if not radius:
            raise CommandError(35)
        target_radius = math.hypot(dx - offsets[0], dy - offsets[1])
        mismatch = abs(radius - target_radius)
        if mismatch > 0.5 or mismatch > 0.005 and mismatch > 0.001 * radius:
            raise CommandError(33)
        angle = math.atan2(-offsets[1], -offsets[0])
        end_angle = math.atan2(dy - offsets[1], dx - offsets[0])
        sweep = direction * ((direction * (end_angle - angle)) % math.tau or math.tau)
        turns = values.get("P", 1)
        if turns != int(turns) or not 1 <= turns <= 255:
            raise CommandError(39)
        sweep += direction * math.tau * (turns - 1)
        return cls(origin, target, (a, b, axial), (origin[a] + offsets[0], origin[b] + offsets[1]),
                   radius, angle, sweep)

    @property
    def length(self):
        axial = self.plane[2]
        return math.hypot(self.radius * self.sweep, self.target[axial] - self.origin[axial])

    def point(self, fraction):
        if fraction == 0:
            return self.origin
        if fraction == 1:
            return self.target
        a, b, axial = self.plane
        angle = self.angle + self.sweep * fraction
        position = list(self.origin)
        position[a] = self.center[0] + self.radius * math.cos(angle)
        position[b] = self.center[1] + self.radius * math.sin(angle)
        position[axial] += (self.target[axial] - self.origin[axial]) * fraction
        return tuple(position)

    def checkpoints(self):
        """Split the path where a circular coordinate changes direction."""
        quarter = math.pi / 2
        lower, upper = sorted((self.angle, self.angle + self.sweep))
        fractions = ((i * quarter - self.angle) / self.sweep
                     for i in range(math.floor(lower / quarter) + 1, math.ceil(upper / quarter)))
        return [0.0, *sorted(fractions), 1.0]

    def direction(self, fraction):
        a, b, axial = self.plane
        angle = self.angle + self.sweep * fraction
        tangent = [0.0, 0.0, 0.0]
        tangent[a] = -math.sin(angle) * self.radius * self.sweep
        tangent[b] = math.cos(angle) * self.radius * self.sweep
        tangent[axial] = self.target[axial] - self.origin[axial]
        length = self.length
        return tuple(value / length for value in tangent)

    def axis_factors(self):
        a, b, axial = self.plane
        factor = self.length / (self.radius * abs(self.sweep))
        axial_travel = abs(self.target[axial] - self.origin[axial])
        return [(a, factor), (b, factor)] + ([(axial, self.length / axial_travel)] if axial_travel else [])


@dataclass(frozen=True)
class Spline:
    points: tuple
    distances: tuple

    @classmethod
    def from_controls(cls, controls):
        points = [controls[0]]
        distances = [0.0]

        def subdivide(vertices, depth=0):
            origin, target = vertices[0], vertices[-1]
            degree = len(vertices) - 1
            deviation = max(math.dist(vertex, tuple(a + (b - a) * index / degree for a, b in zip(origin, target)))
                            for index, vertex in enumerate(vertices[1:-1], 1))
            if deviation <= 0.01 or depth >= 12:
                distance = math.dist(points[-1], target)
                if distance:
                    points.append(target)
                    distances.append(distances[-1] + distance)
                return
            left, right = [origin], [target]
            while len(vertices) > 1:
                vertices = [tuple((a + b) / 2 for a, b in zip(first, second))
                            for first, second in zip(vertices, vertices[1:])]
                left.append(vertices[0])
                right.append(vertices[-1])
            subdivide(left, depth + 1)
            subdivide(right[::-1], depth + 1)

        subdivide(controls)
        return cls(tuple(points), tuple(distances))

    @property
    def length(self):
        return self.distances[-1]

    def checkpoints(self):
        return [distance / self.length for distance in self.distances] if self.length else [0.0]

    def segment(self, fraction):
        return min(len(self.points) - 2, bisect_right(self.distances, fraction * self.length) - 1)

    def point(self, fraction):
        if fraction <= 0 or not self.length:
            return self.points[0]
        if fraction >= 1:
            return self.points[-1]
        index = self.segment(fraction)
        start, end = self.distances[index:index + 2]
        progress = (fraction * self.length - start) / (end - start)
        return tuple(a + (b - a) * progress for a, b in zip(self.points[index], self.points[index + 1]))

    def direction(self, fraction):
        index = self.segment(fraction)
        length = self.distances[index + 1] - self.distances[index]
        return tuple((b - a) / length for a, b in zip(self.points[index], self.points[index + 1]))

    def axis_factors(self):
        return [(0, 1.0), (1, 1.0)]
