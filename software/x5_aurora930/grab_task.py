"""Bounded interpreter for the grab console's C++ task subset."""

import ast
import math
import operator
import re
import time
from types import SimpleNamespace


COLORS = dict(ORANGE=0, BLUE=1, GREEN=2, BLACK=3, RED_ZONE=0, BLUE_ZONE=1)
OPS = {
    ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
    ast.Div: operator.truediv, ast.Mod: operator.mod, ast.Lt: operator.lt,
    ast.LtE: operator.le, ast.Gt: operator.gt, ast.GtE: operator.ge,
    ast.Eq: operator.eq, ast.NotEq: operator.ne,
}
CALLS = {"move_point", "motor", "search_item", "search_zone", "gripper", "gimbal", "delay", "pid", "abs", "printf"}
ITEM_FIELDS = {"id", "color", "x", "y"}
PRINTF_SPEC = re.compile(r"%(?!%)(?:[-+0 #]*\d{0,3}(?:\.\d{0,3})?)[diuoxXfFeEgG]")
# Trial calibration for the currently installed F407 firmware.
ENCODER_FORWARD_SIGNS = (1, -1)
START_PWM_PERMILLE = 400


def compile_task(source):
    if not isinstance(source, str) or not 1 <= len(source) <= 6000:
        raise ValueError("任务代码长度须为 1–6000 字符")
    source = re.sub(r"/\*[\s\S]*?\*/|//[^\n]*", "", source)
    source = re.sub(r"(?m)^\s*#define\s+(ORANGE|BLUE|GREEN|BLACK)\s+([0-3])\s*$",
                    lambda m: "" if COLORS[m[1]] == int(m[2]) else m[0], source)
    source = re.sub(r"\bvoid\s+task\s*\(\s*\)\s*\{([\s\S]*)\}\s*$", r"\1", source)
    source = re.sub(r"\bstruct\s+\w+\s*\{\s*int\s+id\s*;\s*int\s+color\s*;\s*"
                    r"double\s+x\s*,\s*y\s*;\s*\}", "Item ", source)
    lines, depth, arrays = [], 0, {}
    for token in re.split(r"([{};])", source):
        token = token.strip()
        if not token or token in ("{", ";"):
            continue
        if token == "}":
            depth -= 1
            if depth < 0:
                raise ValueError("多余的右花括号")
            continue
        token = re.sub(r"\b(bool|true|false)\b", lambda m: {
            "bool": "int", "true": "True", "false": "False"}[m[0]], token)
        token = token.replace("&&", " and ").replace("||", " or ")
        token = re.sub(r"!(?!=)", " not ", token).strip()
        token = re.sub(r"(?<=[(,])\s*&\s*(?=[a-zA-Z_])", "", token)
        array = re.fullmatch(r"Item\s+(\w+)\s*\[\s*(\d+)\s*\]", token)
        if array:
            name, count = array[1], int(array[2])
            if depth or not 1 <= count <= 100 or name in arrays:
                raise ValueError("Item 数组须在任务开头声明，长度 1–100")
            arrays[name] = count
            continue
        token = re.sub(r"^(?:double|int|float)\s+(\w+)$", r"\1 = 0", token)
        token = re.sub(r"^(?:double|int|float)\s+(?=\w+\s*=)", "", token)
        token = re.sub(r"^(\w+)\+\+$", r"\1 = \1 + 1", token)
        header = re.fullmatch(r"(while|if)\s*\(([\s\S]*)\)", token)
        line = f"{header[1]} {header[2]}:" if header else ("else:" if token == "else" else token)
        lines.append("    " * depth + " ".join(line.split()))
        depth += line.endswith(":")
    if depth or not lines:
        raise ValueError("任务为空或花括号不匹配")
    try:
        tree = ast.parse("\n".join(lines))
    except SyntaxError as exc:
        raise ValueError(f"任务语法错误（语句 {exc.lineno}）：{exc.msg}") from exc
    printf_formats = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "printf":
            if not node.args or not isinstance(node.args[0], ast.Constant) or type(node.args[0].value) is not str:
                raise ValueError("printf 的第一个参数必须是格式字符串")
            printf_formats.add(id(node.args[0]))
    allowed = (ast.Module, ast.Expr, ast.Assign, ast.If, ast.While, ast.Break,
               ast.Continue, ast.Constant, ast.Name, ast.Load, ast.Store, ast.Call,
               ast.Attribute, ast.Subscript, ast.BinOp, ast.UnaryOp, ast.Compare,
               ast.BoolOp, ast.And, ast.Or, ast.Not, ast.UAdd, ast.USub, *OPS)
    for node in ast.walk(tree):
        if not isinstance(node, allowed):
            raise ValueError(f"不支持的语法：{type(node).__name__}")
        if isinstance(node, ast.Call) and (
                not isinstance(node.func, ast.Name) or node.func.id not in CALLS or node.keywords):
            raise ValueError("只能调用抓取任务 API")
        if isinstance(node, ast.Constant):
            if type(node.value) not in (int, float, bool) and not (
                    type(node.value) is str and id(node) in printf_formats):
                raise ValueError("任务仅支持数值、布尔值和 printf 格式字符串")
        if isinstance(node, ast.Attribute) and node.attr not in ITEM_FIELDS:
            raise ValueError("Item 仅支持 id、color、x、y 字段")
    return tree.body, arrays


class BreakLoop(Exception):
    pass


class ContinueLoop(Exception):
    pass


class TaskProgram:
    def __init__(self, program, api):
        self.body, arrays = program
        self.api = api
        self.values = dict(COLORS, screen_x=1, screen_y=1)
        self.values.update({name: [SimpleNamespace(id=-1, color=-1, x=-1, y=-1)
                                  for _ in range(count)] for name, count in arrays.items()})

    def ref(self, node, value):
        if isinstance(node, ast.Name) and node.id not in (*COLORS, "screen_x", "screen_y"):
            if isinstance(self.values.get(node.id), list):
                raise ValueError("不能覆盖 Item 数组")
            self.values[node.id] = value
        elif isinstance(node, ast.Attribute) and isinstance(item := self.value(node.value), SimpleNamespace):
            setattr(item, node.attr, value)
        else:
            raise ValueError("输出参数应为变量或 Item 字段")

    def value(self, node):
        if isinstance(node, ast.Constant):
            return node.value
        if isinstance(node, ast.Name):
            return self.values[node.id]
        if isinstance(node, ast.Subscript):
            items, index = self.value(node.value), self.value(node.slice)
            if not isinstance(items, list) or type(index) is not int or not 0 <= index < len(items):
                raise ValueError("Item 数组下标越界")
            return items[index]
        if isinstance(node, ast.Attribute):
            return getattr(self.value(node.value), node.attr)
        if isinstance(node, ast.BinOp):
            value = OPS[type(node.op)](self.value(node.left), self.value(node.right))
            if not math.isfinite(value) or abs(value) > 1e12:
                raise ValueError("任务数值超出范围")
            return value
        if isinstance(node, ast.UnaryOp):
            value = self.value(node.operand)
            return {ast.Not: operator.not_, ast.UAdd: operator.pos, ast.USub: operator.neg}[type(node.op)](value)
        if isinstance(node, ast.BoolOp):
            values = (self.value(item) for item in node.values)
            return all(values) if isinstance(node.op, ast.And) else any(values)
        if isinstance(node, ast.Compare):
            left = self.value(node.left)
            for op, right_node in zip(node.ops, node.comparators):
                right = self.value(right_node)
                if not OPS[type(op)](left, right):
                    return False
                left = right
            return True
        if isinstance(node, ast.Call):
            name = node.func.id
            if name == "printf":
                return self.api.printf(*(self.value(arg) for arg in node.args))
            if name == "search_item":
                if len(node.args) not in (4, 5, 6):
                    raise ValueError("search_item(id, color, x, y, depth_mm, rank)")
                rank = self.value(node.args[-1] if len(node.args) >= 5 else node.args[0])
                result = self.api.search_item(max(0, rank))
                outputs = 5 if len(node.args) == 6 else 4
                for target, value in zip(node.args[:outputs], result):
                    self.ref(target, value)
                return result[0] >= 0
            if name == "search_zone":
                if len(node.args) not in (4, 5):
                    raise ValueError("search_zone(id, color, x, y, rank=0)")
                rank = self.value(node.args[4]) if len(node.args) == 5 else 0
                result = self.api.search_zone(max(0, rank))
                for target, value in zip(node.args[:4], result):
                    self.ref(target, value)
                return result[0] >= 0
            args = [self.value(arg) for arg in node.args]
            return abs(*args) if name == "abs" else getattr(self.api, name)(*args)
        raise ValueError("无效的任务表达式")

    def run(self, body=None):
        for node in self.body if body is None else body:
            self.api.check()
            if isinstance(node, ast.Assign):
                if len(node.targets) != 1:
                    raise ValueError("每条语句只支持一个赋值目标")
                self.ref(node.targets[0], self.value(node.value))
            elif isinstance(node, ast.Expr):
                self.value(node.value)
            elif isinstance(node, ast.If):
                self.run(node.body if self.value(node.test) else node.orelse)
            elif isinstance(node, ast.While):
                while self.value(node.test):
                    self.api.interruptible_wait(0.02)
                    try:
                        self.run(node.body)
                    except ContinueLoop:
                        continue
                    except BreakLoop:
                        break
            elif isinstance(node, ast.Break):
                raise BreakLoop
            elif isinstance(node, ast.Continue):
                raise ContinueLoop


class TaskAPI:
    def __init__(self, console, cancelled):
        self.console = console
        self.cancelled = cancelled
        self.frame = -1
        self.tick = None
        self.tick_at = time.monotonic()
        self.rpm = (0, 0)
        self.pwm_percent = (0, 0)
        self.power = [0.0, 0.0]
        self.reverse_samples = [0, 0]

    def check(self):
        if self.cancelled.is_set():
            raise InterruptedError("任务已停止")
        if self.console.status.get("fault"):
            raise RuntimeError(self.console.status["fault"])

    def interruptible_wait(self, seconds):
        self.cancelled.wait(seconds)
        self.check()

    def search_item(self, rank):
        if type(rank) is not int or not 0 <= rank < 100:
            raise ValueError("物块排名要用 0–99 的整数")
        pause_motion_at = time.monotonic() + 0.6
        while True:
            self.check()
            with self.console.lock:
                frame, items = self.console.task_frame
                if frame != self.frame:
                    self.frame = frame
                    if rank >= len(items):
                        return -1, -1, -1.0, -1.0, -1
                    item = items[rank]
                    return (rank, *item) if len(item) == 4 else (rank, *item, -1)
                if (self.rpm != (0, 0) or self.pwm_percent != (0, 0)) and time.monotonic() >= pause_motion_at:
                    self.motor(0, 0)
            self.interruptible_wait(0.025)

    def search_zone(self, rank):
        if type(rank) is not int or not 0 <= rank < 2:
            raise ValueError("安全区排名须为 0 或 1")
        previous = None
        while True:
            self.check()
            with self.console.lock:
                status = dict(self.console.status)
            stamp = status.get("updated_unix")
            if stamp is not None and stamp != previous:
                previous = stamp
                geometry = status.get("field_rgbd_geometry") or {}
                zones = []
                for color, name in ((0, "red_zone"), (1, "blue_zone")):
                    polygon = geometry.get(name) or []
                    if len(polygon) < 3:
                        continue
                    points = [(float(point[0]), float(point[1])) for point in polygon]
                    height = max(1, int(status.get("image_height", 400)))
                    width = max(1, int(status.get("image_width", 640)))
                    center_x = sum(point[0] for point in points) / len(points)
                    center_y = sum(point[1] for point in points) / len(points)
                    zones.append((color, center_x / width, center_y / height))
                zones.sort(key=lambda zone: zone[2], reverse=True)
                if rank < len(zones):
                    return rank, *zones[rank]
                return -1, -1, -1.0, -1.0
            self.interruptible_wait(0.025)

    def feedback(self):
        self.check()
        link = self.console.link
        link.poll()
        sample = link.latest
        if sample and sample.tick_ms != self.tick:
            self.tick, self.tick_at = sample.tick_ms, time.monotonic()
        if sample is None or time.monotonic() - self.tick_at > 0.45:
            raise RuntimeError("F407 编码器遥测超时")
        return sample

    def motor(self, left, right):
        if any(not math.isfinite(v) or abs(v) > 100 for v in (left, right)):
            raise ValueError("单轮 PWM 必须在 -100% 到 100%")
        if (left, right) == (0, 0):
            self.pwm_percent = (0, 0)
            self.motor_rpm(0, 0)
            return
        with self.console.lock:
            self.feedback()
            self.rpm = (0, 0)
            self.power[:] = [0, 0]
            self.reverse_samples[:] = [0, 0]
            self.console.send_task_wheels(left * 10, right * 10)
            self.pwm_percent = (left, right)

    def motor_rpm(self, left, right):
        if any(not math.isfinite(v) or abs(v) > 60 for v in (left, right)):
            raise ValueError("单轮速度指令须在 -60 到 60 RPM")
        # Wait for a new encoder sample before updating the wheel speed loop.
        previous_tick = self.tick
        reversal_deadline = None
        desired_rpm = (left, right)
        while True:
            with self.console.lock:
                self.check()
                link = self.console.link
                if (left, right) == (0, 0):
                    link.stop()
                    self.power[:] = [0, 0]
                    self.reverse_samples[:] = [0, 0]
                    self.rpm = (0, 0)
                    return
                sample = self.feedback()
                if sample.tick_ms != previous_tick:
                    previous_tick = sample.tick_ms
                    signs = ENCODER_FORWARD_SIGNS
                    actual = (signs[0] * sample.left_rpm_x100 / 100,
                              signs[1] * sample.right_rpm_x100 / 100)
                    changing_direction = any(
                        desired * prior < 0 or (prior == 0 and desired * measured < 0 and abs(measured) > 5)
                        for desired, prior, measured in zip(desired_rpm, self.rpm, actual))
                    if changing_direction and reversal_deadline is None:
                        link.stop()
                        self.power[:] = [0, 0]
                        self.reverse_samples[:] = [0, 0]
                        self.rpm = (0, 0)
                        reversal_deadline = time.monotonic() + 1.0
                        continue
                    if reversal_deadline is not None and max(map(abs, actual)) > 5:
                        if time.monotonic() >= reversal_deadline:
                            raise RuntimeError("换向前轮速未降到 5 RPM 以下，已停车")
                        continue
                    limit = min(850, link.max_pwm)
                    for i, desired in enumerate(desired_rpm):
                        if desired == 0:
                            self.power[i] = 0
                            self.reverse_samples[i] = 0
                            continue
                        sign = math.copysign(1, desired)
                        if desired * actual[i] < 0 and self.rpm[i] * desired > 0 and abs(actual[i]) > 5:
                            self.reverse_samples[i] += 1
                            if self.reverse_samples[i] >= 3:
                                side = ("左轮", "右轮")[i]
                                raise RuntimeError(f"{side}连续三帧轮速反向，目标 {desired:.1f} RPM，实测 {actual[i]:.1f} RPM")
                            continue
                        self.reverse_samples[i] = 0
                        if self.rpm[i] * desired <= 0:
                            self.power[i] = sign * min(START_PWM_PERMILLE, limit)
                            continue
                        base = abs(self.power[i])
                        self.power[i] = sign * min(limit, max(0, base + 3 * (abs(desired) - sign * actual[i])))
                    self.rpm = (left, right)
                    self.console.send_task_wheels(*self.power)
                    return
                # Keep the hardware watchdog alive only while a fresh sample is expected.
            self.interruptible_wait(0.025)

    def delay(self, milliseconds):
        if not math.isfinite(milliseconds) or not 0 <= milliseconds <= 5000:
            raise ValueError("单次 delay 须在 0–5000 ms")
        end = time.monotonic() + milliseconds / 1000
        while time.monotonic() < end:
            if self.pwm_percent != (0, 0):
                self.motor(*self.pwm_percent)
                self.interruptible_wait(min(0.08, max(0, end - time.monotonic())))
            elif self.rpm != (0, 0):
                self.motor_rpm(*self.rpm)
            else:
                self.interruptible_wait(min(0.05, max(0, end - time.monotonic())))

    def printf(self, format_string, *values):
        if not isinstance(format_string, str) or len(format_string) > 240:
            raise ValueError("printf 格式字符串最长 240 个字符")
        remainder = format_string.replace("%%", "")
        specs = PRINTF_SPEC.findall(remainder)
        remainder = PRINTF_SPEC.sub("", remainder)
        if "%" in remainder:
            raise ValueError("printf 仅支持 %d、%f、%x 等数值格式和 %%")
        if len(specs) != len(values):
            raise ValueError("printf 格式符数量与参数数量不一致")
        converted = []
        for spec, value in zip(specs, values):
            if type(value) not in (int, float, bool) or not math.isfinite(value):
                raise ValueError("printf 只接受有限数值参数")
            conversion = spec[-1]
            converted.append(int(value) if conversion in "diuoxX" else float(value))
        try:
            line = format_string % tuple(converted)
        except (TypeError, ValueError, OverflowError) as failure:
            raise ValueError(f"printf 格式错误：{failure}") from failure
        self.console.append_task_log(line[:500])
        return 0

    @staticmethod
    def pid(error):
        # Default P-only tuning. Error is normalized to the frame width.
        return min(30, max(-30, error * 90))

    def gimbal(self, angle):
        if not math.isfinite(angle) or not 0 <= angle <= 180:
            raise ValueError("云台角度须在 0–180°")
        with self.console.lock:
            self.check()
            self.console.link.set_servo(1, round(angle))

    def gripper(self, angle):
        if not math.isfinite(angle) or not 0 <= angle <= 90:
            raise ValueError("夹爪闭合角度须在 0–90°")
        left = round(angle)
        self.motor(0, 0)
        with self.console.lock:
            self.check()
            link = self.console.link
            if left == 90:
                link.close_claws()
            else:
                link.set_servo(2, left)
                link.set_servo(3, 180 - left)

    def move_point(self, forward_cm, right_deg):
        if any(not math.isfinite(v) for v in (forward_cm, right_deg)) or abs(forward_cm) > 100 or abs(right_deg) > 180:
            raise ValueError("单次 move_point 最大 100 cm、180°")
        ticks_per_mm = 1560 / (math.pi * 70)
        turn = math.radians(right_deg) * 75 * ticks_per_mm
        travel = forward_cm * 10 * ticks_per_mm
        for label, left, right in (("编码器闭环转向", turn, -turn), ("编码器闭环直行", travel, travel)):
            if max(abs(left), abs(right)) < 3:
                continue
            self.motor(0, 0)
            with self.console.lock:
                self.console.status["stage"] = label
                start = self.feedback()
            deadline = time.monotonic() + 12
            while time.monotonic() < deadline:
                with self.console.lock:
                    sample = self.feedback()
                signs = ENCODER_FORWARD_SIGNS
                errors = (left - signs[0] * (sample.left_count - start.left_count),
                          right - signs[1] * (sample.right_count - start.right_count))
                if max(map(abs, errors)) <= 12:
                    self.motor(0, 0)
                    break
                self.motor_rpm(*(0 if abs(e) <= 12 else math.copysign(min(30, max(8, abs(e) * 0.2)), e)
                             for e in errors))
            else:
                self.motor(0, 0)
                raise RuntimeError(f"{label}超时")
