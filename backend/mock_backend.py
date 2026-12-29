"""Deterministic UI driver. No simulator or graphics context required."""
from datetime import datetime
from io import BytesIO
from math import dist, hypot, sqrt
from threading import Event, Lock
from time import monotonic

from PIL import Image, ImageDraw, ImageFont

from shared.objects import GSO_BINS, GSO_LAYOUTS, WORK_ITEMS
from shared.schemas import (
    ActionResult, ArmState, Camera, CameraView, GripperRequest, RobotBackend, RobotState,
    Scene, StepRequest, TaskObject,
)


# Millimetre fixtures for the UI. No simulator, scene meshes or physics imports.
PUCK_START, PUCK_GOAL = (-65, -75, 12), (-65, 75)
PUCK_RADIUS, RING_RADIUS = 32, 50
RAIL_START, RAIL_END = 25, -103
STATIONS = {
    'push_target': [('puck', '珊瑚红圆盘', PUCK_START)],
    'rail_slider': [('slider', '黄色滑块', (RAIL_START, 70, 33))],
    'button_sequence': [('button_blue', '蓝色按钮', (-45, -83, 40)),
                        ('button_orange', '橙色按钮', (-45, 83, 40))],
}


def _items(scene):
    if scene in STATIONS:
        return [TaskObject(id=k, name=name, xyz_mm=p) for k, name, p in STATIONS[scene]]
    if scene in GSO_LAYOUTS or scene in WORK_ITEMS:
        layout = WORK_ITEMS.get(scene) or GSO_LAYOUTS[scene]
        return [TaskObject(id=k, name=name, xyz_mm=(1000*x, 1000*y, 25))
                for k, (name, x, y) in layout.items()]
    y = 180 if scene == 'single_pick_place' else 100
    return [TaskObject(id='cube', name='橙色积木', xyz_mm=(60, y, 20))]


def _bin(scene):
    x, y = GSO_BINS.get(scene, (0, -.1 if scene == 'single_pick_place' else -.2))
    return x * 1000, y * 1000


def _draw_table(draw, state):
    # Use the same affine projection as the head camera's TCP and axis overlay.
    def bounds(x, y, rx, ry):
        u, v = 320 - y * .5, 220 - x * .27
        return u - ry * .5, v - rx * .27, u + ry * .5, v + rx * .27

    green = '#5fe0a4'
    if state.scene == 'push_target':
        draw.ellipse(bounds(*PUCK_GOAL, RING_RADIUS, RING_RADIUS), outline=green, width=3)
    elif state.scene == 'rail_slider':
        draw.rectangle(bounds(-39, 70, 86, 39), fill='#344561', outline='#aabdd1')
        draw.rectangle(bounds(RAIL_END, 70, 22, 39), fill=green)
    elif state.scene not in STATIONS and state.scene not in WORK_ITEMS:
        draw.rectangle(bounds(*_bin(state.scene), 75, 75), fill='#614b37', outline='#efcf9f', width=3)
    colors = {'puck': '#f65249', 'slider': '#ffc431', 'button_blue': '#287eff',
              'button_orange': '#ff8821', 'blue_mug': '#43caca', 'teal_bowl': '#48c1da',
              'chocolates': '#ab6448', 'cocoa': '#ffc431'}
    for item in state.objects:
        x, y, z = item.xyz_mm
        color = colors.get(item.id, '#ff8821')
        if item.id == 'slider':
            draw.rectangle(bounds(x, y, 22, 31), fill=color)
        else:
            r = 24 if item.id.startswith('button_') and z <= 32 else 32
            draw.ellipse(bounds(x, y, r, r), fill=color, outline='white')


class MockRobotBackend(RobotBackend):
    def __init__(self):
        self._lock = Lock()
        self._font = ImageFont.load_default(size=18)
        self.reset("single_pick_place")

    def state(self) -> RobotState:
        with self._lock:
            snapshot = self._state.model_copy(deep=True)
            if self._settled_since is not None and monotonic() - self._settled_since >= .18:
                snapshot.task_success = True
                snapshot.task_progress = 1.
            return snapshot

    def reset(self, scene: Scene) -> ActionResult:
        with self._lock:
            items = _items(scene)
            self._settled_since = None
            self._phase = 0
            self._held = {}
            self._state = RobotState(
                left=ArmState(xyz_mm=(0, 180, 200), rpy_deg=(0, 0, 0), jaw_mm=100),
                right=ArmState(xyz_mm=(0, -180, 200), rpy_deg=(0, 0, 0), jaw_mm=100),
                objects=items,
                object_mm=None if scene in STATIONS or scene in WORK_ITEMS else items[0].xyz_mm,
                scene=scene,
                camera_views={
                    "head_overview": CameraView(right=(0, -.5, 0), down=(-.27, 0, 0)),
                    "table_side": CameraView(right=(0, -.5, 0), down=(0, 0, -.45)),
                },
            )
        return ActionResult()

    def _push(self, before, after):
        # The mock uses a point tool. Only a low, approaching horizontal step
        # transfers its remaining travel after contact; retracting never pulls.
        state = self._state
        slider = state.scene == 'rail_slider'
        axis = 0 if before[0] != after[0] else 1
        delta = after[axis] - before[axis]
        if not delta or (slider and axis != 0):
            return
        pos = list(state.objects[0].xyz_mm)
        offset = abs(after[1-axis] - pos[1-axis])
        if abs(after[2] - pos[2]) > (15 if slider else 12) or offset > (31 if slider else PUCK_RADIUS):
            return
        reach = 22 if slider else sqrt(PUCK_RADIUS**2 - offset**2)
        sign = 1 if delta > 0 else -1
        gap = (pos[axis] - before[axis]) * sign
        if not 0 < gap < reach + abs(delta):
            return
        pos[axis] += sign * (abs(delta) - max(0, gap - reach))
        if slider:
            pos[0] = min(RAIL_START, max(RAIL_END, pos[0]))
            distance = pos[0] - RAIL_END
            travel, tolerance = RAIL_START - RAIL_END, 4
        else:
            distance = dist(pos[:2], PUCK_GOAL)
            travel, tolerance = dist(PUCK_START[:2], PUCK_GOAL), RING_RADIUS - PUCK_RADIUS
        if tuple(pos) != state.objects[0].xyz_mm:
            state.objects[0].xyz_mm = tuple(pos)
            state.task_progress = max(0., min(.99, 1 - distance / travel))
            self._settled_since = monotonic() if distance <= tolerance else None

    def _buttons(self):
        state = self._state
        depths = []
        for button in state.objects:
            x, y, _ = button.xyz_mm
            height = min((z for u, v, z in (state.left.xyz_mm, state.right.xyz_mm)
                          if hypot(u-x, v-y) <= 31), default=48)
            depth = min(12., max(0., 48 - height))
            button.xyz_mm = (x, y, 40 - depth)
            depths.append(depth)
        # Require four distinct edges. After an invalid press both caps must rise.
        if self._phase == -1:
            if max(depths) <= 1.5:
                self._phase = 0
        elif self._phase < 4:
            active, other = depths if self._phase < 2 else reversed(depths)
            if other >= 8 or (active >= 8 and other > 1.5):
                self._phase = -1
            elif (active <= 1.5 if self._phase % 2 else active >= 8):
                self._phase += 1
        state.task_progress = max(0, self._phase) / 4
        state.task_success = self._phase == 4

    def _place(self, arm, previous_jaw):
        state = self._state
        pose = getattr(state, arm)
        if previous_jaw > 40 >= pose.jaw_mm:
            for item in state.objects:
                if item not in self._held.values() and dist(item.xyz_mm, pose.xyz_mm) <= 30:
                    self._held[arm] = item
                    break
        if arm not in self._held:
            return
        item = self._held[arm]
        x, y, z = pose.xyz_mm
        bx, by = _bin(state.scene)
        over = abs(x-bx) < 75 and abs(y-by) < 75
        if pose.jaw_mm > 40:
            del self._held[arm]
            z = (20 if item.id == 'cube' else 25) + (6 if over else 0)
        item.xyz_mm = (x, y, z)
        item.in_box = over and z <= 52
        item.released_in_box = item.in_box and arm not in self._held
        state.object_mm = state.objects[0].xyz_mm
        state.in_box = any(o.in_box for o in state.objects)
        state.task_success = any(o.released_in_box for o in state.objects)
        state.task_progress = float(state.task_success)

    def _move(self, arm, field, target, cancel):
        pose = getattr(self._state, arm)
        start = getattr(pose, field)
        for i in range(1, 9):
            if cancel.wait(0.01):
                return ActionResult(ok=False, code="ESTOP_ACTIVE", message="Motion stopped")
            with self._lock:
                before, jaw = pose.xyz_mm, pose.jaw_mm
                if field == "jaw_mm":
                    pose.jaw_mm = start + (target - start) * i / 8
                else:
                    setattr(pose, field, tuple(a + (b - a) * i / 8 for a, b in zip(start, target)))
                if self._state.scene in WORK_ITEMS:
                    # A mock cannot verify support, insertion or lid alignment.
                    continue
                if self._state.scene not in STATIONS:
                    self._place(arm, jaw)
                elif field == 'xyz_mm':
                    if self._state.scene == 'button_sequence':
                        self._buttons()
                    else:
                        self._push(before, pose.xyz_mm)
        return ActionResult()

    def step(self, req: StepRequest, cancel: Event) -> ActionResult:
        translate = req.mode == "translate"
        field = "xyz_mm" if translate else "rpy_deg"
        target = list(getattr(getattr(self.state(), req.arm), field))
        axis = "xyz".index(req.axis)
        label = ("左臂" if req.arm == "left" else "右臂") + " " + req.axis.upper()
        if abs(req.delta) > (100 if translate else 15):
            limit = "100mm" if translate else "15°"
            return ActionResult(ok=False, code="STEP_LIMIT", message=f"{label} 单步超出 {limit}")
        value = target[axis] + req.delta
        if translate:
            low, high = ((-320, 320), (-400, 400), (11, 420))[axis]
            clipped = min(high, max(low, value))
            if value != clipped:
                edge = "下限" if value < low else "上限"
                reason = f"{label}={value:g}mm，{edge} {clipped}mm"
                if clipped == target[axis]:
                    code = "TABLE_COLLISION" if axis == 2 and value < low else "WORKSPACE_LIMIT"
                    return ActionResult(ok=False, code=code, message=reason)
                target[axis] = clipped
                result = self._move(req.arm, field, target, cancel)
                return ActionResult(code="LIMIT_CLAMPED", message=reason+"，已钳位") if result.ok else result
        target[axis] = value
        return self._move(req.arm, field, target, cancel)

    def gripper(self, req: GripperRequest, cancel: Event) -> ActionResult:
        return self._move(req.arm, "jaw_mm", req.target_mm, cancel)

    def render(self, camera: Camera) -> bytes:
        state = self.state()
        image = Image.new("RGB", (640, 480), "#142337")
        draw = ImageDraw.Draw(image)
        for x in range(0, 640, 40):
            draw.line((x, 60, x, 380), fill="#26384c")
        for y in range(60, 381, 40):
            draw.line((0, y, 640, y), fill="#26384c")
        if camera == 'head_overview':
            _draw_table(draw, state)
        stamp = datetime.now().isoformat(timespec="milliseconds", sep=" ")
        draw.text((22, 20), f"MOCK  /  {camera}      {stamp}", font=self._font)
        for i, (name, color) in enumerate((("left", "#4edaca"), ("right", "#87b5ff"))):
            arm = getattr(state, name)
            x, y, z = arm.xyz_mm
            label = f"{name.upper():6}  XYZ  {x:6.1f}   {y:6.1f}   {z:6.1f} mm     Jaw  {arm.jaw_mm:.1f} mm"
            draw.text((22, 396 + 32 * i), label, font=self._font, fill=color)
            if camera.endswith("wrist") and not camera.startswith(name):
                continue
            cx, cy = 320, 220
            if view := state.camera_views.get(camera):
                cx += sum(a*b for a,b in zip(view.right, arm.xyz_mm))
                cy = (370 if camera == "table_side" else 220) + sum(a*b for a,b in zip(view.down, arm.xyz_mm))
            draw.line((120 + i * 400, 375, cx, cy), fill=color, width=15)
            gap = 6 + arm.jaw_mm * (1 if camera.endswith("wrist") else 0.4)
            draw.line((cx - gap, cy, cx + gap, cy), fill=color, width=10)
            for dx in (-gap, gap):
                draw.line((cx + dx, cy, cx + dx, cy - 45), fill=color, width=10)
        buf = BytesIO()
        image.save(buf, format="JPEG", quality=78)
        return buf.getvalue()

    def close(self) -> None:
        pass
