"""Deterministic UI driver. No simulator or graphics context required."""
from datetime import datetime
from io import BytesIO
from threading import Event, Lock

from PIL import Image, ImageDraw, ImageFont

from shared.objects import GSO_LAYOUTS
from shared.schemas import (
    ActionResult, ArmState, Camera, CameraView, GripperRequest, RobotBackend, RobotState,
    Scene, StepRequest, TaskObject,
)


class MockRobotBackend(RobotBackend):
    def __init__(self):
        self._lock = Lock()
        self._font = ImageFont.load_default(size=18)
        self.reset("single_pick_place")

    def state(self) -> RobotState:
        with self._lock:
            return self._state.model_copy(deep=True)

    def reset(self, scene: Scene) -> ActionResult:
        with self._lock:
            items = [TaskObject(id=k, name=name, xyz_mm=(1000*x, 1000*y, 25))
                     for k, (name, x, y) in GSO_LAYOUTS.get(scene, {}).items()]
            if not items:
                y = 180 if scene == 'single_pick_place' else 100
                items = [TaskObject(id='cube', name='橙色积木', xyz_mm=(60, y, 20))]
            self._state = RobotState(
                left=ArmState(xyz_mm=(0, 180, 200), rpy_deg=(0, 0, 0), jaw_mm=100),
                right=ArmState(xyz_mm=(0, -180, 200), rpy_deg=(0, 0, 0), jaw_mm=100),
                objects=items,
                object_mm=items[0].xyz_mm,
                scene=scene,
                camera_views={
                    "head_overview": CameraView(right=(0, -.5, 0), down=(-.27, 0, 0)),
                    "table_side": CameraView(right=(0, -.5, 0), down=(0, 0, -.45)),
                },
            )
        return ActionResult()

    def _move(self, arm, field, target, cancel):
        pose = getattr(self._state, arm)
        start = getattr(pose, field)
        for i in range(1, 9):
            if cancel.wait(0.01):
                return ActionResult(ok=False, code="ESTOP_ACTIVE", message="Motion stopped")
            with self._lock:
                if field == "jaw_mm":
                    pose.jaw_mm = start + (target - start) * i / 8
                else:
                    setattr(pose, field, tuple(a + (b - a) * i / 8 for a, b in zip(start, target)))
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
