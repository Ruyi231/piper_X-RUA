"""Shared wire models and synchronous driver boundary (mm, degrees)."""
from abc import ABC, abstractmethod
from threading import Event
from typing import Annotated, Literal, get_args

from pydantic import BaseModel, ConfigDict, Field, StrictBool, model_validator

from shared.inspection import inspection_issue

Arm = Literal["left", "right"]
Scene = Literal["single_pick_place", "bimanual_handover", "gso_semantic_sorting", "gso_bimanual_handover",
                "gso_relayout", "push_target", "rail_slider", "button_sequence",
                "kitchen_breakfast", "kitchen_canister", "pantry_drawer", "pantry_shelf",
                "workshop_bridge", "workshop_keying"]
Camera = Literal["head_overview", "table_side", "left_wrist", "right_wrist"]
CAMERAS = get_args(Camera)
Mode = Literal["manual", "skydive"]
Code = Literal["OK", "INVALID_REQUEST", "LIMIT_CLAMPED", "STEP_LIMIT", "WORKSPACE_LIMIT", "SELF_COLLISION",
               "TABLE_COLLISION", "OBSTACLE_COLLISION", "JOINT_LIMIT", "IK_UNREACHABLE",
               "TRACKING_ERROR", "BUSY", "ESTOP_ACTIVE", "TRAJECTORY_LIMIT", "UNSUPPORTED", "STALE_FRAME",
               "EMPTY_SELECTION", "INSUFFICIENT_POINTS", "SEGMENTATION_FAILED", "GRIPPER_CLEARANCE", "INVALID_DESTINATION",
               "NO_GRASP", "PAYLOAD_UNVERIFIED", "GRASP_FAILED", "GRASP_LOST", "CONTACT_MISSED",
               "RELEASE_FAILED", "SENSOR_ERROR", "PLACEMENT_UNCONFIRMED"]
Vec3 = tuple[float, float, float]


class Model(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)


Number = Annotated[float, Field(strict=True, ge=-1e6, le=1e6)]
Coordinates = tuple[Number, Number, Number]
Duration = Annotated[float, Field(strict=True, gt=0, le=120)]


class Waypoint(Model):
    xyz_mm: Coordinates
    rpy_deg: Coordinates | None = None


class CheckRequest(Model):
    arm: Arm
    waypoints: list[Waypoint] = Field(min_length=1, max_length=64)


class TrajectoryRequest(CheckRequest):
    duration_s: Duration | None = None
    max_speed_mps: float = Field(default=.25, strict=True, gt=0, le=.5)


class ArcRequest(Model):
    arm: Arm
    target_xyz_mm: Coordinates
    target_rpy_deg: Coordinates | None = None
    clearance_mm: float = Field(default=80., strict=True, ge=0, le=420)
    duration_s: Duration | None = None


class ObserveRequest(Model):
    overlay_grid: bool = True


class PixelRequest(Model):
    cam_id: Camera
    u: int = Field(strict=True, ge=0, lt=640)
    v: int = Field(strict=True, ge=0, lt=480)
    patch_radius: int = Field(default=2, strict=True, ge=0, le=16)
    frame_id: str | None = Field(default=None, max_length=64)


class TrajectoryProgress(Model):
    arm: Arm
    progress: float = Field(ge=0, le=1)
    duration_s: float


class StepRequest(Model):
    arm: Arm
    mode: Literal["translate", "rotate"]
    axis: Literal["x", "y", "z"]
    delta: float = Field(strict=True)


class GripperRequest(Model):
    arm: Arm
    action: Literal["open", "close", "set"]
    opening_mm: float | None = Field(default=None, strict=True, ge=0, le=100)

    @model_validator(mode="after")
    def check_set(self):
        if self.action == "set" and self.opening_mm is None:
            raise ValueError("set requires opening_mm")
        return self

    @property
    def target_mm(self) -> float:
        if self.action == "set":
            return float(self.opening_mm)
        return 100.0 if self.action == "open" else 0.0


Pixel = tuple[Annotated[int, Field(strict=True, ge=0, lt=640)],
              Annotated[int, Field(strict=True, ge=0, lt=480)]]


Finish = Literal['home', 'standby', 'retreat', 'hold']


class GraspOptions(Model):
    arm: Arm
    grasp_part: Literal['auto', 'body', 'handle'] = 'auto'
    strategy: Literal['auto', 'top', 'tilted', 'side'] = 'auto'
    clearance_mm: float = Field(default=80., strict=True, ge=40, le=180)
    return_home: StrictBool = True
    finish: Finish | None = None
    keep_upright: StrictBool = True

    @property
    def end_policy(self):
        return self.finish or ('home' if self.return_home else 'retreat')

    @model_validator(mode='after')
    def consistent_end(self):
        if not self.return_home and self.finish not in (None, 'retreat'):
            raise ValueError('Conflicting return_home and finish options')
        return self


class GraspRequest(GraspOptions):
    frame_id: str = Field(min_length=1, max_length=64)
    target_uv: Pixel


class NamedPickRequest(GraspOptions):
    target: Literal['blue_mug', 'orange_cube']
    destination: Literal['storage_box']


class PickRequest(GraspRequest):
    destination_uv: Pixel


class TidyRequest(PickRequest):
    arm: Literal['auto', 'left', 'right'] = 'auto'
    # Additional camera motion requires explicit admission, never implied by a photo.
    scan: Literal['off', 'auto', 'always'] = 'off'


class Linear(Model):
    type: Literal['move_linear']
    target_xyz_mm: Coordinates
    target_rpy_deg: Coordinates | None = None


class Arc(Linear):
    type: Literal['move_arc']
    clearance_mm: float = Field(default=80., strict=True, ge=0, le=420)


class Grip(Model):
    type: Literal['gripper']
    action: Literal['open', 'close', 'set']
    opening_mm: float | None = Field(default=None, strict=True, ge=0, le=100)

    @model_validator(mode='after')
    def require_width(self):
        if (self.action == 'set') != (self.opening_mm is not None):
            raise ValueError('Only set requires opening_mm')
        return self


class Guard(Model):
    type: Literal['assert_grasp', 'return_home', 'standby', 'retreat']


class SequenceRequest(Model):
    arm: Arm
    actions: list[Annotated[Arc | Linear | Grip | Guard, Field(discriminator='type')]] = Field(min_length=1, max_length=24)


FrameId = Annotated[str, Field(min_length=1, max_length=64)]
Speed = Annotated[float, Field(strict=True, gt=0, le=.5)]
Width = Annotated[float, Field(strict=True, ge=2, le=98)]
Bearing = Annotated[float, Field(strict=True, ge=-180, le=180)]


class AnalyzeRegionRequest(Model):
    frame_id: FrameId
    target_uv: Pixel
    suggest_grasps: StrictBool = False
    scan: Literal['off', 'auto', 'always'] = 'off'
    arm: Literal['auto', 'left', 'right'] | None = None
    view_yaw_deg: Bearing | None = None
    view_yaws_deg: tuple[Bearing, Bearing] | None = None

    @model_validator(mode='after')
    def authorized_arm(self):
        problem = inspection_issue(self.scan, self.arm, self.view_yaw_deg, self.view_yaws_deg)
        if problem:
            raise ValueError(problem)
        return self


class RegionRequest(Model):
    frame_id: FrameId
    cam_id: Camera
    roi: tuple[Pixel, Pixel]
    z_range_mm: tuple[Number, Number] | None = None
    stride: int = Field(default=4, strict=True, ge=1, le=64)

    @model_validator(mode='after')
    def bounds(self):
        (x, y), (u, v) = self.roi
        if x > u or y > v or (self.z_range_mm and self.z_range_mm[0] > self.z_range_mm[1]):
            raise ValueError('ROI and height range must be ordered')
        return self


class GraspPose(Model):
    xyz_mm: Coordinates
    rpy_deg: Coordinates
    opening_mm: float = Field(strict=True, gt=2, le=100)
    expected_width_mm: Width | None = None


class EvaluateGraspRequest(GraspPose):
    arm: Arm | None = None
    frame_id: FrameId


class EvaluateGraspsRequest(Model):
    arm: Arm
    frame_id: FrameId
    candidates: list[GraspPose] = Field(min_length=1, max_length=32)


class InspectGraspsRequest(EvaluateGraspsRequest):
    target_uv: Pixel


class ProgramLine(Linear):
    arm: Arm | None = None
    max_speed_mps: Speed = .25
    duration_s: Duration | None = None


class ProgramPose(ProgramLine):
    """An explicit 6-DOF target; omitted attitude is never interpreted as vertical."""
    type: Literal['move_pose']
    target_rpy_deg: Coordinates


class ProgramArc(Arc):
    arm: Arm | None = None
    max_speed_mps: Speed = .25
    duration_s: Duration | None = None


class Spline(Model):
    arm: Arm | None = None
    type: Literal['move_spline']
    waypoints: list[Waypoint] = Field(min_length=1, max_length=64)
    max_speed_mps: Speed = .25
    duration_s: Duration | None = None


class GuardedMove(Model):
    """A bounded translation and withdrawal, preserving the incoming TCP frame."""
    type: Literal['move_guarded']
    arm: Arm | None = None
    surface_xyz_mm: Coordinates
    target_xyz_mm: Coordinates
    retract_mm: float = Field(strict=True, ge=2, le=200)
    force_limit_n: float = Field(strict=True, ge=.5, le=12)
    contact_radius_mm: float = Field(default=24., strict=True, ge=5, le=47)
    max_speed_mps: float = Field(default=.045, strict=True, ge=.005, le=.08)


class ContactStroke(Model):
    type: Literal['push', 'press']
    arm: Arm | None = None
    surface_xyz_mm: Coordinates
    target_xyz_mm: Coordinates
    max_speed_mps: float = Field(default=.045, strict=True, ge=.005, le=.08)


class ProgramGrip(Grip):
    arm: Arm | None = None
    expected_width_mm: Width | None = None
    min_opening_mm: Width | None = None
    receive_from: Arm | None = None
    release_to: Arm | None = None
    until: Literal['stable_contact'] | None = None
    require_tracked_payload: StrictBool = False

    @model_validator(mode='after')
    def check_contact(self):
        if self.require_tracked_payload and (self.action != 'close' or self.receive_from):
            raise ValueError('Only an initial close can require tracked pickup geometry')
        if self.release_to and self.action != 'open':
            raise ValueError('Only open accepts release_to')
        if self.action == 'close':
            if (self.min_opening_mm is not None and self.expected_width_mm is not None and
                    self.min_opening_mm > self.expected_width_mm):
                raise ValueError('min_opening_mm exceeds expected_width_mm')
        elif any(v is not None for v in (self.expected_width_mm, self.until, self.receive_from, self.min_opening_mm)):
            raise ValueError('Only close accepts contact parameters')
        return self


class ProgramGuard(Guard):
    arm: Arm | None = None


class ProgramPlan(Model):
    # A raw action list grants no implicit motion. The task client resolves its
    # default once, before submission, for both comparison and execution.
    finish: Finish = 'hold'
    arm: Arm | None = None
    actions: list[Annotated[ProgramArc | ProgramLine | ProgramPose | Spline | GuardedMove | ContactStroke | ProgramGrip | ProgramGuard,
                            Field(discriminator='type')]] = Field(min_length=1, max_length=24)

    @model_validator(mode='after')
    def budget(self):
        if sum(len(a.waypoints) for a in self.actions if isinstance(a, Spline)) > 128:
            raise ValueError('Program exceeds 128 spline waypoints')
        if any(not (a.arm or self.arm) for a in self.actions):
            raise ValueError('Specify an arm per action or a default arm')
        # A segment may begin mid-task. Only reject contradictions visible
        # here; actual starting contacts must be checked by the driver.
        closed = set()
        had_close = False
        released = set()
        for a in self.actions:
            if not isinstance(a, ProgramGrip):
                continue
            arm = a.arm or self.arm
            if a.action != 'close':
                if a.release_to and (a.release_to == arm or a.release_to in released or arm in released):
                    raise ValueError('release_to requires two distinct holding arms')
                closed.discard(arm)
                released.add(arm)
                continue
            if a.receive_from:
                if a.receive_from == arm or a.receive_from in released:
                    raise ValueError('receive_from must name the other, still holding arm')
                closed.add(a.receive_from)
            if arm in closed or (had_close and not a.receive_from):
                raise ValueError('A second grip requires an explicit same-load receive')
            had_close = True
            closed.add(arm)
            released.discard(arm)
        return self

    @property
    def pickup_arm(self) -> Arm | None:
        for a in self.actions:
            if isinstance(a, ProgramGrip) and a.action == 'close' and not a.receive_from:
                return a.arm or self.arm
        return None


class ProgramRequest(ProgramPlan):
    frame_id: FrameId


class CompareProgramsRequest(Model):
    preflight: Literal['geometry', 'physics'] = 'geometry'
    frame_id: FrameId
    programs: list[ProgramPlan] = Field(min_length=1, max_length=4)

    @model_validator(mode='after')
    def geometric_evidence_only(self):
        if self.preflight == 'physics' and any(isinstance(a, ProgramGrip) and a.require_tracked_payload
                                               for plan in self.programs for a in plan.actions):
            raise ValueError('Physics diagnostics cannot certify RGB-D pickup evidence')
        return self


class SkillProgress(Model):
    arm: Arm
    stage: str
    index: int
    count: int


class ResetRequest(Model):
    scene: Scene | None = None


class EstopRequest(Model):
    active: StrictBool


class ModeRequest(Model):
    control_mode: Mode


class EpisodeStart(Model):
    task_name: str = Field(min_length=1, max_length=128)
    notes: str = Field(default="", max_length=2048)


class EpisodeStop(Model):
    success: StrictBool
    notes: str = Field(default="", max_length=2048)


class EpisodeStarted(Model):
    episode_id: str


class EpisodeSummary(EpisodeStarted):
    total_steps: int
    elapsed_ms: float
    rejected: int
    success_rate: float
    success: bool


class ArmState(Model):
    xyz_mm: Vec3
    rpy_deg: Vec3
    jaw_mm: float


class CameraView(Model):
    """Image basis after mirroring. No forward vector denotes an affine mock view."""
    origin_mm: Vec3 = (0, 0, 0)
    right: Vec3
    down: Vec3
    forward: Vec3 | None = None


class TaskObject(Model):
    id: str
    name: str
    xyz_mm: Vec3
    in_box: bool = False
    released_in_box: bool = False


class RobotState(Model):
    left: ArmState
    right: ArmState
    scene: Scene
    skill: SkillProgress | None = None
    trajectory: TrajectoryProgress | None = None
    object_mm: Vec3 | None = None
    objects: list[TaskObject] = Field(default_factory=list)
    in_box: bool = False
    task_success: bool = False
    task_progress: float = Field(default=0., ge=0., le=1.)
    task_checks: dict[str, bool] = Field(default_factory=dict)
    camera_views: dict[Literal["head_overview", "table_side"], CameraView] = Field(default_factory=dict)


class ActionResult(Model):
    ok: bool = True
    code: Code = "OK"
    message: str = "OK"
    pos_err_mm: float | None = None
    rot_err_deg: float | None = None
    limit_joints: tuple[str, ...] = ()
    collision: dict | None = None


class SkillResult(ActionResult):
    selected_arm: Arm | None = None
    inspection: dict | None = None
    verification: dict | None = None
    grasp: dict | None = None
    steps: list[dict] = Field(default_factory=list)
    failed_index: int | None = None
    failed_waypoint_idx: int | None = None
    failed_arm: Arm | None = None
    failed_stage: str | None = None
    failure_phase: str | None = None
    planning_ms: float = 0


class SkillResponse(SkillResult):
    step_ms: float


class ProgramResult(SkillResult):
    # Execution only; never inferred from a successful preview or release.
    arm_finish: dict[Arm, dict] | None = None
    grip_state: dict | None = None
    preflight: Literal['geometry', 'physics'] | None = None
    geometry: dict | None = None
    evaluations: list[dict] | None = None
    obstruction: dict | None = None
    preview: list[dict] | None = None


class ProgramResponse(ProgramResult):
    step_ms: float


class Reachability(ActionResult):
    reachable: bool
    failed_waypoint_idx: int | None = None
    reason: str | None = None
    max_pos_err_mm: float = 0.
    max_rot_err_deg: float = 0.
    duration_s: float | None = None


class PlanResponse(Reachability):
    step_ms: float


class State(RobotState):
    runtime: Literal['sim', 'shadow'] = 'sim'
    motion_enabled: bool = True
    online: bool = True
    control_mode: Mode = "manual"
    estop: bool = False
    busy: bool = False
    fps: float = 0
    last_step_ms: float = 0
    command_age_s: float | None = None
    last_action: ActionResult = Field(default_factory=ActionResult)


class ActionResponse(ActionResult):
    step_ms: float
    state: State


class RobotBackend(ABC):
    """Drivers own physical state. The service owns admission and cancellation."""

    @abstractmethod
    def state(self) -> RobotState: ...

    @abstractmethod
    def reset(self, scene: Scene) -> ActionResult: ...

    @abstractmethod
    def step(self, req: StepRequest, cancel: Event) -> ActionResult: ...

    @abstractmethod
    def gripper(self, req: GripperRequest, cancel: Event) -> ActionResult: ...

    @abstractmethod
    def render(self, camera: Camera) -> bytes: ...

    @abstractmethod
    def close(self) -> None: ...
