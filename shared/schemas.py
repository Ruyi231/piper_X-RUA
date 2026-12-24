"""Shared wire models and synchronous driver boundary (mm, degrees)."""
from abc import ABC, abstractmethod
from threading import Event
from typing import Annotated, Literal, get_args

from pydantic import BaseModel, ConfigDict, Field, StrictBool, model_validator

Arm = Literal["left", "right"]
Scene = Literal["single_pick_place", "bimanual_handover", "gso_semantic_sorting", "gso_bimanual_handover"]
Camera = Literal["head_overview", "table_side", "left_wrist", "right_wrist"]
CAMERAS = get_args(Camera)
Mode = Literal["manual", "skydive"]
Code = Literal["OK", "LIMIT_CLAMPED", "STEP_LIMIT", "WORKSPACE_LIMIT", "SELF_COLLISION",
               "TABLE_COLLISION", "OBSTACLE_COLLISION", "JOINT_LIMIT", "IK_UNREACHABLE",
               "TRACKING_ERROR", "BUSY", "ESTOP_ACTIVE", "TRAJECTORY_LIMIT", "UNSUPPORTED", "STALE_FRAME",
               "SEGMENTATION_FAILED", "GRIPPER_CLEARANCE", "INVALID_DESTINATION",
               "NO_GRASP", "GRASP_FAILED", "GRASP_LOST", "RELEASE_FAILED", "SENSOR_ERROR", "PLACEMENT_UNCONFIRMED"]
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


class GraspOptions(Model):
    arm: Arm
    grasp_part: Literal['auto', 'body', 'handle'] = 'auto'
    strategy: Literal['auto', 'top', 'tilted', 'side'] = 'auto'
    clearance_mm: float = Field(default=80., strict=True, ge=40, le=180)
    return_home: StrictBool = True
    keep_upright: StrictBool = True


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
    type: Literal['assert_grasp', 'return_home']


class SequenceRequest(Model):
    arm: Arm
    actions: list[Annotated[Arc | Linear | Grip | Guard, Field(discriminator='type')]] = Field(min_length=1, max_length=24)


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
    camera_views: dict[Literal["head_overview", "table_side"], CameraView] = Field(default_factory=dict)


class ActionResult(Model):
    ok: bool = True
    code: Code = "OK"
    message: str = "OK"
    pos_err_mm: float | None = None
    rot_err_deg: float | None = None
    limit_joints: tuple[str, ...] = ()


class SkillResult(ActionResult):
    selected_arm: Arm | None = None
    verification: dict | None = None
    grasp: dict | None = None
    steps: list[dict] = Field(default_factory=list)
    failed_index: int | None = None
    planning_ms: float = 0


class SkillResponse(SkillResult):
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
