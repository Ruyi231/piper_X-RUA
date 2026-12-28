# 从 6DOF 位姿编排完整程序

普通抓放和复杂任务都由 Agent 写整案。抓取复用 [目标分析](perception.md) 返回的 `frame_id`、截面和 [夹姿](grasp.md)；空爪接触看 [contact.md](contact.md)。不追加近拍，不逐步试路。只有当前帧有效，运动后不能复用该帧。

## 坐标与动作

- 世界系 +X 向桌面深处、+Y 向左、+Z 向上，位置 mm，外禀 XYZ 姿态 deg，速度 m/s。TCP 局部 ±Y 对夹、−Z 接近。每段按实测净空、物体朝向和授权选择目标位置与朝向，不把表面坐标当 TCP，不把未知角度填零。
- `move_pose` 强制 6DOF：`target_xyz_mm`、`target_rpy_deg` 均为必填三元数组，TCP 直线插值，姿态 SLERP。可代替 `move_linear` 表达强制姿态。即使保持朝向也显式写出该姿态。`move_arc` 同样写目标位姿并自选 `clearance_mm`；连续转弯用一个 `move_spline`，各 `waypoints` 写 `xyz_mm` 和 `rpy_deg`。
- 先检查开爪、接近、对夹和提离的指垫、指杆与掌部净空，再检查搬运时负载和另一臂的通道，最后核对释放与撤离。仅取嵌套物时测露出部分和口沿，先提离再横移。不得擅自旋转负载、松爪或移动未授权臂。不同臂的动作也按列表顺序串行，见 [交接](bimanual.md)。
- `gripper` 用 `set` 和 `opening_mm` 设预开度；`close` 仅一次，控制器限力找正并等待稳定接触，不预设夹紧宽度；仅已授权释放时写 `open`。程序中 `arm` 为默认臂，逐项可覆盖；无默认臂时逐项必填。

## 仅构造，不执行

以下仅展示手写计划的字段；按任务增删动作。所有位置、姿态、开度、路线和收尾均由 Agent 依据本轮观测与授权确定，不照搬动作顺序。Python 导入见 [compare.md](compare.md)。

```python
actions = [
    dict(type='gripper', action='set', opening_mm=opening),
    rua.move_pose(entry_xyz, entry_rpy),
    rua.move_pose(grasp_xyz, grasp_rpy),
    dict(type='gripper', action='close'),
    rua.move_pose(lift_xyz, lift_rpy),
    *carry_moves,
    rua.move_pose(release_xyz, release_rpy),
    dict(type='gripper', action='open'),
    rua.move_pose(exit_xyz, exit_rpy),
]
plan = rua.plan(actions, arm=arm, finish=finish)
```

PowerShell 等价字段（`$actions` 中的每个动作都使用当前测量值，`$carryMoves` 为 Agent 编写的完整搬运段）：

```powershell
$actions = @(
  @{type='gripper'; action='set'; opening_mm=$opening},
  @{type='move_pose'; target_xyz_mm=$entry; target_rpy_deg=$entryRPY},
  @{type='move_pose'; target_xyz_mm=$pick; target_rpy_deg=$pickRPY},
  @{type='gripper'; action='close'},
  @{type='move_pose'; target_xyz_mm=$lift; target_rpy_deg=$liftRPY}
) + $carryMoves + @(
  @{type='move_pose'; target_xyz_mm=$release; target_rpy_deg=$releaseRPY},
  @{type='gripper'; action='open'},
  @{type='move_pose'; target_xyz_mm=$exit; target_rpy_deg=$exitRPY}
)
$plan = @{arm=$arm; actions=$actions; finish=$finish}
```

**收尾也要规划**：显式指定 `finish`，不要依赖隐式回位。`hold` 保留末位（包括指定终姿或持物等待）；授权回位用 `finish='home'` 或显式 `return_home` 动作。另可选 `standby` 待机、`retreat` 上退。自行写收尾路径时用 `hold`，不再追加动作。未确认释放、失败或急停不补发回位，禁止用复位代替回位。

按 [完整方案对比](compare.md) 做同帧整案几何预检。`check-program` 等价 `preview`，仅预览单条轨迹，不能代替整案比较。保持原臂、姿态、动作和 `finish`，获准后只执行通过的整案一次。失败按 [停止规则](recovery.md) 处理；成功后用新图核对物品和终态，接触或开度不能证明身份。
