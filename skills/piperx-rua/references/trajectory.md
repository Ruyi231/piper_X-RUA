# 用 6DOF 位姿编排当前段

Agent 自选动作和段末，短任务可单段完成。后续依赖实测反馈时仅编排到下一个可稳定保持、能重新观察的状态，不假定接手成功或虚构后续路径。不要拆成试探性点动。初次抓取复用 [目标分析](perception.md) 返回的 `frame_id`、截面和 [夹姿](grasp.md)；空爪接触看 [contact.md](contact.md)。不追加近拍，不逐步试路。只有当前帧有效，运动后不能复用该帧。

## 坐标与动作

- 世界系 +X 向桌面深处、+Y 向左、+Z 向上，位置 mm，外禀 XYZ 姿态 deg，速度 m/s。TCP 局部 ±Y 对夹、−Z 接近。每段按实测净空、物体朝向和授权选择目标位置与朝向，不把表面坐标当 TCP，不把未知角度填零。
- `move_pose` 强制 6DOF：`target_xyz_mm`、`target_rpy_deg` 均为必填三元数组，TCP 直线插值，姿态 SLERP。可代替 `move_linear` 表达强制姿态。即使保持朝向也显式写出该姿态。`move_arc` 同样写目标位姿并自选 `clearance_mm`；`move_spline` 支持连续转弯，各 `waypoints` 写 `xyz_mm` 和 `rpy_deg`。
- 核对整条路径上指垫、指杆、掌部、双臂连杆和负载的扫掠净空，包括释放和回程。嵌套取物须分清目标露出面和容器边界。不把遮挡当空闲空间，不擅自旋转、释放负载或改变指定路径。
- `gripper` 的 `set` 配 `opening_mm` 表示预开度；`close` 每次抓取只发一次，由控制器限力找正并等待稳定接触，不预设夹紧宽度。只在获准释放时写 `open`。

## 动作归属

`arm` 为程序默认臂，动作可显式覆盖；无默认臂则逐项必填。Agent 选定的工作臂不是用户指定的限制，也不自动授予对侧权限。用户限定单臂时不得调动另一臂。双臂均获准时，是否需要空臂配合、何时移动及移动到哪里由 Agent 决定。动作按列表串行，配合避让不等于 [同物交接](bimanual.md)。

## 字段示例（仅构造，不是动作顺序）

Python：`rua.move_pose(xyz, rpy, arm=arm)`，夹爪动作如 `dict(type='gripper', arm=arm, action='set', opening_mm=opening)`。用 `rua.plan(actions, arm=arm, finish=finish)` 封装末段；非末段用 `rua.segment(actions, arm=arm)`，不追加回位。导入与提交见 [分段预检](compare.md)。

PowerShell 等价动作字段，`$actions` 由 Agent 自行编排：

```powershell
$pose = @{type='move_pose'; arm=$arm; target_xyz_mm=$xyz; target_rpy_deg=$rpy}
$jaw = @{type='gripper'; arm=$arm; action='set'; opening_mm=$opening}
$plan = @{arm=$arm; actions=$actions; finish=$finish}
```

**收尾也要规划**：末段显式指定 `finish='home'`，仅本段参与臂回标称 TCP，不重置夹爪。若前段参与臂也应回位，放稳后在末段显式加入该臂的 `return_home`。仅明确指定其他终态或有连续操作才按 [收尾规则](compare.md) 改变。持物等待和纯移动不附加回位。`standby` 是待机，`retreat` 是上退，均非 Home。未确认释放、失败或急停不补发回位，禁止用复位代替回位。

用 `compare-programs` 同帧预检本段全部动作，单案也传数组。`check-program` 等价 `preview`，仅预览，不授予提交权限。获准后只执行通过的本段一次，提交时不改臂、姿态、动作或 `finish`。失败按 [停止规则](recovery.md) 处理；成功后用新图核对物品和终态，接触或开度不能证明身份。
