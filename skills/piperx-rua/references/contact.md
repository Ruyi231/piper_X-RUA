# 空爪限力接触：move_guarded

仅明确授权接触时使用。Agent 从当帧 RGB-D 选择获准空臂、接触部位、接近位姿、开度、端点、撤离距离与力限。不依据名称推断方向、行程或动作顺序。不能确认目标、可用净空、允许的受力或终点即停。

1. 用 [固定视图测量](perception.md) 的 `pixel2world`、`measure` 或 `cloud` 找到**实际指垫将扫过**的可见表面 `surface_xyz_mm`。按当前开度和旋转后的两块指垫分别核对，不选任意物体中心、爪间空隙或被挡住的点。
2. 先在同一程序里用 `move_pose` 明确接近点和姿态。空爪不要求收拢；若需改变开度，预先显式写 `gripper` 的 `set`。`move_guarded` 保持接近时的姿态和开度，不再传 RPY，也不闭爪。接近与撤离通道都须有净空。
3. `target_xyz_mm` 是 TCP 端点，不是表面点。从接近点到端点走三维直线，行程 3–200 mm；到端点沿来路撤 `retract_mm`（必填，2 mm 至行程全长）。下一段从撤后位置起算。接触和脱离在同一段。后续依赖接触结果时，可在稳定脱离后结束本段，重新观察再规划。
4. `force_limit_n` 必填，0.5–12 N，超限立即停。可选 `max_speed_mps` 为 0.005–0.08 m/s。`contact_radius_mm` 可选 5–47 mm，默认 24 mm；局部 RGB-D 指垫接触放行和首次触碰检查都以实测表面点为中心、用此半径。不能放大范围绕过障碍；不放行指杆或掌部接触。

```python
# 仅构造；所有参数由 Agent 从当帧证据及授权确定。导入见 compare.md。
plan = rua.plan([
    rua.move_pose(entry_xyz, entry_rpy),
    rua.move_guarded(surface_xyz, end_xyz, retract_mm=retract, force_limit_n=limit,
                     contact_radius_mm=radius, max_speed_mps=speed),
], arm=arm, finish='home')
```

按 [比较与提交](compare.md) 同帧预检，检查 `runtime_checks` 中的 `contact`。末段将回 Home 一起预检。仅用户明确要求留位或有连续操作才按 compare.md 指定例外，禁止为绕过预检而省略回程。获准后仅提交通过的本段一次。实际必须接触且脱离；核对 `contacts` 或本地 `steps[].contact` 的样本、峰值力和 `released`。`released=true` 仅表示脱离接触。`arm_finish` 的 `local_retract` 仅表示沿来路局部退开，不能称已撤出工作区或归位；须逐臂检查 `home_verified`。无接触、未脱离、过载、失联或结果未知立即[停止](recovery.md)，不补动作。反馈和程序 OK 都不能证明任务成功；看新图核对终态，不能从静态图推断未观测到的顺序。
