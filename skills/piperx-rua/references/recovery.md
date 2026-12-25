# 停止与诊断（不重发）

在仓库根目录，`$py = '.\.venv\Scripts\python.exe'`，`$cli = '.\skills\piperx-rua\cli.py'`。

`executed=true` 表示已进入执行（可能仅近拍或中途失败），不代表移动成功。`false` 是未执行，`null` 或缺失视为未知。`last_arm`、`last_stage` 表示最后尝试的阶段；`scan_arm` 为近拍臂。`PLACEMENT_UNCONFIRMED` 不等于未放下。不要靠重发获取详情。

排障时 `diagnostics <diagnostics_id> --section steps` 只读本地回执。按需将 `steps` 替换为 `inspection`、`grasp`、`verification`；省略 section 返回完整响应。外层 ok 只说明读取成功。`diagnostics_unavailable` 表示未能存档。无记录不代表没动。

- 运动异常、碰撞风险或人要求停止：立即 `& $py $cli estop`。超时或断线不能假设已停，禁止重发动作；检查监控页和 `state`。人工确认前保持锁存。
- 预检失败时报告 `failed_waypoint_idx` 和 `reason`，等待人工确认。禁止读场景源码、日志、`object_mm`、`objects`、`qpos` 或真值标签来定位、判断成功或绕过碰撞检查。
- 可用 `gripper --arm right --action set --opening <mm>` 指定 0–100 mm 开度。`reset [--scene <name>]` 会清空现场并解除锁存，只在明确获准时使用。场景名：`single_pick_place`、`bimanual_handover`、`gso_semantic_sorting`、`gso_bimanual_handover`。
