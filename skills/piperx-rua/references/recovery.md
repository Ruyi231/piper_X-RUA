# 停止与诊断（不重发）

在仓库根目录，`$py = '.\.venv\Scripts\python.exe'`，`$cli = '.\skills\piperx-rua\cli.py'`。

`executed=true` 表示已进入执行（可能仅近拍或中途失败），不代表移动成功。`false` 是未执行，`null` 或缺失视为未知。`last_arm`、`last_stage` 表示最后尝试的阶段；`scan_arm` 为近拍臂。`PLACEMENT_UNCONFIRMED` 不等于未放下。不要靠重发获取详情。

`state` / `look` 为 `runtime=shadow` 时仅可只读观测、几何预检及急停，不发运动、复位、近拍或物理诊断。`motion_enabled=false` 不代表获准解除锁存。

排障时 `diagnostics <diagnostics_id> --section steps` 只读本地回执。按需将 `steps` 替换为 `inspection`、`geometry`、`grasp`、`verification`；省略 section 返回完整响应。外层 ok 只说明读取成功。`diagnostics_unavailable` 表示未能存档。无记录不代表没动。

仅几何比较的本地输出丢失时，用事先保留的 ID、同一帧、原方案和相同绕行选项恢复，不发 HTTP：Python `d = rua.recover_comparison(rid, frame_id, programs, repair_retreat=allow_detour)`；PowerShell `$batch | & $py $cli recover-comparison --receipt-id $rid --frame-id $id --programs - @opts`。只读 `diagnostic_only=true` 的 `result.evaluations` 辅助离线改案；不能据此发动作。无匹配、超时、实动或状态不明就停，不猜最新文件、不重发。

- `measure` / `cloud` 只读固定视图，出错用 `diagnostics_id` 看原结果。`EMPTY_SELECTION` 表示 Z 筛选为空，不是传感故障；按 `raw_z_range_mm` 同帧调整或移除 `--z-range`。`INSUFFICIENT_POINTS` 表示局部点不足，先调 ROI 或步长；授权内且本轮尚未主动分析时，可按 [目标分析](perception.md) 补观测一次。只读或禁止近拍不得移动。`SENSOR_ERROR` 是传感故障，立即停止，不以补拍代替排障。
- `analyze-region --scan auto|always` 可能实动。成功后只复用返回的 `frame_id` 和 `geometry`；原帧及返回帧都不再补拍。主动分析失败、已拍仍不足或运动状态未知就停，不换命令追拍。
- `GRASP_FAILED` 看 `steps[].contact.outcome`：`empty` 空夹，`one_sided` 单侧受阻或未形成同物双指接触，`minimum_reached` 到显式下限，`overload` 持续过载。`jaw_mm` 是实测开度，`stop_mm:0` 是自由闭合指令，不是夹稳开度。接手失败绝不释放交出臂或重发。
- 运动异常、碰撞风险或人要求停止：立即 `& $py $cli estop`。超时或断线不能假设已停，禁止重发动作；检查监控页和 `state`。人工确认前保持锁存。
- 区分 `failure_phase/failed_stage/failed_arm` 与 `last_stage`：后者可能仅是成功的近拍回位。CLI 评估或预览的失败可读 `diagnostics <ID> --section obstruction`（批量用 `evaluations`）或 `collision`，查看干涉部件、夹爪坐标范围或涉事 TCP。
- 仅 `evaluate-grasp(s)`、`preview`、`compare-programs`，且 `executed=false`、画面有效、空闲未急停、控制权明确时，允许以下改案（合计最多三轮）：
  - 本地参数错误：必须同时有 `INVALID_REQUEST`、`failure_phase=local_validation`、`sent=false`。查看 `message` 和 `diagnostics <ID> --section issues`，按从 0 起算的方案、动作、航点和对应轴一次修完所有格式错误；保留原始测量值、帧、臂与授权。只重新离线评估、预览或比较，不直接执行。未知数值不猜、不填零。HTTP 422、超时、断线及帧失效不属于本地纠错。
  - 几何拒绝：净空不足按已测截面调整未限定的抓高、角度或开度，不反复猜高度；IK/限位改姿态或航点；交接撤离受阻先按 compare.md 查看 `repair`，修复通过才用原组替换指定一项，未通过则保留已验证前缀；交接前跨臂干涉按 compare.md 的 `replan` 区分待机占道与接手进场冲突；其余路径碰撞按 `failed_index` 和 `failed_waypoint_idx` 增加绕行点或获准的另一臂避让。不放宽保护、不改指定部位。按 [完整方案对比](compare.md) 区分方案 `index` 与组内 `failed_index`；顶层 `ok` 不能代替逐组检查。无可行方案则报告阻塞。
  - 几何预检没有实测接触，`contacts=[]` 不等于失败。仅显式仿真诊断中的 `GRASP_FAILED` / `GRASP_LOST` 可查看预测 `contacts`；执行期同码一律停止。静态净空通过不代表夹稳；按同帧观测重新量夹持截面、改变未指定的部位或接手方向，重新比较完整方案。不得把单指接触当成功，也不降低安全阈值。
- `inspect-grasps`、`tidy-item`、`execute-program` 属实动请求，失败或不确定立即停，即使回执为空也不重发。禁止读场景源码、日志、`object_mm`、`objects`、`qpos` 或真值标签来定位、判断成功或绕过碰撞检查。
- 可用 `gripper --arm right --action set --opening <mm>` 指定 0–100 mm 开度。`reset [--scene <name>]` 会清空现场并解除锁存，只在明确获准时使用。场景名：`single_pick_place`、`bimanual_handover`、`gso_semantic_sorting`、`gso_bimanual_handover`、`gso_relayout`、`push_target`、`rail_slider`、`button_sequence`。`scenes` 只读列出目标。`CONTACT_MISSED` 或 `RELEASE_FAILED` 发生在实动中时立即停止，不补推、不补按、不自动回位。
