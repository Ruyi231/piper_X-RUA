# 停止与诊断（不重发）

在仓库根目录，`$py = '.\.venv\Scripts\python.exe'`，`$cli = '.\skills\piperx-rua\cli.py'`。

`executed=true` 表示已进入执行（可能仅近拍或中途失败），不代表移动成功。`false` 仅指该请求未执行，不撤销先前成功段，`null` 或缺失视为未知。`last_arm`、`last_stage` 表示最后尝试的阶段；`scan_arm` 为近拍臂。`PLACEMENT_UNCONFIRMED` 不等于未放下。不要靠重发获取详情。

`state` / `look` 为 `runtime=shadow` 时仅可只读观测、几何预检及急停，不发运动、复位、近拍或物理诊断。`motion_enabled=false` 不代表获准解除锁存。

- `CONNECT_TIMEOUT` / `CONNECT_FAILED`：只读观测未连上服务（`sent=false`），核对项目端口和本机网络权限，不能归因于 IK 或相机。已连接但 `SENSOR_TIMEOUT` / `SENSOR_TRANSPORT` 时服务可能已更换帧。均停止，不复用旧帧，不自动重发。受限环境首次访问本机服务应通过宿主的权限申请，不能自行改安全配置。

排障时 `diagnostics <diagnostics_id> --section steps` 只读本地回执。按需将 `steps` 替换为 `inspection`、`geometry`、`grasp`、`verification`；省略 section 返回完整响应。外层 ok 只说明读取成功。`diagnostics_unavailable` 表示未能存档。无记录不代表没动。

上一段已成功且持物时，仅以新图与 `grip_state` 规划续段，勿补写前段动作。`GRASP_LOST`、接手失败或无法核实负载时不继续、不松爪。

- `PAYLOAD_UNVERIFIED` 先看 `obstruction.holding`。`false` 表示新抓前没有可跟踪的表面，本段未动；看 `payload.reason/pad_cells`，不要报成夹取失败。`true` 表示夹持反馈仍在，但负载表面无法安全配准；`obstruction.reason=no_anchor` 为没有可靠的参考表面，`unmatched` 为本帧与参考不符。不要报成空夹，不依据夹爪开度盲搬、松开或重抓。`GRASP_LOST` 则是夹持反馈已丢失或漂移。两者都停止并说明持物状态。

仅几何比较的本地输出丢失时，用事先保留的 ID、同一帧与原方案恢复，不发 HTTP：Python `d = rua.recover_comparison(rid, frame_id, programs)`；PowerShell `$batch | & $py $cli recover-comparison --receipt-id $rid --frame-id $id --programs -`。只读 `diagnostic_only=true` 的 `result.evaluations` 辅助离线改案；不能据此发动作。无匹配、超时、实动或状态不明就停，不猜最新文件、不重发。

- `BUSY` 立即停止，不重发。感知回执中的 `blocking_action`、`busy_reason` 指出被哪个请求占用；同帧测量不等于机械臂在动。仅本次只读请求可报 `executed=false`，前段动作另述。
- `measure` / `cloud` 只读固定视图，出错用 `diagnostics_id` 看原结果。`EMPTY_SELECTION` 表示 Z 筛选为空，不是传感故障；按 `raw_z_range_mm` 同帧调整或移除 `--z-range`。`INSUFFICIENT_POINTS` 表示局部点不足，先调 ROI 或步长；授权内且本轮尚未主动分析时，可按 [目标分析](perception.md) 补观测一次。只读或禁止近拍不得移动。`SENSOR_ERROR` 是传感故障，立即停止，不以补拍代替排障。
- `analyze-region --scan auto|always` 可能实动。成功后只复用返回的 `frame_id` 和 `geometry`；原帧及返回帧都不再补拍。主动分析失败、已拍仍不足或运动状态未知就停，不换命令追拍。
- `GRASP_FAILED` 看 `steps[].contact.outcome`：`empty` 空夹，`one_sided` 单侧受阻或未形成同物双指接触，`minimum_reached` 到显式下限，`overload` 持续过载。`jaw_mm` 是实测开度，`stop_mm:0` 是自由闭合指令，不是夹稳开度。接手失败绝不释放交出臂或重发。
- 实动异常、现场有碰撞风险或人要求停止（非离线预检拒绝）：立即 `& $py $cli estop`。超时或断线不能假设已停，禁止重发动作；检查监控页和 `state`。保持锁存，不自行解锁或复位。
- 区分 `failure_phase/failed_stage/failed_arm` 与 `last_stage`：后者可能仅是成功的近拍回位。CLI 评估或预览的失败可读 `diagnostics <ID> --section obstruction`（批量用 `evaluations`）或 `collision`，查看干涉部件、夹爪坐标范围或涉事 TCP。
- 仅 `evaluate-grasp(s)`、`preview`（`check-program`）、`compare-programs`，且 `executed=false`、画面有效、空闲未急停、控制权明确时，允许以下改案（合计最多三轮）：
  - 本地参数错误：必须同时有 `INVALID_REQUEST`、`failure_phase=local_validation`、`sent=false`。查看 `message` 和 `diagnostics <ID> --section issues`，按从 0 起算的方案、动作、航点和对应轴一次修完所有格式错误；保留原始测量值、帧、臂与授权。只重新离线评估、预览或比较，不直接执行。未知数值不猜、不填零。HTTP 422、超时、断线及帧失效不属于本地纠错。
  - 几何拒绝仅针对当前程序。根据 `index` 定位本段候选，`failed_index`、`failed_waypoint_idx` 定位其中的动作和航点；结合 `collision`、`obstruction`、`pos_err_mm`、`rot_err_deg`、`limit_joints`（如有）和当帧观测判断原因。`SELF_COLLISION` 不一定涉及另一臂，先核对部件。
  - 目标、限制和权限明确且证据充分时，Agent 自主调整未限定的部分，若后续依赖未获得的实测反馈，可另编一段能独立安全完成的动作，不能直接执行被拒前缀。按 [本段预检](compare.md) 重验，不因普通路径受阻重复请示。无需遍历策略、凑候选或用满轮次。不重试同案，不降低安全阈值，不实动试路。没有安全可行的改法或达到上限就停，报告已验证的阻塞；仅确需用户澄清目标或授权时再询问。
- 几何通过不证明夹稳。执行期 `GRASP_FAILED` / `GRASP_LOST` 一律停止，不补动作。单指接触、物理诊断都不是夹稳证据。
- `inspect-grasps`、`execute-program`（含 SDK `batch.submit`）属实动请求，失败或不确定立即停，即使回执为空也不重发。禁止读场景源码、日志、`object_mm`、`objects`、`qpos` 或真值标签来定位、判断成功或绕过碰撞检查。
- `move_guarded` 实动中 `CONTACT_MISSED`、`RELEASE_FAILED`、过载或反馈异常立即停止，不追加接触、撤离或回位。报告 `code`、`executed`、`failure_phase`、`failed_stage`、`failed_index` 和 `diagnostics_id`，缺失项标为未知。
