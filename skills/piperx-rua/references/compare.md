# 整案比较与单次提交

普通抓放和复杂任务走同一入口。抓取复用 [分析](perception.md) 返回帧和几何；[空爪接触](contact.md) 用当帧实测表面。Agent 自写 [完整程序](trajectory.md)，包括收尾。只预检不执行时到选案为止。Python 与 CLI 二选一，不重复发包。

## 收尾与验收

- 完整抓放、交接、空爪接触默认 `finish='home'`，将所有参与臂的回程一起预检。若回程受阻，仅离线改案；不得为通过预检而删掉回程。纯移动或持物等待不追加。明确指定上退或待机时分别用 `retreat`、`standby`。
- 完整任务仅用户明确要求留位时可写 `finish='hold', hold_reason='user_requested'`；确有已授权的后续连续操作时用 `hold_reason='continuation'`，末段仍规划回位。不得虚构理由。单案 CLI 对应 `--finish hold --hold-reason …`。理由仅客户端校验，不传 HTTP。
- 按 `arm_finish[臂名].status` 逐臂报告：仅整案成功且 `home_verified` 可说“已归位”。`released` 只证实脱离接触，`local_retract` 是沿来路退开，`retreat` 是竖直上退，`standby` 是待机，`hold` 为保留末位。不得笼统说“已撤离”。缺反馈、超差或失败须说明未确认，不能补发。新图只验收物品，不替代 TCP 反馈。

## Python SDK

仓库根目录先 `. .\env.ps1`，用 `.\.venv\Scripts\python.exe -B -X utf8`。同一 Python 进程保留候选、回执和 `batch`，不拼子进程或解析终端输出。

```python
import sys
sys.path.insert(0, 'skills/piperx-rua')
import rua

# 完整任务；双臂也可逐动作给 arm。
plan = rua.plan(actions, arm=arm, finish='home')
programs = [plan]  # 可并列其他手写整案，不拆分前后段
rid = rua.new_id()  # 发包前保留；改案换新 ID
batch = rua.Batch(frame_id, programs)
allow_detour = False  # 仅获准改变交接撤离路径时可改为 True
r = batch.compare(receipt_id=rid, repair_retreat=allow_detour)
```

`rua.check_program(frame_id, plan)` 等价 `rua.preview(frame_id, **plan)`，只预览；仅需比较时可用 `rua.compare(frame_id, programs)`。预览、夹姿评估、比较本身都不执行。

## 读回执，再由 Agent 选案

1. 顶层 `ok=true` 只表示比较完成。必须 `code=OK`、`preflight=geometry`、`executed=false`，`evaluations` 与输入数量、顺序一致。原案只认 `passed_indices` 中且对应行 `index` 一致、`ok=true`、`code=OK` 的项，索引从 0 起。不把 `repaired_indices` 当原案通过。
2. 几何预检不预测夹稳、接手或触碰，`contacts=[]` 正常；按计划核对 `runtime_checks` 中的 `grasp` / `transfer` / `contact`。按可见支撑、负载净空、路径、`min_joint_margin_deg`、`joint_travel_rad` 与任务终态选案，不默认第一组或最快组。`duration_s` 不含闭爪与等待。物理诊断不能用作控制依据。
3. 被拒看该行 `code/message`、`failed_index`（组内动作）、`failed_stage`、`failed_arm`、`failed_waypoint_idx`。`diagnostics <diagnostics_id> --section evaluations` 只读本地详情。输出丢失仅按 [停止与诊断](recovery.md) 只读恢复，不从存档执行。仅可纠正的离线拒绝允许改案，合计最多三轮，不重复同案。
4. 仅当实动授权明确、帧与控制权仍有效、空闲、未急停且 `motion_enabled=true`，由 Agent 指定已核对的原案索引 `choice`，**只调用一次** `result = batch.submit(choice, authorized=True)`。参数仅表明已核实授权，不授予权限。`Batch` 使用本批原始帧、默认臂、动作、姿态和 `finish` 的副本；改案要另建批次重新预检。提交前即消耗整批，不能换组重试。
5. `execute-program` 实动失败、超时或结果不明立即停止，不重发、不回位、不解锁。成功后重新 `look` 看图核对物品和终态，程序 OK 不等于任务成功。

## 先设计差异，再比较整条路径

- Agent 从当前帧的可见支撑、对夹宽度、净空和末端目标反推方案。未指定部位时**没有部位偏好**，主动比较不同夹持点、方向、高度；[交接](bimanual.md) 时联合改变交出点、接手点、交接姿态，获准时也可换起手臂。不得按任务名、物品名预设动作或复制示例。
- 固定用户指定的目标、部位、手臂、姿态、路径、交接方式和终态。只变更未限定的自由度；每组都写全获准的动作，不能把前后段拆成不同方案。证据只够一组就只验一组，不凑数。
- `compare-programs --frame-id ID --programs JSON [--brief]`，`JSON` 可替换为 `-` 从标准输入读取。一次传 1–4 组，数组每项为 `{arm?, actions, finish?, hold_reason?}`，与 `execute-program` 规则相同。组内默认 `arm` 为 `left` 或 `right`，逐动作可覆盖；省略默认臂时逐项必填。只在外层传一次帧 ID。各组从同一关节读数和 RGB-D 观测独立做整条路径的几何预检，不串接、不实动、不自动选案。

`duplicate_of` 是整案重复，不算新尝试；`similar_pickup_to` 表示同臂起手位置差 ≤4 mm、姿态差 ≤5° 且夹宽差 ≤3 mm。同一夹姿失败时优先改变未限定的夹持部位或方向；若仅撤离段几何受阻，则保留此前缀。`reused_prefix_steps` 是离线检查点复用数，不是实动步数。

## 交接前跨臂碰撞

接收臂占道时首轮就加入显式避让候选。Python `staged = rua.with_standby(plan, move)` 仅复制整案并前置一条 Agent 指定接收臂的 `move_pose`、`move_linear`、`move_arc` 或 `move_spline` 动作（显式写姿态）；不选位置、不发送。将 `staged` 本身放入 `programs`；有待机动作就修改原动作，不重复添加。

`SELF_COLLISION` 先看 `replan.phase`、`blocking_arm` 和 `collision.parts`，优先于 `similar_pickup_to`。`plan_standby/revise_standby`：获准时新增或修正接收臂避让。`meeting_pose_and_entry`：连杆冲突，联合调整交接位置、腕姿和接手进场绕行点，保持同一负载的两夹持点相对关系。`entry_and_grip_clearance`：查指杆、掌部或 TCP 净空，调整接近方向和夹持截面。提示不是通过证据；改后重验整案，仅限 recovery.md 允许的轮次。

## 松爪后撤离受阻

空中交接且允许撤离绕行时，可给 `compare-programs` 加 `--repair-retreat`。已指定严格直线、路线、时序或不允许绕行时禁用。它只做离线搜索，不额外移动、不改变夹持分工，不放宽限位。仅计划明确接手、松爪后的交出臂直线撤离可替换成样条，终点、终姿、速度上限不变。保留所有前后动作，重新验证后续搬运与释放。

- 原方案仍看 `passed_indices`。原案失败时，独立看 `repaired_indices` 和对应的 `repair.ok`，**不得执行被拒的原直线**。核对 `repair.action_index` 与 `failed_index` 一致，指向接手、松爪后的交出臂撤离；`runtime_checks` 含 `transfer`，`repair.replacement.type=move_spline`。核对 `receive_from`、松爪顺序、中间航点、终点、终姿、`exit_direction`、速度和 `duration_s`。仅在授权内由 Agent 决定是否用 `repair.replacement` 替换该一项，作为新候选重新比较整案；不执行原拒绝索引或直接提交修复回执。
- `collision.kind=observed` 时按 `parts` 和 `xyz_mm` 找可见障碍点；其余 `collision.parts` 和 `clearance_mm` 指失败采样点的部件与有符号间隙，负值表示重叠；`kind=tcp` 时是距 TCP 安全下限的余量。`normal_0_to_1` 是接触法向，不能当作无碰撞路径。`repair.ok=false` 只说明本次有界搜索未通过。

## PowerShell 等价入口

`$plan` 来自本轮手写程序。用 `-InputObject` 保留单元素数组，保留原始方案及顺序，不从回执重建动作。

```powershell
$py = '.\.venv\Scripts\python.exe'
$cli = '.\skills\piperx-rua\cli.py'
$choice = $null
$checkedFrame = $id
$opts = @() # 仅允许交接撤离绕行时可用 @('--repair-retreat')
$programs = @($plan)
$batch = ConvertTo-Json -InputObject $programs -Depth 12 -Compress
$rid = [guid]::NewGuid().ToString('N')
$r = $null
$r = $batch | & $py $cli compare-programs --receipt-id $rid --frame-id $id --programs - --brief @opts | ConvertFrom-Json -ErrorAction Stop
if ($LASTEXITCODE -ne 0) { throw '停止，不重发' }
$r | ConvertTo-Json -Depth 12
```

按上文逐项核对并确认授权后，才给 `$choice` 赋通过原案的整数索引。不得修改 `$id`、`$batch` 或拼接多个候选。

```powershell
if (!$checkedFrame -or $id -cne $checkedFrame -or $r.ok -ne $true -or $r.code -ne 'OK' -or $r.preflight -ne 'geometry' -or $r.executed -ne $false -or
    ($choice -isnot [int] -and $choice -isnot [long]) -or $choice -lt 0 -or $choice -ge $programs.Count -or
    $r.evaluations.Count -ne $programs.Count -or $r.evaluations[$choice].index -ne $choice -or
    $r.evaluations[$choice].ok -ne $true -or $r.evaluations[$choice].code -ne 'OK' -or
    $r.passed_indices -notcontains $choice -or
    (ConvertTo-Json -InputObject $programs -Depth 12 -Compress) -cne $batch) { return }
$selected = $programs[$choice]
$choice = $null
$checkedFrame = $null
$armArgs = @()
if ($selected.arm) { $armArgs = @('--arm', $selected.arm) }
if ($selected.finish) { $armArgs += @('--finish', $selected.finish) }
if ($selected.hold_reason) { $armArgs += @('--hold-reason', $selected.hold_reason) }
$json = ConvertTo-Json -InputObject $selected.actions -Depth 12 -Compress
$json | & $py $cli execute-program --brief --frame-id $id @armArgs --actions -
```
