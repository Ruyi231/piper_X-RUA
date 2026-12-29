# 分段预检与单次提交

`compare-programs` 只预检当前段。Agent 根据本轮[观测](perception.md)写[动作](trajectory.md)，**一段只需一案**。段末应可稳定停留。不要求先预测整个任务，也不自动执行被拒程序的前缀。多案仅用于有必要的对比，没有固定组合、次序或数量要求。只预检不执行时止于回执。Python 与 CLI 二选一。

## 收尾与验收

- 在任务末段明确指定 `finish='home'`，将应回位的手臂列入该段并验证回程。离线受阻可改案；后续依赖实测反馈时可另编独立阶段，不省略最终收尾。纯移动或持物等待不追加。明确指定上退或待机时分别用 `retreat`、`standby`。
- 完整任务仅用户明确要求留位时可写 `finish='hold', hold_reason='user_requested'`；确有已授权的后续连续操作时用 `hold_reason='continuation'`，末段仍规划回位。不得虚构理由。单案 CLI 对应 `--finish hold --hold-reason …`。理由仅客户端校验，不传 HTTP。
- 按 `arm_finish[臂名].status` 逐臂报告：仅该段成功且 `home_verified` 可说“已归位”。`released` 只证实脱离接触，`local_retract` 是沿来路退开，`retreat` 是竖直上退，`standby` 是待机，`hold` 为保留末位。不得笼统说“已撤离”。缺反馈、超差或失败须说明未确认，不能补发。新图只验收物品，不替代 TCP 反馈。

## Python SDK

仓库根目录先 `. .\env.ps1`，用 `.\.venv\Scripts\python.exe -B -X utf8`。同一 Python 进程保留候选、回执和 `batch`，不拼子进程或解析终端输出。

```python
import sys
sys.path.insert(0, 'skills/piperx-rua')
import rua

# 当前段；是否末段由 Agent 决定。
plan = rua.plan(actions, arm=arm, finish='home') if final else rua.segment(actions, arm=arm)
programs = [plan]
rid = rua.new_id()  # 发包前保留；改案换新 ID
batch = rua.Batch(frame_id, programs)
r = batch.compare(receipt_id=rid)
```

`rua.check_program(frame_id, plan)` 等价 `rua.preview(frame_id, **plan)`，只预览；仅需比较时可用 `rua.compare(frame_id, programs)`。预览、夹姿评估、比较本身都不执行。

## 核对原案与执行权限

1. 顶层 `ok=true` 只表示比较完成。必须 `code=OK`、`preflight=geometry`、`executed=false`，`evaluations` 与输入数量、顺序一致。原案只认 `passed_indices` 中且对应行 `index` 一致、`ok=true`、`code=OK` 的项，索引从 0 起。不把 `repaired_indices` 当原案通过。
2. 几何预检不预测夹稳、接手或触碰，`contacts=[]` 正常；按计划核对 `runtime_checks` 中的 `grasp` / `transfer` / `release_to` / `contact`。按可见支撑、负载净空、路径、`min_joint_margin_deg`、`joint_travel_rad` 与任务终态选案，不默认第一组或最快组。`duration_s` 不含闭爪与等待。物理诊断不能用作控制依据。
3. 被拒看该行 `code/message`、`failed_index`（组内动作）、`failed_stage`、`failed_arm`、`failed_waypoint_idx`。`diagnostics <diagnostics_id> --section evaluations` 只读本地详情。输出丢失仅按 [停止与诊断](recovery.md) 只读恢复，不从存档执行。仅可纠正的离线拒绝允许改案，合计最多三轮，不重复同案。
4. 仅当实动授权明确、帧与控制权仍有效、空闲、未急停且 `motion_enabled=true`，由 Agent 指定已核对的原案索引 `choice`，**只调用一次** `result = batch.submit(choice, authorized=True)`。参数仅表明已核实授权，不授予权限。`Batch` 使用本批原始帧、默认臂、动作、姿态和 `finish` 的副本；改案要另建批次重新预检。提交前即消耗整批，不能换组重试。
5. `execute-program` 实动失败、超时或结果不明立即停止，不重发、不回位、不解锁。成功后重新 `look`，核对新图、`grip_state` 和逐臂终态。需要继续时按新帧、新动作建新批次，禁止复用旧帧或批次。某段 OK 不等于任务成功。

## 输入与反馈

- `compare-programs --frame-id ID --programs JSON [--brief]`，`-` 从 stdin 读 JSON。数组容量 1–4，每项 `{arm?, actions, finish?, hold_reason?}` 是同一阶段的一套候选动作。各项从同一初态独立预检，不串接、不实动、不自动选案。
- `duplicate_of` 表示重复方案，`similar_pickup_to` 只表示起手夹姿相近，不说明路径相同或夹姿有错。`reused_prefix_steps` 是同批复用的预检步数，不是实动。
- 首次抓取看每行 `payload`（预览/执行摘要在顶层）。`tracked` 表示按 `samples` 个可见表面样本验证负载，不能保证背面净空。`static` 或缺失不证明负载可穿过狭口或在下一段被追踪；若路线依赖这些证据，不能仅凭 `ok` 执行。先在同帧核对轮廓与净空，无法证实就停。
- 定位冲突看失败行的 `collision.kind`、`parts` 和 `xyz_mm`（如有）。`clearance_mm` 为有符号间隙，负值表示重叠；`kind=tcp` 时是相对 TCP 下限的余量。TCP 间距充足也可能有连杆碰撞。`normal_0_to_1` 是接触法向，不是可行路径。按 [诊断](recovery.md) 自主改案。

## 仅限空中交接的可选工具

`replan` 标记交接前冲突阶段和相关手臂，`focus` 仅供参考，不要求按提示改案。`rua.with_standby(plan, move)` 仅给同物交接程序前置一条 Agent 指定的接收臂运动，返回副本，不选位置、不发送。普通任务无需模拟交接；按 [动作字段](trajectory.md) 写获准动作即可。

空中交接且允许撤离绕行时，可给 `compare-programs` 加 `--repair-retreat`（SDK：`batch.compare(receipt_id=rid, repair_retreat=True)`）。已指定严格直线、路线、时序或不允许绕行时禁用。它只做离线搜索，不额外移动、不改变夹持分工，不放宽限位。仅计划明确接手、松爪后的交出臂直线撤离可替换成样条，终点、终姿、速度上限不变。保留所有前后动作，重新验证后续搬运与释放。

- 原方案仍看 `passed_indices`。原案失败时，独立看 `repaired_indices` 和对应的 `repair.ok`，**不得执行被拒的原直线**。核对 `repair.action_index` 与 `failed_index` 一致，指向接手、松爪后的交出臂撤离；`runtime_checks` 含 `transfer`，`repair.replacement.type=move_spline`。核对 `receive_from`、松爪顺序、中间航点、终点、终姿、`exit_direction`、速度和 `duration_s`。仅在授权内由 Agent 决定是否用 `repair.replacement` 替换该一项，作为新候选重新比较本段；不执行原拒绝索引或直接提交修复回执。
- `repair.ok=false` 只说明本次有界搜索未通过。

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
