# 分段预检与单次提交

`compare-programs` 只预检当前段。Agent 根据本轮[观测](perception.md)写[动作](trajectory.md)，**一段只需一案**。段末应可稳定停留。不要求先预测整个任务，也不自动执行被拒程序的前缀。多案仅用于有必要的对比，没有固定组合、次序或数量要求。只预检不执行时止于回执。Python 与 CLI 二选一。

## 收尾与验收

- 在任务末段明确指定 `finish='home'`，将应回位的手臂列入该段并验证回程。离线受阻可改案；后续依赖实测反馈时可另编独立阶段，不省略最终收尾。纯移动或持物等待不追加。明确指定上退或待机时分别用 `retreat`、`standby`。
- 完整任务仅用户明确要求留位时可写 `finish='hold', hold_reason='user_requested'`；确有已授权的后续连续操作时用 `hold_reason='continuation'`，末段仍规划回位。不得虚构理由。单案 CLI 对应 `--finish hold --hold-reason …`。理由仅客户端校验，不传 HTTP。
- 使用 `rua.segment`（或 `hold_reason=continuation`）新夹取且段末仍持物，客户端自动在初抓 `close` 要求 `require_tracked_payload:true`。独立段若离不开负载净空证据，也可显式加该字段。预检缺证据不动，不得改成普通模式绕过。它只要求当前帧能建立参考，不预排未来动作，不保证下一帧仍可见。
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

1. 顶层 `ok=true` 只表示比较完成。必须 `code=OK`、`preflight=geometry`、`executed=false`，`evaluations` 与输入数量、顺序一致。原案只认 `passed_indices` 中且对应行 `index` 一致、`ok=true`、`code=OK` 的项，索引从 0 起。不从失败回执拼接或推断动作。`UNCONFIRMED / verify_comparison` 表示回执矛盾或不完整，整批停用，不改案重发。`executed=null` 不能报成未动。
2. 几何预检不预测夹稳、接手或触碰，`contacts=[]` 正常；按计划核对 `runtime_checks` 中的 `grasp` / `transfer` / `release_to` / `contact`。按可见支撑、负载净空、路径、`min_joint_margin_deg`、`joint_travel_rad` 与任务终态选案，不默认第一组或最快组。`duration_s` 不含闭爪与等待。物理诊断不能用作控制依据。
3. 被拒看该行 `code/message`、`failed_index`（组内动作）、`failed_stage`、`failed_arm`、`failed_waypoint_idx`。`diagnostics <diagnostics_id> --section evaluations` 只读本地详情。输出丢失仅按 [停止与诊断](recovery.md) 只读恢复，不从存档执行。仅可纠正的离线拒绝允许改案，合计最多三轮，不重复同案。
4. 仅当实动授权明确、帧与控制权仍有效、空闲、未急停且 `motion_enabled=true`，由 Agent 指定已核对的原案索引 `choice`，**只调用一次** `result = batch.submit(choice, authorized=True)`。参数仅表明已核实授权，不授予权限。`Batch` 使用本批原始帧、默认臂、动作、姿态和 `finish` 的副本；改案要另建批次重新预检。提交前即消耗整批，不能换组重试。仅可复制方案和回执，不可复制或序列化 `Batch`。
5. `execute-program` 实动失败、超时或结果不明立即停止，不重发、不回位、不解锁。成功后重新 `look`，核对新图、`grip_state` 和逐臂终态。需要继续时按新帧、新动作建新批次，禁止复用旧帧或批次。某段 OK 不等于任务成功。

## 输入与反馈

- `compare-programs --frame-id ID --programs JSON [--brief]`，`-` 从 stdin 读 JSON。数组容量 1–4，每项 `{arm?, actions, finish?, hold_reason?}` 是同一阶段的一套候选动作。各项从同一初态独立预检，不串接、不实动、不自动选案。
- `duplicate_of` 表示重复方案，`similar_pickup_to` 只表示起手夹姿相近，不说明路径相同或夹姿有错。`reused_prefix_steps` 是同批复用的预检步数，不是实动。
- 首次抓取看每行 `payload`（预览/执行摘要在顶层）。`tracked` 表示按 `samples` 个可见表面样本验证负载，不能保证背面净空。`static` 或缺失不证明负载可穿过狭口或在下一段被追踪；若路线依赖这些证据，不能仅凭 `ok` 执行。`pad_cells` 为 TCP −Y/+Y 两侧覆盖的独立格数，不是实际接触；`reason` 区分缺侧面（`missing_pad_support`）、多连通面、碎片、周边包围或其他归属不足。自主核对轮廓和净空；需要补观测仅在获准且空爪时按 [感知规程](perception.md) 取新帧重验，无法证实就停。
- 定位冲突看失败行的 `collision.kind`、`parts` 和 `xyz_mm`（如有）。`clearance_mm` 为有符号间隙，负值表示重叠；`kind=tcp` 时是相对 TCP 下限的余量。TCP 间距充足也可能有连杆碰撞。`normal_0_to_1` 是接触法向，不是可行路径。按 [诊断](recovery.md) 自主改案。

## PowerShell 等价入口

`$plan` 来自本轮手写程序。用 `-InputObject` 保留单元素数组，保留原始方案及顺序，不从回执重建动作。

```powershell
$py = '.\.venv\Scripts\python.exe'
$cli = '.\skills\piperx-rua\cli.py'
$choice = $null
$checkedFrame = $id
$programs = @($plan)
$batch = ConvertTo-Json -InputObject $programs -Depth 12 -Compress
$rid = [guid]::NewGuid().ToString('N')
$r = $null
$r = $batch | & $py $cli compare-programs --receipt-id $rid --frame-id $id --programs - --brief | ConvertFrom-Json -ErrorAction Stop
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
