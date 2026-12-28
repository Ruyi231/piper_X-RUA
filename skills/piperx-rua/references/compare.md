# 完整方案对比（离线）

推按按 [接触操作](contact.md) 直接测表面，不做抓取分析。自定义 `finish` 必须在每个候选中声明，并在单案预览、实动时传相同 `--finish`。普通单件抓放仍只用一次 `tidy-item --brief --scan auto`。需要自己规划夹姿、路径或交接时，先按 [目标分析](perception.md) 用一次 `analyze-region --scan auto`（指定授权臂；只读或禁止近拍用 `--scan off`）。复用返回的 `frame_id` 和 `geometry` 按 [程序](trajectory.md) 构造候选，不为每组或每轮改案重复补拍。

Python 编排优先用项目内 SDK，**不临时拼 subprocess 或自行解码**。在项目根目录运行；`programs` 是本轮完整方案列表，`allow_detour` 仅在允许改撤离路径时为 `True`。函数直接返回字典，不解析终端输出，不代选、不执行。单案预检用 `rua.preview(frame_id, actions, arm=arm)`，对夹评估用 `rua.evaluate_grasps(frame_id, arm, candidates)`。

```python
import json, sys
sys.path.insert(0, 'skills/piperx-rua')
import rua
rid = rua.new_id()  # 发包前保留本轮 ID 和原方案；改案换新 ID
r = rua.compare(frame_id, programs, repair_retreat=allow_detour, receipt_id=rid)
print(json.dumps(r))  # 仅展示；后续直接读取 r
```

## 先设计差异，再比较整条路径

- Agent 从当前帧的可见支撑、对夹宽度、净空和末端目标反推方案。未指定部位时**没有部位偏好**，主动比较不同夹持点、方向、高度；[交接](bimanual.md) 时联合改变交出点、接手点、交接姿态，获准时也可换起手臂。不得按任务名、物品名预设动作或复制示例。
- 固定用户指定的目标、部位、手臂、姿态、路径、交接方式和终态。只变更未限定的自由度；每组都写全获准的动作，不能把前后段拆成不同方案。证据只够一组就只验一组，不凑数。
- `compare-programs --frame-id ID --programs JSON [--brief]`，`JSON` 可替换为 `-` 从标准输入读取。一次传 1–4 组，数组每项为 `{arm?, actions}`，与 `execute-program` 规则相同。组内默认 `arm` 为 `left` 或 `right`，逐动作可覆盖；省略默认臂时逐项必填。只在外层传一次帧 ID。各组从同一关节读数和 RGB-D 观测独立做整条路径的几何预检，不串接、不实动、不自动选案。

`duplicate_of` 是整案重复，不算新尝试；`similar_pickup_to` 表示同臂起手位置差 ≤4 mm、姿态差 ≤5° 且夹宽差 ≤3 mm。同一夹姿失败时优先改变未限定的夹持部位或方向；若仅撤离段几何受阻，则保留此前缀。`reused_prefix_steps` 是离线检查点复用数，不是实动步数。

## 交接前跨臂碰撞

接收臂占道时首轮就加入显式避让候选。Python `staged = rua.with_standby(plan, move)` 仅复制整案并前置一条 Agent 指定接收臂的 `move_linear/arc/spline` 动作；不选位置、不发送。将 `staged` 本身放入 `programs`；有待机动作就修改原动作，不重复添加。

`SELF_COLLISION` 先看 `replan.phase`、`blocking_arm` 和 `collision.parts`，优先于 `similar_pickup_to`。`plan_standby/revise_standby`：获准时新增或修正接收臂避让。`meeting_pose_and_entry`：连杆冲突，联合调整交接位置、腕姿和接手进场绕行点，保持同一负载的两夹持点相对关系。`entry_and_grip_clearance`：查指杆、掌部或 TCP 净空，调整接近方向和夹持截面。提示不是通过证据；改后重验整案，仅限 recovery.md 允许的轮次。

## 松爪后撤离受阻

空中交接且用户未限定撤离路径时，首轮就给 `compare-programs` 加 `--repair-retreat`。已指定严格直线、路线、时序或不允许绕行时禁用。它只做离线搜索，不额外移动、不改变夹持分工，不放宽限位。仅计划明确接手、松爪后的交出臂直线撤离可替换成样条，终点、终姿、速度上限不变。保留所有前后动作，重新验证后续搬运与释放。

- 原方案仍看 `passed_indices`。原案失败时，独立看 `repaired_indices` 和对应的 `repair.ok`，**不得执行被拒的原直线**。`repair.action_index` 从 0 起；只把该项换成 `repair.replacement`。核对原计划显式 `receive_from` 和松爪顺序，检查中间航点、`exit_direction` 和 `duration_s` 是否符合授权。无通过修复不自行套用方向。
- `collision.kind=observed` 时按 `parts` 和 `xyz_mm` 找可见障碍点；其余 `collision.parts` 和 `clearance_mm` 指失败采样点的部件与有符号间隙，负值表示重叠；`kind=tcp` 时是距 TCP 安全下限的余量。`normal_0_to_1` 是接触法向，不能当作无碰撞路径。`repair.ok=false` 只说明本次有界搜索未通过。

在项目根目录使用 PowerShell。`$id` 是当前帧 ID；`$planA`、`$planB` 分别由本轮实测值构造，如 `@{arm=$arm; actions=$actions}`。用 `-InputObject` 保留单元素数组，保留原始方案及顺序，不从回执重建动作。

```powershell
$py = '.\.venv\Scripts\python.exe'
$cli = '.\skills\piperx-rua\cli.py'
$choice = $null
$opts = @() # 空中交接且允许改撤离路径时：$opts = @('--repair-retreat')
$programs = @($planA, $planB)
$batch = ConvertTo-Json -InputObject $programs -Depth 12 -Compress
$rid = [guid]::NewGuid().ToString('N')
$r = $null
$r = $batch | & $py $cli compare-programs --receipt-id $rid --frame-id $id --programs - --brief @opts | ConvertFrom-Json -ErrorAction Stop
$r | ConvertTo-Json -Depth 12
```

## 读回执，选定后单独执行

输出丢失只按 [本地恢复](recovery.md) 查同一回执。不要重发或根据历史通过项执行。

1. 顶层 `ok=true` 只表示比较完成，**不是候选通过**。核对 `executed=false`，按输入顺序看 `evaluations`。`index` 从 0 起；仅考虑通过的原案或通过的修复案；两个列表都空则不执行。
2. 核对 `preflight=geometry`。`contacts=[]` 正常；`runtime_checks` 是待实测的 `grasp` / `transfer`，不是已接稳。按实测夹持面、路径与负载净空、`min_joint_margin_deg`、`joint_travel_rad` 和任务终态选案，不默认选第一组或最快组。行内 `duration_s` 只估算已通过运动段，不含闭爪与等待。`--preflight physics` 仅供显式仿真研发诊断，不是普通操作的一步，不能用预测接触代替实测。
3. 被拒时查看该组 `code/message`、`failed_index`（组内动作）、`failed_stage`、`failed_arm`、`failed_waypoint_idx`。`diagnostics <diagnostics_id> --section evaluations` 只读本地详情。仅按 [停止与诊断](recovery.md) 处理可纠正的离线拒绝，合计最多三轮离线改案，不重复同案。
4. 仅在有实动授权、帧与控制权仍有效、空闲且未急停时，把核对过的通过索引赋给整数 `$choice`，用同一 `$id`、原组默认臂和选定方案**只发一次**。不得拼接多组或自行改写通过方案。

```powershell
if ($r.ok -ne $true -or $r.preflight -ne 'geometry' -or $r.executed -ne $false -or ($choice -isnot [int] -and $choice -isnot [long]) -or
    $choice -lt 0 -or $choice -ge $programs.Count -or $r.evaluations[$choice].index -ne $choice) { return }
$plan = $programs[$choice]
$row = $r.evaluations[$choice]
$selected = @($plan.actions)
if ($row.ok -ne $true -or $r.passed_indices -notcontains $choice) {
    $fix = $row.repair
    if ($opts -notcontains '--repair-retreat' -or $r.repaired_indices -notcontains $choice -or
        $fix.ok -ne $true -or $row.runtime_checks -notcontains 'transfer' -or
        $null -eq $fix.action_index -or $fix.action_index -ne $row.failed_index -or
        $fix.action_index -lt 0 -or $fix.action_index -ge $selected.Count -or
        $fix.replacement.type -ne 'move_spline') { return }
    $selected[$fix.action_index] = $fix.replacement
}
$armArgs = @()
if ($plan.arm) { $armArgs = @('--arm', $plan.arm) }
if ($plan.finish) { $armArgs += @('--finish', $plan.finish) }
$json = ConvertTo-Json -InputObject $selected -Depth 12 -Compress
$json | & $py $cli execute-program --brief --frame-id $id @armArgs --actions -
```

实动失败、超时或结果不明立即停，不重试、不改发其他组。成功后用新图核对物品和终态，几何可行与接触反馈不证明任务成功。
