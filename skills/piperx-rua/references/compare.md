# 完整方案对比（离线）

普通单件抓放仍只用一次 `tidy-item --brief --scan auto`。需要自己规划夹姿、路径或交接时，先按 [目标分析](perception.md) 用一次 `analyze-region --scan auto`（指定授权臂；只读或禁止近拍用 `--scan off`）。复用返回的 `frame_id` 和 `geometry` 按 [程序](trajectory.md) 构造候选，不为每组或每轮改案重复补拍。

## 先设计差异，再比较整条路径

- Agent 从当前帧的可见支撑、对夹宽度、净空和末端目标反推方案。未指定部位时**没有部位偏好**，主动比较不同夹持点、方向、高度；[交接](bimanual.md) 时联合改变交出点、接手点、交接姿态，获准时也可换起手臂。不得按任务名、物品名预设动作或复制示例。
- 固定用户指定的目标、部位、手臂、姿态、路径、交接方式和终态。只变更未限定的自由度；每组都写全获准的动作，不能把前后段拆成不同方案。证据只够一组就只验一组，不凑数。
- `compare-programs --frame-id ID --programs JSON [--brief]`，`JSON` 可替换为 `-` 从标准输入读取。一次传 1–4 组，数组每项为 `{arm?, actions}`，与 `execute-program` 规则相同。组内默认 `arm` 为 `left` 或 `right`，逐动作可覆盖；省略默认臂时逐项必填。只在外层传一次帧 ID。各组从同一初态独立做完整离线 PD 预演，不串接、不实动、不自动选案。

`duplicate_of` 是整案重复，不算新尝试；`similar_pickup_to` 表示同臂起手位置差 ≤4 mm、姿态差 ≤5° 且夹宽差 ≤3 mm。同一夹姿失败时优先改变未限定的夹持部位或方向；若已接稳只需改撤离，则保留此前缀。`reused_prefix_steps` 是离线检查点复用数，不是实动步数。

在项目根目录使用 PowerShell。`$id` 是当前帧 ID；`$planA`、`$planB` 分别由本轮实测值构造，如 `@{arm=$arm; actions=$actions}`。用 `-InputObject` 保留单元素数组，保留原始方案及顺序，不从回执重建动作。

```powershell
$py = '.\.venv\Scripts\python.exe'
$cli = '.\skills\piperx-rua\cli.py'
$choice = $null
$programs = @($planA, $planB)
$batch = ConvertTo-Json -InputObject $programs -Depth 12 -Compress
$r = $batch | & $py $cli compare-programs --frame-id $id --programs - --brief | ConvertFrom-Json
$r | ConvertTo-Json -Depth 12
```

## 读回执，选定后单独执行

1. 顶层 `ok=true` 只表示比较完成，**不是候选通过**。核对 `executed=false`，按输入顺序看 `evaluations`。`index` 从 0 起；只考虑 `ok=true` 且列入 `passed_indices` 的组。空列表不执行。
2. 对照每次闭爪的 `contacts[].arm`、`jaw_mm` 与 `expected_mm`、双指接触 `bilateral`、稳定闭合 `stable` 与两指法向力 `pad_normal_n`；接手还要确认 `same_load=true`。结合路径净空和任务终态选案，不默认选第一组或最快组。行内 `duration_s` 是已预演的模拟时长，失败时可能只是一段；顶层耗时不是动作时长。
3. 被拒时查看该组 `code/message`、`failed_index`（组内动作）、`failed_stage`、`failed_arm`、`failed_waypoint_idx`。`diagnostics <diagnostics_id> --section evaluations` 只读本地详情。仅按 [停止与诊断](recovery.md) 处理可纠正的离线拒绝，合计最多三轮离线改案，不重复同案。
4. 仅在有实动授权、帧与控制权仍有效、空闲且未急停时，把核对过的通过索引赋给整数 `$choice`，用同一 `$id`、原组默认臂和原动作**只发一次**。不得拼接或改写通过方案。

```powershell
if ($r.ok -ne $true -or $r.executed -ne $false -or ($choice -isnot [int] -and $choice -isnot [long]) -or
    $choice -lt 0 -or $choice -ge $programs.Count -or $r.passed_indices -notcontains $choice -or
    $r.evaluations[$choice].index -ne $choice -or $r.evaluations[$choice].ok -ne $true) { return }
$plan = $programs[$choice]
$armArgs = @()
if ($plan.arm) { $armArgs = @('--arm', $plan.arm) }
$json = ConvertTo-Json -InputObject $plan.actions -Depth 12 -Compress
$json | & $py $cli execute-program --brief --frame-id $id @armArgs --actions -
```

实动失败、超时或结果不明立即停，不重试、不改发其他组。成功后用新图核对物品和终态，预演与接触反馈不证明任务成功。
