# 目标分析与固定视图测量

在仓库根目录，`$py = '.\.venv\Scripts\python.exe'`，`$cli = '.\skills\piperx-rua\cli.py'`。普通单件抓放仍只用一次 [tidy-item](grasp.md)，不先分析或补拍。

## 双臂和自定义规划：先分析一次

先看本轮头图和侧图，确认物品与指定部位。`$id` 取当前 `frame_id`，`$u,$v` 取已镜像头图上目标的可见表面，避开空洞、夹爪、盒底和边缘。不要复制旧坐标。仅在空闲、未急停、控制权和授权明确时继续。

- 已授权操作且允许近拍：用 `analyze-region --scan auto`。在操作授权范围内不需另行提示。服务先看固定视图，证据不足才做一次腕部近拍往返，可能包含多个视点。`auto` 和强制近拍 `always` 都必须传 `--arm`；`$scanArm` 取获准的 `left` 或 `right`，仅两臂均获准且未限定观察臂时可用 `auto`。不要用 `always` 追拍。观察臂不决定抓取臂，后续评估和程序仍用具体的 `left` / `right`。
- 只读、只预演或禁止近拍：将下例的 `--scan auto --arm $scanArm` **替换**为 `--scan off`（默认），不得移动。两种方式不串行调用。

```powershell
$a = & $py $cli analyze-region --scan auto --arm $scanArm --frame-id $id --target $u $v --brief | ConvertFrom-Json
if ($LASTEXITCODE -ne 0 -or $a.ok -ne $true -or $null -eq $a.executed -or !$a.frame_id -or !$a.geometry) {
  $a | ConvertTo-Json -Depth 8
  throw '停止，不重发'
}
$id = $a.frame_id
$g = $a.geometry
$g | ConvertTo-Json -Depth 8
```

- `inspection.reason` 解释是否需要近拍，`executed=false` 表示未动，`true` 表示进入了观察动作，不代表已抓取。完整响应的 `inspection.frame_id` 在摘要顶层也叫 `frame_id`。评估、比较、执行一律用返回的 `$id` 和对应几何；不要再 `look` / `observe` 覆盖证据。已分析的原帧和近拍返回帧视为同一轮，不按候选、手臂或改案轮次再拍，也不叠加 `inspect-grasps`。
- 若 `scope=visible_patch`，近拍深度一致但表面归属不确定，`bands=[]`。先看原图辨认，再用同一令牌的 `diagnostics … --section geometry`、`measure` / `cloud` 核对露出面与周围障碍。锚点半径 25 mm 内可能有多个物体，不能把整片跨度当夹宽。只有独立看清目标、两侧夹持面和退路才可按 [夹姿](grasp.md) 评估及做整案几何预检。不自动改为搬容器，不再近拍；证据仍不足就停。
- 普通截面的 `anchor_mm` 是表面锚点；结合支撑面 `support_mm`、口沿 `rim_mm`、可见高度 `height_mm` 及 `bands` 各段的 `z_range_mm`、点数、跨度和中位数选取有支撑的夹持截面。世界轴跨度不等于任意方向的对夹宽度，不把表面 Z 当 TCP 高度。`diagnostics <diagnostics_id> --section geometry` 本地取完整截面和 `points_mm`（最多 512 点，非全量）；`--section inspection` 查看 `views`。
- 几何不能证明物品身份或补全遮挡。`low_evidence=true` 或证据矛盾时不据此执行；仍无法确认就停，不反复猜高度，不改变显式部位、手臂、姿态、路径或交接方式。

## 固定视图补测（只读）

`measure` / `cloud` 仍只读指定相机的固定视图，不触发近拍，也不返回融合截面。按当前帧重选 ROI。优先 `measure` 看全部有效点的最小值、最大值、中位数和跨度；细窄边沿用 `--stride 1`。要逐像素点时才用 `cloud`，`uv` 与 `xyz_mm` 一一对应，超过 4096 个有效点会抽样并标记 `downsampled=true`，统计量仍基于全部 `valid_count` 个点。换 `--cam table_side` 时按侧图重选像素。

```powershell
& $py $cli measure --frame-id $id --roi $u0 $v0 $u1 $v1 --stride 2
& $py $cli cloud --frame-id $id --roi $u0 $v0 $u1 $v1 --stride 1 --z-range $low $high
& $py $cli pixel2world --frame-id $id --cam head_overview --u $du --v $dv
```

`EMPTY_SELECTION`：Z 筛选为空，按 `raw_z_range_mm` 调整或去掉筛选，不是传感故障。`INSUFFICIENT_POINTS`：局部点不足，可同帧改选区或减小步长；仅在获准且本轮尚未主动分析时可按上节补观测一次。`SENSOR_ERROR`：传感故障，立即停。失败详情用 `diagnostics <diagnostics_id>`，见 [停止与诊断](recovery.md)。
