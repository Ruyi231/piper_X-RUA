# 目标分析与固定视图测量

在仓库根目录，`$py = '.\.venv\Scripts\python.exe'`，`$cli = '.\skills\piperx-rua\cli.py'`。普通抓放和复杂任务共用同一套 RGB-D 观测。抓取看下节；只测落点、障碍或[接触面](contact.md)时直接用固定视图。

## 阶段边界

成功执行后必须用新 `look` 观察，检查 `grip_state` 和实际位置；新图替代旧帧。已持物时不重做首次抓取分析，不发主动近拍。结合固定视图测量与[交接条件](bimanual.md)选下一段。`contact` 不等于 `holding`；状态与图像冲突、反馈缺失或仍看不清就停。

## 首次抓取：同一目标只分析一次

先看本轮头图和侧图，确认物品与指定部位。`$id` 取当前 `frame_id`，`$u,$v` 取已镜像头图上目标的可见表面，避开空洞、夹爪、盒底和边缘。不要复制旧坐标。仅在空闲、未急停、控制权和授权明确时继续。

- 已获实动授权且允许近拍：用 `analyze-region --scan auto`。服务先看固定视图，证据不足才做一次腕部近拍往返，可能包含多个视点。`auto` 和强制近拍 `always` 都必须传 `--arm`；Agent 按视野、净空和授权选空臂 `$scanArm`（`left` 或 `right`）。不要用 `always` 追拍。观察臂不决定抓取臂，后续评估和程序仍用具体的 `left` / `right`。
- 若从原始视图就看出负载轮廓被遮挡、可用净空很窄，或下一段需要辨认被夹持表面，可在**第一次**分析时选 `--scan always --arm $scanArm` 获得双视点证据；只限获准近拍的空臂。`auto` 根据当前深度判断，不知道后续任务。
- 视角有要求时，在同一次近拍请求传 `--view-yaw $deg`（SDK：`view_yaw_deg=deg`），必须明确指定一条获准的观察臂。范围 −180° 到 180°，指**从相机看向目标**的水平中心方向：0° 沿世界 +X，+90° 沿 +Y（相机位于目标 −Y 侧）。按缺口自主选角；它不是夹姿，也不授权运动。两视点绕焦点展开，`auto` 仍可能不动。回执中 `view_yaw_deg` 是请求角，实拍机位见 `inspection.views[].origin_mm`。不可达不改臂、不追拍。
- 若两个具体视向或先后顺序很重要，用 `--view-yaws $w1 $w2`（SDK：`view_yaws_deg=(w1,w2)`）**替代** `--view-yaw`。同一获准空臂、同一次往返，两角各在 ±180° 内，短弧夹角 30°–120°。按给定顺序预检，不调换、不另选。`inspection.focus_mm` 是计划焦点，是否真的拍到看实际机位及步骤。
- 只读、只预演或禁止近拍：保持下例的 `--scan off`（默认），不得移动。`off/auto/always` 三选一，不能串行追拍。
- 若希望参考夹姿，可在**同一次** `analyze-region` 加 `--suggest-grasps`。`geometry.grasp_suggestions` 仅为可选几何建议，不证明身份、可达、夹稳或路径安全；可全部不用。Agent 自选臂、部位、显式姿态与完整路径，不能直接拿建议执行。
- Python SDK（导入见 [compare.md](compare.md)）：`rua.inspect(frame_id, (u, v))` 即 `analyze-region --brief --scan off`；按上面条件才传 `scan='auto', arm=scan_arm`，需要建议时传 `suggest_grasps=True`。与 CLI 二选一。

```powershell
$a = & $py $cli analyze-region --scan off --frame-id $id --target $u $v --brief | ConvertFrom-Json
if ($LASTEXITCODE -ne 0 -or $a.ok -ne $true -or $null -eq $a.executed -or !$a.frame_id -or !$a.geometry) {
  $a | ConvertTo-Json -Depth 8
  throw '停止，不重发'
}
$id = $a.frame_id
$g = $a.geometry
$g | ConvertTo-Json -Depth 8
```

- `inspection.reason` 解释是否需要近拍，`executed=false` 表示未动，`true` 表示进入了观察动作，不代表已抓取。完整响应的 `inspection.frame_id` 在摘要顶层也叫 `frame_id`。评估、比较、执行一律用返回的 `$id` 和对应几何；不要再 `look` / `observe` 覆盖证据。已分析的原帧和近拍返回帧视为同一轮，不按候选、手臂或改案轮次再拍，也不叠加 `inspect-grasps`。
- 若 `scope=visible_patch`，近拍深度一致但表面归属不确定，`bands=[]`。先看原图辨认，再用同一回执的 `diagnostics … --section geometry`、`measure` / `cloud` 核对露出面与周围障碍。锚点半径 25 mm 内可能有多个物体，不能把整片跨度当夹宽。只有独立看清目标、两侧夹持面和退路才可按 [夹姿](grasp.md) 评估及做本段几何预检。不自动改为搬容器，不再近拍；证据仍不足就停。
- 普通截面的 `anchor_mm` 是表面锚点；结合支撑面 `support_mm`、口沿 `rim_mm`、可见高度 `height_mm` 及 `bands` 各段的 `z_range_mm`、点数、跨度和中位数选取有支撑的夹持截面。世界轴跨度不等于任意方向的对夹宽度，不把表面 Z 当 TCP 高度。`diagnostics <diagnostics_id> --section geometry` 本地取完整截面和 `points_mm`（最多 512 点，非全量）；`--section inspection` 查看 `views`。
- 几何不能证明物品身份或补全遮挡。`low_evidence=true` 或证据矛盾时不据此执行；仍无法确认就停，不反复猜高度，不改变显式部位、手臂、姿态、路径或交接方式。

## 固定视图补测（只读）

`measure` / `cloud` 仍只读指定相机的固定视图，不触发近拍，也不返回融合截面。按当前帧重选 ROI。只读补测可共用同一帧（最多 8 个并发），不要与拍照、近拍、预检、实动或复位并发。不同相机分别选像素；以同一个 `frame_id` 传给所有查询。优先 `measure` 看全部有效点的最小值、最大值、中位数和跨度；细窄边沿用 `--stride 1`。要逐像素点时才用 `cloud`，`uv` 与 `xyz_mm` 一一对应，超过 4096 个有效点会抽样并标记 `downsampled=true`，统计量仍基于全部 `valid_count` 个点。换 `--cam table_side` 时按侧图重选像素。抓放时在同帧量目标周围和落点的支撑面、边界、障碍与净空，不用落点像素直接代替释放 TCP。

```powershell
& $py $cli measure --frame-id $id --roi $u0 $v0 $u1 $v1 --stride 2
& $py $cli cloud --frame-id $id --roi $u0 $v0 $u1 $v1 --stride 1 --z-range $low $high
& $py $cli pixel2world --frame-id $id --cam head_overview --u $du --v $dv
```

`EMPTY_SELECTION`：Z 筛选为空，按 `raw_z_range_mm` 调整或去掉筛选，不是传感故障。`INSUFFICIENT_POINTS`：局部点不足，可同帧改选区或减小步长；仅在获准且本轮尚未主动分析时可按上节补观测一次。`SENSOR_ERROR`：传感故障，立即停。失败详情用 `diagnostics <diagnostics_id>`，见 [停止与诊断](recovery.md)。
