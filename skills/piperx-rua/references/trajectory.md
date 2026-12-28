# 指定路径与嵌套取物

先按 [目标分析](perception.md) 做一次 `analyze-region --scan auto` 并指定获准的观察臂；只读或禁止近拍用 `--scan off`。依据 `geometry.bands` 或经图像及同帧测量核实的局部对夹面选夹持截面，用返回的 `frame_id` 按 [夹姿](grasp.md) 同帧批量评估，不追加近拍。将避让、抓取、持物旋转、释放等按授权范围写入程序，不擅自增加松爪。用 [完整方案对比](compare.md) 做整案几何预检（不预测抓稳）。拒绝时按 recovery.md 改案。

在项目根目录 `. .\env.ps1`，设置 `$py = '.\.venv\Scripts\python.exe'`、`$cli = '.\skills\piperx-rua\cli.py'`。仅限本地 MuJoCo，默认 127.0.0.1:8000。检查退出码及 `ok`，不要将 HTTP 200 当成动作成功。仅使用最新照片的 ID，拍新照会使旧帧失效。世界系 +X 向桌面深处、+Y 向左、+Z 向上，位置 mm，外禀 XYZ 姿态 deg，速度 m/s。

仅按明确授权编排整组动作。TCP 局部 ±Y 对夹、−Z 接近。只取内容物时量露出部分与口沿，核对指垫、指杆、掌部和负载净空，先直线提离再横移。证据不足即停，不换部位。不要把自然语言或名称当动作，不做逐步试探。

若另一臂已获授权且在分析前完成避让，用避让后的新图选点，不重复避让。`$id` 取分析返回帧。仅需补量口沿、落点或局部表面时使用下列固定视图 `measure` / `cloud` / `pixel2world`，均不移动。按图重选 ROI 和落点，不用旧坐标；不可把选区内所有点当作同一物品。

```powershell
& $py $cli measure --frame-id $id --roi $u0 $v0 $u1 $v1 --stride 2
& $py $cli cloud --frame-id $id --roi $u0 $v0 $u1 $v1 --stride 1 --z-range $low $high
& $py $cli pixel2world --frame-id $id --cam head_overview --u $du --v $dv
& $py $cli evaluate-grasp --arm $arm --frame-id $id --xyz $x $y $z --rpy $roll $pitch $yaw --opening $opening
```

`evaluate-grasp` 只评估可见几何，不选姿态或保证可达。始终传与后续程序一致的 `--arm`。不传时保守保留双臂点云，悬在目标上方的手指也会被计为障碍物。`failed_index=null`、`steps=[]` 对单独评估属正常，不表示 IK 已失败。不要为了通过检查指定错误手臂。根据局部 ±Y 截面留出预张开量 `$opening`。省略 `--width` 和 `expected_width_mm` 时自动从可见深度估计净空，不需要预测夹稳开度。确有保护下限才传 `min_opening_mm`，不要用估宽代替。零角度竖直向下；非零角度需按旋转后的指垫（TCP 上下各约 10 mm）、指杆、掌部计算净空。用测量值构造每个三元数组：`$pre` 在 `$pick` 沿接近方向的反向约 60 mm 或更高；`$lift` 必须让负载底部也越过容器；`$via` 为绕障点，`$above` 为落点上方，`$release` 为留出负载底部间隙的释放 TCP。不要把表面 Z 直接当 TCP 高度。以下仅说明字段结构，禁止复制示例作为方案。PowerShell 5.1 用数值数组，不拼接 JSON、不把未知值强转为 0。CLI 在发包前校验整组动作；位置、姿态、开度、速度等数值字段可兼容 `"-120"` 这样的 JSON 数字字符串，不接受单位、空串或缺失轴。

```powershell
# 数值来自当前帧的测量和规划；含算术的单个分量加括号。
$pick = @($x, $y, $z)
$rpy = @($roll, $pitch, $yaw)
$actions = @(
  @{type='gripper'; action='set'; opening_mm=$opening},
  @{type='move_arc'; target_xyz_mm=$pre; target_rpy_deg=$rpy; clearance_mm=25},
  @{type='move_linear'; target_xyz_mm=$pick; target_rpy_deg=$rpy; max_speed_mps=0.10},
  @{type='gripper'; action='close'},
  @{type='move_linear'; target_xyz_mm=$lift; max_speed_mps=0.12},
  @{type='move_spline'; waypoints=@(@{xyz_mm=$via}, @{xyz_mm=$above})},
  @{type='move_linear'; target_xyz_mm=$release},
  @{type='gripper'; action='open'},
  @{type='move_linear'; target_xyz_mm=$above}
)
```

**收尾**：完整抓放、交接并释放、推按任务的 CLI/SDK 默认 `home`。只移动或持物等待不自动回位。连续任务用 `finish='standby'` 动态待机，`retreat` 仅竖直上退 90 mm，`hold` 保留末位（含用户指定终姿）。显式 `return_home`/`standby`/`retreat` 动作表示自行安排收尾，不再自动追加。所有收尾均纳入整案预检；若自选待机绕行，请写入动作并用 `hold`。禁止用 `reset` 回位。预检与执行必须传相同的 `finish`。

将每套动作独立装入 `@{arm=$arm; actions=$actions}`。按 [完整方案对比](compare.md) 用 `compare-programs` 逐组检查；`preview` 可另看单条轨迹，不替代整组比较。保留同帧原方案，仅获实动授权后选择通过组原样 `execute-program` 一次。

默认控制一臂；授权双臂协作时逐项指定 `arm`（见 bimanual.md），不移动未授权臂、不自行改路、重试或做语义验收。运动后原帧已消耗。实动请求失败即停，报告 executed、failure_phase、failed_stage 和 failed_index；成功后重新 `look` 看图验收。接触和宽度不能证明物体身份。闭爪只发一次，底层限力找正并等待稳定接触，空夹或失夹即停。连续转弯使用同一个 `move_spline`。
