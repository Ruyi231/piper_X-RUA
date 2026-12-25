# 指定路径与嵌套取物

先按 grasp.md 同帧批量评估多个抓姿。仅用户允许时才用 `inspect-grasps` 主动近拍。将避让、抓取、持物旋转、释放等按授权范围写入程序，不擅自增加松爪或回位。预览拒绝时按 recovery.md 改案。

在项目根目录 `. .\env.ps1`，设置 `$py = '.\.venv\Scripts\python.exe'`、`$cli = '.\skills\piperx-rua\cli.py'`。仅限本地 MuJoCo，默认 127.0.0.1:8000。检查退出码及 `ok`，不要将 HTTP 200 当成动作成功。仅使用最新照片的 ID，拍新照会使旧帧失效。世界系 +X 向桌面深处、+Y 向左、+Z 向上，位置 mm，外禀 XYZ 姿态 deg，速度 m/s。

仅按明确授权编排整组动作。TCP 局部 ±Y 对夹、−Z 接近。只取内容物时量露出部分与口沿，核对指垫、指杆、掌部和负载净空，先直线提离再横移。证据不足即停，不换部位。不要把自然语言或名称当动作，不做逐步试探。

先打开本轮照片。若另一臂已获授权且完成避让，先用 `look` 获取新帧，不重复避让。原图上选择像素范围，所有测量使用同一 `$id`。`measure` 返回选区内可见点的最小值、最大值、中位数与跨度；不是实例分割，不包含被遮挡部分。测量细窄盒沿用 `measure --stride 1`，不必手动拆分大选区。`cloud` 额外返回一一对应的 `uv` 和 `xyz_mm`，超过 4096 个有效点时自动抽样并标记 `downsampled=true`。统计量来自全部 `valid_count` 个有效点，不要用抽样数组替代完整测量。可用 `--cam table_side` 换视角，像素也必须相应重选。先测支撑面、杯沿和目标露出部分，再用 `--z-range` 限定世界 Z 范围，避免把其他物体误算进宽度。

```powershell
& $py $cli measure --frame-id $id --roi $u0 $v0 $u1 $v1 --stride 2
& $py $cli cloud --frame-id $id --roi $u0 $v0 $u1 $v1 --stride 1 --z-range $low $high
& $py $cli pixel2world --frame-id $id --cam head_overview --u $du --v $dv
& $py $cli evaluate-grasp --arm $arm --frame-id $id --xyz $x $y $z --rpy $roll $pitch $yaw --opening $opening --width $width
```

`evaluate-grasp` 只评估可见几何，不选姿态或保证可达。始终传与后续程序一致的 `--arm`。不传时保守保留双臂点云，悬在目标上方的手指也会被计为障碍物。`failed_index=null`、`steps=[]` 对单独评估属正常，不表示 IK 已失败。不要为了通过检查指定错误手臂。根据局部 ±Y 的对夹跨度估计 `$width`，留出预张开量 `$opening`。零角度竖直向下；非零角度需按旋转后的指垫（TCP 上下各约 10 mm）、指杆、掌部计算净空。用测量值构造每个三元数组：`$pre` 在 `$pick` 沿接近方向的反向约 60 mm 或更高；`$lift` 必须让负载底部也越过容器；`$via` 为绕障点，`$above` 为落点上方，`$release` 为留出负载底部间隙的释放 TCP。不要把表面 Z 直接当 TCP 高度。以下是模板，不是固定轨迹。PowerShell 5.1 用数值数组，不拼接 JSON、不把未知值强转为 0。CLI 在发包前校验整组动作；位置、姿态、开度、速度等数值字段可兼容 `"-120"` 这样的 JSON 数字字符串，不接受单位、空串或缺失轴。

```powershell
# 数值来自当前帧的测量和规划；含算术的单个分量加括号。
$pick = @($x, $y, $z)
$rpy = @($roll, $pitch, $yaw)
$actions = @(
  @{type='gripper'; action='set'; opening_mm=$opening},
  @{type='move_arc'; target_xyz_mm=$pre; target_rpy_deg=$rpy; clearance_mm=25},
  @{type='move_linear'; target_xyz_mm=$pick; target_rpy_deg=$rpy; max_speed_mps=0.10},
  @{type='gripper'; action='close'; until='stable_contact'; expected_width_mm=$width},
  @{type='move_linear'; target_xyz_mm=$lift; max_speed_mps=0.12},
  @{type='move_spline'; waypoints=@(@{xyz_mm=$via}, @{xyz_mm=$above})},
  @{type='move_linear'; target_xyz_mm=$release},
  @{type='gripper'; action='open'},
  @{type='move_linear'; target_xyz_mm=$above}
)
$json = ConvertTo-Json -InputObject $actions -Compress -Depth 8
# 只预览，不移动。逐项都指定了 arm 时，两次调用均可省略 --arm。
$preview = $json | & $py $cli preview --arm $arm --frame-id $id --actions - | ConvertFrom-Json
if ($LASTEXITCODE -ne 0 -or $preview.ok -ne $true) { $preview; return }
$preview.preview
```

将数值 JSON 通过标准输入传递，避免 PowerShell 5.1 丢掉引号。预览失败时按 recovery.md 判断能否纠错。仅获授权且预览通过、核对路径后，复用同一 `$json`、`$id` 和手臂设置，**只发一次**：

```powershell
$json | & $py $cli execute-program --brief --arm $arm --frame-id $id --actions -
```

默认控制一臂；授权双臂协作时逐项指定 `arm`（见 bimanual.md），不会自动调整第二臂、改路、回位、重试或做语义验收。运动后原帧已消耗。实动请求失败即停，报告 executed、failure_phase、failed_stage 和 failed_index；成功后重新 `look` 看图验收。接触和宽度不能证明物体身份。闭爪必须传实测宽度，失夹即停。连续转弯使用同一个 `move_spline`。
