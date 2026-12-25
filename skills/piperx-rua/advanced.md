# RUA 高级用法

在项目根目录 `. .\env.ps1`，设置 `$py = '.\.venv\Scripts\python.exe'`、`$cli = '.\skills\piperx-rua\cli.py'`。仅限本地 MuJoCo，默认 127.0.0.1:8000。检查退出码及 `ok`，不要将 HTTP 200 当成动作成功。仅使用最新照片的 ID，拍新照会使旧帧失效。世界系 +X 向桌面深处、+Y 向左、+Z 向上，位置 mm，外禀 XYZ 姿态 deg，速度 m/s。

## 指定路径：Agent 编排，SDK 验证和执行

先打开本轮照片。若另一臂已获授权且完成避让，先用 `look` 获取新帧，不重复避让。原图上选择像素范围，所有测量使用同一 `$id`。`measure` 返回选区内可见点的最小值、最大值、中位数与跨度；不是实例分割，不包含被遮挡部分。测量细窄盒沿用 `measure --stride 1`，不必手动拆分大选区。`cloud` 额外返回一一对应的 `uv` 和 `xyz_mm`，超过 4096 个有效点时自动抽样并标记 `downsampled=true`。统计量来自全部 `valid_count` 个有效点，不要用抽样数组替代完整测量。可用 `--cam table_side` 换视角，像素也必须相应重选。先测支撑面、杯沿和目标露出部分，再用 `--z-range` 限定世界 Z 范围，避免把其他物体误算进宽度。

```powershell
& $py $cli measure --frame-id $id --roi $u0 $v0 $u1 $v1 --stride 2
& $py $cli cloud --frame-id $id --roi $u0 $v0 $u1 $v1 --stride 1 --z-range $low $high
& $py $cli pixel2world --frame-id $id --cam head_overview --u $du --v $dv
& $py $cli evaluate-grasp --arm $arm --frame-id $id --xyz $x $y $z --rpy $roll $pitch $yaw --opening $opening --width $width
```

`evaluate-grasp` 只评估可见几何，不选姿态或保证可达。始终传与后续程序一致的 `--arm`。不传时保守保留双臂点云，悬在目标上方的手指也会被计为障碍物。`failed_index=null`、`steps=[]` 对单独评估属正常，不表示 IK 已失败。不要为了通过检查指定错误手臂。根据局部 ±Y 的对夹跨度估计 `$width`，留出预张开量 `$opening`。零角度竖直向下；非零角度需按旋转后的指垫（TCP 上下各约 10 mm）、指杆、掌部计算净空。用测量值构造每个三元数组：`$pre` 在 `$pick` 沿接近方向的反向约 60 mm 或更高；`$lift` 必须让负载底部也越过容器；`$via` 为绕障点，`$above` 为落点上方，`$release` 为留出负载底部间隙的释放 TCP。不要把表面 Z 直接当 TCP 高度。以下是模板，不是固定轨迹：

```powershell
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
# 可选：只预览，检查实际采样路径。失败时停止，不继续执行。
$json | & $py $cli preview --arm $arm --frame-id $id --actions -
```

将数值 JSON 通过标准输入传递，避免 PowerShell 5.1 丢掉引号。已获授权、已核对预览或选择内置预检后，**只发一次**：

```powershell
$json | & $py $cli execute-program --arm $arm --frame-id $id --actions -
```

程序只控制一臂，不会自动调整第二臂、改路、回位、重试或做语义验收。运动后原帧已消耗。失败时区分 `steps=[]`（未下发）与已有执行记录；成功后重新 `look` 看图验收。接触和宽度不能证明物体身份。

## 已授权的单件抓放：tidy-item

```powershell
& $py $cli tidy-item --scan auto --frame-id $id --target $u $v --destination $du $dv
```

- `--scan auto` 仅用于授权的抓放；不用于只看图。目标较远、可见像素少、盒沿遮挡、指定 `--part handle` 或初始分割/夹姿证据不足时，SDK 会在同一请求内先移动一只空臂，从两个近距离视点测深并回位，再规划抓取。`--arm` 同时限制观察和执行；`--scan off`（省略参数的默认值）禁止额外观察，`always` 强制近拍。`look`、`observe`、`measure`、`cloud`、`preview` 均不扫描或移动。
- 仅提交一次，不重复发 `look` 干扰旧帧。`inspection.reason=sufficient` 表示未补拍；`inspection.views` 列出视角和目标点贡献。若 `steps` 含 `inspect`/`scan_return`，即使后续规划失败，手臂也已执行过观察动作。场景变化、无有效腕部证据、碰撞或急停即停止，禁止自动重试。成功查看 `verification.head_path`，不要仅凭抓取状态判断。
- 从低盒取物时，点物体可见表面中央，不要点盒底。图中应能看到物体周围的底面及留给两指的间隙；以同帧空桌面为落点。服务按测得的支撑面和盒沿自动调整高度，无需另发抬升命令。
- `SEGMENTATION_FAILED` 表示无法分离目标或支撑面，`GRIPPER_CLEARANCE` 表示缺少可对夹的空间或支撑，`INVALID_DESTINATION` 表示落点不合适。报告具体原因，不绕过预检。
- `--arm auto|left|right` 默认 `auto`，允许必要时让空闲臂先避让、结束后恢复；`--no-home` 会把它留在避让位。用户指定手臂时按要求传入，此时另一臂不动。`--part body|auto|handle` 默认 `auto`；明确要求杯把时必须传 `--part handle`，无解也不得改抓杯身。
- `--strategy auto|top|tilted|side` 默认自动。`--clearance` 默认 80 mm，携带时保持抓取姿态，松爪后回当前场景初始 TCP；`--no-home` 仅垂直退出。仅在允许改变负载方向时用 `--allow-reorient`。

## 兼容命令（仅在明确指定或排障时使用）

`pick-place` 保留像素和命名两种模式，须指定左臂或右臂。以下为互斥示例，不得作为 `tidy-item` 失败后的自动替代。`plan-grasp` 仅预检到夹持，不代表能到落点。

```powershell
& $py $cli pick-place --arm right --frame-id $id --target $u $v --destination $du $dv --part handle
& $py $cli pick-place --arm right --object blue_mug --part handle
& $py $cli pick-place --arm left --object orange_cube
& $py $cli plan-grasp --arm right --frame-id $id --target $u $v --part handle
```

### 旧版 sequence（无程序帧保护）

仅供兼容，不用来绕过程序预检。一次请求限定单臂，动作序列最多 24 项。明确给出角度时使用世界系 XYZ 外禀角，`move_linear` 沿直线接近；提起后再返回，`return_home` 不复位场景。夹持后一定插入 `assert_grasp`，失败即停，不执行余下动作。

```powershell
$actions = @(
  @{type='move_arc'; target_xyz_mm=$pre; target_rpy_deg=$rpy},
  @{type='move_linear'; target_xyz_mm=$pick; target_rpy_deg=$rpy},
  @{type='gripper'; action='close'}, @{type='assert_grasp'},
  @{type='move_arc'; target_xyz_mm=$drop; clearance_mm=80},
  @{type='assert_grasp'}, @{type='gripper'; action='open'}, @{type='return_home'}
) | ConvertTo-Json -Compress -Depth 5
& $py $cli sequence --arm left --actions $actions
```

Windows PowerShell 5.1 将 JSON 传给原生程序可能丢失双引号，可改用 `--actions` 后接 `($actions.Replace('"','\"'))`。若接口版本不支持高级技能，不自动退化成几十次单步。

## 低层操作闭环（仅用于特殊任务或排障）

1. **观察**：`observe --grid` 返回 `frame_id`、双臂 TCP/开度、四路 `cameras` 的 `rgb_path`、`grid_path`、`K` 和 `T_world_cam`。实际打开图片，按外观确认目标与容器。先在 `head_overview` 定位，用 `table_side` 辨别高度和遮挡，腕部靠近后复核。网格每 80 px，左上像素为 (0,0)，右下 (639,479)。在原图上复核，避开边缘、夹爪和空洞。
2. **测量**：按图填入下列变量。对抓取表面和容器内部各取几处相邻点，使用同一个 `--frame-id`。`valid=false`、`STALE_FRAME`、深度不一致、目标被遮挡或缺图时重新观察，不得盲猜三维坐标。头图已经镜像，不要再翻转。返回的是**表面**，不是质心。运动后重新拍照。

```powershell
& $py $cli pixel2world --cam head_overview --u $u --v $v --frame-id $frameId
```

3. **规划**：根据实测表面、桌面和物品形状确定夹持高度。规则平放方块可取顶面与桌面中间；杯子应夹杯身，避开杯把和杯口。预抓取点通常在抓取点正上方约 60 mm，必须高于物品。先开爪、再接近，确保另一臂已让路。考虑携带物体最低点和盒沿高度，不能把 TCP 安全等同于负载安全。
4. **预检并执行**：`$x,$y,$z` 必须来自上述测量，不能照抄固定坐标。一次 `move-traj` 提交整个连续接近路径。若斜向接近需要严格垂直的最后一段，先 `move-arc` 到预抓点，再单段下降。检查 `reachable`、失败索引（从 0 开始）、原因与残差。每次执行仍会重新预检实际曲线；`check` 仅对应传入航点，并不替代自动弧线预检。

```powershell
$points = @(@{xyz_mm=@($x,$y,($z+60))},@{xyz_mm=@($x,$y,$z)}) | ConvertTo-Json -Compress
& $py $cli check --arm left --waypoints $points
# 仅在 reachable=true 时执行
& $py $cli move-traj --arm left --waypoints $points --max-speed 0.15
& $py $cli gripper --arm left --action close
& $py $cli observe
```

5. **搬运**：看腕图及 `jaw_mm` 确认没有空夹。再次核对目标，基于实测值选择盒内释放点，确保张爪不碰盒壁。弧顶高度为较高端点加净空；默认 80 mm，不等于避开一切障碍。必要时改用多航点绕行，禁止退化为几十次单步点击。

```powershell
& $py $cli move-arc --arm left --x $dropX --y $dropY --z $releaseZ --clearance 80
& $py $cli gripper --arm left --action open
& $py $cli observe --grid
```

6. **验收**：待物体落稳，必要时先垂直退开，再检查头部与侧面图，确认正确物品已脱爪、在容器内部，其他物品未误移。双臂交接优先采用中央桌面中转：左臂放下、退开，右臂重新观察并接手。报告照片路径与结果；证据不足时说明未确认。

## 停止与恢复

- 运动异常、碰撞风险或人要求停止：立即 `& $py $cli estop`。超时或断线不能假设已停，禁止重发动作；检查监控页和 `state`。人工确认前保持锁存。
- 预检失败时报告 `failed_waypoint_idx` 和 `reason`，等待人工确认。禁止读场景源码、日志、`object_mm`、`objects`、`qpos` 或真值标签来定位、判断成功或绕过碰撞检查。
- 可用 `gripper --arm right --action set --opening <mm>` 指定 0–100 mm 开度。`reset [--scene <name>]` 会清空现场并解除锁存，只在明确获准时使用。场景名：`single_pick_place`、`bimanual_handover`、`gso_semantic_sorting`、`gso_bimanual_handover`。
