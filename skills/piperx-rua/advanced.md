# RUA 高级用法

在项目根目录 `. .\env.ps1`，设置 `$py = '.\.venv\Scripts\python.exe'`、`$cli = '.\skills\piperx-rua\cli.py'`。仅限本地 MuJoCo，默认 127.0.0.1:8000。检查退出码及 `ok`，不要将 HTTP 200 当成动作成功。仅使用最新照片的 ID，拍新照会使旧帧失效。世界系 +X 向桌面深处、+Y 向左、+Z 向上，位置 mm，外禀 XYZ 姿态 deg，速度 m/s。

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

### 自定义连续动作

只在标准抓放不适用时，按下方方式测量出实际坐标。一次请求限定单臂，动作序列最多 24 项。明确给出角度时使用世界系 XYZ 外禀角，`move_linear` 沿直线接近；提起后再返回，`return_home` 不复位场景。夹持后一定插入 `assert_grasp`，失败即停，不执行余下动作。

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
