# RUA 高级用法

在项目根目录 `. .\env.ps1`，设置 `$py = '.\.venv\Scripts\python.exe'`、`$cli = '.\skills\piperx-rua\cli.py'`。仅限本地 MuJoCo，默认 127.0.0.1:8000。检查退出码及 `ok`，不要将 HTTP 200 当成动作成功。仅使用最新照片的 ID，拍新照会使旧帧失效。世界系 +X 向桌面深处、+Y 向左、+Z 向上，位置 mm，外禀 XYZ 姿态 deg，速度 m/s。

按需阅读：[测量](references/perception.md) · [夹姿](references/grasp.md) · [PowerShell 程序模板与嵌套取物](references/trajectory.md) · [完整方案对比](references/compare.md) · [双臂交接](references/bimanual.md) · [停止与诊断](references/recovery.md)。从 [基础技能](SKILL.md) 开始，按需读 [接触运动](references/contact.md) 或 [显式快捷模式](references/shortcut.md)。

普通抓放、双臂或自定义抓取均先按 [目标分析](references/perception.md) 用一次 `analyze-region --frame-id $id --target $u $v --brief`。仅允许近拍时加 `--scan auto --arm $scanArm`；仅双臂均获准可选 `--arm auto`。只读或禁止近拍时用 `--scan off`，不得移动。复用返回的 `frame_id` 和 `geometry`，不重复近拍。同次可加 `--suggest-grasps`，建议不决定夹姿。Agent 用 `move_pose` 明写每个抓取目标的 XYZ+RPY 和完整路径；空爪触碰使用 `move_guarded`。

Agent 按当帧图像确认身份、按实测截面设计夹持与接手组合，无部位偏好，不按任务名预设或照抄示例。保持显式约束，用 `compare-programs --frame-id $id --programs - --brief` 独立预演 1–4 组。顶层 `ok` 仅表示完成比较；交接撤离可绕行时加 `--repair-retreat`，按 compare.md 区分 `passed_indices` 原案与 `repaired_indices` 修复案（修复须作为新案重新比较）。获准后自选通过的整案，原样 `execute-program` 一次。离线改案合计最多三轮，实动不重试。

## 兼容命令（仅明确要求快捷模式且有运动授权时使用）

`pick-place` 保留像素和命名两种模式，须指定左臂或右臂。以下为互斥示例，不得作为 `tidy-item` 失败后的自动替代。`plan-grasp` 仅预检到夹持，不代表能到落点。

```powershell
& $py $cli pick-place --arm right --frame-id $id --target $u $v --destination $du $dv
& $py $cli pick-place --arm right --object blue_mug
& $py $cli pick-place --arm left --object orange_cube
& $py $cli plan-grasp --arm right --frame-id $id --target $u $v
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

## 低层接口示例（仅在明确授权分步操作时使用，不用于普通任务或排障）

1. **观察**：优先复用本轮图像；仅在需要完整标定且尚未分析时才用 `observe --grid`，它返回 `frame_id`、双臂 TCP/开度、四路 `cameras` 的 `rgb_path`、`grid_path`、`K` 和 `T_world_cam`。实际打开图片，按外观确认目标与容器。先在 `head_overview` 定位，用 `table_side` 辨别高度和遮挡，腕部靠近后复核。网格每 80 px，左上像素为 (0,0)，右下 (639,479)。在原图上复核，避开边缘、夹爪和空洞。
2. **测量**：专项规划先用上面的目标分析，`$frameId` 取返回帧。按图填入下列变量。对抓取表面和容器内部各取几处相邻点，使用同一个 `--frame-id`。`valid=false`、`STALE_FRAME`、深度不一致、目标被遮挡或缺图时停止，不得盲猜三维坐标。头图已经镜像，不要再翻转。返回的是**表面**，不是质心。执行方案后重新拍照验收；分析近拍后直接用返回帧。

```powershell
& $py $cli pixel2world --cam head_overview --u $u --v $v --frame-id $frameId
```

3. **规划**：根据实测表面、桌面和物品形状确定夹持高度。规则平放方块可取顶面与桌面中间；严格遵守用户指定抓取部位。预抓取点通常在抓取点正上方约 60 mm，必须高于物品。先开爪、再接近，确保另一臂已让路。考虑携带物体最低点和盒沿高度，不能把 TCP 安全等同于负载安全。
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

6. **验收**：待物体落稳，必要时先垂直退开，再检查头部与侧面图，确认正确物品已脱爪、在容器内部，其他物品未误移。双臂交接按授权方式执行，不擅自改为桌面中转。报告照片路径与结果；证据不足时说明未确认。
