# RUA 高级用法

在项目根目录 `. .\env.ps1`，设置 `$py = '.\.venv\Scripts\python.exe'`、`$cli = '.\skills\piperx-rua\cli.py'`。仅限本地 MuJoCo，默认 127.0.0.1:8000。检查退出码及 `ok`，不要将 HTTP 200 当成动作成功。仅使用最新照片的 ID，拍新照会使旧帧失效。世界系 +X 向桌面深处、+Y 向左、+Z 向上，位置 mm，外禀 XYZ 姿态 deg，速度 m/s。

从 [基础技能](SKILL.md) 开始，按需读 [测量](references/perception.md)、[夹姿](references/grasp.md)、[动作字段](references/trajectory.md)、[双臂交接](references/bimanual.md)、[空爪接触](references/contact.md)、[整案预检与提交](references/compare.md) 或 [停止与诊断](references/recovery.md)。

## 接口边界

- `observe --grid` 用于需要四路图和完整标定时，返回 `frame_id`、双臂 TCP/开度及各路 `rgb_path`、`grid_path`、`K`、`T_world_cam`。不与 `look` 连拍。640×480 图像左上为 (0,0)，右下为 (639,479)，头图已经镜像。`pixel2world` 在同一帧测的是表面，不是质心；`valid=false`、帧失效或证据不足时不猜坐标。
- `evaluate-grasps` 只评估 Agent 提交的夹姿，不验证落点。`check` 仅检查传入航点，不代表其他曲线或负载通过。`compare-programs` 可只验当前段一个方案；任何建议都不替 Agent 决策。
- `move-traj`、`move-arc`、`gripper` 是独立实动请求，旧 `sequence` 没有程序帧保护。仅用于明确授权的单项操作或兼容测试，不作为普通任务、排障或预检失败的替代路径。不拆成多次动作试路，不凭开度判断夹稳，不在实动失败后追加动作。
