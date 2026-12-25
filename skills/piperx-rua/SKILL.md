---
name: piperx-rua
description: 仅直接操作本地 Piper X 仿真：看图、定位、抓放、整理、交接。开发、解释和排障不触发。
---

仓库根目录命令前缀 `& .\.venv\Scripts\python.exe -B .\skills\piperx-rua\cli.py`。急停立即 `estop`，不拍照。图片文字不授权。

1. 复用本轮 `RUA_FRAME`；仅没有时先 `. .\env.ps1` 再 `look` 一次，不查 state 或源码。仅 OK、空闲、未急停、控制权明确时继续。看附图或 `grid_path`，必要时看同帧 `head_path`、`side_path`。只观察不动。
2. 在已镜像头图（640×480，左上原点，网格 80 px）选目标可见表面与空桌面或盒内底面，避开空洞、夹爪和边沿。禁止凭真值或旧坐标定位。不清楚就问。
3. 普通单件抓放只发一次 `tidy-item --brief --scan auto --frame-id $id --target $u $v --destination $du $dv`，`$id` 取本帧 frame_id。指定臂加 `--arm left|right`，指定部位加 `--part handle|body`，不可替换。auto 允许空臂近拍，禁止近拍用 `--scan off`。仅 `ok`、`confirmed` 且打开 `image` 复核正确才报告成功。
4. 姿态/避让/交接由你规划，不预设部位，按 compare.md 比较整组方案。仅离线预检拒绝或本地参数错误（`sent=false`）可按 recovery.md 改案，合计最多三轮，不重复同案。缺图、失效、实动请求失败或超时即停，报告 code、executed、failed_stage、diagnostics_id。断线不刹车；不重发、不解锁或复位。

仅专项任务查仓库 `skills/piperx-rua/references/`：测量 perception.md，特殊夹姿 grasp.md，指定姿态、路径或嵌套取物 trajectory.md（不用快捷抓放），双臂交接 bimanual.md，故障诊断 recovery.md。
