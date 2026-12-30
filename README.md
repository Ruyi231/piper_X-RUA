# Piper X 双臂仿真控制面板

本机 Windows 11 仿真服务。使用官方 Piper X 模型，MuJoCo 执行物理步进，FastAPI 在同一端口提供四路 MJPEG 和静态网页。仅绑定回环地址，不连接真机。`Skydive 式 Agent` 用于记录控制方，不会自动启动外部应用或执行动作。

[RUA 规划与驱动边界](docs/development.md#rua-规划与驱动边界) · [双臂仿真架构蓝图（可编辑 SVG，图中物理预演现为可选诊断）](docs/architecture.svg) · [高清 PNG](docs/architecture.png) · [旧版扁平图源文件（Fireworks JSON）](docs/architecture.json)

## 启动

```powershell
cd D:\agent_space\skydive-piperx-sim
.\run_sim.ps1
```

启动前可在当前 PowerShell 设 `$env:PIPERX_RUNTIME='shadow'`，仅观测和几何预检，允许急停，禁止运动、复位和近拍。默认 `sim` 是现有仿真；`real` 因未接入硬件驱动、传感器和独立安全联锁而拒绝启动。`shadow` 当前仍读仿真传感器，不代表已连接真机。`look` / `state` 返回 `runtime` 与 `motion_enabled`。

等待终端显示启动完成，再用浏览器打开 `http://127.0.0.1:8000`。启动时先在推流线程初始化 OpenGL 资源，不拍照、不发动作，未订阅时不持续渲染。首次加载等待四个画面出现。关闭页面后在终端按 Ctrl+C，自动轮次写入 `logs/episodes/`。端口冲突可用 `-Port 8001`。`-Backend mock` 只用于测试界面；默认 `mujoco`，也可通过 `SIM_BACKEND` 指定。不要启动多个 Uvicorn worker。

- 环境已初始化。重新搭建需 D 盘上的 Python 3.11–3.13 和可执行的 `uv`，启动脚本在缺失 `.venv` 时按 `uv.lock` 创建环境。更新依赖前先执行 `. .\env.ps1`，再执行 `uv sync --locked --no-python-downloads`。
- 建议在 Windows「设置 → 系统 → 显示 → 图形」中为 `D:\agent_space\skydive-piperx-sim\.venv\Scripts\python.exe` 选择高性能 MX350，重启服务生效。本机验收使用 Intel UHD。仓库、依赖、临时目录、缓存和日志均配置在 D 盘。

![双臂控制面板实测](docs/panel.png)

### 机位和坐标

[头部](docs/cameras/head_overview.jpg) · [台面](docs/cameras/table_side.jpg) · [左腕](docs/cameras/left_wrist.jpg) · [右腕](docs/cameras/right_wrist.jpg)

- 头部镜头位于底座中点向操作者伸出 50 mm、高 600 mm 的支架上，向下 55°，主点上移 95 px。显示端水平镜像使蓝标左臂在左、绿标右臂在右。侧前镜头俯角约 10°，适合判断高度。
- 两个浮层随当前选中臂的末端位置透视投影。切换左右臂时箭头角度可能改变，世界轴定义不变。腕部相机保持原始挂载和 64° 视场。
- `python -m sim.export_views` 从初始物理快照导出四张原始 JPEG 和拼图。外部带贴图刚体及下载说明见 [assets/objects](assets/objects/README.md)。

## 录制与回放

1. 在面板点 **录制**，确认计时开始再给 Agent 下达指令。无需让 Agent 在每步加录像命令。预拍或第一次观测也需要在起录之后，未录到的图像不能追补。
2. 任务结束或失败后点 **停止**，再点 **任务回放**。回放会打开独立只读页，原面板仍可急停。关掉页签不等于停录；停止录像、暂停回放也不等于停止机械臂。
3. **[任务分镜](docs/cameras/rua_story.jpg)**：事件列表点「分镜」，按全程、请求记录或实测步骤浏览，切换四路相机，点任意图片回到对应事件和毫秒。每页最多 12 张，可保存本页 PNG。实测取这一步最后一条能与回执核对的反馈，标出 Z、开度和相机时差，不等于动作完成。未执行的方案不会生成动作分镜；缺帧不补图。
   - 从事件列表选观测、候选比较或执行。事件详情右侧的 **关键帧** 可直接定位点云和回执，连几毫秒的测量也能暂停查看。相同毫秒的场景与复核点云分开列出，C 编号对应点云文件，不是时间顺序。点观测原图核对像素与选区；旋转、缩放或聚焦点云。区分**提交航点、预检通过部分的 FK 采样、双臂实测 TCP**，按编号显隐候选。只提交过的方案才标「已提交」，不意味着实动成功。红叉需有实际碰撞坐标。
   - [像素与选区测量](docs/cameras/rua_measure.jpg)：单点显示世界 XYZ 和光学深度，有匹配标定时画光心到回波的虚线。ROI 虚框和逐轴中位数来自全部有效样本，不从稀疏预览估算，不是物体尺寸。
4. 在候选或执行事件点 **查看路径投影**，切换头部/侧面原图，开关候选、航点、预检、拦截或已实动的 TCP 图层，**保存 PNG**。只投影到关联的静态观测，不推断遮挡或补画缺测；[示例：侧视图对比三条候选](docs/cameras/rua_projection.png)。没有同帧原图和标定时不提供此选项。
5. 点击阶段跳到对应实测片段；在**机械臂反馈 → 曲线**中选夹爪开度、XYZ、RPY 或两侧指垫力，拖动曲线同步定位录像。缺测不补零；大于 250 ms 的采样空档、欧拉角跨界不连线。单路视频距当前回放时刻超过 250 ms 时，保留并淡化最后一张已解码画面、标明滞后毫秒数；这不是机械臂暂停。
6. 在**事件列表 → 耗时**对照请求、规划计时和动作之间的间隔。点最长请求或最长步间隔可定位。并发请求按时间并集算覆盖；请求间隔不计片头片尾。释放后复核可能占用下一步前的间隔，不能重复相加。记录不完整不推断空档。[耗时视图示例](docs/cameras/rua_timing.png)（预检加速前的录制，不是当前性能基准）。
7. [夹姿对比](docs/cameras/rua_pose.jpg)：选夹姿评估事件，或在程序详情选一条**请求姿态**。箭头沿局部 −Z 指向 TCP，横线表示 ±Y 对夹方向，圆点标 +Y。预开度来自显式请求；没有开度时横虚线只示方向。**实测夹姿**按采样的 RPY 和开度绘制。图标不是实体碰撞模型，夹姿评估不等于轨迹已通过或已执行。
8. [腕部实拍机位](docs/cameras/rua_inspection.jpg)：选近拍事件，点击 **W1 / W2 / 融合** 同步定位到对应点云；点 **实拍机位** 切换光心和朝向。虚线连接光心与选点，不是运动路线。旧录制缺少标定时不画朝向，缺帧不补。事件详情列出各路实测距离和样本数；「实例未确认」表示只看清了局部，不能据此断定可夹。
   - [双视向对照](docs/cameras/rua_direction.jpg)：分别显示调用方请求的 W1 → W2 和实拍光心指向计划焦点的水平方位，不用选点代替焦点。点 **◇ 融合复核** 跳到融合帧，紫菱形标出另一机位独立复核的孤立像素，不证明夹稳或净空。缺标定、无对应帧或证据不足不画。
9. [初抓归属对照](docs/cameras/rua_pickup.jpg)：点「候选对比」再展开点云下方的 **初抓 · 原场景**。按方案看青绿拟抓点、橙色静态障碍、紫色预检夹姿，点 **看局部** 放大。开关「预检曲线」可隐藏预检夹姿。共享起手的候选可共用一张划分。候选对比在自然播放与回执处显示原场景，关键帧按编号逐一展示；手动切换只影响查看，不代表选中方案、已夹稳或实动。每份最多显示 3000 点，未确认归属时没有拟抓点。
10. [持物跨段复核](docs/cameras/rua_load.jpg)：在已有负载的预检或执行事件，点 **场景 / 复核** 对比同一时刻的点云。**看局部** 放大测量区域；用 **配准 / 静态** 单独看已匹配表面和保留作防撞的点。只显示新帧回波，不填补旧参考。事件详情的原始点数不是独立体素数，也不代表夹稳、路径通过或已执行。

![同一时钟下的四路视频、点云、轨迹与实测指力](docs/cameras/rua_replay.jpg)

- **不启动仿真也能看**：在 Edge 中直接打开 [frontend/replay.html](frontend/replay.html)，点「选择录像文件夹」，选 `logs/recordings` 或其中一条的目录。只读本地文件，不向网络上传。选择复制的录像时要带上 `.idx`、`.avi`、JSON 和原图；目录中没有 `summary.json` 的未封口记录不会显示。
- 点各路 **AVI** 或点云 **PLY** 下载。默认目录 `logs/recordings/<id>/`，保留整个目录才能交互回放。单个 AVI 用平均帧率，精确时间以回放页和 `manifest.json` 为准。使用默认启动器时，访问 `http://127.0.0.1:8000/replay.html`。
- **合成一个视频**：执行 `. .\env.ps1` 后用 `& .\.venv\Scripts\python.exe -B -m scripts.export_replay .\logs\recordings\<id>`（将 `<id>` 换成一条录制目录名）。使用项目开发依赖 Playwright 和本机 Edge，无需服务或联网。按原时间戳逐帧等待画面、点云与曲线绘制，输出 `logs/exports/` 下 1280×720 的无声 MJPEG AVI（默认 12 fps）。可选 `--start 3 --end 16 --fps 10` 按秒截取。单文件上限 768 MiB，不覆盖同名文件。建议停止仿真后离线导出，避免占用实时渲染资源。
- **[关键帧复盘版](docs/cameras/rua_freeze.jpg)**：在导出命令末尾加 `--review`，另存 `*-review.avi`。点云和关键回执各额外定格 1 秒，右上角有「复盘定格」标记。同一时刻的不同点云各保留一张；原始时钟、常速帧和录像不变。定格不是执行停顿，判断耗时请看原始时钟或「耗时」面板。
- 记录的是**服务收到的请求和传感器信号**，不含模型思维链、未提交的备选路线、仿真物体真值或可再次执行的帧令牌。点云在已有测深时采样，不是每个视频帧都有新点云。间隔只表示未收到请求，不能据此判断模型在思考还是等待工具。
- 默认关闭，单次最多约 15 分钟、768 MiB 媒体或 2048 个请求，磁盘预留 1 GiB。写入跟不上时显示丢弃数；正常关服会封口。不自动清理旧记录，不纳入 Git。分享前检查画面与请求参数。参见 [API 契约](contracts/api_contract.md)。

## Robot-Use Agent（RUA）

### 低延迟操作入口

先用 `run_sim.ps1` 启动新版服务，保留 Web 面板监看和急停。开发与仿真操作分开：

- **Codex 桌面聊天**：在本项目打开新会话。项目技能在 `.agents/skills/piperx-rua/SKILL.md`。可直接要求「把黄色罐头放进木盒」；也可以显式指定 `$piperx-rua`。未启用预拍时，按技能先执行 `look`，不先读项目进度或单独请求 `state`。
- **在模型推理前拍照**：在本地受信项目中审阅 `.codex/hooks.json` 和 `skills/piperx-rua/prefetch.py`，在桌面端的 Settings → Hooks（或 Codex CLI `/hooks`）中信任本项目 `UserPromptSubmit` 后生效。未信任不会自动运行。钩子只在本地匹配简短直接的仿真指令，向回环地址发一次 `GET /api/look`，不转发或记录提示文本，不发运动、解锁或复位命令。返回本轮 `RUA_FRAME` 和图片路径；模型仍须打开图片判断。匹配是启发式的，不涵盖所有自然语言。每次成功拍照会使旧 ID 失效，请勿让多个会话同时操作。项目换位置需同步调整钩子的绝对路径并重新审阅。可在 Hooks 设置中禁用。
- **独立 CLI 会话**：如果希望直接附图且指定推理强度，使用下方 `run_rua.ps1`（需 PATH 中的 `codex.exe`）。机器人模式在启动 Codex 前先拍照，只附一张头部网格图，原图与侧图保留同帧路径供按需查看，使用 `low`；开发模式用 `high`，设置 `PIPERX_SESSION=dev` 跳过项目预拍。每次独立启动，不续接开发历史。仅覆盖该次启动，取决于模型支持，不修改桌面会话或全局设置。图片将作为该次 Codex 输入，启动器不会代你授权运动。启动前确认当前场景、任务与控制权，停止操作用面板 ESC，不通过启动器。

```powershell
cd D:\agent_space\skydive-piperx-sim
.\run_rua.ps1 '看看桌面'
.\run_rua.ps1 -Mode dev '检查夹爪碰撞判断'
```

**仅检查服务和拍照**（不启动模型）：

```powershell
. .\env.ps1
$py = '.\.venv\Scripts\python.exe'
$cli = '.\skills\piperx-rua\cli.py'
& $py $cli look
```

`look` 只在空闲且未急停时采集两路，返回 `frame_id`、`head_path`、`grid_path`、`side_path`、状态与服务端 `capture_ms`。高级操作需要完整四路和标定时改用 `& $py $cli observe --grid`，不要连续调用两者。非默认端口请给客户端设置 `PIPERX_PORT`。参见 [技能](skills/piperx-rua/SKILL.md) 和 [高级用法](skills/piperx-rua/advanced.md)。

四路照片默认存入 `logs/observations/<frame_id>/`。Agent 自选轨迹使用 `execute-program`，不要反复调用 `pixel2world`、`check`、`move-arc` 和 `gripper`。CLI 过滤旧接口中的仿真物体标签和坐标。动作等待执行完毕才返回；Web 红色按钮、ESC 或独立终端的 `estop` 可抢占，断开客户端**不会**自动刹车。`reset` 会解除锁存并重置场景，不得用作急停。仅供本地仿真，未接真机。

### 按需加载与本地回执

- [项目入口](AGENTS.md) 只负责分流和安全。开发再读 [开发约定](docs/development.md) 与进度；日常操作只读 [基础技能](skills/piperx-rua/SKILL.md)。同名 `.agents` 文件是技能发现副本，不重复读。按需进入 `skills/piperx-rua/references/`，不用一次加载所有文档。桌面端需在新会话使用精简入口，旧对话历史不会被清除。
- Python 编排从项目根目录按 [SDK 示例](skills/piperx-rua/references/compare.md) 导入 `rua`，直接收字典，不用临时 `subprocess`。终端保留 UTF-8，管道 JSON 转义非 ASCII 字符，GBK 和 UTF-8 调用方解析后得到相同中文。几何比较可事先指定 `--receipt-id`；绑定的存档额外记录本轮帧和请求参数，`recover-comparison` 只校验并读本地记录，不能作为执行指令。
- `execute-program` 的 `--brief` 只改变 CLI 回执，不改变底层请求、运动权限或 HTTP 契约；不加仍返回完整字段。`executed=true` 表示进入执行，可能只是观察、避让或失败的尝试；`false` 表示未执行；`null` 或缺失表示不确定。实动请求失败即停，禁止为获取详情重发动作。`duration_s` 为服务端总耗时，不含模型读图、思考和工具启动。
- `--brief`、评估、预览、近拍及本地预检错误将完整回执保存在项目 `logs/rua/<diagnostics_id>.json`，不保存用户提示或复制图片。需要排障时 `& $py $cli diagnostics $result.diagnostics_id --section steps`，按需选 `inspection`、`grasp`、`verification`、`issues` 或 `all`。查询只读文件，不连接服务，不触发拍照或运动。见[诊断说明](skills/piperx-rua/references/recovery.md)。

### 默认流程：Agent 指定 6DOF 抓姿与完整路径

**任务可以分段。** Agent 自主决定本次的动作和停留点。短任务可一次完成，后续依赖实测结果时用 `rua.segment(actions, arm=arm)` 仅编排到安全稳定处，每段单独预检、提交一次，成功后 `look` 核对新图与 `grip_state`，再规划下一段。预检失败不执行该段任何动作，不撤销已完成的前段，不能自动截取失败案的前缀。最后一段明确使用 `finish='home'`，只作用于当段列出的手臂。

普通的「把物品放进盒子」也走这条路径。Agent 看图确定物体、夹持部位和操作臂，按实测截面写预开度、接近方向、抓取与释放姿态、避障、撤离和 `finish`。`move_pose` 强制填写 XYZ 和 RPY，底层做插值、IK、安全检查与反馈控制。离线几何拒绝时，Agent 按反馈自主调整授权内未限定的部分并重验本段，无需重复请示。用户指定的手臂、部位、姿态和路径不能改；权限不明或实动失败即停，不回退到自动抓放。

抓放、交接：复用本轮照片或 `look` → [一次 `analyze-region` 分析可见截面](skills/piperx-rua/references/perception.md)（按需 `measure`/`cloud`/`pixel2world`）→ Agent 选择手臂、对夹方向、预张开量与航点 → 按需批量 `evaluate-grasps`（[候选格式与可选近拍](skills/piperx-rua/references/grasp.md)）→ [`compare-programs` 同帧预检当前段（一案即可）](skills/piperx-rua/references/compare.md) → Agent 自选通过的原案，一次 `execute-program` → 新 `look` 验收。示例见 [动作字段](skills/piperx-rua/references/trajectory.md)，字段见 [API 契约](contracts/api_contract.md)。更新后重启服务，旧服务不识别新路由。

由 Agent 根据授权和图像决定是否使用空臂、如何进场和撤离。避让不等于[同物交接](skills/piperx-rua/references/bimanual.md)。底层只报告实测或预检证据，不指定阻挡臂该做什么，也不枚举替代路径。看[预检规程](skills/piperx-rua/references/compare.md)，按需明确提交当前段；同批可复用已验证前缀，实动前仍完整预检本段。

**夹紧宽度由接触决定。** 程序中用 `{"type":"gripper","action":"close"}`；空中接手加 `"receive_from":"left"`（按实际方向）。交出臂可从上段持物，不需要重复抓取。另段交出时用 `open` 加 `release_to` 指定接收臂，松开前核实同物双指夹持，不能凭夹爪开度推断。`set.opening_mm` 仅预张开；`expected_width_mm` 可省略，只用于净空参考。若明确要求夹爪不能再小才指定 `min_opening_mm`。`/api/gripper` 的独立 `close` 同样检测空夹，若仅需无负载合拢，用 `set` 到 0。

**默认预检不是物理预演**。`check`、轨迹与程序根据关节反馈、机械臂模型和可见 RGB-D 表面做几何检查；不从场景读取物体位姿，不预言能否夹稳。`payload.mode=tracked` 表示能按观测点检查负载，不证明背面无遮挡。`static` 表示无法分离，保留原障碍；请结合 `reason` 和两侧 `pad_cells` 判断还缺什么观测，不能因此断言负载可穿过窄口。`compare-programs` 的 `contacts=[]` 是正常的，`runtime_checks` 标出待实测的抓取、交接或触碰。执行中用双指接触、夹宽及同物联锁推进，松爪前复核。仅仿真研发可显式用 HTTP `POST /api/compare_programs` 的 `preflight=physics` 对照含物体的 PD 预演；不能用它替代实测。详见 [API 契约](contracts/api_contract.md)。

`rua.Batch(frame_id, programs)` 保存原始方案的副本。`batch.compare()` 不运动，顶层 `ok` 仅表示比较完成。确认本轮授权、帧、回执和候选索引后，才调用 `batch.submit(index, authorized=True)`；即使超时也不能重提。只看单条轨迹用 `check-program`（`preview` 别名）。[隔离 HTTP 测试](tests/test_agent_batch_live.py) 演示按照片测量盒沿、对比两种姿态、选中第二个倾斜方案并整案提交。

`analyze-region --frame-id $id --target $u $v --brief` 默认不动、不建议抓姿。可选 `--suggest-grasps` 返回最多 8 个同帧几何候选 `geometry.grasp_suggestions`，不选臂、不自动执行、不证明可达，Agent 可全部不用。只有获准近拍才加 `--scan auto --arm left`（或获准的 `right`，两臂均获准才用 `auto`）。先看固定视图，证据不足才做一次双视点近拍并回位。复用返回的 `frame_id` 和 `geometry`，不再拍新照。腕部与头侧深度一致但物体归属冲突时，`visible_patch` 只提供局部测量，不等于完整物品或允许抓取。`EMPTY_SELECTION` 只表示高度过滤为空，可在原帧调整。

- **离线改案**：CLI 对轨迹和抓姿的 JSON 数值字段兼容 PowerShell 5.1 产生的数字字符串，复用严格 API 模型整组预检。仅只读评估、预览或本段预检的本地参数错误（`failure_phase=local_validation` 且 `sent=false`）和几何拒绝可按[诊断规则](skills/piperx-rua/references/recovery.md)修正，合计最多三轮。真实运动请求失败不自动重发。摘要 `last_stage` 是最后进入的实动，`failed_stage` 才是具体失败环节。
- **关节路径**：`sim/trajectory_planner.py` 用 Mink 解算离散点，对 SciPy 三次样条检查各轴导数根与端点。只有过冲的轴换用保形 PCHIP；不裁剪关节或放宽限位。中点末端误差超限时，沿原始笛卡尔曲线插入 IK 点并重新检查（每段最多三次）。真实越界、IK 无解或碰撞仍拒绝。`failed_waypoint_idx` 从 0 起算，弧线包含自动生成的过渡点。
- **运动时长**：`sim/path_timing.py` 借鉴 TOPP-RA 的前后向可达性思路，按局部曲率及速度、加速度分配时间，不是完整的 TOPP-RA 优化器。`duration_s` 是最短时长，不保证准时到达。Ruckig 社区版的中间航点模式依赖云端，项目未启用它；用 SciPy 在本地平滑统一时间进度，不改原关节路径。必要时延长时间并复核，不满足则返回 `TRAJECTORY_LIMIT`。
- **约束范围**：每段从静止到静止，按 2 ms 对六轴位置指令做差分（速度 ≤3 rad/s、加速度 ≤24 rad/s²、Jerk ≤1200 rad/s³）；同步预张开每指 ≤0.53 m/s。TCP 速度及旋转按参考路径采样估算。它们是仿真规划参数，不是厂商额定值、连续时间 Jerk 保证或实际负载下的测量值。点动、独立夹爪和急停不走这套时钟。
- **左右臂交替**：每个动作可独立指定 `arm`，混合程序在同一个机器人 FK 副本上逐段检查。Agent 明确规划避让、交接点、接手与释放，不能同时移动两臂。见[双臂规则](skills/piperx-rua/references/bimanual.md)。
- **运动程序不解析物体名称或操作意图**。进入 `sim/motion_program.py`，不经过自动分割、选臂或落点搜索。SDK 负责整组离线 IK、关节与碰撞检查、定时插值、稳定接触和滑落保护。`move_spline` 内部平滑经过中间航点，独立动作仍需伺服到位，夹持和释放有必要的物理等待。
- 例如[取出杯中物品（初始、提离、释放）](docs/cameras/program_extraction.jpg)：该测试用露出面规划提离和搬运，不是通用抓取路线。SDK 不会用“整杯搬运”替代，也不能凭接触判断是否抓对。可见点不是完整物体模型；几何预检通过不保证抓对物体或最终落入容器。用新图核对容器与物品。
- `tests/test_program.py` 在隔离的真实接触仿真中覆盖上述取出、主动绕障、失败不动、CLI、帧失效和急停；`python -m tests.benchmark --program --scene gso_semantic_sorting` 测并发四路视频与程序调度。

### 旧版自动抓放：仅保留 HTTP 兼容与隔离复测

技能文档、CLI 与 `rua.call` 不提供指定物品部位模板、自动整理、一键抓放或绕过帧校验的旧序列。用 `analyze-region` 量表面、`evaluate-grasps` 评估自己选的 6DOF、`compare-programs` 和 `execute-program` 逐段提交。旧版抓取和序列仅保留 [HTTP 兼容接口](contracts/api_contract.md)，不会在通用路径加载，不是预检失败后的备用路径。

- 旧版像素接口可能自动选臂、避让和估算落点。开启近拍时，观察和抓放分开预检；即使没有闭爪也可能已移动。`inspection.views` 记录每个视角的采样结果，点数增加不代表完整重建。`verification.confirmed` 只表示原处清空、落点新增物品的视觉证据，不能证明物体身份或已稳定落入容器。失败不重发。
- 旧版命名识别只支持两种内置物品，按当前颜色和几何匹配，不是通用语义识别。历史实测：[黄罐入盒](docs/cameras/tidy_item.jpg) · [木盒取出](docs/cameras/container_extract.jpg) · [右臂夹杯把入盒](docs/cameras/handle_pick.jpg)。

- **目标**：选择外表面，不需要给 SDK 添加新物体名称。历史照片与当前 RGB-D 核对通过后，才从当前头图、侧图生成抓取候选。小漂移可纠正；替换照片、明显移动、颜色不符或匹配不唯一时返回 `STALE_FRAME`，不再继续运动。关闭扫描时最多离线重算一次；已扫描则丢弃旧点云，不重发动作。
- **容器带内容物**：选外壁或可见口沿，不要点内容物。支持几何上可辨认的环状外壁和内部突出物，按外壁选择夹持位置，给掌部留空间，保持夹持姿态。释放后另外检查上部颜色和高度。[独立仿真实例：木盒已有黄色罐头，带载容器入盒](docs/cameras/loaded_container.jpg)（左列操作前，右列操作后）。这不是通用的堆叠实例识别，不能证明内容物绝不会滑出。
- **落点**：指定可见空平面上的参考点。系统用物体完整水平包络（含把手）在同一连通支撑面内搜索，最多偏移 45 mm；检查张爪空间，找不到位置返回 `INVALID_DESTINATION`。返回的 `grasp.target_uv`、`destination_uv` 和 `destination_shift_mm` 是实际选点与偏移。该接口不适合必须精确落在单点的任务。
- **已知限制**：只处理局部可见、近水平支撑面上的小型刚体。保守感知上限：支撑面距桌面 100 mm、物体最高点距桌面 210 mm、连通域水平轴向跨度 160 mm。固定视角候选夹宽 6–86 mm；近拍候选按局部接触带筛选 6–96 mm，张开量不超过 100 mm。紧贴且无可辨边界的物体可能被合并；未知材质、透明体、深度大面积缺失和运动目标不保证可用。

独立复测（从项目根目录运行，不使用面板服务）：

```powershell
. .\env.ps1
& .\.venv\Scripts\python.exe -X utf8 -m pytest -p no:cacheprovider -q tests/test_generalization.py
& .\.venv\Scripts\python.exe -X utf8 -m tests.rua_trials --trials 200 --seed 1217
& .\.venv\Scripts\python.exe -X utf8 -m tests.benchmark --tidy --scene gso_semantic_sorting
```

随机测试每组 100 次，覆盖空盒和已有另一刚体的盒子。按组变换几何、尺寸、颜色和灯光，逐次随机物体平移、旋转与盒子位置。测试以颜色选点替代 Agent，只在创建场景和事后判分时使用仿真状态。离线时钟跳过等待，不跳过物理步、接触、IK 或图像复核。`placed` 是独立接触判定，`OK` 还要求视觉确认，`false_accept` 是视觉确认但接触验收未通过。两组 `OK` 分别要求 ≥95% 和 ≥85%，均不得误确认；结果不代表开放世界成功率，实时性能单独测量。

- 四路流共用单个 GL 工作线程，JPEG 并行编码。腕部预览省略阴影，头部总是保留。四路连续两轮绘制各超过 70 ms 时，仅侧视预览（含对应录像）暂省阴影；90 轮平均低于 52 ms 后恢复。不开降采样、不复用旧帧，不改变四路拍照、深度和预检。需要固定两路全局阴影时，启动前设置 `$env:PIPERX_STREAM_SHADOWS='full'`。

## 任务场景

点击**顶部场景名称**可按环境选择全部 14 个任务。右侧「切换任务场景」保留原四场景快捷循环。切换会复位，清除上次的物理状态和进度；不要用切场景作为机械臂回位。`GET /api/scenes` 或 RUA `scenes` 只查目录；`POST /api/reset` 接受场景 ID。首次加载在本地编译 MJCF。

|徽章|scene|任务|
|---|---|---|
|单臂抓放|`single_pick_place`|单臂将橙色积木放入收纳盒|
|双臂交接|`bimanual_handover`|左臂将积木交给右臂，右臂放入收纳盒|
|[家居分拣](docs/cameras/gso_semantic_sorting.jpg)|`gso_semantic_sorting`|从黄色可可粉罐、蓝绿马克杯、橙色机器人中选一件放到右盒|
|[实物交接](docs/cameras/gso_bimanual_handover.jpg)|`gso_bimanual_handover`|两臂协作转移巧克力礼盒，验收入盒与交接需分别核对|
|桌面换位分拣|`gso_relayout`|青色小碗和巧克力礼盒在中央偏右，选一件放入左侧木盒|
|推盘入圈|`push_target`|沿桌面推动自由圆盘，整盘进入绿圈后停稳 180 ms；抬起后放进去不计分|
|滑轨拨动|`rail_slider`|沿导轨推动黄色滑块，在绿色端点 4 mm 内停稳 180 ms|
|顺序按键|`button_sequence`|蓝键按下、弹回，再按橙键、弹回；错序或重叠须先全部松开|
|厨房 · 早餐摆盘|`kitchen_breakfast`|将两件物品分放到不同承托面；中间有可碰撞调味架|
|厨房 · 茶罐合盖|`kitchen_canister`|罐体移至隔热垫，盖子对中并稳定落在罐体上|
|餐边柜 · 抽屉归置|`pantry_drawer`|实际拉开滑轨、装入、带物关严；空抽屉往返不通过|
|餐边柜 · 分层补货|`pantry_shelf`|高层与狭口下层分别装载；悬檐有真实碰撞|
|工坊 · 搭建桥架|`workshop_bridge`|两柱分别立稳，横梁转向并同时受到两柱支撑|
|工坊 · 定向嵌装|`workshop_keying`|两个零件按不同方向嵌入，检查触底和长轴对齐|

![六个工位的实测画面](docs/cameras/worksites.jpg)

[查看基础机构任务的主相机截图](docs/cameras/task_stations.jpg) · [推按操作说明](skills/piperx-rua/references/contact.md)

- **操作**：抓放和接触都由 Agent 编排。空爪接触先测表面，用 `move_pose` 指定入射姿态，`move_guarded` 指定行程终点、撤离距离和力限；按段同帧预检，每段执行一次。不用抓取分割或 `close`。旧推按原语仅在原始 HTTP 兼容，技能客户端会在本地拒绝。场景布置只用于建模与验收，不是给技能的目标坐标表。旧名称入口保留兼容；不适合未知物体。
- **收尾**：CLI/SDK 默认将完整抓放、交接、空爪接触（含 `move_guarded`）的回程纳入当段预检。只有用户明确指定留位或有连续操作时才用 `finish=hold`，完整任务还需 `hold_reason=user_requested|continuation`。`home` 返回参与臂的标称 TCP 位姿，不复位物体或重置开度。`--finish standby` 在工作区外侧选待机位；`retreat` 只竖直上退 90 mm；`hold` 保留末位。纯移动、持物等待、显式收尾和原始 HTTP 动作列表不隐式追加回位。所有返回路径先预检，失败、急停或未确认释放时不强行回位。
- **归位验收**：`released` 只表示脱离，`local_retract` 只表示局部退开。执行结束重新读取关节并计算各参与臂的 TCP，`arm_finish[臂名].status=home_verified` 且该段成功才能确认回位（≤3 mm、≤2°）。旧服务缺失应有的反馈会返回 `UNCONFIRMED`，不可重发动作。
- **验收**：面板显示场景目标和进度。入盒只证明有物品释放入盒，不能证明选对了物品或发生过交接；推按按机构状态计分。Agent 以图像和动作回执复核，不能靠动作成功推断任务达成。`/api/state` 的物体真值与得分仅用于模拟器监控和测试，RUA `state` 不输出它们。

## 人工鼠标验收：单臂抓放

选择「单臂抓放」和 `Left arm`，点「回初始位姿」。开始计时，每次等上一步成功后再点击。表内数字为步长预设（mm），`×2` 表示两次独立点击。

|目标|鼠标操作|
|---|---|
|下降到积木|80 → `-Z Down`；10 → `-Z Down` ×2|
|抓取、抬升|`Close grip`；80 → `+Z Up`；10 → `+Z Up` ×2|
|右移到盒上|80 → `-Y` ×2；40 → `-Y`|
|放入盒中|80 → `-Z Down`；`Open grip`|

通过标准：120 秒内看到积木脱离夹爪落在盒底，反馈为「积木已入盒」。记录人工用时和实际结果，自动化点击不能替代人工验收。急停按钮或 Escape 会中断并锁存；确认状态后点「解除急停」，被打断的动作不会重放。

早期点动面板的桌面中转验收样例只在 `tests/manual_sequences.py`，不在服务或 Skill 中运行。RUA 不规定中转、左右臂顺序或段数。+X 向桌面深处，+Y 向左，+Z 向上；`in_box` 在活动盒体的局部坐标系内判断积木质心，`task_success` 还要求接触盒底且只接触盒体。

### 实时物理

- 服务启动后，后台物理线程以 2 ms 固定步长按墙钟连续运行。四路 MJPEG 只在有订阅时从最新状态渲染，无人操作时积木和收纳盒仍受重力、碰撞与摩擦影响。
- 积木、扫描物品与收纳盒各用一个自由关节。夹爪靠指垫接触抓取，无焊接或位置绑定。动作请求等待伺服到位或超时，不等待释放物体落稳；高处松爪后请以视频和实时状态为准。
- 观察下落：单臂复位后沿 -Z 下降 100 mm，闭爪，再沿 +Z 分次上移 100、100、30 mm，查看台面侧视图并松爪。`tests/test_sim.py` 另用带初始倾角和水平速度的 250 mm 落体测试撞击盒沿、翻转与静止。

### IK 与回撤

- `mink` + DAQP 在当前场景的 home 姿态附近求解，每次点击从实际关节位置出发。40/80 mm 分为 4/8 个子步；关节贴限但误差合格时正常执行。预检拒绝时不下发控制量，可反向点击。动作开始后的急停、碰撞或超时会就地制动，不回滚已发生的物理运动。已有旧环境先执行 `. .\env.ps1` 和 `uv sync --locked --no-python-downloads`。
- `tests/test_sim.py` 分别检查 40–200 mm 高度网格、两臂 J4 上限回撤和各 50 步往返。15 ms 门禁按一次点击的所有子步 IK 求解时间之和计算，不包含伺服仿真和 HTTP。

## 复测

在根目录执行。测试服务使用独立端口和临时日志，不操作正在使用的面板。浏览器检查使用已安装的 Microsoft Edge。

```powershell
. .\env.ps1
.\.venv\Scripts\Activate.ps1
python -m pytest -q -s
node --check frontend/panel.js
python -m frontend.check_ui   # Mock：按钮、遥测、急停、窗口布局
python -m tests.check_panel   # MuJoCo：面板实测、急停和点击控制
python -m tests.check_replay --images .tmp/replay  # 独立录制与只读回放检查
# 离线门禁复用 tests.test_replay.run_example 生成的一条测试录像：
# python -m tests.check_replay --offline --fixture <测试录像目录>
python -m tests.benchmark     # 4 路各 5 个 2 秒窗口，期间 20 次动作
python -m tests.benchmark --continuous  # 10 秒连续动作，上一条完成后再发下一条
python -m tests.benchmark --large       # 四路并发下 80/40 mm 大步往返
python -m tests.benchmark_tasks  # 基础机构与换位任务
python -m tests.benchmark_worksites --images .tmp/worksites --report .tmp/worksite-report.json
# 全程四路 HTTP + 录像 + 真实接触验收。独占运行；报告路径须尚不存在。
# 用 --keep .tmp/recordings 保留封口录像；--scenes 后可列出需单独复测的工位。
python -m tests.benchmark --large --scene gso_semantic_sorting
python -m tests.benchmark --large --scene gso_bimanual_handover
python -m tests.benchmark --tidy --scene gso_semantic_sorting  # 旧 HTTP 兼容测试：黄罐一次请求，四路推流
python -m tests.benchmark --skill  # 旧 HTTP 兼容测试：一次请求自动抓放回位
python -m tests.benchmark --skill --scene gso_semantic_sorting  # 旧 HTTP 兼容测试：右臂抓杯把入盒
python -m tests.benchmark --rua --scene gso_semantic_sorting  # 并发四路 + 弧线、拍照和测深
```

基准要求每路每窗口积木 ≥12 Hz、GSO ≥10 Hz、空载基准最大 HTTP 单步往返 <250 ms、服务峰值工作集 <2 GB。动作耗时包含实际行程；长距离负载搬运或倾斜夹持会限速，耗时可能超过 250 ms。文件审计覆盖测试服务 Python 的写入打开事件，不代表系统级或驱动级文件跟踪。性能测试应独占运行。

六个扩展工位验收使用 [测试专用的分段方案](tests/worksite_trials.py)，不由服务或 Skill 生成。隔离服务上 Intel UHD 的一次独占实测：同时推四路、录制与执行 14 段，105 个完整 2 秒窗口中单路最低 11 Hz，均值 13.07–14.10 Hz；六段录像 10,843 帧，录制队列未丢弃，服务峰值 472.9 MiB。12 次拾取有 6 次仅保留静态障碍，并非每次都能确认负载表面；覆盖的是物理可执行性，不是开放世界 Agent 成功率。并行跑重任务可能低于 10 Hz，未在 MX350 上复测。

- [任务书](spec.md) · [接口与单位](contracts/api_contract.md) · [进度与验收证据](PROGRESS.md)
- [官方资产版本、许可与校验值](assets/piper_x/PROVENANCE.json)。仓库已含离线可用的 MJCF；仅在需要重建时执行 `python -m sim.scene_builder`，会重写衍生模型文件。
