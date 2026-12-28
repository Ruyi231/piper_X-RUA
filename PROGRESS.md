# 项目进度
## 当前阶段
### 2026-12-28 · RGB-D 负载与静态障碍分离
- `c980149`：原四案第 7 步被旧杯沿拦截。仅分离双侧证据充分的 RGB-D 连通表面，逐点检查负载、桌面、环境与两臂；交接换系，歧义保留静态点。最终松爪后重新采集双视角深度，按原轨迹复查撤离，不改案、不重发。隔离近拍 4/4 案可行，首案接触仿真顺时针约 90°、轴偏移 <2 mm 并回 Home。全量 **461 通过，780.18 s**（`.tmp/payload-full01.log`）；隔离 HTTP 比较+旋转，复查 356 ms，四路 640×480 最低 13.5 Hz、峰值 515 MiB、服务 C 盘写入审计通过（`.tmp/payload-bench01.log`）。未动用户服务，需重启后端加载；未验证指定独显或真机。
### 2026-12-28 · 任务回程与逐臂实测验收
- `239b028`：`execute_program` 结束重采关节，逐臂检查标称 TCP（≤3 mm、≤2°），仅 `arm_finish[arm].status=home_verified` 可报归位。接触脱离、局部回退、上退、待机分开；反馈缺失或超差即停，不补发。CLI/SDK 完整抓放、交接和 `move_guarded` 默认整案预检并回 Home；留位须明确请求或连续操作理由。持物、纯移动不追加，原始 HTTP 省略仍保持末位。
- 隔离服务复测右臂推盘：沿原路退 52 mm 后同案 `return_home`，入圈成功，Home 实测误差 0.0002 mm / 0.0000°，左臂未动。全量 **455 通过，864.36 s**（`.tmp/home-full01.log`），三组 GSO 四路 640×480 最低 11.2 Hz；91 个文档链接、技能副本通过。未动用户服务，需重启后端加载终态反馈。
- 2026-12-28 · 组会方法架构图 V3（源码 `f6318dd`）：[4K PNG](docs/group_meeting/fig1_piperx_rua_architecture_v3.png) / [可编辑 PPTX 含讲稿](docs/group_meeting/fig1_piperx_rua_architecture_v3.pptx)。用 11 张卡片区分规划期改案与执行后复核。RenderAudit 复核 12 个节点、12 条连线，PPTX 回渲及 51 个原生文本框编辑回读通过。保留已验证的 V2 工程版 [PNG](docs/group_meeting/fig1_piperx_rua_architecture_v2.png) / [PPTX](docs/group_meeting/fig1_piperx_rua_architecture_v2.pptx)（82 个文本框）与 V1 概览版 [PNG](docs/group_meeting/fig1_piperx_rua_architecture.png) / [PPTX](docs/group_meeting/fig1_piperx_rua_architecture.pptx)（51 个文本框）。
### 2026-12-28 · Agent 决定姿态与整案，底层验证和执行
- `a4d2618`、`b2fc1a9`、`0b4d892`：普通任务按当帧 RGB-D 自选臂、部位、6DOF、航点和收尾；`move_pose` 必填 XYZ+RPY，`check-program` 只读，`rua.Batch` 仅允许显式选中几何通过的原案并提交一次，超时不重提。已移除 `tidy-item`、`pick-place` 的技能文档、CLI 注册和 SDK 入口，旧 HTTP 接口保持兼容。入口 999/1781 B，副本一致；旧命令本地拒绝、零发包，入口与隔离仿真回归 **165 通过**（`.tmp/no-shortcuts01.log`），未动用户服务。见 [说明](README.md) 与 [契约](contracts/api_contract.md)。
- `b4f60b3`、`a3433fb`：`analyze-region --suggest-grasps` 按需提供 0–8 个同帧候选，弱证据/归属不清不建议，不代选不实动。`a622498` 隔离 HTTP 测试不请求建议，初版低释放点被盒沿净空拦住，改用实测盒沿规划；两案通过，自选第二案 9° 斜夹，整案一次入盒并回位，新照片和独立接触判分通过。
- `d6d4418`：空爪 `move_guarded` 由 Agent 选方向、开度、行程、撤离与力限，逐指垫扫掠检查，反馈和仿真接触体联锁分离。三机构、未注册的旋转方块布置、超力停止和旧推按等 19 项通过。`64224f0`：姿态动作支持交接避让和显式启用的撤离建议，原拒绝不改，27 项回归通过。新仿真资产仍需配置碰撞与驱动许可，不保证未知物体成功。
- `python -m tests.benchmark_tasks`：换位分拣和三个通用接触任务，隔离四路 640×480，144 个 2 s 窗口最低 13.5 Hz，各路均值 14.00–14.17 Hz，峰值 446.3 MiB，服务 Python C 盘写入审计通过（`.tmp/agentbench01.log`）。未动用户服务，未验证指定 MX350 或真机。
- 全量首轮 433 项通过；补齐交接避让后最终 **436 通过，790.38 s**（`.tmp/agentfull02.log`）。左右各 50 次点动 IK 峰值 11.69/6.50 ms；轨迹急停含 HTTP 回复与查状态 13.66 ms。GSO 三场景独立渲染测试 12.62/15.25/11.76 Hz。前端 JS 语法和文档链接检查通过。
### 2026-12-28 · 多任务工位与任务收尾
- `c36cdf3`、`09ebaa8`、`aae1095`：保留原四场景，增加左盒换位分拣、自由圆盘入圈、被动滑轨、弹簧顺序键。[四场景截图](docs/cameras/task_stations.jpg)。推盘/滑轨须停稳 180 ms，按钮按蓝下→蓝回→橙下→橙回计分。机构状态按 2 ms 物理步更新，任务分数和物体真值不传给技能规划器。
- `bff50e3`、`f277911`、`7b3b523`：`GET /api/scenes`、RUA `scenes`、面板顶部直达八场景，右侧保留原四场景快捷循环。隔离 Edge/Mock 14 视口、28 按钮与新任务状态通过，JS 语法、技能同步及渐进式入口检查通过。
- `a662f96`：CLI/SDK 完整抓放、交接释放和推按默认仅参与臂回标称 TCP；`finish` 另可 `standby/retreat/hold`。已持物、纯移动或显式收尾不追加，原始 HTTP 动作列表仍默认 hold。预检包括回程，急停、未确认释放或失败不强行回位。仿真杯把→杯身交接入盒 17+2 步，双臂 TCP 位置误差 <0.01 mm。
- `1d315e5`：首轮发现空臂待机可达却阻挡首选抓姿的搬运路径，导致斜夹过载。将搬运走廊纳入排名，最多尝试三个可达避让位并整案检查，不降低力限。罐头入盒再取出、替代避让、回位、换位和两臂 50 次点击共 13 项通过，单步 IK 峰值 7.35/8.54 ms（`.tmp/task-recheck-01.log`）。
- `e491f47`：Agent 选可见顶面和 TCP 终点，`push/press` 只允许局部指垫接触，核对首触、同一机构、过载和脱离。三机构真实 PD 运动、相机选点→CLI 顺序按键和错误拒绝通过。`bce8da3` 新增小碗像素入左盒和多任务视频基准。仿真接触联锁不等于真机保护；兼容名称入口和工位物理规格仍专用。
- `31c26a2`：修复随机夹具切换模型后沿用错误的机器人深度掩码。最终 `python -m tests.rua_trials --trials 40 --seed 1228` 随机方块、圆柱、位置、颜色和照明：空盒 20/20 放入、19/20 视觉通过，已有物品 20/20 双通过，误确认 0（`.tmp/multitask-random02.log`）；不等于任意物体成功率。
- `python -m tests.benchmark_tasks`：四个新场景均已在隔离 HTTP 服务完成任务并回位，四路 640×480 每场景 18 s，144 个 2 s 窗口最低 13 Hz，各路均值 13.89–14.22 Hz，峰值 438.1 MiB，服务 Python C 盘写入审计通过（`.tmp/multitask-stream01.log`）。未动现场、未验证 MX350 或真机。
- 全量首轮 398 通过、3 失败（上面的罐头抓姿及双臂 IK 耗时超限，`.tmp/multitask-full01.log`）。修复避让并新增回归，未放宽测试阈值，最终 **402 通过，863.76 s**（`.tmp/multitask-full02.log`）；左右各 50 次点动 IK 峰值 7.85/7.06 ms，HTTP 轨迹急停含状态查询 13.30 ms。
### 2026-12-28 · RUA 自适应闭爪与同物交接
- `3073b92`：旧逻辑单指接触后固定预压，复现右爪停在 63.51 mm，另一指 0 N。`shared/grip_control.py` 从编码器和接触反馈控制限速闭合、低力找正与保持；双指稳定 20 ms 后按实测开度监测滑落，空夹、持续单侧受阻或过载不算抓稳。交出臂松开前仍须确认同物。
- `d7c6ba7`：程序 `close` 和抓姿检查可省略 `expected_width_mm`；估宽用于几何参考，不再生成闭合下限。`min_opening_mm` 仅显式指定。离线回归故意提示 77 mm 与省略提示，右爪均夹稳于 61.94 mm；保留 RGB-D 可见性、指杆与掌部净空检查。
- 隔离 GSO 实时 HTTP 原交接路线：Agent 不传夹紧宽度，左爪夹杯把 12.09 mm，右爪找正后夹杯身 61.94 mm，确认同物再松左爪，17 步 20.11 s 入盒。34 s 四路 640×480 均值 14.15–14.18 Hz，最低 2 s 窗口 13 Hz，Python C 盘写审计通过（`.tmp/adaptive-exchange01.log`）。
- 全量 pytest **379 通过，815.68 s**（`.tmp/adaptive-full01.log`）。仅用独立仿真验证，未动用户现场、未验证指定 MX350 或真机。仿真指垫反馈与同物联锁不能用真机堵转代替，见 [开发约定](docs/development.md)。
### 2026-12-28 · RUA 回执与空中交接避让
- `be46eb7`、`08039c8`：修复 Windows 调用方按 GBK 解读 UTF-8 中文回执。管道输出 ASCII 转义 JSON，交互终端保留中文；[Python SDK](skills/piperx-rua/rua.py) 进程内复用相同校验与单次调用。CP936、PowerShell 5.1/7.7 均读回原四条碰撞，7 段技能示例语法通过。
- `f43045b`：几何比较可预分配 `--receipt-id`；`recover-comparison` 按 ID、帧、方案顺序及选项只读恢复，不查询最新文件、不发 HTTP、不从存档执行。超时、过期、残缺和实动回执不可当作有效比较。
- `f6f4563`：Agent 显式选接收臂待机与进场路线，`replan` 区分抓前、持物、接手冲突。隔离 GSO 左腕近拍回位后，复现原 4 案拒绝（2/1/1），同帧显式避让改案几何预检 2.111 s，17 步仿真验证同物交接、松爪和杯子入盒（`.tmp/sdk-isolated01.log`）。不改碰撞阈值，未操作用户现场。
- 全量 pytest **369 通过，651.99 s**（`.tmp/rua-wire-all01.log`）；GSO 分拣/交接四路 640×480 分别 13.13/18.31 Hz，HTTP 轨迹急停含回复与状态查询 12.84 ms。未验证独显型号或真机。
### 2026-12-28 · RUA 几何预检与在线反馈
- `c1126a2`、`4aa9e91`：`PIPERX_RUNTIME` 默认 sim；shadow 仅允许观测、几何预检和急停，拒绝运动、复位及物理诊断。面板、look 与预拍入口同步权限。real 无硬件驱动及独立保护，启动失败。技能入口双份 1793 B；权限、Hook 和回执 55 项通过。
- `47e39ef`、`50ee71f`：机器人 FK、Mink、关节限位、桌面、跨臂与 RGB-D 可见表面为默认预检，程序不再强制复制动态场景做 PD 预演。`compare-programs --preflight physics` 仅仿真诊断。几何比较同批复用关节前缀，撤离绕行复用 13 步，执行重新校验；禁用现场快照和步进的隔离测试、比较与退避共 22 项通过。
- `02f1848`：用指垫反馈、夹宽、可选 `min_opening_mm` 和滑落监测推进，接手与释放前均需独立同物证据。仿真同物联锁仍在驱动，未提供真机替代；几何通过不承诺负载完整净空、夹稳或放置成功。
- `485d769`：仅分析时，若腕部深度一致但连通目标与初始障碍标签冲突，可返回 25 mm 实测 `visible_patch`，标记归属未知，不能作为自动抓取依据。缺证据、深度矛盾、过期仍拒绝。未复演用户历史现场。
- `c2465a7`：近拍后快捷技能全程纳入腕部障碍。复核仅重新渲染两路深度和头部 RGB，仍检查旧帧和变化。首次扫描侧路最低 9.5 Hz；优化后 GSO 隔离四路 640×480，程序 13.40–13.50 Hz、近拍抓放各 14.08 Hz，最低 2 s 窗口均 13 Hz，峰值 ≤487.8 MiB；Python C 盘写审计通过（`.tmp/portable-{program,scan}02.log`）。
- 全量 pytest 首轮 351 项通过，最终 **353 通过，630.83 s**（`.tmp/portable-all02.log`），HTTP 轨迹急停含回复和状态查询 13.89 ms。`node --check frontend/panel.js` 和 6 段 PowerShell 示例语法检查通过。仅隔离服务和离线夹具，未动用户服务，未验证指定 MX350 或真机；架构和限制见 [开发约定](docs/development.md)。
## 2026-12-25 · 历史进度（物理预演已改为可选）
- [双臂仿真架构蓝图](docs/architecture.svg)：以双臂工作台和四路相机标明手动控制、视觉任务及反馈路径。新版直接编辑 SVG，JSON 仅对应旧版。Fireworks 结构与布局检查通过，已核对 3600×2240 PNG，未启动仿真。
- 2026-12-25 · `b44ffc2` `compare-programs --repair-retreat`：仅同物接稳且交出臂已松爪后的非定时直线撤离，离线搜索样条，保留终点/终姿/限速，修复案与被拒原案分列。重构同部件同索引碰撞测试（非原始计划）：第 14 步左指杆与右掌冲突，复用前 13 步，2.253 s 验证绕行与全部后续动作，18 步入盒，48 s 四路均值 14.21–14.23 Hz，最低 2 s 窗口 13 Hz（`.tmp/rua-retreat-bench02.log`）。未动现场服务，非指定显卡验证。首轮 337 项过，冷启动 look 4.50 s 超时 1 项（`.tmp/rua-retreat-all01.log`）。CLI `look` 单次等待从 4 s 调至 8 s，不自动重试，Hook/运动/急停未改；全量复测 **338 通过，615.13 s**（`.tmp/rua-retreat-all02.log`）。
- 2026-12-25 · `552cc7e`、`6111d66` 比较预演缓存通过的状态而非执行指令，按帧、起始状态、动作前缀与起手臂隔离；重复整案去重，近似夹姿标记。15 项通过（`.tmp/prefix02.log`），改末段复用 16 步，执行仍全程复检。实测静止时求解器热启动值仍有数值抖动，缓存匹配剔除时钟与热启动猜值，检查接触对、物理状态与控制输入；独立服务跨请求复用 13 步（`.tmp/rua-retreat-bench02.log`）。
- 2026-12-25 · `analyze-region` / `/api/analyze_region`：双臂和自定义规划共用头侧分析，默认只读。授权 `--scan auto --arm …` 后证据不足才单次双视点近拍，回位复核并换帧绑定腕部证据。Agent 决定夹姿与计划，兼容入口 `tidy-item` 不叠加扫描。全量 335 通过，628.79 s（`.tmp/rua-survey-all01.log`）。更新需重启，未动现场服务。
- 隔离 CLI 回放（`.tmp/rua-survey-bench01.log`）：杯子头图 1.746 mm/px，左腕自动近拍往返及融合 5.665 s，实测可见高度 48.0 mm；同帧预演三组测试方案，第三组 17 步同物交接入盒，含计划比较和验收约 39.34 s。48 s 四路 640×480 HTTP 均值各 14.21 Hz，最低 2 s 窗口 11.5 Hz，非指定 MX350 验证。
- `05eda29` 区域采样拆分 EMPTY_SELECTION（返回过滤前 Z 范围）、INSUFFICIENT_POINTS 和 SENSOR_ERROR；新增仅据可见点计算的分层几何摘要。区域与兼容回归 22 项通过。
- `896821b` · `compare-programs` / `/api/compare_programs`：Agent 同帧提交 1–4 组计划，逐组独立 PD 预演、按起手臂分离深度掩码，返回稳定性、指力、同物接手和失败位置。比较不选案、不实动、不消费帧；Agent 保持授权约束，选通过组原样执行一次，闭爪程序重新做物理预检。见 `skills/piperx-rua/references/compare.md`。全量 278 通过，600.58 s（`.tmp/rua-cmp-all02.log`）。`tests/test_compare_programs.py` 与隔离实时 CLI 回放（`.tmp/rua-cmp-bench01.log`）：测试夹姿仅用于回归。50° 抓把手左右指力 2.5/0 N 被拒；第二方案接手路径跨臂碰撞；第三方案左夹杯身、右接把手确认同物、17 步释放入盒。比较 9.901 s，执行含复检 22.035 s，非模型决策耗时。46 s 四路 640×480 HTTP 各均值 13.91–13.93 Hz，最慢 2 s 窗口 11 Hz。未实测指定独显、未操作或重启现场服务。
- `6a73c08` 单件抓取：`sim/grasp_planner.py`、`sim/local_grasps.py` 取消把手倾角加 12 分和窄夹优先，统一按对夹支撑、接触、偏心力臂、姿态、开度余量排序；`sim/skill_executor.py` 按几何选择上部替代点与释放余量。显式部位约束保留。中立排序、净空和闭爪 17 项通过（`.tmp/neutralmain02.log`）。
- 轨迹 `e97d80a`、`00d318e`、`6972281`：仅过冲轴切换 PCHIP，中点 IK 最多细化 3 次；前后向速度包络和本地共同时间平滑，500 Hz 指令差分复核（3/24/1200 rad/s、rad/s²、rad/s³），不使用云端 Ruckig。合成瓶颈 7.809→3.388 s。全量 256 通过（`.tmp/path-all01.log`），急停 16.05 ms，另测抬高 340 mm 第 4 轴原过冲 0.011503° 现已到位（`.tmp/path-p304.log`）。`.tmp/path-stream01.log`：隔离 GSO 单臂抓杯把入盒 8.55 s，四路 640×480 HTTP 各均值 14.10–14.20 Hz，最低窗口 14 Hz；未单独验证 MX350、未重启现场服务。`6400123` 每功能验证后独立提交；`9e11e45`、`62f8694` 批量评估与授权近拍。
- `7955965`、`52bb2c2`：逐动作 `arm`，串行 PD 预演，显式 `receive_from`、持续监测原物接触。持物旋转不再将段初冻结负载误作障碍，同臂与已夹负载强制动态预演及实动检查。隔离 CLI 积木交接、杯把斜夹后转水平通过。
- `a282c5b`、`24d81df`、`752ae2b`、`582a195`：区分预检和实动，报告阶段、臂、航点、部件，CLI 兼容 PowerShell 5.1 数字字符串。离线改案合计最多三轮、实动不重发，回执和技能同步等 47 项通过（`.tmp/rua-adapter05.log`）。
## 2026-12-25 · 抓取高度与反馈闭爪
- `sim/grasp_planner.py`、`sim/active_perception.py`、`sim/skill_executor.py`：原先用整件宽度预检，忽略指垫高度处较窄的罐身和外扩上沿。比较夹爪局部截面，`auto` 证据不足时双视点近拍，`off` 可在固定视图中另选上部夹姿，不按物品名或位置特判。
- `sim/motion_program.py`、`sim/mujoco_backend.py`、`sim/jaw_feedback.py`：原先预检停在估宽，实际按空爪曲线朝零开度推进，复现 31.46 mm 时左指杆碰撞。带估宽闭爪统一预检与执行行程，检查找正余量、限速、按同物双指反馈预紧，稳定 20 ms 后才搬运；指杆碰撞仍拦截。`steps[].contact` 见 `contracts/api_contract.md`、`README.md`。
- `tests/test_grasp_feedback.py`：斜姿截面、真实指杆碰撞及空夹拒绝、隔离 HTTP/CLI 原像素复测。自动双视点、一次闭爪，开度 36.02 mm，指垫 9.574/9.415 N，指杆 0 N，目标独立释放入盒；请求 15.346 s（含近拍、不含 Agent 时间）。
## 2026-12-25 · 渐进式入口与主动感知
- `5bd8123`：`AGENTS.md`、技能和按需参考分层，开发资料见 `docs/development.md`。`launch.py` 仅预附网格；`prefetch.py` 开发时跳过。`--brief` 文档和 `diagnostics` 在 `skills/piperx-rua/`，诊断文件仅保存在本地 `logs/rua/`。
- `shared/schemas.py`、`backend/app.py`、`skills/piperx-rua/` 和项目技能副本：旧快捷抓放一次 `tidy-item --scan auto`；`off`（省略时兼容默认）或 `always` 可选。`look`、`observe`、`preview` 不运动。显式手臂约束全程，指定把手不换部位。`frontend/panel.js` 显示观察、回位、融合阶段。接口见 `contracts/api_contract.md`。
- `sim/active_perception.py`、`sim/camera_renderer.py`、`sim/mujoco_backend.py`：按分辨率、几何证据和任务部位决定是否近拍。观察臂从实时手眼外参规划两个视点，先预检完整往返，在 PD 到位后采深度，不从物体真值读取位姿。回位后检查头侧变化；`steps` 保留已经执行的观察，失败不重发。
- `sim/local_fusion.py`、`sim/local_grasps.py`、`sim/skill_executor.py`、`sim/motion_program.py`：按请求融合头、侧、两次腕部深度（1.5 mm 体素），过滤双臂投影与不一致观测；搜索多方向、高度、开度，筛查扫掠净空、Mink IK 和完整路径。近拍不是全物体补全；不可见、紧贴或动态目标仍可能拒绝，松爪后遮挡可导致验收未确认。
- `tests/test_active_perception.py`、`tests/test_local_fusion.py`、`tests/test_local_grasps.py`：新增 30 项。隔离测试远端积木头图 454 个目标点、腕部 7298/7384；右臂从盒内夹杯把放右侧桌面通过。跨臂冲突落点仍被拒绝。实时 CLI 杯把入盒用时 16.89 s（观察运动计划 4.96 s），左腕两次近拍基线 104.74 mm，筛出 27 个候选，右臂一次闭爪，验收通过。
- 全量 pytest 179/179，465.43 s（`.tmp/ap_suite01.log`），GSO 分拣/交接渲染 13.53/18.29 Hz。`python -m tests.benchmark --scan --scene gso_semantic_sorting` 强制近拍罐头入盒 16.54 s，24 s 四路 640×480 HTTP 每路平均 14.08 Hz，最低 2 s 窗口 13 Hz，峰值 471 MiB，服务 Python C 盘写入审计通过（`.tmp/ap_bench_final.log`）；未单独验证 MX350。
## 2026-12-25 · 选区测量、点云返回上限与自身深度过滤
- `shared/schemas.py`、`sim/perception.py`：原先在 Z 过滤前把 4096 点限制应用到了所有测量请求。现在允许最大 640×480，按指定步长和有效深度完整统计；仅 `cloud` 对返回数组做保留极值的确定性抽样，返回 `valid_count/count/downsampled`。`backend/app.py`、`sim/mujoco_backend.py` 将统计移出 GL 线程。测量参数非法仍为 422，CLI 透传 `INVALID_REQUEST` 与明确诊断。接口与操作见 `contracts/api_contract.md` 和 `skills/piperx-rua/advanced.md`。
- `tests/test_program.py`：4096 边界、细沿保留、镜像反投影、Z 过滤、避让后新帧大区测量、无效参数和过期帧。隔离 CLI 全图 307200 点，点云返回 4096，213×171 选区实测盒沿 52 mm，未执行左臂抓放。未操作用户服务，重启会重置场景。
- 对照 08:12 的头、侧照片，在独立 GSO 分拣仿真重现相同画面。旧 `evaluate_grasp` 把悬空的右指当作下降后掌部范围内的障碍。`sim/camera_renderer.py`、`sim/mujoco_backend.py`、`sim/perception.py` 仅在抓取检查中排除与所选臂同帧 FK 投影深度差 ≤0.5 mm 的像素，不补遮挡、不使用物体位姿，不修改原始帧配准或物理碰撞判据。
- `backend/app.py`、`shared/schemas.py`、技能文档和 CLI：独立 `evaluate-grasp` 指明 `--arm right` 或 `--arm left`；未传时保守保留两臂。程序预览与执行使用程序指定的手臂。未重启或操作用户服务。
- `tests/test_program.py` 新增前景与自身证据隔离、真实 HTTP+CLI 桌面抓取回归：同一夹姿未指定臂/指定左臂均保留右臂障碍，右臂夹持开度 42.46 mm，玩偶上升 95.02 mm。全量 pytest 144/144 通过，401.07 s（`.tmp/arm-depth-suite-01.log`）；GSO 四路 640×480 渲染分拣/交接 11.98/16.91 Hz。
## 2026-12-24 · Agent 自主轨迹与运动程序
- `sim/motion_program.py` 从 `sim/skill_executor.py` 提取共用编译和执行内核。`execute_program` 不调用语义分割、容器策略或自动选臂，严格按 Agent 给出的单臂动作、姿态、速度和样条航点执行。整组先用独立数据做 Mink 和接触预检；`preview_trajectory` 返回实际关节路径 FK 采样。动作边界有物理稳定等待，连续过点使用一个 `move_spline`。
- `sim/perception.py`、`sim/frame_guard.py`、`sim/mujoco_backend.py`、`sim/safety.py`：同帧像素选区点云和测量、指定姿态可见净空评估、头侧复拍、执行消耗帧。空载防推挤，夹持按预计开度预检而非穿过实物扫至零；物理闭爪要求同一物体双指稳定接触 20 ms 并核对宽度，滑落中止。不会按物品名称改路，不保证遮挡区安全、负载动力学或语义正确性，完成后 Agent 须看新图。
- `shared/schemas.py`、`backend/app.py`、`frontend/panel.js`、`skills/piperx-rua/`、`.agents/skills/piperx-rua/SKILL.md`：新增 `cloud`、`measure`、`evaluate-grasp`、`preview`、`execute-program`，支持 PowerShell `--actions -`；规程和契约见 `README.md`、`contracts/api_contract.md`。原 `tidy-item`/`pick-place` 为可选快捷技能，不作自动回退。
- `tests/test_program.py` 12 项；全量 `python -X utf8 -u -m pytest -p no:cacheprovider -q -s --tb=short --basetemp=.tmp/program-all-01`：142/142 通过，395.58 s（`.tmp/program-all-01.log`）。隔离 GSO 嵌套测试用 RGB-D 代替 VLM 选点，直达路径跨臂碰撞预检拒绝、无运动；调用方指定侧绕后一次 9 项取出并转移玩偶，杯子位移 <3 mm。实拍 `docs/cameras/program_extraction.jpg`（左至右：初始、提离、放下；上头图下侧图）。不等于任意堆叠物体均可操作。
- `tests/benchmark.py`：`python -m tests.benchmark --program` 与追加 `--scene gso_semantic_sorting`，10 s 四路 640×480 实时空载样条往返，经典/GSO 每路均值 14.0/13.3 Hz，最小 2 s 窗口 13.5/12.5 Hz，最大阶段**调度间隔** 0.056/0.060 ms（不含伺服稳定或 Agent 推理）。服务 C 盘 Python 写入审计通过，`.tmp/program-bench-{classic,gso}.log`。未单独验证 MX350。
## 2026-12-24 · Git 基线与 RUA 通用抓放
- `main` 和 `pre-rua-refactor` 指向重构前的 `9b320c0`（286 个文件）；当前 `refactor/rua-generalization`。无远程、未上传。`.gitignore` 排除虚拟环境、日志、缓存和本地凭据。
- `sim/frame_guard.py`、`sim/mujoco_backend.py`、`sim/skill_executor.py`：保留最新帧 RGB 与同步深度，局部深度和颜色联合配准（≤3 px 且横向估计 ≤6 mm）。执行前再检查一次，像素模式只在运动前最多重算一次；不明确、复位、急停或已执行均不重发。旧命名规则隔离在 `sim/legacy_targets.py`。
- `sim/perception.py`、`sim/grasp_planner.py`：多高度环形轮廓识别、突出负载与掌部净空、支撑面和环绕盒沿判定。`sim/placement_planner.py` 用完整水平包络在同面 ≤45 mm 内搜索并估计张爪高度；`sim/placement_check.py` 按实际选点和上部负载证据复核。可见、可分离的小刚体为适用范围，非任意堆叠/开放词表实例分割。单位、范围和字段见 `contracts/api_contract.md`、`README.md`。
- 全量 `python -X utf8 -u -m pytest -p no:cacheprovider -q -s --tb=short --basetemp=.tmp/rua-suite-03`：130/130 通过，362.75 s（`.tmp/rua-suite-03.log`）。新增 `tests/test_generalization.py` 17 项，含现有场景未使用的 `teal_bowl` 与装玩偶的杯子放入空盒/有罐头的盒子。软接触单步可能断开，测得杯底波动约 0.03 mm；测试在独立副本连续 125 步检查分窗支撑比例和漂移。实拍仿真图 `docs/cameras/loaded_container.jpg`。整理急停 9.48 ms。
- `python -m tests.rua_trials --trials 200 --seed 1217`：随机尺寸、颜色、光照、位置和旋转，长方体/圆柱各半；离线时钟逐步执行真实接触，颜色选点代替 VLM。物理入盒 200/200，视觉与物理均确认：空盒 99/100、盒内另有一件物品 97/100，4 次未确认，0 次误确认（`.tmp/rua-generalization-200.log`）。不代表任意场景成功率。
- `backend/app.py` 将技能模块加载从首次请求移至 MuJoCo 服务启动；修复首个 2 s 窗口仅 4 Hz。`python -m tests.benchmark --tidy` 四路 640×480，GSO 分拣（加 `--scene gso_semantic_sorting`）均值 14.2–14.3 Hz、最小窗口 12 Hz；经典均值 14.1 Hz、最小 14 Hz，服务 Python C 盘写入审计通过（`.tmp/rua-streams-gso-02.log`、`.tmp/rua-streams-classic.log`）。曾与随机压测并行时 GSO 全画质渲染 9.66 Hz；单独全量回归分拣/交接 12.45/16.71 Hz，不承诺多实例并发性能。未单独验证 MX350。
- `env.ps1`、`pyproject.toml`、`uv.lock`、`.venv`：Python 3.13.5、MuJoCo 3.17.0，`uv pip check` 46 个包兼容，`uv lock --check` 通过；mink 1.5.0、daqp 0.12.1、qpsolvers 4.14.0 已装 D 盘 .venv，缓存 D:\cache\uv。`run_sim.ps1` 已验证本机 8000 端口启动、冲突拒绝、页面和 Ctrl+C 关闭。默认 MuJoCo，也可切换 Mock。
- `assets/piper_x/PROVENANCE.json`：官方 `agx_arm_urdf` 提交 `680fa925cd00db7e2628563d2edc5540963045de`，MIT，URDF + 夹爪 Xacro、11 个 STL。`sim/scene_builder.py` 从原始表面提取并简化网格，保留包围尺寸，单臂 9020 个三角面。`sim/workcell.py` 生成浅木纹/牛皮纸 PNG、室内背景、无碰撞支架、哑光黑灰机械臂和三点光，主灯投影。GSO 资产与重建命令见 `assets/objects/README.md`。
- `sim/export_views.py` 已导出 `docs/cameras/*.jpg`（4×640×480）、`assets/piper_x/preview.jpg`；面板实测图 `docs/panel.png`。检查两个初始场景，蓝标左、绿标右，工作区、积木和盒子可见，腕部对准夹爪，未见黑屏、支架挡镜或明显穿模。`tests/test_cameras.py` 对比阴影开关、GL 投影与 JPEG 实际像素，并验证腕部挂载与主侧机位。
- 经典场景上轮 `python -m tests.benchmark --large`：Intel UHD 四路 640×480 同时推流，10 s 内完成 52 次空载 80/40 mm 往返请求。头部均值 12.9 Hz，其余各 12.8 Hz；所有 2 s 窗口最低 12.5 Hz。HTTP 均值 193.1 ms、最大 206.9 ms，峰值 238.7 MiB。进程 CPU 无订阅空闲 8.6%、推流并运动 63.9%（单逻辑核为 100%）。测试服务 Python 写入 C 盘 0 次，不涵盖系统或驱动。
- `node --check frontend/panel.js`、`python -m frontend.check_ui` 通过：Mock 28 个按钮、四场景循环/物品名称、急停与四路刷新。`python -m tests.check_panel` 真实 MuJoCo + 无头 Edge 通过：经典和三物品场景分别检查 14 个视口，J4 拒绝后反向往返 50 步；单臂 3.39 s、双臂 10.01 s、礼盒交接 29 步 8.51 s。修正测试将旧 POST 位姿与轮询后 SVG 比较的竞态，按同一帧 TCP 复算投影，方向容差仍为 2e-6。
## 2026-12-24 · 指令预拍与开发/操作分流
- `AGENTS.md`、`.agents/skills/piperx-rua/SKILL.md`、`skills/piperx-rua/`：项目技能通过 quick_validate；仅操作跳过开发资料，复用本轮预拍，无预拍先 `look`；高级用法见 `advanced.md`。`.codex/hooks.json` → `prefetch.py` 本地筛选短指令，只读拍照并返回路径与 ID，不执行动作、传递提示文本或解锁。需用户在 Settings → Hooks 或 CLI `/hooks` 审阅信任。`run_rua.ps1` + `launch.py` 另提供 CLI 先附图 low / 开发 high 启动参数；未修改桌面推理配置。
- `backend/app.py`、`sim/mujoco_backend.py`、`sim/perception.py`、`contracts/api_contract.md`、`README.md`：`GET /api/look` 合并忙碌/急停检查和同步头侧图 + 头部网格，共用最近帧，旧四路 `observe` 兼容。`tests/test_fast_rua.py`：脚本子进程、真实 CLI 抓放、旧帧、急停和互斥通过，启动器验证参数，不启动外部模型。未重启用户服务或验证桌面自动触发、模型实际首图耗时。
- `.tmp/ruafast-bench.log`：独立服务预热后各 7 次 HTTP 中位数，GSO `observe` 221.30 → `look` 99.94 ms，3227 → 619 字节；经典 182.83 → 74.82 ms。四路同时推流，每秒一次预拍，含 Python 启动 10 次脚本中位数分别 446.7 / 482.7 ms，5×2 s 最低 13.0 / 13.5 Hz。服务 Python C 盘写入审计通过，未单独验证 MX350。
## 2026-12-24 · 低盒内感知与取出
- `sim/perception.py`：旧版从桌面以上 3 mm 开始分割，把高约 6 mm 的盒底、盒壁与黄罐合并成 166 mm 的连通域，超过 125 mm 上限。现按头图周围可见平面估高，再融合头/侧深度分离物体、保留障碍点、估计盒沿。未放宽尺寸门限，未读取仿真物体坐标定位。
- `sim/grasp_planner.py`、`sim/skill_executor.py`、`sim/placement_check.py`：按支撑面修正抓放高度，检查指垫和指杆净空，抬升越过盒沿；头图复核改查原支撑面是否露出。`shared/schemas.py`、`contracts/api_contract.md`、`skills/piperx-rua/SKILL.md`、`README.md`：区分 `SEGMENTATION_FAILED`、`GRIPPER_CLEARANCE`、`INVALID_DESTINATION`。仅适用可见低平面，不保证贴墙、堆叠、遮挡下成功。
- `tests/test_container_perception.py`：6/12/20 mm 支撑面、低净空、无效选点和真实 CLI/HTTP。独立服务先入盒，再移开右臂拍照，一次 `tidy-item` 取黄罐放到木盒右侧，8.00 s，估计夹宽 35.58 mm、盒沿 52 mm、原支撑面露出率 91.5%，验收通过；[前后图](docs/cameras/container_extract.jpg)。未操作用户实例。
- `python -m tests.benchmark --tidy`（GSO 加 `--scene gso_semantic_sorting`），四路 640×480、5×2 s：GSO 入盒均值 14.4–14.5 Hz、最低 13.5 Hz；经典均值 14.1–14.2 Hz、最低 14 Hz。服务 Python C 盘写入审计通过，未单独验证 MX350。
## 2026-12-24 · 单次整理 tidy-item（旧流程）
- `skills/piperx-rua/`、`backend/app.py`、`shared/schemas.py`、`contracts/api_contract.md`、`README.md`：默认 `observe --grid` 读头图 → `tidy-item --frame-id $id --target $u $v --destination $du $dv` → 查看 `verification.head_path`。一个 `POST /api/tidy_item` 完成一件，返回 `selected_arm`、各阶段耗时、验收证据。不使用场景物体名称、预置物体坐标或真值标签定位。
- `sim/skill_executor.py`、`sim/trajectory_planner.py`、`sim/mujoco_backend.py`：复现左臂搬黄罐与右夹爪底座相撞；自动模式整组预检含空闲臂让路和恢复，指定臂不动另一臂。同步调爪与接近，预抓点不断速，保留夹持、释放与安全停顿。实时监测同物双指接触及闭爪宽度。`sim/placement_check.py`：比较前后头图 RGB-D，查原处清空和目标附近新增物品；遮挡可拒绝，不保证任意动态负载避障、容器边界或落稳。失败不重发。
- `tests/test_tidy.py`、`tests/test_placement_check.py`：真实 CLI/HTTP 独立仿真，先右臂抓杯把 8.88 s，后左臂放黄罐到已有杯子的盒内并双臂回位 12.39 s（夹宽 33.31 mm）；每件只有一次运动请求，急停 10.11 ms。实拍 `docs/cameras/tidy_item.jpg`。测试用图像选点代替外部 VLM，上述耗时不包含模型看图和思考。
- `tests/benchmark.py --tidy`（`python -m tests.benchmark --tidy`，GSO 加 `--scene gso_semantic_sorting`）四路 640×480，5×2 s：积木 6.26 s，均值 14.2、最低 14 Hz；黄罐 13.35 s，均值 13.5、最低 11.5 Hz，峰值 387.6 MiB。两次服务 Python C 盘写入审计均通过。`frontend/panel.js`、`tests/check_panel.py`：node 语法、独立无头 Edge 两组 14 视口、整理进度与 ESC、原有按钮回归通过。未重启用户服务。
## 2026-12-24 · 任务级抓取规划与本地执行
- `sim/perception.py`、`sim/grasp_planner.py`：头/侧同步深度融合，5 mm 体素分离，PCA、支撑带法向、杯沿拟合和外伸杯把估计，按指垫净空、关节余量、运动代价排名。命名模式只覆盖内置蓝绿杯、橙色积木到收纳盒；其他目标由 Agent 指定头图像素，遮挡或歧义可拒绝。`handle` 不回退抓杯身。不读取物体坐标定位。
- `sim/skill_executor.py`、`sim/mujoco_backend.py`：私有副本预检全序列后复用轨迹；双指接触、闭爪开度、失夹检测和在线安全检查，失败即停，夹持不焊接。不预测未来负载碰撞；保持夹持姿态不等于保证落稳，需复拍验收。
- `backend/app.py`、`shared/schemas.py`、`skills/piperx-rua/`：`plan-grasp`、`pick-place`、`sequence`，一次准入、一个 Episode 动作含阶段耗时。家居分拣 `pick-place --arm right --object blue_mug --part handle`，单臂 `pick-place --arm left --object orange_cube`。操作见 `README.md`、`contracts/api_contract.md`。未改用户正在运行的实例。
- `tests/test_skills.py`：左臂倾斜 22° 抓积木入盒回位 10.81 s；右臂按名称从 RGB-D 找杯把，俯仰 10°、偏航 7.68°、实测夹持宽 12.49 mm，入盒并回位 12.39 s。两次最大阶段调度间隔 0.048/0.057 ms（不含伺服到位时间）。急停 13.66 ms。另测错误部位、旧帧、空抓、预检原子性与互斥。实拍拼图：`docs/cameras/handle_pick.jpg`。
- `frontend/panel.js`、`tests/check_panel.py`：node 语法和真实 Edge 两组 14 视口、单轨迹与任务进度、ESC 抢占、50 次回撤及三场景鼠标自动化通过。`sim/ik_solver.py`：复测曾出现右臂 IK 26.46 ms；新增点动平移候选缓存，复核起点、FK、限位和碰撞，复位清空，未改门禁。最终左右 50 步峰值 9.55/10.09 ms；双臂各 625/625 和 855/855 网格通过。
- `backend/streams.py`、`sim/camera_renderer.py`：原基准部分窗口不足，改为单 GL + 并行 JPEG、定时漂移补偿，仅腕部实时流略去阴影，所有拍照与主侧实时保留阴影。`tests.benchmark --skill` 4×640×480、5×2 s：积木自动抓放回位 8.45 s，每路均值 14.0–14.1 Hz、最低 13.5，峰值 298.1 MiB；GSO 杯把 12.72 s，14.5–14.6 Hz、最低 14.0，420.7 MiB。Python 服务 C 盘写入审计通过；未单独验证 MX350，不含外部大模型推理。
## 2026-12-24 · Robot-Use Agent
- `sim/trajectory_planner.py`、`sim/mujoco_backend.py`：单段五次最小加加速度，多航点三次 Hermite 样条、S 形时间律和四元数 SLERP，弧线带竖直段及平滑转角。独立 MjData + Mink QP 预检整条路径，复核关节样条中点、指尖高度、真实接触和跨臂间距；失败返回航点索引、原因及残差，不下发部分路径。500 Hz 物理线程逐 tick 写 ctrl；预检不预测携带物未来运动，仍启用在线碰撞拦截。
- `sim/perception.py`：同一快照输出 4×640×480 原图、可选 80 px 网格、真实 GL 视锥 K 和右手 T_world_cam（m）；头图负 fx 表示镜像。`frame_id` 绑定最近一次观测的延迟深度渲染，默认取 5×5 有效深度中值，反投影只使用深度和相机参数。照片默认在 `logs/observations/`；示例 `docs/cameras/rua_head_grid.png`。
- `backend/app.py`、`shared/schemas.py`、`frontend/panel.js`、`frontend/panel.css`：5 个接口均接 Episode 和急停锁存。深度/RGB 与 MJPEG 共用 GL 线程，PNG 在另一线程保存。真实 Edge 验证外部轨迹百分比、按钮互斥、ESC 中断、人工解锁和原四场景。协议见 `contracts/api_contract.md`。
- `skills/piperx-rua/cli.py`、`SKILL.md`、`README.md`：本机 HTTP/JSON，CLI 隐去旧接口的物体坐标和成功标签。`tests/test_rua.py` 仅通过 CLI 拍照、按颜色找积木与盒内像素、测深、预检、多航点接近、夹取、弧线搬运、释放、退开和复拍复测；结束后单独核对 Episode 成功。不是外部大模型自主执行实测。
- 头部/左腕实测顶面反投影误差 0.776/0.258 mm；另验证方块中心估计、旧帧一致性及失效处理。样条/弧线 TCP 峰速 0.140/0.235 m/s，2 ms 相邻速度差最大 0.00165/0.00437 m/s。HTTP 急停含运动返回与状态复查 12.25 ms，通过 100 ms 门禁。
- `tests/benchmark.py --rua`：Intel UHD，四路 640×480，10 s（5×2 s）窗口并发弧线、按需拍照和测深。单臂每路均值 12.5–12.6 Hz、最低 12.0 Hz、峰值 259.2 MiB；GSO 分拣均值 11.5–11.6 Hz、最低 10.0 Hz、峰值 386.2 MiB。服务 Python 写 C 盘审计均为 0，不覆盖系统/驱动。未在 MX350 实测。
## 2026-12-23 · GSO 家居分拣与实物交接
- `scripts/fetch_gso_objects.py`：仅取 `kevinzakka/mujoco_scanned_objects@6ff8d275cebfd5b47e49685e3cfbe64b20e49a3c` 五个目录的 175 个源文件与 LICENSE，未克隆全库。`assets/objects/gso/PROVENANCE.json` 记录许可、变换和 SHA-256；`--offline` 校验重建通过。蓝绿马克杯、黄色可可粉罐、巧克力礼盒、橙色机器人、浅蓝碗（备用）Y 宽分别 63/37/49/43/74 mm，质量 80–115 g。
- `sim/scene_builder.py`、`sim/mujoco_backend.py`、`sim/safety.py`、`sim/camera_renderer.py`：按场景懒编译并整体切换模型、状态和 IK，GL 线程切换渲染器。每件为自由刚体，保留原始 UV/PNG 与 32 个凸碰撞体；无碰撞视觉网格、condim=4、摩擦 1/.01/.002。按所有网格最低点留 2 mm，马克杯扫描底面校平 2.23° 后 1 s 静置达标。双指必须接触同一物体，可触及不同凸片。
- `shared/objects.py`、`shared/schemas.py`、`backend/mock_backend.py`、`frontend/`：`/api/reset` 和面板支持全部四场景。`objects` 提供每件物品 ID、中文名、实时质心与释放状态。按语音目标分拣时须核对该 ID 的 `released_in_box`，不把任一物体入盒当作选对。契约与参考抓取坐标见 `contracts/api_contract.md`、`README.md`。
- `gso_semantic_sorting`：真实 HTTP 选第三件橙色机器人抓放入盒；另用驱动独立验证马克杯、可可罐抓放，均只有目标物入盒。`gso_bimanual_handover`：`sim/sequences.py` 用 Z=30 mm 双指抓礼盒，中央放置退开后由右臂接手入盒。沿用积木 Z=20 mm 会使一侧指杆而非指垫接触包装，未绕过接触判断。
- `tests/test_sim.py`：两场景初态无穿模，1 s 后自由关节速度范数 <1e-5，无警告；逐物品对照移除绘制材质前后像素，交接右腕在接手时验证。四路 640×480 同步重绘吞吐分拣/交接 13.77/19.02 Hz，仿真时间比均 1.001。实拍拼图 `docs/cameras/gso_semantic_sorting.jpg`、`docs/cameras/gso_bimanual_handover.jpg`。
- `python -m tests.benchmark --large --scene <场景 ID>`：Windows 11，OpenGL 查询为 Intel UHD；四路同时推流，各 5×2 s，叠加 80/40 mm 连续往返。分拣每路均值 12.6 Hz、窗口最低 12.0 Hz，51 次请求峰值 218.0 ms，峰值 361.9 MiB；交接每路均值 12.8 Hz、最低 12.5 Hz，52 次请求峰值 216.8 ms，峰值 290.8 MiB。推流运动 CPU 分别为 107.9% / 78.4%（单逻辑核 100%）。两轮测试服务 Python 写入 C 盘均 0 次，不含系统、浏览器和驱动。
## 2026-12-23 · 连续实时物理
- `sim/mujoco_backend.py`：原实现请求内快算整段轨迹后才换快照，闲时停步。现由唯一物理线程按 perf_counter + sleep 限速，锁内每 2 ms 推进一步；动作只规划、提交 PD 控制轨迹并等到位/超时。FK 预检仅写私有副本，实时关节由 ctrl 驱动；状态与渲染在锁外使用独立快照，移除动作级 JPEG 缓存。急停/执行异常就地制动，不倒放场景；close 停止并回收线程。
- `sim/scene_builder.py`、`assets/piper_x/mjcf/dual.xml`、`sim/safety.py`：保留 45 g 自由积木，原 mocap 收纳盒改为 218.85 g 自由刚体，6 mm 盒底、8 mm 壁，按几何积分惯量。允许盒体与桌面接触；入盒按动态盒体局部坐标判断。无焊接、物体绑定、运行时位姿搬运或自由关节阻尼。implicitfast、重力 -9.81、impratio=10、noslip_iterations=3；指垫 condim=4、摩擦 1.2/0.01/0.002。
- `tests/test_sim.py`：只在测试初态将积木置于 250 mm，带倾角及水平初速，逐步采样。1.200 s 仿真对应 1.199 s 墙钟，前 180 ms 满足重力轨迹；192 ms 碰盒沿，峰值角速度 38.74 rad/s，反弹翻转后静止于盒底（中心 Z=25.995 mm）。另用真实夹持抬至 250 mm，松爪中 Z=227.89 mm，约 142 ms 返回时 Z=163.47 mm，不再操作仍继续落到桌面；侧视帧连续变化。
- `tests/test_e2e.py` 验证 POST 等待阶段并发 GET 可见中间位姿；`tests/check_panel.py` 验证急停以外的预检拒绝允许既有伺服微小收敛。`tests/benchmark.py` 按墙钟运行 10 s，不再假设 60 ms 完成一次动作。`README.md`、`contracts/api_contract.md` 同步动作、超时及急停语义。
## 2026-12-23 · 同臂近邻碰撞与空中交接
- 历史日志 `ebbe43c162ce4ae28ff8a36a71850119` 的 16 次 SELF_COLLISION 中，7 次是左腕 link4/link6，4 次是旧 90 mm 间距拦截，5 次是左指杆与右 link4 的跨臂碰撞，后者仍须拦截。
- `sim/safety.py`、`sim/scene_builder.py`、`assets/piper_x/mjcf/dual.xml` 共用同臂近邻规则，每臂 21 对，按 body 覆盖两指 gripper_link1/2 的指垫、指杆。验证两臂 J5=85° 时 link4/link6 凸包重叠不再生成接触。未改关节、碰撞体或自由积木。
- `sim/mujoco_backend.py`、`sim/safety.py`、`contracts/api_contract.md`：规划及逐物理步统一 TCP 下限 40 mm；39.99 mm 拒绝，40 mm 通过间距检查。跨臂和同臂非近邻几何仍独立拦截；同高并排夹爪的壳体碰撞由预检拒绝。
- `tests/test_sim.py`：纯动作驱动左臂抓取上缘并提至中央，右臂全开、倾斜 60° 从 -Y 靠近后闭合。四指垫同时接触 40 mm 积木时 TCP 间距 48.371 mm，积木中心 (0.011, 0.176, 119.830) mm。左臂释放退开，右臂独立抬高 40 mm 再沿 -Y 搬运 80 mm。双臂各 50 次点击 IK 最大耗时左 7.58、右 9.05 ms。
## 2026-12-23 · IK、限位与 Mink 迁移
- 原采样两臂各 408/500，主要问题是底座位置、单位混用的收敛阈值、单初值与跟踪偏差误报。底座从 (190, ±260, 0) 调至 (240, ±170, 150) mm，未改臂长、关节范围或物体位置。
- `sim/safety.py` 保留 Y ±400 mm，单轴钳位成功才报 LIMIT_CLAMPED，按实际指垫和指杆投影留桌面 1 mm。TCP 最小间距 40 mm，逐物理步检查真实接触；API、UI 和日志区分工作空间、碰撞、关节、求解与跟踪错误。
- `sim/ik_solver.py`：两套 mink.Configuration，TCP FrameTask + home PostureTask + DampingTask + ConfigurationLimit。40/80 mm 分 4/8 步，优先留 0.01 rad，必要时用真实闭区间。位置 ≤3 mm、平移姿态 ≤8°、旋转 ≤2°；合法触限仅诊断，失败不下发。
- 迁移时 `tests/test_sim.py` 24/24。J4 贴限 0.42 mm / 1.31° 可接受；两臂各自触限后拒绝不可达目标，状态不变，可立即回撤并连续 50 步 ±80/40 mm。单击 IK 独占复测最大 7.68 ms，非硬实时保证。
- 另一臂退避，双臂各自覆盖 Z=40/80/120/160/200 mm。X ±40、Y ±240 mm 按 20 mm 采样，纯 IK 各 625/625，最小关节余量 5.38°；物理三区按 10 mm 采样，X ±40、Y 180..220 / -40..40 / -220..-180 mm，含碰撞检查各 855/855，最小余量 9.08°。保留原 40–160 mm 关节余量 >10° 门禁，新增 200 mm 层 >5°。最大误差 <0.006 mm / 0.0022°。网格是独立目标位姿，非任意路径无碰撞保证。
## 关键决定
- 项目位于 `D:\agent_space\skydive-piperx-sim`，PowerShell 先执行 `. .\env.ps1`，依赖和缓存仅放 D 盘。仿真 m/rad，API mm/deg；+X 向桌面深处，+Y 向左，+Z 朝上。
- 物理轴不变：双底座连线沿 Y，底座中心 (240, ±170, 150) mm，头部按桌面基准向操作者伸出 50 mm 至 (190, 0, 600) mm，俯角 55°、主点上移 95 px，JPEG 水平镜像一次以保持左臂在左。台面相机 (-720, 950, 360) mm，俯角约 10°，两光轴夹角约 101°。腕部 64° 不变。
- `shared/schemas.py` 和 `contracts/api_contract.md` 新增 `camera_views`。`sim/camera_renderer.py` 从当前相机位姿导出含镜像的显示基向量；`frontend/panel.js` 在选中臂 TCP 处实时透视投影，不使用固定 SVG 角度。
- 仿真和 Mock 共用同步 RobotBackend；服务负责串行准入、急停事件和单线程按需渲染，前端同源静态托管。
- 默认双臂脚本仍采用中央桌面放置后接手；空中交接由独立物理回归测试验证。物理循环持续运行，推流按订阅限速并只保留最新 JPEG。入盒场景 `in_box` 只判断质心，`task_success` 要求至少一件物品接触盒底且只接触盒体，供界面和自动日志确认释放。
## 阻塞与当前状态
- 自动鼠标操作不能替代人工两分钟抓放门禁，Phase 2 尚未最终签收。未实际调用外部 Skydive；本机 OpenGL 使用 Intel UHD，未验证 MX350 路径。
## 下一步
1. 在 `D:\agent_space\skydive-piperx-sim` 执行 `.\run_sim.ps1`，按 `README.md` 的人工步骤在 `http://127.0.0.1:8000` 用鼠标完成一次单臂抓放，记录是否在 120 秒内出现「积木已入盒」。
2. 确认全屏与半屏下画面、按钮和坐标可读，关闭页面后按 Ctrl+C 保留 `logs/episodes/` 记录；将实际用时和人工结论补入本文件。
3. 若要签收独显性能，按 `README.md` 为 Python 选择高性能 MX350 后重启，并在该 GPU 下复测 GSO 与 RUA 基准。
