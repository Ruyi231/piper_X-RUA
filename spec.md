# Skydive × Piper X 双臂仿真控制平台开发任务书（SPEC.md）

本规范用于直接驱动 Codex（主代理 + 最多 3 个并行子代理）在 Windows 11 笔记本上从零构建 **AgileX Piper X 双臂 MuJoCo 仿真环境、统一动作控制后端与 Skydive 友好型 Web 控制面板**，并在架构上预留后续无缝迁移真机的扩展能力。

## 1. 项目目标与范围

- **核心闭环**：搭建可被 OpenAI Skydive（Windows 版 ChatGPT 桌面应用）通过实时视觉观察屏幕并点击网页按钮零样本操控的 Piper X 双臂仿真系统。
- **最小可验证任务**：
  1. `single_pick_place`（单臂基线）：左臂抓起高对比度橙色积木并放入桌面右侧收纳盒。
  2. `bimanual_handover`（双臂协同）：左臂抓取左侧物体移至中央交接区（或放置区），右臂接手或协同完成双物体分拣入盒。
- **架构解耦原则**：后端通过 `RobotBackend` 抽象层隔离仿真与真机，当前实现 `MuJoCoBimanualBackend`，未来接入 Piper X 真机（`PyAgxArm` / ROS2）或现有 G200 时仅替换后端实现，前端与 HTTP/MJPEG 契约零改动。

## 2. 宿主环境与硬件硬约束（必须严格遵守）

本机为 **联想小新 15 2020（XiaoXin-15IIL / Windows 11 专业工作站版 26300）**：

| 硬件/系统项 | 实机规格 | Codex 执行硬约束 |
|---|---|---|
| CPU | Intel Core i5-1035G1（4 核 8 线程） | 严禁高负载多线程空转；MJPEG 推流与物理步进按需节流 |
| 内存 | 16 GB DDR4 | 避免缓存大量未压缩帧；视频流采用单帧覆盖式环形缓冲 |
| 独显 | NVIDIA GeForce MX350（2 GB 显存） | **禁用 Isaac Sim / Isaac Lab**；锁定 **MuJoCo**，渲染分辨率默认 `640×480` @ `12–15 Hz` |
| 磁盘空间 | **C 盘仅剩 10 GB**；D 盘剩 56 GB | **所有仓库、虚拟环境、包缓存必须位于 D 盘**，严禁向 C 盘写入大体积依赖或日志 |
| 操作系统 | Windows 11 x64 | 所有启动脚本提供 PowerShell（`.ps1`）版本，避免依赖 Linux 专用命令 |

### D 盘路径与缓存重定向（Phase 0 必做）

默认项目根目录：`D:\projects\skydive-piperx-sim`（若用户指定其他 D 盘路径则以用户路径为准）。所有环境与缓存显式指向 D 盘：

```powershell
$env:PIP_CACHE_DIR = "D:\cache\pip"
$env:UV_CACHE_DIR = "D:\cache\uv"
$env:NPM_CONFIG_CACHE = "D:\cache\npm"
$env:HF_HOME = "D:\cache\huggingface"
```

## 3. Codex 多代理编排规则（最多 3 个子代理）

主代理（Lead / Integrator）负责架构锁定、子代理派发、冲突仲裁与最终端到端验收；**并发子代理数量上限严格为 3 个**，禁止子代理再嵌套创建子代理。

### 阶段划分与文件所有权隔离

| 阶段 | 执行角色 | 独占可写目录/文件 | 核心产出 |
|---|---|---|---|
| Phase 0 | 主代理（Lead） | 根目录、`contracts/`、`shared/`、`pyproject.toml`、`PROGRESS.md` | 初始化 D 盘环境、锁定共享 Schema 与接口契约、验证官方 Piper X URDF 可获取 |
| Phase 1（并行） | Subagent 1：`sim-mujoco-engineer` | `assets/`、`sim/`、`tests/test_sim.py` | Piper X 双臂 MJCF、2 个任务场景、4 路相机、6-DOF IK、安全钳位与无头抓放测试 |
| Phase 1（并行） | Subagent 2：`backend-api-engineer` | `backend/`、`tests/test_api.py` | FastAPI 服务、`RobotBackend` ABC、`MockRobotBackend`、MJPEG 推流、急停/看门狗、Episode 日志 |
| Phase 1（并行） | Subagent 3：`frontend-ui-engineer` | `frontend/` | 1:1 暗色控制面板、Skydive 交互优化（快捷步长/轴向浮层/强反馈）、独立 Mock 联调验证 |
| Phase 2 | 主代理（Lead） | 跨模块集成文件、`run_sim.ps1`、`tests/test_e2e.py`、`PROGRESS.md` | 接入真实 `MuJoCoBimanualBackend`、跑通全量测试与性能基准、交付一键启动脚本 |

### 多代理协作硬规则

1. **契约先行**：Phase 0 未完成 `shared/schemas.py` 与 `contracts/api_contract.md` 锁定前，不得启动 Phase 1 子代理。
2. **零文件冲突**：子代理严禁修改非自己独占目录下的文件；若发现契约字段缺失，必须在返回报告中提出变更建议，由主代理统一更新后再同步。
3. **独立自测门禁**：每个子代理交付前必须在本地运行各自模块的 `pytest` 或构建检查，汇报准确通过率与命令输出。
4. **进度落盘**：主代理在每个 Phase 结束时原地更新 `PROGRESS.md`（控制在 150 行以内），记录已锁定决策、关键文件、测试结果与遗留风险。

## 4. 仓库结构与核心接口契约（Phase 0 锁定）

### 目录结构

```text
D:\projects\skydive-piperx-sim\
├── SPEC.md
├── PROGRESS.md
├── pyproject.toml
├── run_sim.ps1
├── contracts/
│   └── api_contract.md
├── shared/
│   ├── __init__.py
│   └── schemas.py              # Pydantic 请求/响应模型与 RobotBackend ABC
├── assets/
│   └── piper_x/
│       ├── PROVENANCE.json     # 记录官方仓库 URL、commit hash 与许可信息
│       ├── urdf/               # 原始 Piper X URDF 与 mesh
│       └── mjcf/               # 转换后的单臂/双臂 MJCF 与任务场景 XML
├── sim/
│   ├── __init__.py
│   ├── scene_builder.py        # 双臂场景加载与任务切换
│   ├── ik_solver.py            # 世界坐标系 6-DOF 增量 IK（DLS / mink）
│   ├── safety.py               # 工作空间钳位、桌面防穿模、双臂最小间距检测
│   ├── camera_renderer.py      # 4 路离屏渲染（640x480 JPEG 输出）
│   └── mujoco_backend.py       # MuJoCoBimanualBackend（实现 RobotBackend）
├── backend/
│   ├── __init__.py
│   ├── mock_backend.py         # MockRobotBackend（纯 CPU/无 MuJoCo 依赖，供单测与前端开发）
│   ├── episode_logger.py       # 自动记录每轮实验步骤、耗时、报错与结果 JSON
│   └── app.py                  # FastAPI 应用、MJPEG 流、防抖队列与急停锁存
├── frontend/                   # React+Vite+TS 或零构建轻量原生 HTML/CSS/TS（优先 Vite+TS 或单页静态资源由 FastAPI 托管）
├── logs/episodes/              # 运行时 Episode JSON 记录
└── tests/
    ├── test_sim.py
    ├── test_api.py
    └── test_e2e.py
```

### 单位与坐标系统一约定

- **仿真内核（`sim/`）**：严格使用 SI 单位（米 `m`、弧度 `rad`）。
- **API 与前端展示层（`shared/`、`backend/`、`frontend/`）**：统一使用毫米 `mm` 与角度 `deg`，与控制面板视觉数值一一对应。
- **世界坐标系方向**：`+X` 向前（远离操作台前方/向桌面深处）或按桌面正面视角清晰定义，**必须在 `contracts/api_contract.md` 中写死并在前端叠加 `+X/+Y/+Z` 方向浮层保持绝对一致**，`+Z` 严格为竖直向上。

### FastAPI 核心接口契约

| 方法与路径 | 用途 | 请求体 / 查询参数 | 响应要点 |
|---|---|---|---|
| `GET /api/state` | 获取实时状态 | 无 | `online`, `control_mode` (`manual`\|`skydive`), `estop`, `busy`, `fps`, `last_step_ms`, `scene`, `left`/`right` (`xyz_mm`, `rpy_deg`, `jaw_mm`), `last_action` (`ok`, `message`, `code`) |
| `POST /api/step` | 单步平移或旋转 | `{"arm": "left"\|"right", "mode": "translate"\|"rotate", "axis": "x"\|"y"\|"z", "delta": 40.0}` | `{"ok": true\|false, "code": "OK"\|"LIMIT_CLAMPED"\|"IK_UNREACHABLE"\|"ESTOP_ACTIVE"\|"BUSY", "message": "...", "step_ms": 120, "state": {...}}` |
| `POST /api/gripper` | 夹爪控制 | `{"arm": "left"\|"right", "action": "open"\|"close"\|"set", "opening_mm": 89.0}` | 同上，返回更新后的 `jaw_mm` 与完整 `state` |
| `POST /api/reset` | 复位双臂与物体 | `{"scene": "single_pick_place"\|"bimanual_handover"}`（可选） | 复位初始位姿与任务物体，解除软阻塞 |
| `POST /api/estop` | 急停 / 解除急停 | `{"active": true\|false}` | 立即终止当前插值动作并锁存急停态 |
| `POST /api/mode` | 切换控制方 | `{"control_mode": "manual"\|"skydive"}` | 更新顶部状态栏与日志标记 |
| `GET /api/stream/{cam_id}` | MJPEG 视频流 | `cam_id` ∈ `head_overview`, `table_side`, `left_wrist`, `right_wrist` | `multipart/x-mixed-replace`，默认 `640×480` @ `12–15 Hz`，JPEG quality `78` |
| `POST /api/episode/start` | 开始录制日志 | `{"task_name": "...", "notes": "..."}` | 返回 `episode_id` |
| `POST /api/episode/stop` | 结束并保存日志 | `{"success": true\|false, "notes": "..."}` | 写入 `logs/episodes/<episode_id>.json` 并返回汇总统计 |

## 5. 三个子代理详细任务规范

### Subagent 1：`sim-mujoco-engineer`（资产、场景、IK 与渲染）

1. **官方 Piper X URDF 获取与校验**：
   - 优先从 `https://github.com/agilexrobotics/agx_arm_urdf` 获取 **Piper X（带夹爪）** 模型；备用源为 `https://github.com/agilexrobotics/piper_ros` 的 `humble_beta1` 分支下 `piper_x_description`。
   - **严禁使用普通 6 轴 Piper 模型重命名冒充 Piper X**。将拉取来源、精确 commit hash、文件路径与许可证写入 `assets/piper_x/PROVENANCE.json`。
   - 将 URDF 转换为 sim-ready MJCF（可使用 `urdf-to-mjcf` 或脚本化构建），验证所有关节限位、质量/惯量与平行夹爪左右指耦合约束（`equality` 约束，确保夹爪开度平滑对称）。
2. **双臂台面场景构建**：
   - 实例化 `left_` 与 `right_` 两台 Piper X（固定于操作台两侧，间距保证中央存在明显双臂共享交接区且初始位姿不自碰撞）。
   - 场景内包含高对比度桌面、任务物体（如橙色方块/圆柱体，摩擦系数与质量调校合理以便稳定夹持不滑飞）和目标收纳盒（棕色/白色高对比度开口箱）。
   - 支持 `single_pick_place` 与 `bimanual_handover` 两种复位配置。
3. **四路相机配置**：
   - `head_overview`：头部斜俯视全局，完整覆盖左右臂工作区、积木与盒子。
   - `table_side`：台面侧前方视角，清晰呈现末端高度（Z 轴）与桌面距离，解决单视角深度歧义。
   - `left_wrist` / `right_wrist`：分别挂载于左/右夹爪末端连杆，第一人称对准夹爪指尖正前方。
   - 默认分辨率 `640×480`，确保在 Windows MX350/OpenGL 下 4 路渲染总耗时 < 50 ms（≥ 15 Hz 裕量）。
4. **6-DOF 世界坐标增量 IK 与安全护栏**：
   - 实现稳定的世界坐标系增量平移（`±X/±Y/±Z`）与旋转（`±roll/±pitch/±yaw`）IK 求解与多步平滑插值（每步仿真步进足够子步保证物理稳定与接触不穿透）。
   - 安全护栏：单步平移上限 `100 mm`、桌面 Z 轴最低安全边界（防夹爪砸穿桌面）、工作空间 XYZ 盒状钳位、双臂末端最小安全距离防自碰撞；不可达或超限时返回明确错误码而非强行发散。
5. **验收门禁（`tests/test_sim.py`）**：
   - 场景加载与 `mj_forward` 零报错。
   - 左右臂随机目标点增量 IK 位置误差 < `2 mm`、姿态误差 < `2°`。
   - 4 路相机均输出非黑屏、尺寸为 `640×480` 的有效 JPEG 字节流。
   - 脚本化闭环测试：通过调用 `step` + `gripper` 成功抓取橙色积木并放入收纳盒，物体最终质心落入盒内判定通过。

### Subagent 2：`backend-api-engineer`（FastAPI 服务、流控与日志）

1. **后端实现与双模式切换**：
   - 基于 `shared/schemas.py` 中的 `RobotBackend` ABC，先实现纯内存 `MockRobotBackend`（维护假位姿并生成带坐标/时间戳叠加的 4 路测试 JPEG 画面），供自身单测与前端独立开发。
   - 通过环境变量 `SIM_BACKEND=mujoco|mock` 动态挂载后端，支持优雅关闭与后台渲染线程清理。
2. **并发防抖与安全状态机**：
   - 引入异步串行锁（`asyncio.Lock`）与可选单步队列策略：若机械臂正在执行上一步，新请求直接返回 `code="BUSY"`（或短超时等待），防止 Skydive 快速连点造成动作堆积过冲。
   - 急停锁存（`estop=true`）：立即拒绝一切 `step`/`gripper` 请求，直到显式调用 `/api/estop` (`active: false`) 或 `/api/reset`。
   - 指令看门狗：记录最近指令时间并在 `/api/state` 中回传连接新鲜度（如 `Live · 0.2 s ago`）。
3. **MJPEG 推流优化**：
   - 4 路流共享后台低开销渲染缓存，每路独立限速至 `12–15 Hz`，避免多个浏览器标签或高刷新率拖垮 4 核 CPU。
4. **Episode 自动记录**：
   - 每次调用 `/api/step`、`/api/gripper`、`/api/reset`、`/api/estop` 时自动追加结构化日志（时间戳、动作参数、耗时、是否被限位/IK 拒绝、前后位姿），结束时输出总步数、总耗时、拒执次数与成功率字段至 `logs/episodes/`。
5. **验收门禁（`tests/test_api.py`）**：
   - `pytest` 覆盖所有 HTTP 路由、限位报错、急停拦截与解除、`BUSY` 防抖逻辑、MJPEG 首帧读取及 Episode JSON 落盘校验，通过率 100%。

### Subagent 3：`frontend-ui-engineer`（Skydive 友好型暗色控制面板）

1. **1:1 视觉与布局复刻**：
   - 深色工业风 UI，满屏无多余滚动条（适配 1920×1080 及常见笔记本 1080p 缩放窗口）：
     - **顶部栏**：标题（`Piper X 双臂原子能力控制面板`）、在线与场景状态徽章、`人工操作 | Skydive 式 Agent` 切换、醒目红色 `急停 ESC` 按钮（同时绑定全局 `Escape` 键）、实时回传帧率与单步耗时。
     - **左侧 2×2 四路视频区**：依次展示 `头部全局视角`、`台面外部视角`、`左腕·夹爪第一视角`、`右腕·夹爪第一视角`，角标显示 `Hz` 与 `Jaw xx mm`。
     - **右侧控制面板**：
       - `Arm` 切换：`Left arm` / `Right arm`（高亮边框明确区分当前激活臂）。
       - `Translation step size`：滑块（`1–100 mm`，默认 `40 mm`）+ **快捷预设按钮（`10 mm` / `40 mm` / `80 mm`）**。
       - `Move or grip · Click to send one step`：`-X`、`+X`、`-Y`、`+Y`、`-Z Down`、`+Z Up`、`Open grip`、`Close grip`。
       - `Jaw opening`：滑块（显示当前 `mm`）+ 快捷开合联动。
       - `Rotation step size`：`1°` | `5°` | `15°`。
       - `World rotation`：`-X roll`、`+X roll`、`-Y pitch`、`+Y pitch`、`-Z yaw`、`+Z yaw`。
       - 底部快捷区：`回初始位姿`、`切换任务场景`、`坐标浮层开关`。
     - **底部遥测与安全状态栏**：实时 `LEFT / RIGHT XYZ mm` 与 `Jaw mm`、上一步指令反馈（成功绿色 / 限位或 IK 不可达橙红色醒目提示）、安全限幅指示条。
2. **面向 Skydive 视觉点击的专项增强**：
   - **大热区 + 明确按钮文字**：所有按钮高度 ≥ 36 px、高对比度文字、禁止纯图标无文字按钮。
   - **坐标轴提示浮层（默认开启，可开关）**：在 `头部全局视角` 和 `台面外部视角` 角落绘制简洁的 `+X / +Y / +Z` 方向箭头标识，帮助 Skydive 零样本快速对齐轴向。
   - **防连点过冲反馈**：点击按钮后立刻高亮并在状态栏显示 `执行中...`，请求返回后短暂闪烁确认，按钮在 `busy` 期间呈现清晰禁用/执行态，减少 Skydive 因帧延迟重复点击。
3. **部署友好性**：
   - 构建产物可直接输出为静态目录并由 FastAPI 统一托管（单端口访问 `http://127.0.0.1:8000`），避免用户手动开两个终端端口。
4. **验收门禁**：
   - `npm run build`（或静态检查）零错误；配合 `MockRobotBackend` 启动后，所有按钮点击、步长切换、`Escape` 急停、四路画面刷新与遥测更新均正常工作。

## 6. Phase 2 联调与最终验收标准（主代理执行）

1. **端到端联调**：将 `backend/app.py` 默认切换为 `SIM_BACKEND=mujoco`，编写并跑通 `tests/test_e2e.py`（启动真实 FastAPI + MuJoCo 服务，经 HTTP 完成复位 → 连续步进抓取 → 放置入盒 → 保存 Episode 日志）。
2. **本机性能核验**：在 Windows 11 笔记本上验证 4 路 `640×480` 视频流稳定输出 ≥ 10 Hz、单步动作接口延迟 < 250 ms、进程内存占用 < 2 GB、C 盘零额外大文件写入。
3. **一键启动脚本（`run_sim.ps1`）**：
   - 自动激活 D 盘 `.venv`、设置缓存环境变量、校验端口并启动 FastAPI（同时托管前端静态页），自动打印 `http://127.0.0.1:8000` 访问地址。
   - 在 README / 终端启动日志中给出 Windows 图形设置提示（建议将 `.venv\Scripts\python.exe` 设为高性能 MX350）。
4. **人工 + Skydive 就绪检查**：
   - 人工仅用鼠标点击浏览器控制面板按钮，在 2 分钟内完成一次积木抓取入盒。
   - 浏览器全屏或半屏无遮挡展示时，4 路画面、所有控制按钮与底部坐标读数清晰可读，随时可直接开启 Windows 版 Skydive 进行语音/文字测试。
