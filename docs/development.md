# Piper X 开发约定

## 目标与入口

- 在 Windows 11 上搭建 MuJoCo 双臂仿真、FastAPI 动作服务和供人工与 Skydive 点击操作的四路视频控制面板。
- 先验证 `single_pick_place` 单臂抓放，再验证 `bimanual_handover` 双臂协作。当前只做仿真，通过 `RobotBackend` 预留真机接入能力。
- [开发任务书](../spec.md) 是需求与验收依据：第 2 节为环境限制，第 3–4 节为分工与接口，第 5–6 节为模块和集成验收。当前状态见 [项目进度](../PROGRESS.md)。

## 开发约束

- 使用当前根目录 `D:\agent_space\skydive-piperx-sim`。仓库、虚拟环境和包缓存放在 D 盘，缓存按任务书第 2 节配置。不得向 C 盘写入大体积依赖或日志。启动脚本提供 PowerShell 版。
- 仅用 MuJoCo，不使用 Isaac Sim / Isaac Lab。四路视频默认每路 640×480、12–15 Hz，只保留最新帧；物理步进和推流按需节流。
- 只使用可追溯的官方带夹爪 Piper X 模型，不得用普通 Piper 替代。来源、提交、路径与许可记录在 `assets/piper_x/PROVENANCE.json`。
- 仿真用 m/rad，API 和界面用 mm/deg。世界坐标 +Z 向上，其余轴向以接口契约为准，界面浮层须与之一致。
- Phase 0 锁定 `shared/schemas.py` 和 `contracts/api_contract.md` 后才能启动 Phase 1。并行开发按任务书第 3 节隔离写入范围，最多 3 个子代理，禁止嵌套；共享契约由主代理维护。

## RUA 规划与驱动边界

- `backend/app.py` 负责启动模式、互斥、急停和帧生命周期。`sim` 为仿真，`shadow` 在相同数据源上只准观测和几何预检；`real` 拒绝启动。模式不等于用户授权。预拍脚本只传递已验证的模式和运动许可，不替代服务端准入。
- `sim/kinematics.py` 只需要关节读数、标称 home、夹爪传感器及校准的 RGB-D。MuJoCo 仍用作固定工位与机器人 FK/碰撞库，Mink 负责 IK；不是完整场景的未来预测。新工位必须改用已标定的机械臂模型、桌面与安装位，并通过关节顺序、相机外参、深度单位和时间同步检查。不可把未观测空间当作已验证的净空。
- 普通任务和新任务同样由 Agent 按 RGB-D 指定夹点、臂、XYZ+RPY、航点和 `finish`。新增场景只扩展仿真资产、驱动能力、说明与验收，不在技能、几何或执行层按物体名、场景 ID、评分或 `kind` 选择动作。旧自动抓放仅保留 HTTP 兼容和隔离测试，不在技能文档、CLI 或 SDK 暴露，Agent 不可调用或回退。`sim/grasp_suggestions.py` 只在请求时给几何建议；不替代 Agent 的选择或执行前预检。
- `sim/motion_program.py` 只编译 Agent 提交的当前段，不规定臂序、段数或任务图。段内所有动作与收尾须通过，禁止自动运行失败案的前缀。成功后重拍，下一段按新帧与实测夹持开始；接手可引用上段的交出臂，不能要求重复抓取。`sim/payload.py` 的跨段依据只含传感器夹持约束和 TCP 局部 RGB-D 表面。新帧须重新核实，不把程序、候选或接触体 ID 副本交给规划层。`sim/program_comparison.py` 只在同批比较中共享几何前缀。`sim/serial_program.py` 和 `sim/rollout_cache.py` 承载显式物理诊断。不能把该诊断的输出送回规划器作抓取证据或作为控制指令。
- `shared/grip_control.py` 的 `AdaptiveClose` 只接收 `JawReading`、速度、行程终点和采样时间。`sim/jaw_feedback.py` 负责把限力请求换成耦合双指的 PD 预紧量，不改 TCP 或物体坐标。单侧接触以低力缓慢加压，持续受阻、过载或反馈异常即停；稳定后保留 PD 指令，以实测开度监控漂移。执行器限力不等于指垫峰值上限，阈值仅用于当前仿真。
- `shared/feedback.py` 的 `force_n` 表示可选的整体夹持力，`pad_normal_n` 为可选的独立指垫反馈。无独立夹持证据时置 `bilateral=None`，不能把电流、开度不变或堵转当作双指接触。交接还需独立同物判定。`sim/mujoco_backend.py` 中的接触体联锁只属于仿真驱动。真机要另接关节与夹爪采集、轨迹跟踪、失联停机、硬件急停和负载确认；缺信号不得松开交出臂。`shadow` 不能代替这些验收。
- 验证使用 `tests/live.py` 隔离端口或 `OfflineRobot`。优先跑 `tests/test_runtime.py`、`tests/test_geometry_planning.py`、`tests/test_feedback_gate.py`、`tests/test_analyze_region.py`。四路流与测试套件错开测量：`python -m tests.benchmark --program --scene gso_semantic_sorting`，再将 `--program` 换为 `--scan`。

## 场景、触碰与收尾

- 新场景先登记 `shared/schemas.py` 的 `Scene` 与 `shared/scenes.py` 的公开说明。`shared/objects.py` 维护入盒布局及初始位，`sim/task_stations.py` 构造被动机构并逐物理步评分。`sim/task_state.py` 只供面板和日志使用，程序规划不得调用评分器或读取目标真值。旧名称入口隔离在 `sim/legacy_targets.py`，新任务不用名称查坐标。
- `shared/rua_input.py` 在客户端预检和执行前为完整释放与空爪接触（含 `move_guarded`）统一补 `home`；完整任务留位要有 `hold_reason`，持物或纯移动不追加，原始 HTTP 省略仍不追加。声明继续的段若新夹取且段末仍持物，客户端在初抓闭爪添加 `require_tracked_payload`，由同一几何预检核实，不把其他候选的较弱通过结果用于此段。验收使用新关节样本与标定 Home，不依赖接触脱离、指令目标或场景评分。`sim/task_finish.py` 的建议位置不是运动许可，收尾与末段同批编译、预检、跟踪，不能在 `finally`、急停或负载状态未知时发回位。Skill 说明工具与安全边界，不规定候选数量或避障顺序。Agent 按同帧反馈自主离线改案；只有获准的空臂才能配合避让，用户限定单臂时不得调用对侧。
- Agent 从 RGB-D 选择表面、入射姿态和行程。`sim/contact_motion.py` 用各指垫扫掠盒核对同帧表面；`sim/legacy_contact.py` 仅适配旧推按。`shared/guarded_contact.py` 的 `TouchGate` 只收法向力和采样时间；驱动声明 `contact_capabilities`，在仿真端隔离首触位置和同一接触体联锁。接触权限按工位能力、动作和指垫收窄，不可放宽普通动作或指杆、手掌的碰撞策略。真实设备仍需可校准的触觉、力限、权限及独立保护。
- 回归：`tests/test_task_finish.py`、`tests/test_stations.py`、`tests/test_task_state.py`、`tests/test_contact_tasks.py`、`tests/test_guarded_motion.py`（未登记布局）、`tests/test_agent_batch_live.py`（双方案选择与实动）。独占测量用 `python -m tests.benchmark_tasks --images .tmp/task-views`，跑同一隔离服务上的四个新任务，每个 9 个 2 秒窗口；推按负载测试使用固定测试夹具，图像选点按键由独立 CLI 测试验证。

## 环境、证据与录制边界

- 房间材质与远景在 `sim/interiors.py`，仅作视觉背景。新工位在 `shared/objects.py`、`sim/furnishings.py` 配置工作件和实体家具；`sim/objectives.py` 根据支撑、方向与静置更新面板，不向 Agent 供位姿或选动作。加入场景不应要求改动 Skill。基于具体布局的动作和测评答案只放 `tests/`。
- 仿真接触权限由可信资产声明，见 `sim/safety.py::Surface`。MJCF `body.user[0]`：0 或缺省是障碍，1 仅指垫接触，2 允许双指夹持的自由物体，3 仅允许落在桌上的自由支撑体，4 指垫接触且允许落在桌面。5 仅兼容原有手动点动，程序仍限制到指垫；新物体用 2。权限按该刚体生效，不传给子节点。不在 UI 目录中查找物品决定可夹性，也不从 `freejoint`、颜色、名称或前缀推断。未知值、机器人或世界节点授权、非自由体的移动权限会拒绝加载。权限只限制驱动碰撞与同物联锁，不替代 RGB-D 预检或实测双侧夹持。
- `analyze-region` 以已观测表面为输入；可选几何建议由 `sim/surface_grasps.py` 产生。指垫证据按独立空间格计数，重复射线不能当作多点支持。`payload.mode=static` 不是已验证的负载净空；`reason` 和 `pad_cells` 指出缺口。不要为了让预检通过而移除未归属点、用真值补齐或自动套用改案。
- 低处环绕判定不固定世界系扇区起点。闭合轴须近水平、下部不超出接触轮廓，两侧从指垫中心到底部须有独立横向测量。若仅一面因掠视使相邻原生像素跨过 4 mm 分层，该面须有同一机位至少三条完整、分离、无遮挡的像素带贯穿全高，逐对间距 ≤6 mm、距接触平面 ≤0.25 mm，另查两路反证。近桌面低于点云过滤高度的正深度只作末端佐证，不加入负载。双侧稀疏、缺行、交错遮挡、外伸等仍保留作障碍，不填洞。见 `tests/test_lower_profile.py`。
- 跨段配准先确认固定锚点与新帧主表面双向重叠。掠视时相邻像素可能相隔超过 4 mm；`sim/depth_evidence.py` 只检查同帧独立的邻接像素、连续切平面与另一视角反证。`sim/payload.py` 要求原锚点的独立二维支持；较大片还需已测机器人遮挡。只归属实际采到的整片点，不增加注册半径，不用新归属证明其他点，不生成平面填洞。缺证据时仍作静态障碍。镜像、重放、深度阶跃及匿名物段间复核见 `tests/test_optical_fringe.py`。
- 首抓双视角还保留世界系的保守首回波表（4×4 像素加一圈，取最小值向下取整；两路共 75 KiB）。仅用于检验「此处原来没有、现在有」的变化，不能证明路径净空。离散小片须在原锚点 4 mm 范围内，有二维支持和同期独立邻像素；被指爪分开的大片仍须遮挡桥和双向重合，非紧贴边缘另查新旧射线。未知、撞上机器人掩码、反证或重放不得提供新票。换手不平移旧相机，松开即丢弃。门禁见 `tests/test_temporal_support.py`。
- 掠视时常见沿像素方向连续、跨列间隔却大于 4 mm 的薄片。对仍未配准的候选，只有每条当前回波都距原锚点 ≤4 mm、旧帧确认原处为空、且同一实拍视角可复核整片时，才尝试二次验证。至少 6 个独立像素拟合切面；两个非共线方向各自最多跨两条 ≤6 mm 的实测边，终点只能来自主表面或已证实的遮挡桥。对照固定锚点局部切面，核实法向及沿射线的误差。不在未测区域补点，不将新配准结果递归扩张；缺口、不同平面、机器人回波或其他相机反证仍作障碍。各项阈值仅验证于仿真 RGB-D。见 `tests/test_oblique_registration.py`。
- 单臂已有夹持锚点时，下一段规划在**同一时刻**读取持物腕的深度和双臂掩码，补固定双视角被手指挡住的部分；不移动、不替换观测令牌、不读取物体真值。只增加负载配准邻域内实测点，不覆盖原始点；机位须与当前关节一致，未配准点继续防撞。无唯一持物臂时不指定哪只腕相机，由固定双视角复核；双指与同物联锁不变。见 `tests/test_hold_view.py`。
- `sim/perception.py::calibrated_depth` 在规划入口要求配准后的米制浮点深度、同尺寸机械臂投影、无错切内参和右手外参。镜像由负 fx 表达；不要直接传设备的整数深度。0、负数及非有限值均为未知，不能投成光心或用来证明净空。程序提交和主动观察出发前均复核整张头、侧图；结构或传感器故障报 `SENSOR_ERROR`，连续区域变化报 `STALE_FRAME`。门禁见 `tests/test_rgbd_contract.py`。
- 固定相机掠射时，粗分割中一个孤立像素可能与连续表面相距多格。`sim/facet_evidence.py` 只为分析复核：原像素确实存在且孤立，另一机位有 3×3 实测面片，沿同一连续面还能核实至少三个不共线的原支撑点。重复、断面、相邻障碍、深度反证或任一不合格都不合并。复核不改动路径与夹姿碰撞使用的点云，不证明可抓。见 `tests/test_sparse_facet.py`。
- `backend/recordings.py` 订阅现有 JPEG 和实测反馈，`backend/replay_data.py` 只处理已发生的观测、测量、预检、提交和回执。`sim/control_trace.py` 从已编译控制量抽样做 FK。初抓仅在刚完成几何归属时按原始变换还原已测点，各独立前缀最多 3000 个、同批不超过 12000 个；不跟随规划路线移动，重复或共享前缀共用同一份。`pickup_view` 绑定首个候选、动作、机械臂和 TCP，避免同毫秒同点数错配。续段仅在持物配准实际发生时另存不超过 12000 个新回波，不用历史锚点或规划姿态代替采样。可用 `tests/test_tracked_requirement.py` 隔离实录配合 `python -m tests.check_replay --offline --fixture <目录>` 校验。记录不产生运动许可。回放只发 GET，未成功封口或缺测时不要将缺失项显示成成功。录像文件按服务日志所在盘存放，独立于 Episode 生命周期。
- `sim/stream_scene.py` 仅在专用渲染模型上剔除不可见几何，保留可能投进画面的阴影；不得修改实时模型的显示组、观察标定或深度掩码。改动后验 `tests/test_stream_scene.py`。独占测 `python -m tests.benchmark_worksites`，区分每路每 2 秒的接收速率、录像丢弃数和任务稳定评分。测试夹具检验可执行性，不表示多模态模型独立解题成功率。
- `tests/test_rua_boundary.py` 防止控制路径读取任务目录和遗留策略；`tests/test_unseen_rua.py` 用匿名、旋转、局部缺失的几何测感知；`tests/test_kitchen_skill.py` 走隔离 HTTP/CLI 看图选点。浏览器门禁使用 `python -m tests.check_panel` 与 `python -m tests.check_replay`，不连接用户实例。
- `python -m tests.benchmark_unseen --trials 16 --seed 80947 --report .tmp/unseen.json`：隔离的随机尺寸、质量、角度、位置验收，报告不覆盖已有文件。调用方只看标定深度，在测试范围内找平坦顶面；比较固定视角和独立指定方向的一次腕拍，不按前者的结果改案。只有定向预检通过才提起并用新帧复核；拒绝、低证据不重试。评分器单独量真实抬升、归位偏差和静置速度。结果是分阶段统计，不是外部模型或任意形状的成功率。用同一随机种子、相同数量和另一个报告文件加 `--ordered-pair`，可配对比较调用方指定中心或两个观察方向（均从本轮实测顶面轴计算）。双角报告以标定光心和计划焦点复算实拍角。选臂、候选动作和顺序不根据对照的成败调整，选角策略只存在于试验调用方。

## 会话约定

开始开发或项目查阅前读取根目录的 `PROGRESS.md`（如存在）；完成实质里程碑后更新现有进度文件；只读任务仅查阅。每个阶段结束时由主代理核对验证结果，保持进度文件不超过 150 行。
