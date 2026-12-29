# 项目进度
## 当前阶段
- 回放可对比同点不同角度：显式 RPY/开度、程序动作与实时采样分层显示，不猜缺失方向或开度。67 组姿态与 SciPy 数值对照、断网和 HTTP 各 8 尺寸通过。真实隔离只读评估 3 案 1 通过 2 拒绝，16 个文件校验后放入本地录像 `bfd8e20d…`（`.tmp/{pose01-*,eval-angles04}.log`）。
- `python -m scripts.export_replay <录像目录>` 断网逐帧合成 1280×720 AVI，支持按秒截取，限额且不覆盖。Windows 改用同卷拒覆盖重命名，含并发同名、坏帧等 10 通过，Mock 面板 21 尺寸、断网和 HTTP 回放各 8 尺寸通过。`logs/exports` 三段 12 fps 实录逐帧解码和索引检查 252+402+478=1,132 帧；不进 Git（`.tmp/movie-{unit02,panel-mock,frame03-*}.log`）。
- 回放「耗时」显示请求时间条、规划计时与步间隔，跳转最长记录；并发取并集，未完结或丢记录不推断空档。1,024 组重叠区间对照通过，断网/隔离 HTTP Edge 各 8 尺寸、缺记录与跳转通过（`.tmp/timing02-{offline,http}.log`）。预检优化前的三案实录共 20.919 s，请求间隙合计 147 ms，最长步间隔 704.76 ms 含释放后复核，不能归因于模型思考。
- 修复近拍和冷启动问题后完整 pytest **652 通过**，1407.13 s（`.tmp/full02.log`）。回放采样空档超过 250 ms 时同步清除实测标记、夹持高亮、当前步骤和曲线读数，数据恢复再显示。Edge 以断网及隔离 HTTP 验证 8 尺寸、等于/超过界限的缺测样本与断线绘制（`.tmp/gap01-{offline,http}.log`）。
- 空中接手复现：重复一条射线 20 次把无证据的停止半宽从 0 变为 14 mm，重复离群点把 14 变为 25 mm。现在接收 TCP 两侧独立计格并估算光学界限；不足则检查完整行程，保留原始碰撞点，不指定夹紧宽度或交接顺序。镜像反例修前 2 失败、修后含真实接触交接和分段等 51 通过（`.tmp/receiver-{before,after}.log`）。
- 通用 FK 预检：有向盒按长轴分段包围，只剔除确定空集；原始点、0.5 mm 余量、报告顺序不变。与旧版同帧交错各 4 次，三案/厨房/层架评估完全相同，中位 2704→1630、1148→1067、1454→1188 ms。几何等 39 通过；修正新增测试的 SciPy 角数组维度后，随机盒、边角与负载坐标对照 3 通过（`.tmp/guard-{ab02,regression01,regression02}.log`）。
- 上轮 `test_sequence_estop` 在 5 秒轮询期内尚无技能阶段；隔离 Episode 显示首段前约 5 秒不在技能计时内。GL 资源改在服务就绪前同线程建好，不提前曝光。独立样本首 `look` HTTP 1461→419 ms、首序列到 10% 3.78→2.72 s、急停 8.3 ms（启动本身变长）。API、GL 初始化/失败清理、原两项急停等 34 通过（`.tmp/cold-phase0{1,2}.log`、`.tmp/warm01.log`）。
- 首轮全量 641/643。复现 15 条有效射线被合成 4 格误报 `NO_GRASP`。仅光学可见性允许单张标定图的二维实测小片按像素足迹独立复核，不拼重复点、不降低估宽、碰撞或负载门禁。原遮挡用例不变，含镜像和空洞反例 36 通过（`.tmp/mask-{before,after}.log`）。另一次冷启动序列急停测试未进入动作阶段，独立调查。
- 候选和实动可投到本次头/侧原图，区分航点、已编译曲线、实测 TCP 与碰撞坐标，支持保存 PNG。断网与 HTTP 两种回放均验证负焦距反投影、两路实际拦截像素、缺测断线、图层、导出与 8 尺寸（`.tmp/projection02-{offline,http}.log`）。
- 直接双击 `frontend/replay.html`，手选一条或多条封口录像，按 AVI 索引读取单帧，无需仿真和上传。断网 Edge 8 尺寸、目录切换、坏索引隔离、原图/点云/曲线/AVI 通过，页面只读本地；HTTP 同案 8 尺寸、仅 72 GET 通过（`.tmp/offline01.log`、`.tmp/source-http01.log`）。
- 文档列出全部 14 场景、录制入口、实拍图与门禁，去掉高级技能中过期的旧序列引用。11 份文档 85 个相对链接、双入口一致性和两张实拍图校验通过。三案对照、分层补货和抽屉实录 74 个文件 SHA-256 一致，放在本地 `logs/recordings`，不提交录像。
- 独占 Intel UHD：六工位 14 段均验收、回位，四路 640×480 × 105 个完整 2 秒窗口最低 **11 Hz**，工位单路均值 13.07–14.10 Hz；实录 10,843 帧，未丢弃，峰值 472.9 MiB，服务 C 盘写审计通过（`.tmp/bench-{work03.log,report03.json}`）。12 次拾取中 6 次 tracked、6 次 static，其余 2 段是接触；固定调用方夹具，不代表外部模型、重负载或 MX350 结果。
- `payload.reason/pad_cells` 在预检、CLI 摘要和回放区分缺边、碎片、环绕等证据不足，不让 Agent 把静态回退当作负载已通过。纠正分段测试传入的对臂掩码参数。相关 71 通过；新增实录断言复核双侧格数 27/235，隔离 Edge 回放 8 尺寸 77 GET、真实面板急停与点动通过（`.tmp/spatial-facts01.log`、`.tmp/{replay-final,panel-real-final}.log`）。
- 回放机械臂反馈新增夹爪、XYZ、RPY、两侧指垫力 9 种时序曲线，可拖动联动录像和点云。采样缺口与欧拉角跨界断开绘制。隔离 Edge 真实录像 8 尺寸、键盘、切指标与阶段跳转通过，74 个请求均只读 GET（`.tmp/replay-signals01.log`）。
- MJPEG 使用私有可见性模型和可复用 `MjData`，仅拷贝实时姿态；按相机视锥剔除不会投影到画面或投影阴影的几何。8 场景 × 3 姿态 × 4 路与原图逐像素相等，原模型与深度不变（`.tmp/client-and-stream02.log`）。六工位开启录像后平均每路已超过 12 Hz，但并行开发时仍有 2 秒窗口低于 10，未按平均值签收（`.tmp/bench-work02.log`）。
- 技能端拒绝旧推按动作（要求显式受限接触）和含物体的未来预演，原始 HTTP 仍可作兼容/仿真诊断；图像选点测试改走真实 `move_guarded`。入口、接触、运行时、预拍等 210 通过，修正对 HTTP 原始回执误读客户端字段的 1 个断言后，含补测、相机共 118 通过（`.tmp/client-boundary01.log`、`.tmp/client-and-stream02.log`）。
- 自动预拍要求每个分句都像直接操作，否定、急停、解释、引用、代码及非操作会话优先排除，不解析目标或输出动作。两个入口仅用 Mock，新增 68 项通过（含 50 条反例，原误触 42→0）；原有直接提示和未知物件过滤通过（`.tmp/client-and-stream02.log`）。模糊自然语言仍可能漏判，预拍不构成运动授权。
- 陌生几何体盲测复现：同一像素复制 4 次会让缺一侧的候选从无到有。现在以 TCP 局部独立体素和支撑跨度核实夹姿、可见样本和双侧锚点；碰撞仍检查原始点。固定种子、旋转/镜像、遮挡、扰动、指垫反例和实际工位分段 **49 通过**（`.tmp/independent-return01.log`）。
- 删除技能侧交接角色推断、待机拼接和后端固定撤离搜索。仅验证调用方原案并报告碰撞证据；旧修复选项本地/HTTP 均拒绝，不影响实测同物联锁。原第 13 步仍正确拒绝；测试调用方另提交样条才通过并执行，坏后缀仍拒绝。几何、物理对照、SDK/CLI 与回放 **85 通过**（`.tmp/explicit-routes01.log`）。
- 通用入口下线 `plan-grasp`、无帧 `sequence`；旧动作只在对应旧 HTTP 调用时才加载，默认建控制器不加载选物策略。兼容与入口首轮 55 通过、1 项新增门禁缺事件循环，修正测试后入口及架构 33 通过（`.tmp/legacy-split0{1,2}.log`）。
- 监控新增独立录制/停止和新页只读回放：四路同步、按事件或实测阶段跳转、原图选点、点云聚焦旋转、候选失败点/实际提交、夹持反馈和下载。面板 21 种尺寸与 ESC 通过（`.tmp/panel-capture03.log`）；隔离 Edge 用真实 23.56 s / 7 帧点云记录，8 尺寸、PNG 标注、AVI/PLY、路径切换均通过，只发 GET（`.tmp/replay-ui02.log`）。
- 独立轨迹→闭爪会遮住原先可见的一侧。现在仅保留上次成功接近末端附近的短期双视角表面，按实测开度和关节重建锚点；下一段必须用新深度重配准，跨段核验双侧力。掠视细条需遮挡投影、前帧支持与相邻像素连续性；不放宽碰撞距离。原 CLI 闭环、三段停留、低位开爪真碰撞、深度冲突等 **28 通过**（`.tmp/direct04.log`，前轮含串行动作 36 通过）。
- 工坊新增搭桥、异向嵌装，共 14 个场景；评分验证实际支撑、释放、长轴方向和稳定，错向、仅搭边、撤掉一端、受扰回退均有反例。六套扩展工位的固定验收动作仅在 `tests/worksite_trials.py`，不进运行时或 Skill。工位、只读状态、隔离厨房 CLI 和架构边界 **24 通过**（`.tmp/workshop01.log`）。
- 录像复盘：同帧 PNG、ROI/双视角/腕部点云及 PLY、候选与实际提交关联、已编译段的稀疏 FK、实测 TCP/双侧力分别记录；不重新渲染或推算拒绝段。隔离真实 HTTP 三案（拒一、通过二、提交 #1）入盒归位、近拍和弧线、断线/急停/限额等 **24 通过**（`.tmp/trace04.log`）。复现 0.4 s 初始物体尚在滑动，测试等静置后拍照，不改过期帧保护。
- 场景面板：按环境分组，保留经典快捷循环，支持组合任务逐项进度、回退和断线清空。隔离 Edge 模拟端 21 种宽高、原 28 个按钮、鼠标和 ESC 中断均通过（`.tmp/group-ui02.log`）。
- `75dcfe3` / `dedfe76` 后：固定点动脚本仅在 `tests/`；通用夹姿建议仅在局部表面采样，不拟合特定部件或调用旧 HTTP 选物逻辑。机器人标定引用不加载场景目录。增加架构门禁及平移、环形和非环形点云回归；含旧 API、实测点动、e2e 等 **63 通过**（`.tmp/generic02.log`）。
- `6de22b7` 同源录像已存。预拍只识别明确的操作语句和安全排除项，去掉具体物品词表，未匹配交 Agent；预览、执行、逐候选简报保留 `payload.mode/samples`，不代选；补充首次获准近拍和净空证据边界。预拍、入口和隔离双案 **34 通过**（`.tmp/input-neutral01.log`）。
### 2026-12-29 · 任务录制与通用 RUA
- `9a7c914` 隔离 CLI 验收已存。录像旁路同源四路 JPEG、实测 TCP、夹爪和请求时钟，不触发拍照或控制。断开浏览器、急停、停止/关机封口、写盘异常、限额、随机按帧读取等 **31 通过**（`.tmp/recording02.log`），附 Windows 原生 AVI 读取器独立抽查。
- `f75f857` 后复核：`tests/test_kitchen_skill.py` 只在隔离测试用图色选区和同帧并发 ROI，自行算夹点与第二段目标，真实 HTTP/CLI 两次预检、执行和新帧验收通过（同上）。测试替身不进 Skill/规划器，不等同外部 Agent 自主决策。
- 餐边柜：被动滑轨实拉—装入—实推回、悬檐下层与高层分放；把手授权来自 MJCF 接触面标记，不按名字选择动作。空屉、开缝、撞檐反例及腕部双视角横移入格通过；工位、接触、隔离 CLI 等 **33 通过**（`.tmp/work-pantry02.log`）。
- `6a1b496` 厨房组合任务已保存。持物修复：以双指反馈和可核实的 TCP 局部表面分辨 `PAYLOAD_UNVERIFIED`、`GRASP_LOST`、实际障碍；双视角配准考虑夹爪遮挡，宽水平面留作静态支撑。隔离复现倒杯夹柄后重拍，旧低位开爪仍被盒沿拦截；调用方在同帧改高释放后真实入盒、回 Home。含交接与独立轨迹 **36 通过**（`.tmp/held-fix-main01.log`）。
### 2026-12-29 · 多环境与组合任务
- `72b9288`：三套厨房、餐边柜和工坊室内外观，13 张脚本生成的贴图约 438 KiB；8 项物理、视野、渲染检查通过。各环境装饰不参与接触，任务区家具使用独立实体碰撞几何。
- 厨房摆盘、茶罐合盖：独立自由物体和机架、易失效的支撑与稳定评分、4 项模型缓存。独立测试夹具走分段 RGB-D 预检、真实 PD、松手复核与逐臂回位；含挡架、盖子移位反例，相关测试 **32 通过**（`.tmp/worksite-kitchen03.log`）。不代表外部模型决策。
- `ecc9cec` 修复同帧并发。只读 CLI 与预拍区分未连上（CONNECT_TIMEOUT/CONNECT_FAILED）和已连接后超时或响应异常；本机连接最多等 2 s，`look` 渲染保留 8 s，不自动重发。CLI、SDK、预拍和回执回归 **135 通过**（`.tmp/read-connection01.log`）。
### 2026-12-29 · RUA 同帧并发与只读诊断
- 现场 `63dfb433…` 只存 BUSY，无法追溯当时占用者。复现旧单感知槽会拒绝重叠测量；现同帧支持 8 个只读请求、2 个计算槽，按相机复用冻结深度，实时复核不走缓存。急停取消整批，令牌失效丢结果；照片/复位仍互斥。失败回执有执行标志和阶段，忙时指出占用来源，不重发。
- 隔离 HTTP、并发/断线/急停、CLI、API、投影 60 通过（`.tmp/read-gate01.log`），追加旧服务 BUSY 回执后 CLI 42 通过（`.tmp/read-cli02.log`）。未动用户服务，后端需重启加载。
### 2026-12-29 · Agent 自选阶段，按实测状态续接
- `0c24a5d`：仅离线诊断在恢复状态后重算接触力，不推进物理时间，修正缓存前缀后误判失夹。原 `295a9333…` 在本地要求交出臂同段重抓；现允许本段从持物、接手或条件松爪开始，不要求先写完后续路径。各段独立验证，拒绝不运行前缀或撤销上段。
- `sim/payload.py`、`sim/kinematics.py`：保留夹持开度基准及 TCP 局部 RGB-D 表面，新帧核对双向重叠与连通性；未匹配点仍有碰撞保护，接手换系、失夹失效。`receive_from` 指定同物接手，`release_to` 条件松开；开爪前再次确认同物，双持不允许拖动。无任务图、物体真值或固定左右顺序。
- `rua.segment`、Skill 双入口和参考文档：Agent 定臂序、段末与下一段；中段保持，成功后 `look` 重拍并核对 `grip_state`，只从新帧继续。隔离 GSO 杯五段（含抓稳后重拍、跨段接手和条件松开）、实时 HTTP 积木三段均入盒，预检拒绝仅阻断本段。相关回归 **148 通过**（`.tmp/segment-gate03.log`），技能双副本校验、101 个本地链接通过。未动用户服务或验证外部模型自主决策，服务需重启后加载。
- 验证记录：全量首轮 473/474（`.tmp/segment-full01.log`，1286.84 s），唯一失败是旧进程的离线接触力恢复，已在修复后的 148 项回归中通过。独立轨迹入口同样拦截双持拖动，最后分段与 RUA 复测 **10 通过**（`.tmp/segment-direct.log`）。当前收集 475 项，含新增的角色诊断测试；结果为分批覆盖，未重跑第二轮全量。
### 2026-12-28 · Agent 自主规划与单案纠错
- `8341bd3`：预检摘要保留净空点、IK 残差和触限关节。Skill 与入口不再规定多案、待机顺序、进场方向或固定预抓高度；仅授权内离线改案，整案通过后一次提交，实动失败即停。隔离 GSO 黄罐旋转 90° 测试中，第 6 项跨臂碰撞，调用方同帧新增空臂配合后单案通过，两轮预检均未实动。9 个相关测试文件 **128 通过**（140.44 s），入口与避让复测 4 通过，技能双副本校验、95 个链接及 7 段示例语法通过。未动用户服务，未实测外部模型决策。
### 2026-12-28 · RGB-D 负载与静态障碍分离
- `c980149`：原四案第 7 步被旧杯沿拦截。仅分离双侧证据充分的 RGB-D 连通表面，逐点检查负载、桌面、环境与两臂；交接换系，歧义保留静态点。最终松爪后重新采集双视角深度，按原轨迹复查撤离，不改案、不重发。隔离近拍 4/4 案可行，首案接触仿真顺时针约 90°、轴偏移 <2 mm 并回 Home。全量 **461 通过，780.18 s**（`.tmp/payload-full01.log`）；隔离 HTTP 比较+旋转，复查 356 ms，四路 640×480 最低 13.5 Hz、峰值 515 MiB、服务 C 盘写入审计通过（`.tmp/payload-bench01.log`）。未动用户服务，需重启后端加载；未验证指定独显或真机。
### 2026-12-28 · 任务回程与逐臂实测验收
- `239b028`：`execute_program` 结束重采关节，逐臂检查标称 TCP（≤3 mm、≤2°），仅 `arm_finish[arm].status=home_verified` 可报归位。接触脱离、局部回退、上退、待机分开；反馈缺失或超差即停，不补发。CLI/SDK 完整抓放、交接和 `move_guarded` 默认整案预检并回 Home；留位须明确请求或连续操作理由。持物、纯移动不追加，原始 HTTP 省略仍保持末位。
- 隔离服务复测右臂推盘：沿原路退 52 mm 后同案 `return_home`，入圈成功，Home 实测误差 0.0002 mm / 0.0000°，左臂未动。全量 **455 通过，864.36 s**（`.tmp/home-full01.log`），三组 GSO 四路 640×480 最低 11.2 Hz；91 个文档链接、技能副本通过。未动用户服务，需重启后端加载终态反馈。
- 2026-12-28 · 组会插图（源码 `6aedd7f`）：图 1A 整体架构 [PNG](docs/group_meeting/fig1a_piperx_rua_overview.png) / [PPTX](docs/group_meeting/fig1a_piperx_rua_overview.pptx)，图 1B 规划与双闭环 [PNG](docs/group_meeting/fig1b_piperx_rua_pipeline_and_loops.png) / [PPTX](docs/group_meeting/fig1b_piperx_rua_pipeline_and_loops.pptx)。4K RenderAudit、回渲及 33+35 个文本框编辑回读通过，每页含 4 层 SVG 和讲稿。保留 V3 方法版 [PNG](docs/group_meeting/fig1_piperx_rua_architecture_v3.png) / [PPTX](docs/group_meeting/fig1_piperx_rua_architecture_v3.pptx)（51 个文本框）、V2 工程版 [PNG](docs/group_meeting/fig1_piperx_rua_architecture_v2.png) / [PPTX](docs/group_meeting/fig1_piperx_rua_architecture_v2.pptx)（82 个文本框）与 V1 概览版 [PNG](docs/group_meeting/fig1_piperx_rua_architecture.png) / [PPTX](docs/group_meeting/fig1_piperx_rua_architecture.pptx)（51 个文本框）。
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
- `b44ffc2`、`552cc7e`、`6111d66`、`896821b`：历史 PD 比较、前缀缓存与可选交接撤离诊断。新程序由 Agent 决策，默认几何预检，物理诊断不授权执行。
- `analyze-region` 默认固定视图；授权后可单次腕部近拍并更换帧令牌。`05eda29` 区分空选区、点不足和传感故障。`6a73c08` 旧单件抓取取消把手倾角和窄夹加分。
- 轨迹 `e97d80a`、`00d318e`、`6972281`：仅过冲轴切换 PCHIP，中点 IK 最多细化 3 次；前后向速度包络和本地共同时间平滑，500 Hz 指令差分复核（3/24/1200 rad/s、rad/s²、rad/s³），不使用云端 Ruckig。合成瓶颈 7.809→3.388 s。全量 256 通过（`.tmp/path-all01.log`），急停 16.05 ms，另测抬高 340 mm 第 4 轴原过冲 0.011503° 现已到位（`.tmp/path-p304.log`）。`.tmp/path-stream01.log`：隔离 GSO 单臂抓杯把入盒 8.55 s，四路 640×480 HTTP 各均值 14.10–14.20 Hz，最低窗口 14 Hz；未单独验证 MX350、未重启现场服务。`6400123` 每功能验证后独立提交；`9e11e45`、`62f8694` 批量评估与授权近拍。
- `7955965`、`52bb2c2`：逐动作 `arm`，串行 PD 预演，显式 `receive_from`、持续监测原物接触。持物旋转不再将段初冻结负载误作障碍，同臂与已夹负载强制动态预演及实动检查。隔离 CLI 积木交接、杯把斜夹后转水平通过。
- `a282c5b`、`24d81df`、`752ae2b`、`582a195`：区分预检和实动，报告阶段、臂、航点、部件，CLI 兼容 PowerShell 5.1 数字字符串。离线改案合计最多三轮、实动不重发，回执和技能同步等 47 项通过（`.tmp/rua-adapter05.log`）。
- 12/24–25 历史验收（详见 `30fc51c:PROGRESS.md`）：程序/像素选区、双指反馈、局部融合、可选腕拍。测量按完整区域统计，仅返回的点云限 4096 点；标定深度与机器人投影相差 ≤0.5 mm 的像素可按当前臂剔除。无不可见空间保证。
- `5bd8123`：技能入口精简与按需参考；亮度、局部视点与视觉确认曾跑 179 项。早期快捷抓放仅留 HTTP 兼容，Agent 改为分段自选姿态，见本页最新记录。
## 2026-12-24 · Git 基线与 RUA 通用抓放
- Git 基线 `9b320c0`，虚拟环境、日志和缓存不入库。D 盘 Python 3.13、MuJoCo、Mink + DAQP，`run_sim.ps1` 默认 MuJoCo，Mock 仅用于 UI 测试。
- `sim/frame_guard.py` 以 RGB-D 配准，旧名称规则仅在 `sim/legacy_targets.py`。历史 `tests.rua_trials --trials 200 --seed 1217` 用图像选点替代 VLM，方块/圆柱物理入盒 200/200，视觉确认 196/200，不代表新场景成功率。
- `assets/piper_x/PROVENANCE.json`：官方 `agx_arm_urdf` 提交 `680fa925cd00db7e2628563d2edc5540963045de`，MIT，URDF + 夹爪 Xacro、11 个 STL。`sim/scene_builder.py` 从原始表面提取并简化网格，保留包围尺寸，单臂 9020 个三角面。`sim/workcell.py` 生成浅木纹/牛皮纸 PNG、室内背景、无碰撞支架、哑光黑灰机械臂和三点光，主灯投影。GSO 资产与重建命令见 `assets/objects/README.md`。
- `sim/export_views.py` 已导出 `docs/cameras/*.jpg`（4×640×480）、`assets/piper_x/preview.jpg`；面板实测图 `docs/panel.png`。检查两个初始场景，蓝标左、绿标右，工作区、积木和盒子可见，腕部对准夹爪，未见黑屏、支架挡镜或明显穿模。`tests/test_cameras.py` 对比阴影开关、GL 投影与 JPEG 实际像素，并验证腕部挂载与主侧机位。
- 经典场景上轮 `python -m tests.benchmark --large`：Intel UHD 四路 640×480 同时推流，10 s 内完成 52 次空载 80/40 mm 往返请求。头部均值 12.9 Hz，其余各 12.8 Hz；所有 2 s 窗口最低 12.5 Hz。HTTP 均值 193.1 ms、最大 206.9 ms，峰值 238.7 MiB。进程 CPU 无订阅空闲 8.6%、推流并运动 63.9%（单逻辑核为 100%）。测试服务 Python 写入 C 盘 0 次，不涵盖系统或驱动。
- `node --check frontend/panel.js`、`python -m frontend.check_ui` 通过：Mock 28 个按钮、四场景循环/物品名称、急停与四路刷新。`python -m tests.check_panel` 真实 MuJoCo + 无头 Edge 通过：经典和三物品场景分别检查 14 个视口，J4 拒绝后反向往返 50 步；单臂 3.39 s、双臂 10.01 s、礼盒交接 29 步 8.51 s。修正测试将旧 POST 位姿与轮询后 SVG 比较的竞态，按同一帧 TCP 复算投影，方向容差仍为 2e-6。
## 2026-12-24 · 指令预拍与开发/操作分流
- `AGENTS.md`、`.agents/skills/piperx-rua/SKILL.md`、`skills/piperx-rua/`：项目技能通过 quick_validate；仅操作跳过开发资料，复用本轮预拍，无预拍先 `look`；高级用法见 `advanced.md`。`.codex/hooks.json` → `prefetch.py` 本地筛选短指令，只读拍照并返回路径与 ID，不执行动作、传递提示文本或解锁。需用户在 Settings → Hooks 或 CLI `/hooks` 审阅信任。`run_rua.ps1` + `launch.py` 另提供 CLI 先附图 low / 开发 high 启动参数；未修改桌面推理配置。
- `backend/app.py`、`sim/mujoco_backend.py`、`sim/perception.py`、`contracts/api_contract.md`、`README.md`：`GET /api/look` 合并忙碌/急停检查和同步头侧图 + 头部网格，共用最近帧，旧四路 `observe` 兼容。`tests/test_fast_rua.py`：脚本子进程、真实 CLI 抓放、旧帧、急停和互斥通过，启动器验证参数，不启动外部模型。未重启用户服务或验证桌面自动触发、模型实际首图耗时。
- `.tmp/ruafast-bench.log`：独立服务预热后各 7 次 HTTP 中位数，GSO `observe` 221.30 → `look` 99.94 ms，3227 → 619 字节；经典 182.83 → 74.82 ms。四路同时推流，每秒一次预拍，含 Python 启动 10 次脚本中位数分别 446.7 / 482.7 ms，5×2 s 最低 13.0 / 13.5 Hz。服务 Python C 盘写入审计通过，未单独验证 MX350。
- 低盒历史：局部可见平面估高，再融合头/侧深度分离物品，仍保留障碍；不保证贴墙、堆叠和遮挡。早期抓放及并行 JPEG 验收见 `30fc51c:PROGRESS.md`。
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
