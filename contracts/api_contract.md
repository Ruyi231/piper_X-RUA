# Piper X v1 — Phase 0 锁定

以 `shared/schemas.py` 为字段定义。单进程 FastAPI 托管 `frontend/index.html` 和同目录静态资源，浏览器走同源 `/api`。无鉴权，仅限 127.0.0.1；非真机安全控制器。
- 程序 `close` 默认按接触反馈夹持，不需要指定宽度。`expected_width_mm` 仅提示预张开和净空，不作为闭合目标、隐含下限或搬运基准。可选 `min_opening_mm` 是显式保护下限；两者均为 2–98 mm，同时给出时下限不得高于估宽。接手和交出臂松爪前均需独立同物确认。模拟器的接触体联锁不代表硬件具备该传感器。
- 启动时 `PIPERX_RUNTIME=sim`（默认）或 `shadow`（只读，用当前驱动采集，尚无真机接入）。`state` 和 `look` 带 `runtime`、`motion_enabled`；影子模式允许传感、只读几何分析、预检、急停和日志，拒绝运动、复位、授权近拍，不能通过 `/mode` 切换。`real` 未完成驱动与硬件保护，拒绝启动。

## 坐标与边界

桌面中央为原点，正面观察者面向桌面深处：+X 向前（深处），+Y 向左，+Z 向上，右手系。头部机位从后向前，水平镜像输出以保持左臂在左；台面机位从左前方低角度观察。浮层以当前选中臂末端为投影参考点。世界轴外旋、RPY 为 XYZ 外禀角。API 使用 mm、deg，仿真内部 m、rad。步进绝对值限平移 100、旋转 15，超出单步上限拒绝。工作空间 X ±320、Y ±400、Z 11–420 mm，两臂共用，指部最低点须距桌面 ≥1 mm，TCP 间距 ≥40 mm，同臂近邻和两指闭合接触除外，非近邻自撞和跨臂几何碰撞仍逐物理步拦截。夹爪总开度 0–100 mm。

## HTTP

JSON 请求，非法字段/类型 422。GET `/api/state` → State：`online,control_mode,estop,busy,fps,last_step_ms,command_age_s,scene,left,right,trajectory,last_action,object_mm,objects,in_box,task_success,task_progress,task_checks,camera_views`。左右臂均为 `{xyz_mm:[x,y,z],rpy_deg:[roll,pitch,yaw],jaw_mm}`；命令年龄单位秒，未操作为 null。在入盒类场景，`objects` 按场景定义顺序返回可抓取物品数组，每项为 `{id,name,xyz_mm,in_box,released_in_box}`，对应稳定标识、中文名称、实时质心、质心在活动盒内、落在盒底且只与盒体接触。`object_mm` 兼容旧客户端，始终指第一件物体的质心。顶层 `in_box`、`task_success` 分别表示任一物品在盒内、任一物品已释放入盒；语义分拣需根据指定物体的 `id` 核对 `released_in_box`，不能仅凭顶层标志判断选对。last_action 为 `{ok,code,message,pos_err_mm,rot_err_deg,limit_joints}`。

GET `/api/scenes` → `{场景ID:{title,kind,goal}}`，基础场景 `kind` 为 `place/push/slide/press`。仅描述任务，不提供坐标或运动权限。`state.task_progress` 取值 0–1。`place` 按释放入盒返回 0/1；其他场景 `objects` 是机构、圆盘或独立工作件，`object_mm=null`，入盒字段为 false，`task_success` 按下述规则判定。任务分数和物体真值仅供仿真面板与日志，RUA `state` 不返回这些字段。

扩展工位另有 `environment`，`state.task_checks` 是面板用的「验收项→布尔值」（普通场景为空），不属于 Agent 观测。扩展工位不使用旧版 `in_box`；`task_progress` 为当前满足的项目占比，所有项目同时满足才成功，可随物体移动回退。静置判定要求指定支撑接触、松爪、位置与直立姿态正确、速度收敛至少 180 ms。

- `kitchen_breakfast`（arrange）：马克杯在杯垫、礼盒在白盘。
- `kitchen_canister`（stack）：茶罐在隔热垫，木盖在罐体上对中。
- `pantry_drawer`（stow）：被动导轨拉开、食品盒在抽屉底停稳、带物合拢。曾打开为历史事件，其余按当前状态验收；空屉往返不通过。仅把手允许指垫接触，机构不是自由负载。
- `pantry_shelf`（shelve）：瓶直立于上层垫、盒平放下层。低格有实体悬檐和夹具狭缝，不能让宽盒垂直穿过。
- `workshop_bridge`（span）：立柱分别稳定在对应底座，横梁居中且同时接触两根立柱，长轴与两柱连线偏差 ≤7°。单侧支撑或仍在扶持不通过。
- `workshop_keying`（fit）：两零件分别嵌入对应定位槽，触底、长轴与槽口偏差 ≤7°（180° 对称）。搭在边沿不通过。

- `push_target`：圆盘从圈外沿桌面进入、整盘在圈内且落桌停稳 ≥180 ms；`rail_slider`：滑块距末端 ≤4 mm 且停稳 ≥180 ms。移动或离开目标后撤销完成状态。
- `button_sequence`：按下 ≥8 mm，回弹至 ≤1.5 mm。蓝按→蓝松→橙按→橙松各占 25%；错序或重叠后须先释放两键，完成锁存至复位。进度按物理步更新，与浏览器轮询频率无关。

`camera_views` 按 `head_overview`、`table_side` 返回光心 `origin_mm` 和显示基向量 `right/down/forward`，来自当前 MuJoCo 相机世界位姿，已含镜像，前端不能再翻转。令 `v = TCP_mm - origin_mm`，归一化像平面坐标为 `(right·v, down·v)/(forward·v)`。正轴箭头沿 `投影(TCP + Δ轴) − 投影(TCP)`，仅归一化长度；选臂、位姿或机位改变时重新计算。方形像素的等比例缩放与主点平移不影响方向。Mock 的 `forward=null` 表示仿射投影，不做透视除法。

以下原有控制 POST 返回 200 ActionResponse（last_action 各字段加 `step_ms,state`），不得自动重试。`message` 含具体轴、边界、距离、接触部件或失败子步。结果及诊断同步到 state.last_action 和动作日志。

- `ok=true`：`OK`，或 `LIMIT_CLAMPED`（单轴目标越界，已执行到安全边界，实际位置以 state 为准）。
- `ok=false`：单步超限 `STEP_LIMIT`、已到工作空间边界 `WORKSPACE_LIMIT`、桌面 `TABLE_COLLISION`、双臂或臂内碰撞 `SELF_COLLISION`、盒体/底座障碍 `OBSTACLE_COLLISION`、触限且未达到容差 `JOINT_LIMIT`、求解未收敛 `IK_UNREACHABLE`、执行偏差 `TRACKING_ERROR`、急停 `ESTOP_ACTIVE` 或忙 `BUSY`。预检拒绝不会改变控制目标。执行中的急停、碰撞或超时就地制动，不回滚物理状态；超时返回 `TRACKING_ERROR`。
- `pos_err_mm` / `rot_err_deg` 为失败子步最佳解的实际残差（跟踪错误为执行终点残差），其他情况为 null。`limit_joints` 为该解触限的关节名数组，未触限为 `[]`。平移每子步 ≤10 mm，旋转每子步 ≤2°。求解和执行均以位置 ≤3 mm、姿态误差平移 ≤8° / 旋转 ≤2° 验收。关节合法范围含两端点，贴限本身不拒绝。失败不锁存 IK 目标，下一步从实测状态重新求解，可直接反向回撤。

|路径|请求|
|---|---|
|`/api/step`|arm: left/right，mode: translate/rotate，axis: x/y/z，delta: 有符号数值|
|`/api/gripper`|arm，action: open/close/set；仅 set 需要 opening_mm；仿真 close 限速限力，空夹返回 GRASP_FAILED，单纯调开度用 set|
|`/api/reset`|scene 可省略（当前场景），`single_pick_place`（默认）、`bimanual_handover`、`gso_semantic_sorting`、`gso_bimanual_handover`、`gso_relayout`、`push_target`、`rail_slider`、`button_sequence` 或 `/api/scenes` 中的扩展工位|
|`/api/estop`|active: 布尔值，true 立即中断并锁存，false 显式解锁|
|`/api/mode`|control_mode: manual/skydive，仅标记控制方|

POST `/api/episode/start` `{task_name,notes?}` → `{episode_id}`；POST `/api/episode/stop` `{success,notes?}` → `{episode_id,total_steps,elapsed_ms,rejected,success_rate,success}`。success_rate 为接受动作占比（空为 0），success 为任务结果。冲突 409。未显式开始也记录动作，自动轮次在显式开始或退出时按最终 task_success 统计结果，并保存至 `logs/episodes/`。

GET `/api/stream/{cam_id}` → multipart/x-mixed-replace；每段 image/jpeg，640×480、质量 78、目标 12–15 Hz（GSO 场景验收下限 10 Hz）。cam_id 为 head_overview、table_side、left_wrist、right_wrist。每路仅缓存最新帧，无订阅不渲染。

## 本地录像（非控制接口）

- `POST /api/recordings/start`、`POST /api/recordings/stop` 空体 → `{ok,code,id?,message?}`；一次只录一份，不改变 Episode、控制权、相机帧令牌和急停锁存。手动停止等待文件封口，不等待运动完成；服务正常退出也封口。无订阅者时也录全部四路，复用同一批 640×480 JPEG，不渲染第二份。
- `GET /api/recordings/status` → `{active:摘要或null}`；`GET /api/recordings` 另有按新到旧的 `recordings`。摘要含 `id,started_at,duration_ms,status,error,dropped,bytes,event_count,cloud_count`。后台队列满丢采样而不阻控制；`dropped` 为丢弃项总数。单次至多约 15 分钟 / 768 MiB 媒体 / 2048 请求，预留 1 GiB，不自动删除旧录像。状态 `recording/ready/limited/error`。
- `GET /api/recordings/{id}` 获取已封口时间轴：`cameras[相机]` 是实际每帧拍摄时间（起录后 ms）；`samples` 是左右臂 TCP、RPY 与夹爪实测；`events` 记录实际到达的请求，未返回即停录标 `IN_PROGRESS`，不能据此认定成功或重试。无物体坐标真值、无 Agent 内部思考。数据存放在 `EPISODE_DIR` 同级的 `recordings/<32位小写hex>/`。
- `GET /api/recordings/{id}/video/{camera}` 下载可独立播放的 MJPEG AVI（平均帧率）；`GET /api/recordings/{id}/frames/{camera}/{index}` 获取原始 JPEG，按 0 起帧号随机访问。浏览器回放用各自真实时间戳对齐，不用视频中的平均帧率推算。
- `events[].number` 从 0 开始，`t_ms/end_ms` 为起录后的毫秒时间。请求与结果去除文件路径和图像令牌；`executed` 分已实动、未实动、未知（null）。`paths` 区分显式请求航点（request）和已完整编译的几何段（preview，关节控制样本经独立 FK 降采样），按 `candidate/arm` 分组；拒绝处不外推。仅最近同帧比较有唯一完全相同的方案时关联 `compared_event/submitted_candidate` 与 `submissions`，提交不等于执行成功。实测 `samples` 约 20 Hz，另含驱动可提供的 `stage/arm/step`、双侧接触和指垫力。MuJoCo 的相机与反馈各自在复制实时状态的锁内取单调时钟，队列等待、FK、GL 与编码时间不改变采样时刻；没有采集时钟的反馈驱动使用读数返回时刻。各路独立采样，不保证同时曝光。
- `GET /api/recordings/{id}/observations/{number}/{camera}` 返回对应 look/observe 事件拍到的 PNG；其他请求的 `observation` 指向可关联的照片事件。`clouds` 按时序列出已有深度的可视化采样，每份最多 12000 点。`GET /api/recordings/{id}/clouds/{index}` 返回 `points=[[x,y,z,r,g,b],…]`，世界 mm，颜色 0–255；`color=rgb/height/mixed/registration` 分别表示已配准颜色、高度伪彩、二者混合、负载复核的表面归属。`GET /api/recordings/{id}/points/{index}` 下载 ASCII PLY。仅供复盘，不是完整障碍模型或控制依据。
- `events[].load_check` 仅在从前段持物锚点实际复核时出现。`arm,wrist,tcp_mm,radius_mm,t_ms` 为当前参考臂、是否纳入原地腕部深度、配准中心/范围和原采样时间；`matched` 只表示有无配准。`matched_points,static_points` 数的是本帧局部回波，不是独立体素。专用 `cloud` 指向 `clouds[].index` 而非时间排序下标；前 `shown_matched` 点为配准点，其余仍为静态。无数据则不写 `cloud`，不复制历史锚点或补点。不能用作运动许可、夹稳或身份判定。
- 近拍实际采集的每个点云可带 `inspection_view={ordinal,camera,width,height,K,T_world_cam}`。`ordinal` 是该事件 `inspection.views` 的 0 起曝光顺序，包含头、侧基准，不是点云编号；空图或丢帧跳号。光心取自实测外参（m），回执中 `origin_mm` 和 `baseline_mm` 为 mm。老录像缺标定时不推断朝向。单臂持物时，同快照下若存在有效深度采样，固定视角的点云会加入用双臂掩码过滤的当前持物腕样本，标 `持物腕`，不视为新一轮主动近拍；仅作视图，不能由此认定负载已配准。

## Robot-Use Agent（RUA，MuJoCo 仿真）

以下 5 个接口均写 Episode，锁存期间返回 `ok=false,code=ESTOP_ACTIVE`，Mock 返回 `UNSUPPORTED`。参数非法为 HTTP 422。其余以 HTTP 200 JSON 内的 `ok`、`code`、`valid` 或 `reachable` 判断。原控制接口保持 `ActionResponse`；RUA 不返回物体真值。所有动作不得自动重试。

|方法与路径|请求与响应|
|---|---|
|GET `/api/look`|仿真操作快速入口：一次检查空闲与急停并拍照。返回 `ok,code,busy,estop,control_mode,scene,capture_ms`，成功另含 `frame_id,head_path,grid_path,side_path,jaw_mm:{left,right}`；仅渲染同步头图、侧图，额外保存头图网格，无标定矩阵或物体真值。`capture_ms` 为服务端耗时，非模型延迟。|
|GET `/api/observe?overlay_grid=true`|默认启用网格。返回 `frame_id,time_s,left,right,cameras`。`cameras[cam_id]` 有 `rgb_path,grid_path?,width,height,mirrored,K,T_world_cam`，文件为服务器本地 PNG；不接受用户指定输出路径。|
|POST `/api/pixel_to_3d`|`{cam_id,u,v,patch_radius?:2,frame_id?}`。整数 u=0…639、v=0…479、半径 0…16。返回 `valid,xyz_mm,depth_m,height_above_table_mm`。无有效深度时 `valid=false`、测量值为 null。|
|POST `/api/check_reachability`|`{arm,waypoints}`，只计算，不提交执行。|
|POST `/api/move_trajectory`|`{arm,waypoints,duration_s?:null,max_speed_mps?:0.25}`，自动预检、执行并等待到位。|
|POST `/api/move_arc`|`{arm,target_xyz_mm,target_rpy_deg?:null,clearance_mm?:80,duration_s?:null}`。最高点为较高端点 Z 加净空（0…420 mm），水平距离 <2 mm 走近垂直单段；弧线不自动搜索绕障路线。|

- `waypoints` 为 1…64 个 `{xyz_mm:[x,y,z],rpy_deg?:[roll,pitch,yaw]}`。不填姿态时延续前一目标姿态（首段为实测姿态）。弧线姿态全程 SLERP。最大速度范围 `(0,0.5]` m/s；`duration_s` 为请求的最短时间，受速度、转动和曲率限制可能延长，超过 120 s 拒绝。规划不直接控制物体，不保证物体随夹爪运动或动态环境无碰撞。
- 三个规划接口返回 `ok,code,message,step_ms,reachable,failed_waypoint_idx,reason,max_pos_err_mm,max_rot_err_deg,duration_s` 及原动作诊断字段。索引从 0 开始，指向失败段的终点；弧线按内部生成的升起、圆角、越障、下降航点计数。预检失败不下发控制，`TRAJECTORY_LIMIT` 表示超时长。执行失败和急停以 `ok/code` 为准，`step_ms` 含预检和实际等待。`/api/state` 执行期间的 `trajectory={arm,progress,duration_s}` 按控制步数统计，`progress` 范围 0…1，其他时间为 null。每次至多一个规划或动作，忙时 `BUSY`；人工急停不受互斥锁阻挡。
- 像素原点为左上角像素中心。光学坐标右、下、前，`T_world_cam` 的平移单位 **m**，深度是光轴 Z（m），桌面世界 Z=0。`P_world = T_world_cam @ [depth_m * inv(K) @ [u,v,1], 1]`。头图镜像已计入负 `fx`；不能再翻转。深度中值对应可见表面，不代表物体中心。传 `frame_id` 可延迟渲染与照片同步的深度；只保留最近一次拍照快照，新拍照或复位使旧 ID 失效（`STALE_FRAME`）。省略 ID 读取实时深度。同一冻结帧的 `measure_geometry`、`get_pointcloud` 和带 ID 的 `pixel_to_3d` 可合计并发 8 个（2 个计算槽，GL 单线程按相机复用同帧深度）。复核/碰撞检测仍取实时深度，计算期间令牌被消耗或替换则丢弃结果，返回 `STALE_FRAME`。换帧或实时采集独占感知通道；普通 `observe` 和测深可与运动并行，不可与复位并行。感知失败带 `executed=false,failed_stage,failure_phase`，`BUSY` 还含 `blocking_action`、`busy_reason`（reset/control/exclusive_sensor/different_frame/frame_read_limit），仅描述本请求，不能推断先前动作。`look` 与运动、复位和其他感知互斥，忙时返回 `BUSY`，急停优先 `ESTOP_ACTIVE`；仅在采集和保存期间占用动作锁，不预留后续控制权。`look` 与 `observe` 共享单帧 ID，后续仍校验陈旧帧、急停和运动安全。渲染/保存失败返回 `SENSOR_ERROR`。

重复平移点动可复用近期 Mink 关节候选（单臂至多 64 条，复位清空）。命中仍要求起始关节与目标姿态接近、角度在限位内、真实 FK 复核、各子步安全和接触复查；不缓存碰撞结论。不满足则重新求解。小于 1 mm 的位移、纯旋转和技能轨迹不复用点动候选。

## 驱动生命周期

MuJoCo 后台线程独占实时步进，步长 0.002 s。`step` 和 `gripper` 规划后提交 PD 控制轨迹，等待到位或超时；`step_ms` 包含实际运动时间。等待期间可读取 `busy=true` 的中间状态和视频。松爪成功表示夹爪到位，不保证积木已落稳。无命令、无订阅和急停时重力与自由物体接触仍生效。仅复位重新载入场景关键帧，退出时停止并回收物理线程。

`backend.app:app` 选择无参 `backend.mock_backend.MockRobotBackend` 或 `sim.mujoco_backend.MuJoCoBimanualBackend`，构造完成即处于单臂场景。同步驱动按 RobotBackend 签名，state() 快速返回一致快照，render(camera) 与 close() 由同一专用线程调用（延迟创建 GL），可与动作并行。服务以异步锁串行准入，忙时拒绝不排队。每次动作传独立 threading.Event，插值逐步检查，置位后停止并返回 ESTOP_ACTIVE。急停绕过动作锁，不得因解锁复用或清除旧事件；锁存时拒绝动作，成功复位可解锁，但不可覆盖复位期间的新急停。

## Agent 运动程序（指定路径）

以下均为本地 POST，使用同一 `look` 或 `observe` 的 `frame_id`。不接收自然语言、物品名和目标实例 ID。API 为 mm、外禀 XYZ 度；所有姿态均按 TCP 定义，局部 ±Y 对夹、−Z 接近。

| 路由 | 输入与行为 |
|---|---|
| `/api/measure_geometry`、`/api/get_pointcloud` | `{frame_id,cam_id,roi:[[u0,v0],[u1,v1]],stride?:4,z_range_mm?:[low,high]}`。在冻结帧内按请求步长 1–64 采样（范围含端点），支持 640×480 全图。过滤无效深度和 Z 范围后，全部有效点计入 `valid_count,min_mm,max_mm,span_mm,median_mm`。`measure_geometry` 的 `count=valid_count`。`get_pointcloud` 的 `count` 是实际返回的 `uv,xyz_mm` 对数，最多 4096；超出时 `downsampled=true`，保留各轴极值并分层抽样。数组不写入 Episode。有有效深度但 Z 过滤为空时返回 `EMPTY_SELECTION` 和过滤前 `raw_valid_count,raw_z_range_mm`，允许同帧调整筛选；局部无深度为 `INSUFFICIENT_POINTS`，整帧无有效深度为 `SENSOR_ERROR`；参数非法返回 HTTP 422 `INVALID_REQUEST`、`detail`、`failed_index:null`、`steps:[]`，不消耗帧也不执行运动。 |
| `/api/evaluate_grasp` | `{frame_id,arm?,xyz_mm,rpy_deg,opening_mm,expected_width_mm?}`。建议明确指定 `arm`，省略时保留两臂作为障碍。仅检查指定夹姿的可见双视角对夹区域、开度和指垫/指杆/掌部净空，不做 IK，不生成替代姿态。`grasp.visible_samples` 常规以局部 1.5 mm 体素计数；可见样本不足时，单幅有标定的高分辨率深度图可独立证实二维小片区（按像素足迹，最细 0.75 mm）。不拼接多次少量观测，不用此补测估宽或认定负载，障碍检查保留原始点。`grasp.visible_y_span_mm` 是局部样本跨度，不是接触证明。 |
| `/api/compare_programs` | POST `{frame_id,programs:[{arm?,actions,finish?}],preflight?:"geometry"}`。1–4 组，按同一初态独立比较，不实动、不选案、不消耗帧。`ok` 仅指比较完成；看 `evaluations[]` 的 `index,ok,code,message,preflight,duration_s,contacts`，失败可附 `failed_index,failed_stage,failed_arm,failed_waypoint_idx,collision,obstruction,grasp`。`duplicate_of` 指相同整案，`similar_pickup_to` 标记近似起手夹姿，`reused_prefix_steps` 为复用的已验证动作数。索引从 0 起。帧复核失败或急停时整批作废。 |
| `/api/check_program`、`/api/preview_trajectory` | 同一只读处理器，Episode 动作名 `preview_trajectory`。与执行程序相同的请求和整组离线检查，不下发、不消耗帧。`preview[]` 按动作列出 `stage`；运动段另含 `duration_s,max_pos_err_mm,max_rot_err_deg,path`，路径由实际关节控制序列前向运动学采样，每段至多 33 个 `{t_s,xyz_mm,rpy_deg}`。 |
| `/api/execute_program` | `{frame_id,arm?:"left"或"right",actions:[...],finish?:"hold"}`。一次独占准入，自动重做预检，无需先调用预览。不自动选臂、改道或重发。 |

指定手臂后，抓取净空与目标证据检查仅排除与该臂当前 FK 投影同像素且光轴深度相差 ≤0.5 mm 的观测点。`grasp.excluded_arm_samples` 为两幅图合计排除的样本数，不是目标附近碰撞点数量。保留前景、另一臂及未知遮挡，未填补不可见表面。`preview_trajectory`、`execute_program` 和 `compare_programs` 每组独立使用首次抓取动作的有效 `arm`；原始 RGB-D 配准、IK 和物理碰撞检查不做此过滤。

一次请求的程序表示 Agent 自选的**当前段**，不要求包含将来动作。该段完整预检失败不下发任何动作；已经执行过的其他段不回滚。成功后重新 `look`，下一段换新帧、新批次，旧帧失效。段内实动失败即停，不自动补发、重试或执行部分方案。`rua.segment(actions, arm=...)` 等价于 `rua.plan(..., finish='hold', hold_reason='continuation')`；分段任务最后明确 `finish='home'`，仅本段涉及的臂参与回位。

`look`、`observe` 和成功的 `execute_program` 返回 `grip_state={left,right,same_load}`。两臂分别为 `holding`（双指接触与开度支持负载）、`contact`（接触未确认夹稳）、`empty`（无接触）或 `unknown`（反馈不可用）；`same_load=true` 需两臂均有夹持且驱动独立确认同物。此状态为当前采样，不能据此授权动作或确认物品身份。执行摘要 `transfers[]` 保留接手步的索引、臂和同物结果，不能用末段的空爪状态反推是否成功交接。

`rua.Batch` 保存输入副本，在同帧几何比较成功后由调用者显式选择通过的索引，提交前消耗该批次，超时不重试。只读 `check-program`/`preview` 不授予提交权限。单次提交限制属于该 SDK 实例，不是服务端幂等凭证；HTTP 执行总会独立验证帧、预检并检查运行时反馈。

程序 1–24 项，另可展开最多两个收尾动作，含收尾运动总计 ≤110 s。每项可传 `arm` 覆盖顶层默认臂；无默认时每项必填。只串行，`preview[].arm`、`steps[].arm` 为实际手臂，混合程序 `selected_arm=null`。

- 当前段结束后，`arm_finish[arm]` 仅列参与臂，使用同一次新关节反馈在标定机器人模型上计算 `xyz_mm`、`rpy_deg`、`home_pos_err_mm`、`home_rot_err_deg`，简报也返回。`status` 为 `local_retract`（接触后局部回退）、`hold`（保持）、`retreat`（上退）、`standby`（待机）或 `home_verified`（末动作是回位且位置误差 ≤3 mm、姿态误差 ≤2°）。任一应归位臂超差 `home_mismatch/TRACKING_ERROR`，无效反馈 `unverified/SENSOR_ERROR`；阶段 `verify_finish`，不补动作。要求归位但旧服务缺实测证据时客户端报 `UNCONFIRMED`，不可重发。仅 `released:true` 不代表归位。
- `finish`：原始 HTTP 比较、预览、执行默认 `hold`（不追加）。`home` 回标称 TCP 位姿，不复位关节、开度或场景；`standby` 按视野遮挡、对臂距离和观测点云净空筛选待机位；`retreat` 竖直上退 90 mm。仅涉及动作中已授权的手臂，最后活动臂先退，本段预检。禁止带负载回位；实动失败、急停或松开未确认时停止，不另发收尾。
- CLI/SDK 在预览、比较、执行时对完整 `close`→`open`（含交接）和空爪接触 `move_guarded` 统一补 `finish:"home"`。不向纯移动、仍持物或已显式安排收尾的程序追加动作。完整任务显式留位须同时给 `finish:"hold"` 和 `hold_reason:"user_requested"`（明确要求）或 `"continuation"`（有后续操作），单案 CLI 为 `--hold-reason`。遗漏或冲突以 `INVALID_REQUEST` 在客户端拦截，绝不改写为回位后执行。此字段仅客户端校验，原始 HTTP 不接受。
- `geometry`：比较默认、预览和执行唯一预检方式。读取机器人关节与夹爪反馈，只用双臂与固定工装的独立 FK 模型，无可动物体或未来接触。检查 IK、关节、桌面、自碰撞以及头/侧和已绑定腕部深度的可见障碍。路径点和区间中点检查连杆、腕、掌、指杆和指垫包络，指垫允许局部预期接触；首次拾取可用局部 RGB-D 估计指垫截面（`grasp.width_source=rgbd`，显式估宽为 `hint`），仍要求可见证据和净空。接手不挪用拾取处估宽；无提示时按预开外廓预检后续路线。闭合行程检查桌面和跨臂硬限制。`collision.kind=observed` 带部件与世界 `xyz_mm`。手动点动和独立夹爪仍用驱动自身安全检查。
- 初次 `gripper/close` 可要求 `require_tracked_payload:true`（严格布尔，默认 false；接手、非闭爪及旧物理诊断不能启用）。此时若预检不能建立可跟踪表面，返回 `PAYLOAD_UNVERIFIED`、`failed_stage=close`、`obstruction={part:"payload",arm,holding:false,reason}` 和 `grasp.payload`；只有该候选未通过，本段不实动。几何比较前缀按该条件区分，不能用普通模式的通过结果替代。客户端仅在显式 `hold_reason=continuation` 且本段新抓后仍持物时自动要求该证据；不为仅接手、段内已完整释放、纯移动等推断新抓取。此开关不授权运动，也不代替新段复核。
- 几何程序首次闭爪后，`grasp.payload={mode,samples,pad_cells?,reason?}` 说明预检假设。`pad_cells` 为 TCP −Y/+Y 指垫带各自观测到的独立空间格数，不能证明接触；仅归属不足时返回 `reason`（`sparse_surface`、`missing_pad_support`、`insufficient_topology`、`ambiguous_components`、`uncertain_extent`、`fragmented_surface`、`surrounding_surface`）。`tracked` 只从固定和已绑定腕部 RGB-D 中分离两指间有双侧证据的连通表面，按 TCP 刚性变换检查负载与桌面、可见障碍、两臂的冲突（`collision.kind=payload`）。显式交接以交出臂松开时的位姿换系，最后释放按该处表面检查后续路径；`static` 表示归属证据不足，保留原静态障碍和原有局部指垫规则。候选间只读复用已验证前缀。成功结束且仍持物时，驱动仅保留实测夹持基准和已分离的 TCP 局部点云。新段按夹持漂移、双向表面重叠与连通性重验；新的可见负载点参与碰撞检查，未匹配点仍为静态障碍。证据不足时禁止跨段带载搬运或接手。双臂已夹持时，任何一侧 `open` 都会改变持物状态：同样须新帧核实负载，缺锚点或配准失败返回 `PAYLOAD_UNVERIFIED`，不能省略 `release_to` 绕过。最后一只持物臂原地释放与 `assert_grasp` 仍受各自条件约束。复位、其他运动、持续失夹或最终释放清除延续证据。不补全遮挡、不预测掉落或变形、不代表实际抓稳或放置成功，实动仍需夹持、同物与释放反馈。
- `execute_program` 仅在最后持物臂确认松开后，重新采集头、侧深度与双臂掩码。用新观测检查已批准的剩余轨迹与空爪开合，不重新求解、不换案、不增加运动。松爪步骤的 `release_check={ok,elapsed_ms}` 表示此次安全复查，不表示目标摆位正确。采集失败 `SENSOR_ERROR/release_refresh`，新障碍拦截时指向未执行的动作索引，均保留已执行步骤（`failure_phase=execution`），不得重发。交接中仍有持物臂时不复拍；下一次任务仍须取新帧。
- 几何比较返回 `contacts=[]`，`runtime_checks` 按动作顺序列出待实测的 `grasp`、`transfer`、`contact`。`duration_s` 为已通过的运动段计划时长，不含夹爪和等待；`joint_travel_rad` 为六轴累计绝对行程，`min_joint_margin_deg` 为运动段采样最小关节余量（无运动为 null）。仅同批同起手臂相同动作前缀可复用关节预测和统计，不保存控制序列。预览、执行从头编译，不使用比较缓存。
- `physics`：仅 `sim` 模式通过 HTTP 显式比较时可选（技能 CLI/SDK 不接受），使用带物体的独立仿真副本、PD 和重力，`duration_s` 为已预演模拟时长。`contacts` 含预测的夹宽、指力、稳定性，交接含 `same_load`。同帧同初态可复用最多 64 个物理检查点。诊断不授权运动，也不能充当真机反馈。`preview_trajectory` 和 `execute_program` 均不接受 `preflight` 参数。

- 交接是调用方的计划，不自动插入动作。每段至多一次独立拾取。同物接手用 `close` 加 `receive_from` 指定仍持物的另一臂，可作为本段首个闭爪，交出臂无需在本段重抓。交出时 `open` 可加 `release_to` 指定接收臂（跨段交出应使用），缺少任一夹持则拒绝，不退化为普通放下；同臂、自相矛盾的参数拒绝。`assert_grasp` 可声明本段的持物前提。`runtime_checks` 的 `transfer` / `release_to` 分别标记接手和条件松开。执行时检查双指接触、夹宽和独立同物证据，接手成功步带 `same_load:true`；松爪前再次核对，证据缺失则停止，不下发释放。共同夹持期间只能确认或显式松开一臂，执行中持续保护持物臂。禁止把第二次独立拾取伪装成接手。

允许：

- `{type:"move_pose",target_xyz_mm,target_rpy_deg,max_speed_mps?,duration_s?}`：世界系 TCP 位置与外禀 XYZ 角度均必填，直线 + 最短弧 SLERP。姿态约束与显式指定 RPY 的 `move_linear` 一致；不改臂、不改姿态、不自行另选夹点。姿态与位置仍受 IK、跟踪及碰撞容差约束。
- `move_linear` / `move_arc`：`{type,target_xyz_mm,target_rpy_deg?,clearance_mm?}`，仅弧线支持 `clearance_mm`（默认 80）。`move_spline`：`{type,waypoints:[{xyz_mm,rpy_deg?},...]}`，每段 1–64 个航点，整组样条最多 128 个航点。三种运动均支持 `duration_s`（期望最短时长）和 `max_speed_mps`（默认 0.25，最大 0.5）；姿态省略时保持前一姿态。速度连续经过同一样条的内部点，独立动作边界等待伺服稳定。
- `{type:"move_guarded",surface_xyz_mm,target_xyz_mm,retract_mm,force_limit_n,contact_radius_mm?:24,max_speed_mps?:0.045}`：双方空爪时，保持入段 TCP 朝向与开度，从当前位置直线前进 3–200 mm 到目标，再沿原路退 `retract_mm`（≥2 mm，不超过来程）。不自动选方向、设开度或回位。速度 0.005–0.08 m/s，限力 0.5–12 N，局部半径 5–47 mm。驱动无此能力 `UNSUPPORTED`；实测表面 8 mm 内不足 5 点 `INSUFFICIENT_POINTS`；表面未落入任一指垫扫掠区 `GRIPPER_CLEARANCE`。预检只豁免指定局部半径内与指垫的预期接触，指杆、掌部、桌面与跨臂保护不放宽。
- `move_guarded` 执行时每物理步检查首触位置与同一接触体，法向合力超限、首触超出指定半径、触及非许可表面或第二个物体时按 `OBSTACLE_COLLISION` 中止。首触区域和同物联锁不能证明物体身份。阈值是反馈停止条件，不保证峰值不过冲。有效触碰不足两次采样 `CONTACT_MISSED`，最后仍触碰 `RELEASE_FAILED`，反馈异常 `SENSOR_ERROR`。回执 `steps[].contact`：`samples,peak_normal_n,force_limit_n,released`，CLI `--brief` 汇入 `contacts`。无语义成功保证。
- 仅 HTTP 兼容（技能 CLI/SDK 在发送前拒绝）`{type:"push"或"press",surface_xyz_mm,target_xyz_mm,max_speed_mps?:0.045}`：同帧可见顶面和最远 TCP 终点（世界 mm），速度 0.005–0.08 m/s。推盘和滑轨支持 `push`（水平 10–200 mm，原路退至多 18 mm）；按钮支持 `press`（从高于表面 12–70 mm 处竖直下压后原路返回）。须先收拢空爪到 0–6 mm 并竖直对准；仅局部指垫可接触，禁止用普通路径穿过机构。工位不支持返回 `UNSUPPORTED`，缺可见证据 `INSUFFICIENT_POINTS`。驱动检查首次接触区域和同一接触体，持续超过 12 N 达 10 ms 按 `OBSTACLE_COLLISION` 停止。未确认接触 `CONTACT_MISSED`，未脱离 `RELEASE_FAILED`。`steps[].contact` 含 `samples,peak_normal_n,released`；程序成功不等于场景得分。
- `{type:"gripper",action:"set",opening_mm}` 或 `action:"open"`（不带开度）。`{type:"gripper",action:"close",expected_width_mm?,min_opening_mm?,until?:"stable_contact"}` 每帧至多一次独立拾取（另可显式接手一次）；预张开度至少比估宽和显式下限多 2 mm。闭爪始终要求稳定双指接触同一物体连续 20 ms 并核对实际宽度；`GRASP_FAILED` 不继续，转运时失夹 `GRASP_LOST`。已有负载时仅 `open` 可释放。可选 `{type:"assert_grasp"}` 及 `{type:"return_home"}`、`{type:"standby"}`、`{type:"retreat"}`。
- `PAYLOAD_UNVERIFIED`：先区分 `obstruction.holding`。`false` 表示上文所述的抓前证据不足，尚未闭爪。`true` 表示已有双指反馈，但图像未核实负载。跨段搬运、接手和独立带载轨迹拒绝；程序返回 `obstruction={part:"payload",arm,holding:true,reason:"no_anchor"|"unmatched"}`。不等同抓前 `NO_GRASP` 或反馈失夹 `GRASP_LOST`。夹持断言本身不授权搬运，不能以其结果覆盖失败的配准。宽水平支撑面始终留在静态环境，只允许与原支撑沿法向分离。
- 执行前核对两路固定相机深度和头图外观，预检后再核对一次。帧被替换、已消耗或场景明显变化返回 `STALE_FRAME`，绝不平移 Agent 航点。开始执行即消耗该帧。单臂和双臂预检均用独立 FK 副本，按预计夹宽检测机械臂接触，不预测负载后续动力学；运行中按实测接触保护。旧 `sequence` 不是该安全协议的替代。
- 返回 `selected_arm,planning_ms,step_ms,steps,failed_index,failed_waypoint_idx,grasp,preview` 等。失败索引从 0 起；空 `steps` 表示尚未执行，非空可能已运动。`ok` 仅指程序完成，`verification` 不自动填充，语义验收由 Agent 新拍照完成。急停、忙碌、Episode、阶段状态同技能接口。

## 兼容 HTTP 接口与独立夹爪

以下 `tidy_item` 和 `pick_and_place` 仅为旧 HTTP 客户端保留，不注册为 RUA 技能命令。Agent 不得直接调用或回退至这两个接口。

- 快捷模式 `POST /api/tidy_item`：`{frame_id,target_uv:[u,v],destination_uv:[u,v],arm?:"auto"|"left"|"right",scan?:"off"|"auto"|"always"}`。仅接受本次头图的两个像素，其他选项同像素 `pick_and_place`。无需提前调用 `plan_grasp`。`auto` 默认许可在跨臂冲突时先移动空闲臂（TCP ≥140 mm，无双指负载），主臂回位后空闲臂回到先前 TCP；`return_home:false` 则仅主臂上退、空闲臂保持避让位。指定单臂绝不移动另一臂。两臂任一检测到负载即拒绝整理。先按距离排序，在离线副本中寻找可行解；开始抓取后不再换臂或重试。
- 快捷技能中 `scan` 仅适用于 `tidy_item`；独立的 `analyze_region` 另有同名参数。`off`（兼容默认）不额外移动，`auto` 允许按需扫描，`always` 请求扫描。无效帧、明显无效像素、已有负载或观察预检失败不会开始扫描。`auto` 根据头图毫米/像素、目标跨度、可见面积、盒沿、指定部位与离线几何判断；只有几何证据不足才升级为一次观察，不在实动失败后重试。自动选臂时可由一臂观察、另一臂抓取；显式指定臂则观察、抓放均限该臂。
- 两个提交点：先离线检查空臂完整往返（含碰撞、关节与 IK），执行 `inspect` ×2、`scan_return`，回到观察前 TCP；再检查固定视角变化、融合有效视角并离线检查抓放。`fusion` 仅为状态阶段。只融合本次请求内同一目标的可见深度，不补全未知体积、不使用物体位姿。视角不一致或证据不足时可在仅完成观察后终止，`steps` 不能忽略。发生观察运动后原帧不可重用，急停时不保证回位。
- `inspection` 可空；启用时含 `mode,reason`，`sufficient` 为无额外运动的快速路径。`uncertain_width` 表示指垫高度处缺少双侧证据、宽度或中心与整体估计不符；`shank_clearance` 表示闭合时上部轮廓可能侵入指杆。扫描时逐步填充 `arm`（观察臂）、`motion_s`（计划观察运动时长）、`views[]:{camera,origin_mm,range_mm,points?,target_points?}`、`baseline_mm,voxel_mm,local_voxels,target_voxels,candidates`。`range_mm` 到原选点；点数按每路有效深度像素计，体素数已去重；候选数为 IK 之前。`planning_ms` 不含已执行的运动耗时，`step_ms` 含整个请求与验收。`failed_index` 若有则从 0 起，包含观察阶段。
- 技能与独立夹爪共用闭合控制。单侧接触时以低力缓慢预紧，允许物体被动找正，不移动腕部或重发。两指夹同物、每指 >0.25 N、低速稳定至少 20 ms 即结束闭合，不等空行程走完。空夹、单侧持续受阻、受力异常或超时停止，指杆碰撞 `OBSTACLE_COLLISION`。`open/set` 仍按开度控制。
- 技能 `steps[].contact`：`expected_mm?` 仅作参考；`stop_mm` 是命令下限（默认 0），`steps[].jaw_mm` 才是实测开度。`alignment` 表示曾低力找正，`stable_ms` 为连续稳定时间。`outcome` 可为 `stable_contact`、`empty`、`one_sided`、`minimum_reached`、`below_minimum`、`unstable`、`unconfirmed`、`overload`、`invalid_feedback`、`timeout`；中途被打断时可能仅记录阶段。另有 `bilateral`、`pad_normal_n`、`shank_normal_n`、`peak_normal_n`、`peak_penetration_mm`。以动作 `ok/code` 和交接 `same_load` 为准，指尖法向力不等同于执行器力。
- `tidy_item` 新增 `selected_arm`、`verification:{confirmed,reason,head_path,...}`（未执行或未采集为 null），`steps[].arm` 标明实际执行臂。`park`、`restore` 是避让与恢复，`approach` 同步两指调宽和连续接近，`verify` 仅为状态阶段。轨迹累计不超过 110 秒。搬运要持续有稳定同物接触，开度 ≥1.2 mm，较夹稳时实测开度漂移不得超过 min(12 mm,45% 夹稳开度)。`PLACEMENT_UNCONFIRMED` 表示释放后原目标未明显移走、落点未观察到相符新增物品或遮挡，`SENSOR_ERROR` 可能表示动作完成但验收采集失败。两者均不可重发。`ok:true` 要求动作和视觉复核通过，仍须查看 `head_path` 复核容器内位置；不以仿真任务标签为证据。

- 像素模式保留最新照片的原始 RGB 与同步深度快照。目标点在不超过 3 px、按焦距和深度估算横向不超过 6 mm 范围内配准；中心深度差须 ≤5 mm，联合检查局部深度、外观与上下文。落点参考像素不跟随移动。执行前复查，未启用扫描的像素任务仅在尚未运动、耗时未超过 4 秒且仍能与原图匹配时允许一次离线重算。持续变化、歧义或失效 ID 拒绝执行；不会重新发送已执行的动作。
- `destination_uv` 是可见支撑面的参考点，不是精确释放中心。在同一连通面、距离参考点 ≤45 mm 内寻找整个负载可容纳的最近可见空位，估计张爪最低高度。`grasp` 增补 `target_uv`、`protruding_load`、`release_min_mm`，有落点时返回 `destination_uv`、`destination_xyz_mm`、`destination_shift_mm`，旧像素流程执行前复查时返回 `replans`。验收以实际选点为准；突出负载还单独比对上部颜色和高度。标志是几何推断，并不证明内容物身份或姿态。
- `POST /api/plan_grasp`：`{arm,frame_id,target_uv:[u,v],grasp_part?:"auto"|"body"|"handle",strategy?:"auto"|"top"|"tilted"|"side"}`。不下发动作，预检至闭爪，`steps` 为空。使用最新照片 ID 与头图整数像素；当前头图对比历史深度后，与同一时刻的侧图融合。`STALE_FRAME` 表示照片已替换、复位、标定变化或 RGB-D 配准不可靠。`SEGMENTATION_FAILED` 表示支撑面或目标轮廓不可靠，`GRIPPER_CLEARANCE` 表示无满足开度、对夹支撑与指垫净空的姿态，`INVALID_DESTINATION` 表示落点不是独立低平面、空间不足或无法安全张爪。`NO_GRASP` 用于未确认命名目标或指定部位。候选使用局部点云，不读取对象位置、名称或成功标签。
- `POST /api/pick_and_place`：同上，另需 `destination_uv:[u,v]`，可选 `clearance_mm:80`（40–180）、`keep_upright:true`（搬运中维持夹持时的 TCP 姿态，而非强制约束自由物体）、`finish`（同程序可选值，默认 `home`；`hold` 可能遮挡视觉验收），兼容 `return_home:false`（仅等价 `retreat`，不接受冲突选项）。从像素直接生成预张爪、弧线预接近、沿抓取方向接近、闭爪、确认、搬运、再确认、释放和退回。明确 `handle` 不得改抓杯身；`side` 为约 70° 倾斜接近，不保证可达。适用桌面或低盒内可独立分割的物体和空旷低平放置区，非任意障碍物路径搜索。
- 命名模式也用 `POST /api/pick_and_place`，以 `target:"blue_mug"|"orange_cube",destination:"storage_box"` **代替** `frame_id,target_uv,destination_uv`，不混用。其余参数相同。按需拍摄同一快照的头部 RGB、头部和侧面深度，颜色连通域选点并复核物体几何；没有唯一匹配时拒绝。
- `POST /api/execute_sequence`：`{arm,actions:[...]}`，1–24 项，每项为 `{type:"move_linear",target_xyz_mm,target_rpy_deg?}`、`{type:"move_arc",target_xyz_mm,target_rpy_deg?,clearance_mm?:80}`、`{type:"gripper",action:"open"|"close"|"set",opening_mm?}`（仅 set 必填开度）、`{type:"assert_grasp"}` 或 `{type:"return_home"}`。沿用现有速度/姿态约束，整组轨迹时长上限 110 秒。需要确认抓取时必须显式加入 `assert_grasp`。
- 以上接口共用 `SkillResponse`：`ok,code,message,step_ms,planning_ms,grasp,failed_index,steps` 及原动作诊断字段。`grasp` 含 `part,xyz_mm,rpy_deg,approach,width_mm,opening_mm,score,support_mm,rim_mm`，分数仅供同次排序。后两项为头/侧深度估计的源支撑面与附近盒沿世界高度（未识别盒沿时等于支撑面），取出时可自动增加抬升净空。`verification.source_support_mm` 为复核所用的原支撑面高度。`step_ms` 包含感知、预检和运动，`planning_ms` 不含首次 GL 采集，包含执行前复查和可能的离线重算；`steps` 为实际执行的 `{stage,code,elapsed_ms,gap_ms,jaw_mm?}`（gap_ms 为上一步返回到下一步调度的间隔，夹爪步骤另含实测开度），`failed_index` 为零基动作序号或 null。`GET /api/state` 额外提供 `skill:{arm,stage,index,count}|null`，预检时 count=0。整组单次准入、一次 Episode 记录，忙时 `BUSY`；沿用急停锁存、HTTP 断线不撤销、Mock `UNSUPPORTED` 及参数非法 422。
- 私有 MjData 按动作顺序预检夹爪扫掠、轨迹和安全限制，缓存通过的关节控制序列，执行时核对起点。预检不是完整负载动力学预测。双指必须接触同一抓取物，检查失败 `GRASP_FAILED`、携带中连续约 20 ms 失去双指接触 `GRASP_LOST`、张开仍夹持 `RELEASE_FAILED`。失败或急停跳过余下动作，不回滚或重发。除 `tidy_item` 自动生成验收图外，抓放成功仅表示动作完成，需复拍确认放置结果。
### Agent 批量抓姿评估
- `POST /api/evaluate_grasps`：`{arm,frame_id,candidates:[{xyz_mm,rpy_deg,opening_mm,expected_width_mm?}]}`，1–32 个同臂候选，同帧只反投影一次，不运动、不消费帧。顶层 `ok` 仅表示完成评估；看 `evaluations[].index/ok/code`，成功有 `grasp`，失败可带 `obstruction`（部件、样本数、世界中心、TCP 坐标包围范围或最小预开度）。单姿评估和程序预检也提供干涉详情。本检查不代替 IK 或全路径预检。
- `compare_programs` 仅比较输入原案，不生成或选用其他轨迹。旧 `repair_retreat` 参数已移除，携带该字段返回 422，不静默改案。CLI 的 `passed_indices` 只列通过的原案；`collision.clearance_mm` 为几何间隙（`kind=geometry`，法向 `normal_0_to_1` 从部件 0 指向 1）或 TCP 安全余量（`kind=tcp`）。执行前重新预检，不使用比较缓存。
- `POST /api/analyze_region`：`{frame_id,target_uv:[u,v],suggest_grasps?:false,scan?:"off"|"auto"|"always",arm?:"left"|"right"|"auto",view_yaw_deg?:number,view_yaws_deg?:[number,number]}`。默认 `off` 仅读固定头/侧 RGB-D；`auto` 在采样稀疏、遮挡或分割证据不足时近拍，`always` 强制近拍。后两者必须显式指定获准观察臂（仅两臂均获准才用 `auto`），否则 422。一次空臂往返先预检，持物、急停、忙碌、帧失效或重复近拍拒绝。观察不夹取、不选方案。返回 `inspection.reason,head_mm_per_px,views,frame_id` 和 `geometry`（世界 mm：锚点、支撑面、外缘、可见高度、包围范围、每 10 mm 截面、覆盖质量、最多 512 个可见样本；非物体真值）。`steps` 记录实际动作；无运动沿用原帧，运动后旧帧失效，仅复核通过才返回绑定腕部证据的新令牌。后续评估/比较/预演/执行使用返回令牌；`measure/cloud` 仍按原图测量。仅在腕部复核后深度一致但目标标签与障碍冲突时，返回 `geometry.scope=visible_patch`：锚点 25 mm 半径的实测点，`instance_confirmed=false,low_evidence=true,bands=[]`，不推断物体边界、高度或夹宽。保留障碍参与后续评估；两次腕部各需至少 20 个有效局部样本。深度矛盾仍拒绝。`low_evidence` 时不能据此确认可抓。Episode 不存 `points_mm`。
- `view_yaw_deg`：可选的腕部双视点中心观察方向，单位 °，有限数 [-180,180]。仅 `scan=auto/always` 且 `arm=left/right` 可用，否则 422。世界 +Z 右手方向，从相机看向焦点，0 沿 +X，90 沿 +Y。双视点绕同一焦点旋转，仅离线调整视差；不自动换方向、换臂、改变夹姿或额外近拍。`auto` 可不运动。`inspection.view_yaw_deg` 记录传入值，不代表实动；按 `steps`、`views[].origin_mm` 和 `baseline_mm` 核实。省略时保留原标定方向。
- `view_yaws_deg`（可选，和 `view_yaw_deg` 互斥）：按输入顺序从 W1 和 W2 观察同一焦点，沿用单角的方向约定、许可和 ±180° 范围。两角短弧夹角 30°–120°。只预检原定的同臂往返，不重新排序或换角；预检失败不运动。`inspection.view_yaws_deg` 为请求值，`inspection.focus_mm` 是计划焦点，不是物体位置，不替代 `views[].origin_mm` 或执行回执。
- `inspection.confirmed_rays_mm`（可选）：经独立腕部实测面片和原始支撑点共同核实的固定相机孤立回波坐标，最多 16 个。仅说明原分割的孤点有连续表面支持，不证明物品身份、夹持或净空；不从规划点云删除。归属不清仍只返回 `visible_patch` 或拒绝。
- `suggest_grasps` 严格布尔，默认不生成建议。仅显式打开时增加 `geometry.grasp_suggestions`，包括 CLI `--brief`；用本次分析的完整区域与局部障碍计算，返回 0–8 个 `{xyz_mm,rpy_deg,opening_mm,expected_width_mm}`，可原样交给同帧 `evaluate_grasps`。证据弱、仅局部可见且归属不明或无候选返回 `[]`。不触发额外近拍，不选臂、不做 IK、不生成程序。
- `POST /api/inspect_grasps`：参数同批量评估，另加 `target_uv`。这是运动指令，明确授权指定空臂双视点近拍后回位，无夹取。检查前后场景，返回 `inspection.frame_id` 作为原注册照片的新令牌；旧 ID 失效。仅新 ID 的评估及程序预检叠加腕部证据，换图/复位/提交执行即丢弃。该帧不可再次近拍。
- 失败时 `failure_phase` 区分 `preflight`、`execution`、`inspection`、`verification`。已知时提供 `failed_stage,failed_arm,failed_index,failed_waypoint_idx`（从 0 起），几何接触附 `collision.parts,tcp_mm`（涉事机器人 TCP，非物体真值）。`steps` 只含已进入实动的阶段；`last_stage` 不能代替 `failed_stage`。CLI 评估、预览及显式近拍默认存档，`--brief` 可返回精简摘要；批量结果需看 `passed_indices`。
