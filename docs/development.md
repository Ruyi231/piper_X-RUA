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

## 会话约定

开始开发或项目查阅前读取根目录的 `PROGRESS.md`（如存在）；完成实质里程碑后更新现有进度文件；只读任务仅查阅。每个阶段结束时由主代理核对验证结果，保持进度文件不超过 150 行。
