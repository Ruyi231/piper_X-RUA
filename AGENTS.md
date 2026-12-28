# Piper X 双臂仿真 · D:\agent_space\skydive-piperx-sim

- 急停立即 `& .\.venv\Scripts\python.exe -B .\skills\piperx-rua\cli.py estop`，不拍照。
- 直接操作用 `$piperx-rua`，不读开发资料。先看本轮 `RUA_FRAME`；仅缺帧时 `. .\env.ps1; & .\.venv\Scripts\python.exe -B .\skills\piperx-rua\cli.py look`。观察不动；Agent 按 RGB-D 选臂、部位、显式 6DOF 和整段动作，获授权且预检通过后仅执行一次。仅离线改案；忙碌、急停、权限不明、缺图或实动失败即停，不重发或解锁。
- 开发、解释、排障不是运动授权。开发或项目查阅先读 [进度](PROGRESS.md) 和 [开发约定](docs/development.md)，遵守约束。里程碑后更新进度（≤150 行），只读不改。
- Git：开发前检查分支与工作区；每项独立功能或修复须验证并记录结果，仅暂存相关改动、单独本地提交。禁混入无关改动、覆盖他人工作、改写历史或擅自推送。
