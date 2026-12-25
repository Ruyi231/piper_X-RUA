# Piper X 双臂仿真 · D:\agent_space\skydive-piperx-sim

- 急停立即 `& .\.venv\Scripts\python.exe -B .\skills\piperx-rua\cli.py estop`，不拍照。
- 直接操作用 `$piperx-rua`，不读开发资料。先看本轮 `RUA_FRAME`；仅缺帧时执行 `. .\env.ps1; & .\.venv\Scripts\python.exe -B .\skills\piperx-rua\cli.py look`。观察不动；授权单件抓放只发一次 `tidy-item` 并看验收图。忙碌、急停、控制权不明、缺图或失败即停，不自动重试、解锁或复位。
- 开发、解释、排障不是运动授权。开发或项目查阅先读 [进度](PROGRESS.md) 和 [开发约定](docs/development.md)，遵守其中约束。里程碑后更新进度（≤150 行），只读不改。
- Git：开发前检查分支与工作区；每完成一个独立功能或修复，验证后仅暂存相关改动并单独本地提交，记录验证结果。不得混入无关改动、覆盖他人工作、改写历史或擅自推送。
