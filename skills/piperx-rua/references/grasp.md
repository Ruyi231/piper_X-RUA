# 指定抓取方式

在仓库根目录，`$py = '.\.venv\Scripts\python.exe'`，`$cli = '.\skills\piperx-rua\cli.py'`。

## 已授权的单件抓放：tidy-item

```powershell
& $py $cli tidy-item --brief --scan auto --frame-id $id --target $u $v --destination $du $dv
```

- `--scan auto` 仅用于授权的抓放；不用于只看图。目标较远、可见像素少、盒沿遮挡、指定 `--part handle` 或初始分割/夹姿证据不足时，SDK 会在同一请求内先移动一只空臂，从两个近距离视点测深并回位，再规划抓取。`--arm` 同时限制观察和执行；`--scan off`（省略参数的默认值）禁止额外观察，`always` 强制近拍。`look`、`observe`、`measure`、`cloud`、`preview`、`compare-programs` 均不扫描或移动。
- 仅提交一次，不重复发 `look` 干扰旧帧。`inspection.reason=sufficient` 表示未补拍；`inspection.views` 列出视角和目标点贡献。若 `steps` 含 `inspect`/`scan_return`，即使后续规划失败，手臂也已执行过观察动作。场景变化、无有效腕部证据、碰撞或急停即停止，禁止自动重试。成功查看摘要 `image` 并核对 `confirmed`，不要仅凭抓取状态判断。
- 从低盒取物时，点物体可见表面中央，不要点盒底。图中应能看到物体周围的底面及留给两指的间隙；以同帧空桌面为落点。服务按测得的支撑面和盒沿自动调整高度，无需另发抬升命令。
- `SEGMENTATION_FAILED` 表示无法分离目标或支撑面，`GRIPPER_CLEARANCE` 表示缺少可对夹的空间或支撑，`INVALID_DESTINATION` 表示落点不合适。报告具体原因，不绕过预检。
- `--arm auto|left|right` 默认 `auto`，允许必要时让空闲臂先避让、结束后恢复；`--no-home` 会把它留在避让位。用户指定手臂时按要求传入，此时另一臂不动。`--part body|auto|handle` 默认 `auto`；明确要求杯把时必须传 `--part handle`，无解也不得改抓杯身。
- `--strategy auto|top|tilted|side` 默认自动。`--clearance` 默认 80 mm，携带时保持抓取姿态，松爪后回当前场景初始 TCP；`--no-home` 仅垂直退出。仅在允许改变负载方向时用 `--allow-reorient`。

详细字段见本次回执对应的 [诊断](recovery.md)。指定角度、轨迹或只取紧密嵌套的内容物时，按 [程序](trajectory.md) 处理，不能改抓容器。

## 自定义夹姿

先按 [目标分析](perception.md) 用一次 `analyze-region --scan auto` 并指定获准的观察臂；只读或禁止近拍用 `--scan off`。已有结果直接复用 `frame_id` 和 `geometry.bands`，不逐个高度试拍。

- Agent 自选姿态：按图和测量提出 1–32 个同臂候选（不同高度、角度、预开度），以 `[{"xyz_mm":[...],"rpy_deg":[...],"opening_mm":...}]` 经 stdin 传 `evaluate-grasps --arm left --frame-id $id --candidates -`。`expected_width_mm` 仅为可选净空参考，默认省略。只看 `evaluations` 各项 `ok`；顶层 OK 不是抓取许可。按 `obstruction.part/xyz_mm/tcp_bounds_mm` 调整，勿缩小估宽绕过检查。这只筛选夹姿；随后按 [完整方案对比](compare.md) 用 `compare-programs` 比较包含后续路径与接手的完整程序。
- `inspect-grasps` 仍是会移动的兼容命令，不作为分析后的补拍或失败回退。已获腕部证据时复用其返回帧，失败、取消或未知立即停，不重发。
