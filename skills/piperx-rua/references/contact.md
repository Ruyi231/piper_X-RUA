# 推移与按压（不抓取）

仅明确授权才操作。`scenes` 查询任务说明；`state` 核对当前场景和授权臂，**不自行 reset**。复用 `RUA_FRAME` 或空闲时的 `look`。推盘/拨滑块用 `push`；顺序按钮用 `press`。不要调用 `tidy-item`、`close`、`assert_grasp` 或逐步试探。

1. 在同一头图看清目标、方向与终点，用 `pixel2world --frame-id … --cam head_overview --u … --v …` 测目标顶面中心 `surface_xyz_mm`，再测终点。必要时用 [测量](perception.md) 的 `measure` 或 `cloud` 看轮廓、桌高和基座。不能把目标中心当成水平推移时的 TCP 终点。
2. 每个授权臂先 `gripper set` 到 0 mm（仅收拢空爪），再 `move_arc` 以 `[0,0,0]` 竖直姿态到接触前的位置。每个 `push` 或 `press` 自带脱离段，不重复下发。`surface_xyz_mm` 是三维可见证据，`target_xyz_mm` 是 Agent 规划的 TCP 最远端。必须是真实测量值，不用名称推断位置。
3. `push`：按绿色目标与箭头确认方向。沿目标中心线测出运动方向上的物体半宽。收拢的指垫在 X、Y 两侧各伸出约 12、8 mm。接近点在物体后侧边缘之外再留指垫半宽和 12–22 mm；推移终点是目标中心减去物体半宽及指垫半宽。TCP 高度选择顶面下约 4–7 mm，保持同高，核对底端（TCP 下 10 mm）不碰桌面和底座。推程 10–200 mm，推后沿原路退最多 18 mm。
4. `press`：从顶面正上方约 25 mm 处竖直下压，指垫底端比 TCP 低 10 mm，按机械行程选择 TCP 最低点。当前弹簧按钮行程 12 mm，可在实测顶面 Z 减 1 mm 处折返。回到接近点后才能转移。蓝→橙按顺序写在同一程序；只获单臂授权时用该臂串行完成，不能擅自启用另一臂。

```python
# 所有变量来自当帧测量与 Agent 的几何计算；只构建候选，不执行。
actions = [
    dict(type='gripper', action='set', opening_mm=0, arm=arm),
    dict(type='move_arc', target_xyz_mm=entry, target_rpy_deg=[0, 0, 0], arm=arm),
    dict(type=kind, surface_xyz_mm=surface, target_xyz_mm=limit, max_speed_mps=0.04, arm=arm),
]
programs = [dict(actions=actions, finish='home')]
```

按 [整案比较](compare.md) 在同帧预检，跳过抓取选区分析，检查 `runtime_checks` 中的 `contact`，整案只发一次。`finish` 与预检保持一致。成功后看新图；核对接触样本和脱离反馈。两张静态图片不能证明按键顺序；不确定时只报告观测到的动作，不宣称任务已验收。遇到拒绝、失联或急停按 [恢复规则](recovery.md) 停止。
