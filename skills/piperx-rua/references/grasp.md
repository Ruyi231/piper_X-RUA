# 从可见几何选夹姿

普通和复杂抓取都按 [目标分析](perception.md) 复用本轮返回的 `frame_id` 和 `geometry`。按图辨认物品与指定部位，不能把最高点、邻近物或支撑面当抓取目标。只取内容物时不得改抓容器。无可靠证据即停。

1. Agent 在获准臂中按可达方向、另一臂位置和后续搬运通道选臂。结合 `bands`、支撑和开口边界选两侧均有支撑的夹持部位。保留指定部位；未指定时可比较不同部位，不按名称套方案。
2. 自选 6DOF：`xyz_mm` 是 TCP 位置，`rpy_deg` 是外禀 XYZ 角。按旋转后工具局部 ±Y 对夹、−Z 接近，核对指垫、指杆、掌部和负载的扫掠净空。由可见截面决定预张开量 `opening_mm`，表面高度不是 TCP 高度。`geometry.grasp_suggestions` 如有也仅作参考，不能替换指定姿态。
3. 需要筛选时，同一臂一次传 1–32 个候选 `[{'xyz_mm': xyz, 'rpy_deg': rpy, 'opening_mm': opening}, ...]` 给 `rua.evaluate_grasps(frame_id, arm, candidates)` 或以 JSON 从 stdin 传 `evaluate-grasps --arm $arm --frame-id $id --candidates -`。只看各项 `ok`，按 `obstruction.part/xyz_mm/tcp_bounds_mm` 调整未限定的自由度。夹姿通过不保证整段可达。
4. `expected_width_mm` 仅为可选净空参考，默认省略，不能缩小估宽绕过检查。仅有明确保护下限时给 `close` 传 `min_opening_mm`。不预设夹紧开度，不补发闭爪。单侧受阻由控制器限力找正，空夹、持续受阻、过载或滑落即停。

将选定的完整 XYZ、RPY 和开度原样用于 [动作程序](trajectory.md)，按 [比较与提交](compare.md) 预检整案。不因离线拒绝再近拍，也不换用自动抓放。
