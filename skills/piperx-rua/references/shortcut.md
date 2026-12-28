# 兼容快捷抓放（仅用户明确要求快捷时）

普通抓放不走此入口。快捷会委托旧规划器；仅用户明确要求快捷、授权本次实动且所有约束都能表达时，才从下列命令中选一个，**只提交一次**。不得作为预检拒绝、缺证据或实动失败的替代。要求具体姿态、路径或交接时用 [Agent 程序](trajectory.md)。

- 复用本轮有效帧，在头图选可见目标表面和空闲落点，避开边沿和遮挡。Agent 指定获准的 `$arm`（`left` / `right`）。命令前缀见技能入口，不用名称查位。两者均在动作前预检，不另发试抓。
- `tidy-item --brief --frame-id $id --arm $arm --target $u $v --destination $du $dv --scan off`。仅近拍也获准且未补拍过时，可改为 `--scan auto`；可能先移动观察再回位。检查 `ok`、`confirmed` 均真并查看 `image` 核对终态。
- `pick-place --frame-id $id --arm $arm --target $u $v --destination $du $dv` 不加 `--brief`。检查完整回执和验收图；无图或终态不明不得声称成功。
- 指定部位时传对应 `--part handle|body`，不擅自换部位。需要限定收尾时传 `--finish`；不得擅自旋转负载。任何失败、超时、急停或结果未知立即按 [停止规则](recovery.md) 停止，不重发、不切换命令、不解锁。
