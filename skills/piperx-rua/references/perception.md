# 同帧测量（只读）

在仓库根目录，`$py = '.\.venv\Scripts\python.exe'`，`$cli = '.\skills\piperx-rua\cli.py'`。

先打开本轮照片。若另一臂已获授权且完成避让，先用 `look` 获取新帧，不重复避让。原图上选择像素范围，所有测量使用同一 `$id`。`measure` 返回选区内可见点的最小值、最大值、中位数与跨度；不是实例分割，不包含被遮挡部分。测量细窄盒沿用 `measure --stride 1`，不必手动拆分大选区。`cloud` 额外返回一一对应的 `uv` 和 `xyz_mm`，超过 4096 个有效点时自动抽样并标记 `downsampled=true`。统计量来自全部 `valid_count` 个有效点，不要用抽样数组替代完整测量。可用 `--cam table_side` 换视角，像素也必须相应重选。先测支撑面、杯沿和目标露出部分，再用 `--z-range` 限定世界 Z 范围，避免把其他物体误算进宽度。

```powershell
& $py $cli measure --frame-id $id --roi $u0 $v0 $u1 $v1 --stride 2
& $py $cli cloud --frame-id $id --roi $u0 $v0 $u1 $v1 --stride 1 --z-range $low $high
& $py $cli pixel2world --frame-id $id --cam head_overview --u $du --v $dv
```

优先 `measure`，只在需要逐像素数据时取 `cloud`，在本地筛选后再看必要数据。深度是表面而非质心，禁止从真值定位。无效深度、缺图、过期或证据矛盾即停。仅需要腕图或完整标定时才用 `observe --grid` 代替 `look`；拍新照会使原帧失效。
