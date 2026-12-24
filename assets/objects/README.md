# 外部刚体资产

## Google Scanned Objects

仅下载 [Kevin Zakka 的 MJCF 仓库](https://github.com/kevinzakka/mujoco_scanned_objects/tree/6ff8d275cebfd5b47e49685e3cfbe64b20e49a3c) 中指定的 5 个对象。原始模型、贴图：Google Scanned Objects，Downs 等，2022，[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)；上游 MJCF：[MIT](gso/LICENSE)。上游目录、提交、变换、质量和逐文件 SHA-256 见 [清单](gso/PROVENANCE.json)。

```powershell
# 在 D:\agent_space\skydive-piperx-sim 下运行，已有资产无需联网
. .\env.ps1
.\.venv\Scripts\python.exe scripts/fetch_gso_objects.py --offline  # 校验原件并重新封装
.\.venv\Scripts\python.exe scripts/fetch_gso_objects.py            # 联网按需补缺、修复原件并重新封装
```

|ID|物体|Y 向包围宽度 mm|质量 g|场景|
|---|---|---:|---:|---|
|cocoa|黄色可可粉罐|37|90|分拣|
|blue_mug|蓝绿马克杯|63|115|分拣|
|orange_figure|橙色机器人|43|85|分拣|
|chocolates|巧克力礼盒|49|80|交接|
|teal_bowl|浅蓝碗|74|90|备用，不加入当前场景|

每个 `gso/<id>/` 原样保存 `upstream.xml`、带 UV 的 `model.obj`、`texture.png` 与 32 个凸分解网格。派生 `model.xml` 统一缩放、调整朝向、以全部网格最低点为基准留出 2 mm 间隙。视觉网格无碰撞，透明凸体负责接触；使用包围盒近似惯量，避免重叠凸体重复计重。质量和惯量是仿真设置，不是实测值。仅 `shared/objects.py` 指定的物体会随场景载入。

## 自定义模型

- `meshes/`：带 UV 的 OBJ 网格，坐标单位米；另备低面数凸碰撞体。
- `textures/`：对应 PNG，使用同名文件，例如 `part.obj` / `part.png`。

接入时在 `sim/scene_builder.py` 的 asset 中注册 mesh、2d texture 和 material，视觉与碰撞几何分离；显式指定质心、惯量和质量，并登记来源和许可。此目录不会自动加载未知文件。
