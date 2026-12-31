# GT10-R · 1:10 可跑四驱比例旅行车

**v1.1 装配修订**　8 个摆臂内耳之间开避空槽，前转向节在转向臂融合后贯穿加工轴承孔。静态数字试装仍发现摆臂外端与转向节、下臂与轮辋重叠，整车装配受阻。当前交付适合局部试件，请暂缓整车打印与通电。

**可 3D 打印的四轮双叉臂悬架 × 四驱轴传动 × 前桥舵机转向**

> **设计阶段交付｜可打印几何与数字验证**
> 本项目是一套原创的 1:10 比例 RC 旅行车底盘设计：四个车轮全部采用双叉臂，前桥带实体球铰与舵机转向，后桥外侧为 X 轴光销铰接，电机经中置传动轴驱动前后差速器。
> 本仓库交付 **18 种 / 24 件可打印零件、逐件与 4 盘 3MF、STL、预览图、间隙/运动学校验数据、打印与装配指南、可复现脚本**。
> **尚未实机打印或实车跑动**；3MF 是几何文件，不是切片工程/G-code，详见[范围与限制](#范围与限制)。

![GT10-R 全车 3/4 前视渲染](GT10-R_1-10_RC_Touring_Car/Preview/01_Full_Roller_3Q_Front.png)

## 直接使用

| 我想…… | 打开 |
|---|---|
| **查看全套拼盘** | [`3MF/GT10_Plate_01_Deck_230x230.3mf`](GT10-R_1-10_RC_Touring_Car/3MF/GT10_Plate_01_Deck_230x230.3mf)、[`Plate_02`](GT10-R_1-10_RC_Touring_Car/3MF/GT10_Plate_02_Subframes_230x230.3mf)、[`Plate_03`](GT10-R_1-10_RC_Touring_Car/3MF/GT10_Plate_03_Arms_Uprights_230x230.3mf)、[`Plate_04`](GT10-R_1-10_RC_Touring_Car/3MF/GT10_Plate_04_Rims_Bellcrank_Splices_230x230.3mf)（4 盘，230×230 mm） |
| 只补打某个零件 | [`3MF/` 内 18 个单件 3MF](GT10-R_1-10_RC_Touring_Car/3MF) 或 [`STL/`](GT10-R_1-10_RC_Touring_Car/STL)；文件与数量见[打印件清单](GT10-R_1-10_RC_Touring_Car/Docs/Design_and_Print_Guide.md#1-打印件清单) |
| 了解怎么切片、选材、装配、调间隙 | **[中文设计/打印/装配指南](GT10-R_1-10_RC_Touring_Car/Docs/Design_and_Print_Guide.md)** |
| 买哪些标准件/电子件 | [BOM 与采购建议](GT10-R_1-10_RC_Touring_Car/Docs/BOM.md)（硬件是参考包络，采购前必须实测实物） |
| 看验证了什么、没验证什么 | [验证摘要](GT10-R_1-10_RC_Touring_Car/Docs/Validation_Summary.md) · [JSON 原始报告](GT10-R_1-10_RC_Touring_Car/Docs/GT10_clearance_motion_report.json) · [网格校验](GT10-R_1-10_RC_Touring_Car/Docs/GT10_mesh_validation.json) |
| 看外观与结构 | [`Preview/` 6 张渲染](GT10-R_1-10_RC_Touring_Car/Preview)：[无胎壳悬架与转向](GT10-R_1-10_RC_Touring_Car/Preview/06_Suspension_Chassis_NoTyres.png)、[前桥转向细节](GT10-R_1-10_RC_Touring_Car/Preview/05_Front_Steering_Detail.png)、[仅打印件](GT10-R_1-10_RC_Touring_Car/Preview/03_Printed_Parts_Only.png)、[无胎轮端/传动细节](GT10-R_1-10_RC_Touring_Car/Preview/04_Rolling_Gear_NoTyres.png) |
| 自己重算/重导出 | [`BuildScripts/`](BuildScripts) 与[从源码复现](#从源码复现) |

## 设计一览

| 项目 | 数值 / 方案 |
|---|---|
| 比例与用途 | 1:10 比例四轮驱动（4WD）可跑 RC 旅行车底盘；轻载展示/低速验证优先 |
| 悬架 | **四轮双叉臂**；刚性平行四边形，轮跳时外倾基本不变；前桥含实体打印球铰，后桥外侧为 X 轴铰接 |
| 转向 | 前桥单舵机 + 中央钟形摇臂（bellcrank）+ 推杆 + 左右拉杆；**前导转向臂**，后移式 T 点，给轮缘/拉杆留出空间 |
| 减振 | 每角一支独立弹簧减振器（4 支），参考包络：静止眼距 **54.34 mm**；下臂 ±8° 建模行程对应眼距约 **52.67–56.02 mm** |
| 传动 | 3650/540 级电机横置于后轴前 → 20T 小齿 / 50T 大齿（m0.8，2.5:1）→ 中央传动轴 → 前后差速器 → 四轮狗骨/轮轴 |
| 主尺寸 | 轴距 **256 mm**；轮心轮距 **174 mm**；整车宽约 **200 mm**；长宽高约 **333 × 200 × 82 mm**（不含车壳/尾翼） |
| 轮端 | 胎 **Ø64 × 26 mm**（购件）；打印轮辋 **Ø52 × 26 mm**，10 辐，12 mm 六角座（对边 12.2 mm 打印槽） |
| 打印件 | **18 种 / 24 件**：1 主底板 + 2 副车架 + 4 拼接梁 + 8 A 臂 + 4 转向节 + 1 钟形摇臂 + 4 轮辋 |
| 切片盘 | **4 盘 230×230 mm**；盘 01→04：底板、副车架、臂/转向节、轮辋/摇臂/拼接梁 |
| 建议材料 | 底板/副车架/A 臂/转向节：PA6-CF 或 PETG-CF；轮辋/拼接梁：PETG、PA6-CF 或耐磨树脂。**PA12/PA6 类工程尼龙、PETG-CF、PC 等更适合功能验证**；PLA 仅建议做外观/尺寸试装，不适合作为前球铰弹性卡扣的最终材料 |
| 建议工艺 | 0.4 mm 喷嘴，0.16–0.20 mm 层高，4 圈壁，≥4–5 层实心顶/底，填充 35–60%（结构件）；所有 FDM 间隙需用试片标定 |

## 已验证的数字结果

以下结果来自 `Docs/GT10_clearance_motion_report.json`、`Docs/GT10_mesh_validation.json` 与 3MF 回读校验；是**设计阶段几何/运动学结果**，不是实机签核。

| 检查项 | 结果 |
|---|---|
| 18 种打印件网格 | 全部 **watertight（封闭流形）**、正向体积、**单一连通体**；18 种单件净体积 **393.92 cm³**，按数量计 24 件总净体积 **456.74 cm³** |
| 3MF | 18 个单件 + 4 个拼盘，Core 1.0、毫米单位；单件与拼盘全部回读为正确几何；各盘长宽 ≤ **192.0 × 170.1 mm**、最高 **76.0 mm**（均 < 230×230） |
| 前/后悬架运动学 | 下臂 −8°…+8° 扫掠：轮心竖直行程 **−3.62 … +3.62 mm**（总约 7.24 mm，全尺寸等效约 72 mm）；下臂半径 26 mm；减振器眼距 **52.67 ← 54.34 → 56.02 mm** |
| 前轮转向 | 舵机几何可行范围 **±44°**（尝试 ±45° 时超出）、建议首次通电 EPA **±30°**；表中 ±40° 时仍满足拉杆长度闭合，最大建模主销转角 **22.42°**、最大前轮转角 **21.84°**（该模型接近过中心奇点，不应使用到极限） |
| 打印球铰 | 球 Ø6.80、球窝 Ø7.10（单边名义间隙 0.15 mm）、喉口 Ø6.40、卡入设计过盈 0.40 mm、近似摆角上限 24.04°；属于**弹性卡入式实验结构**，需按实际材料/打印机做 A/B 试件 |
| 轴/孔配合 | A 臂内枢轴：Ø3.40 打印孔对 Ø3.0 销/螺钉杆（单边 0.2 mm）；后桥外铰同样；钟形摇臂轴类似；轮毂 Ø10 轴承位按过盈/胶接调整 |
| 3MF 使用边界 | 文件为纯几何，不含打印温度、流量、支撑、裙边、G-code 或打印机配置；**未在 Bambu Studio 内进行切片/打印验证** |

完整数据、各硬点/配合与说明见[验证摘要](GT10-R_1-10_RC_Touring_Car/Docs/Validation_Summary.md)。

## 预览

| 无胎壳：悬架、转向、四驱 | 打印件阵列 |
|---|---|
| ![无胎壳总成](GT10-R_1-10_RC_Touring_Car/Preview/06_Suspension_Chassis_NoTyres.png) | ![仅打印件](GT10-R_1-10_RC_Touring_Car/Preview/03_Printed_Parts_Only.png) |
| **前桥转向细节（前导转向臂）** | **轮端/传动细节** |
| ![前桥转向](GT10-R_1-10_RC_Touring_Car/Preview/05_Front_Steering_Detail.png) | ![轮端细节](GT10-R_1-10_RC_Touring_Car/Preview/04_Rolling_Gear_NoTyres.png) |

渲染由仓库内 `BuildScripts/softrender.py` 对实际网格进行光照合成，不是 SolidWorks 截图；银色/黄色/黑色等颜色用于区分职责，不代表真实材料颜色或强度。

## 仓库结构

```text
README.md                         本文件
BuildScripts/                     可复现的几何/导出/校验/渲染脚本 + requirements.txt
GT10-R_1-10_RC_Touring_Car/
  3MF/                            18 个单件 + 4 个 230×230 拼盘（打印方向、mm）
  STL/                            18 个已朝向打印平台的 STL（毫米）
  Source/CAD_world/               18 个世界坐标 STL（装配位置/原始设计姿态）
  Preview/                        6 张总成/细节/打印件渲染 PNG
  Docs/
    Design_and_Print_Guide.md     原理、打印件清单、切片/材料/装配/调校指南
    BOM.md                        打印件 + 参考采购硬件/电子件 + 采购核对点
    Validation_Summary.md         数字验证摘要、配合表、限制与测试顺序
    GT10_clearance_motion_report.json  间隙/运动学/转向/球铰/配合原始报告
    GT10_mesh_validation.json     18 件网格统计、盘布局、哈希
```

## 从源码复现

需要 Python 3.11+（开发环境 3.13）。脚本只用 CPU，无需 SolidWorks：

```powershell
python -m pip install -r BuildScripts/requirements.txt
python BuildScripts/gt10_hardware.py       # 重建参考硬件/电子包络
python BuildScripts/gt10_export.py         # 重建打印件、STL、3MF 与网格校验
python BuildScripts/gt10_validation.py     # 重算悬架/转向/配合/网格摘要
python BuildScripts/check_assembly.py      # 回读交付，检查贯穿销和轴承通道
python BuildScripts/render_gt10.py         # 重渲 Preview（较慢，约 1 分钟）
```

在 `BuildScripts/` 所在的仓库根目录运行即可（脚本通过自身位置推导工程目录）。依赖：`numpy`、`trimesh`、`manifold3d`、`Pillow`、`networkx`。

**与 SolidWorks 展示模型的关系**：先前的 `991_GT3R_Front_Suspension_1-18` 是为外观展示制作的单角静态/简化可动 SolidWorks 工程，**不是**本 RC 工程的可打印来源，两者不混用。GT10-R 是为可跑 RC 底盘重新做参数化实体建模、分件、间隙设计与数字验证的独立工程；本仓库不包含也不冒充保时捷原厂 991 数据或 CAD。

## 范围与限制

- **没有实物样机**：未完成 FDM/SLS 实机打印、试装、舵机/电机/电调通电、跑动、刹车、碰撞、疲劳或温升测试。所有“通过”仅表示数字几何/运动学检查通过。
- **不承诺可直接下地竞赛**：球铰卡扣、轴承压配、前悬架载荷、传动轴/差速器座、减振器安装点均需首件验证与必要的加强；用于跑动前必须做低速台架/逐步加载测试。
- **采购件是参考包络**：电机、舵机、电调、电池、差速器、狗骨、轴承、避震、轮胎/轮辋和紧固件在脚本中是尺寸参考，不是指定型号；请以实物卡尺校核，不要盲目按渲染下单。
- **未做全场景自动碰撞扫掠**：已做各轮跳/转向链的运动学闭合、关键配合间隙和轮内空间计算；与车壳、线束、电池膨胀、实物球头护套等的间隙需实装确认。
- **舵机角度**：`±44°` 是几何可行包络，不是推荐工作角；首次通电用 `±30°` 甚至更小 EPA，确认无机械顶死再调整，并使用舵机保护/限位。
- **不是 991 复刻**：GT10-R 是原创 RC 比例底盘设计，不包含保时捷商标、车身外形复刻或原厂硬点；若做车壳请自行解决授权。
- **安全**：LiPo 电池须用合规充电器、平衡充电并远离可燃物；RC 底盘需在无人区低速试跑，避免夹伤/碰撞。打印件与电子产品均不应给儿童单独使用。

详细限制与首件验证顺序见[设计/打印/装配指南](GT10-R_1-10_RC_Touring_Car/Docs/Design_and_Print_Guide.md#8-首件验证与调校顺序)。

## 版本

- `v1.0`（2026-12-31）：GT10-R 数字设计首发。GT10-style 独立 RC 工程；18/24 打印件、4 盘、悬架/转向数字验证、文档与发布脚本。

- v1.1 修订的 10 个零件均在第 3 盘。旧版预览图仅作结构示意。[装配干涉报告](GT10-R_1-10_RC_Touring_Car/Docs/GT10_assembly.json)
