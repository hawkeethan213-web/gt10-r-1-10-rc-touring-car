# GT10-R 1.2 · 双速比四驱旅行车

**数字样车｜1:10 轴传动四驱 · 双叉臂 · 双孔高位转向**

![数字样车总成](GT10-R_1-10_RC_Touring_Car/Preview/01_Full_Roller_3Q_Front.png)

同一只钟形摇臂，移动一个 M3 输入球头并调推杆，无需更换舵机臂或左右拉杆。舵机 +30° 时，前轮平均绝对转角从 Sport 的 11.64° 变成 Fine 的 7.36°，降低 36.8%。这是机械响应变化，不是实测圈速或扭矩提升。

![双孔位置与轮角响应](GT10-R_1-10_RC_Touring_Car/Preview/07_Dual_Ratio.png)

[v1.2 备料表](GT10-R_1-10_RC_Touring_Car/Docs/Parts_v12.md) · [四盘与单件 3MF](GT10-R_1-10_RC_Touring_Car/3MF) · [装配与硬件变更](GT10-R_1-10_RC_Touring_Car/Docs/Design_and_Print_Guide.md) · [验证及限制](GT10-R_1-10_RC_Touring_Car/Docs/Validation_Summary.md) · [七张图](GT10-R_1-10_RC_Touring_Car/Preview) · [v1.1 基线](https://github.com/hawkeethan213-web/gt10-r-1-10-rc-touring-car/tree/b46cc826fc4684ef6bd3bbe52e02dfcc4b9b2258)

改版消除了指定打印件静态重叠，并验证了离散联合姿态。轴距按 X=±128.5 实算为 257 mm；轮距 188 mm，胎外宽 214 mm。旧 200 mm 车壳不要直接套用。硬件仍为参考包络，需先试印一角并逐项校准。未实机切片、装车或路试。

## 复现

在仓库根目录执行（Python 3.13，CPU）：

```powershell
python -m pip install -r BuildScripts/requirements.txt
python BuildScripts/gt10_hardware.py
python BuildScripts/gt10_export.py
python BuildScripts/gt10_validation.py
python BuildScripts/check_assembly.py
python BuildScripts/check_motion.py
python BuildScripts/release_checks.py
python BuildScripts/render_gt10.py
```

要保留原版对照，请在 check_assembly.py 后追加 `--baseline ../gt10-r-v1.1/GT10-R_1-10_RC_Touring_Car`，指向独立检出的旧交付目录。量规、网格和连杆包络分别见报告；不能用闭合方程替代碰撞与强度检查。
