# 手动对焦拟合比较

按留一交叉验证（LOOCV）误差选择模型，避免仅凭训练误差选择过拟合曲线。1/3倍只有3个样本，不比较三参数模型。所有误差单位为镜头焦点值；最终控制值四舍五入为整数。

| 倍率 | 模型 | 训练RMSE | 留一RMSE | 选用 |
|---|---|---:|---:|---|
| 1 | linear | 2.62 | 11.45 | 是 |
| 1 | inverse_distance | 9.64 | 198.97 |  |
| 3 | linear | 6.24 | 23.65 | 是 |
| 3 | inverse_distance | 11.14 | 82.37 |  |
| 5 | linear | 151.17 | 287.45 |  |
| 5 | inverse_distance | 4.96 | 9.91 | 是 |
| 5 | power | 4.39 | 13.77 |  |
| 5 | shifted_inverse | 4.01 | 14.43 |  |
| 7 | linear | 307.36 | 634.01 |  |
| 7 | inverse_distance | 12.88 | 18.31 | 是 |
| 7 | power | 12.79 | 99.22 |  |
| 7 | shifted_inverse | 12.88 | 135.64 |  |
| 10 | linear | 516.80 | 1075.27 |  |
| 10 | inverse_distance | 54.19 | 161.00 |  |
| 10 | power | 17.97 | 155.11 |  |
| 10 | shifted_inverse | 12.26 | 153.74 | 是 |
| 12 | linear | 822.84 | 1698.47 |  |
| 12 | inverse_distance | 23.67 | 64.41 | 是 |
| 12 | power | 14.56 | 104.49 |  |
| 12 | shifted_inverse | 13.15 | 140.79 |  |

公式：linear=a+b*d；inverse_distance=a+b/d；power=a+b*d^(-c)；shifted_inverse=a+b/(d+c)。允许按同一模型向标定距离区间外推；区间内曲线要求为正且单调下降，外推值仍须通过正整数有效性校验。软件校验误差不代表实拍清晰度。
