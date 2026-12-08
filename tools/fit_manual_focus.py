#!/usr/bin/env python3
"""Compare calibration models using leave-one-out validation; regenerate YAML/report."""
from pathlib import Path
import numpy as np
import yaml
from scipy.optimize import curve_fit
DATA = {
 1: ([1,5,7], [29227,29150,29120]),
 3: ([3,7,10], [39907,39804,39750]),
 5: ([1.6,2,4,7,10], [45561,45354,44899,44710,44633]),
 7: ([1.6,3,5,7,10], [48508,47511,47099,46884,46729]),
 10: ([1.6,3,5,7,10], [48972,47365,46480,46102,45818]),
 12: ([1.6,3,5,7,10], [47356,44779,43516,43017,42605]),
}
def fit(model, x, y):
 if model in ('linear', 'inverse_distance'):
  v = x if model == 'linear' else 1/x
  return np.linalg.lstsq(np.column_stack([np.ones(len(x)), v]), y, rcond=None)[0]
 # Three-parameter nonlinear models are compared only with five samples.
 f = FUNCTIONS[model]
 initial = [min(y)-1000, 2000, 1] if model == 'power' else [min(y)-1000, 2000, 0]
 bounds = ([-1e6,0,0.05],[1e6,1e6,5]) if model == 'power' else ([-1e6,0,-0.9*min(x)],[1e6,1e6,20])
 return curve_fit(f,x,y,p0=initial,bounds=bounds,maxfev=30000)[0]
FUNCTIONS = {
 'linear': lambda d,a,b: a+b*d,
 'inverse_distance': lambda d,a,b: a+b/d,
 'power': lambda d,a,b,c: a+b*d**(-c),
 'shifted_inverse': lambda d,a,b,c: a+b/(d+c),
}
def main():
 root=Path(__file__).resolve().parents[1]
 rows=[]; tables=[]
 for zoom,(dist,pos) in DATA.items():
  x=np.array(dist,dtype=float); y=np.array(pos,dtype=float); candidates=[]
  for model in FUNCTIONS:
   if len(x)<5 and model in ('power','shifted_inverse'): continue
   c=fit(model,x,y); prediction=FUNCTIONS[model](x,*c)
   grid=FUNCTIONS[model](np.linspace(min(x),max(x),1000),*c)
   if not np.all(np.isfinite(grid)) or np.any(np.diff(grid)>=0) or min(grid)<=0: continue
   errors=[]
   for i in range(len(x)):
    keep=np.arange(len(x))!=i
    cc=fit(model,x[keep],y[keep])
    errors.append(float(FUNCTIONS[model](x[i],*cc)-y[i]))
   cv=float(np.sqrt(np.mean(np.square(errors))))
   rmse=float(np.sqrt(np.mean((prediction-y)**2)))
   candidates.append((cv,model,c,rmse))
  winner=min(candidates,key=lambda t:t[0])
  for cv,model,c,rmse in candidates:
   rows.append(f'| {zoom} | {model} | {rmse:.2f} | {cv:.2f} | {"是" if model==winner[1] else ""} |')
  cv,model,c,rmse=winner
  tables.append(dict(zoom_level=zoom, samples=[dict(distance_m=float(d),focus_position=int(v)) for d,v in zip(x,y)],fit=dict(model=model,coefficients=[float(v) for v in c],distance_min_m=float(min(x)),distance_max_m=float(max(x)),training_rmse=rmse,loo_rmse=cv)))
 (root/'config/manual_focus_calibration.yaml').write_text(yaml.safe_dump(dict(version=1,distance_metric='xy',rounding='nearest_integer',out_of_range_policy='extrapolate',unsupported_zoom_policy='reject',calibrations=tables),sort_keys=False))
 (root/'docs/manual_focus_model_comparison.md').write_text('# 手动对焦拟合比较\n\n按留一交叉验证（LOOCV）误差选择模型，避免仅凭训练误差选择过拟合曲线。1/3倍只有3个样本，不比较三参数模型。所有误差单位为镜头焦点值；最终控制值四舍五入为整数。\n\n| 倍率 | 模型 | 训练RMSE | 留一RMSE | 选用 |\n|---|---|---:|---:|---|\n'+'\n'.join(rows)+'\n\n公式：linear=a+b*d；inverse_distance=a+b/d；power=a+b*d^(-c)；shifted_inverse=a+b/(d+c)。允许按同一模型向标定距离区间外推；区间内曲线要求为正且单调下降，外推值仍须通过正整数有效性校验。软件校验误差不代表实拍清晰度。\n')
if __name__=='__main__': main()
