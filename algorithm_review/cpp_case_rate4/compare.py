import json,csv
from pathlib import Path
p=Path('algorithm_review/cpp_case_rate4')
r=json.loads((p/'result.json').read_text(encoding='utf-8-sig'))
a=list(csv.DictReader((p/'curve_dense.csv').open()))
a=[{k:float(v) for k,v in row.items()} for row in a]
peak=max(a,key=lambda x:abs(x['curvature_rate']))
k=max(a,key=lambda x:abs(x['curvature']))
arc=[{k:float(v) for k,v in row.items()} for row in csv.DictReader((p/'curve_arc.csv').open())]
e={'length_dense':a[-1]['arc_length'],'length_arc':arc[-1]['arc_length'],'max_curvature_dense':k['curvature'],'max_rate_dense':abs(peak['curvature_rate']),'max_rate_arc':max(abs(x['curvature_rate']) for x in arc),'peak_rate_u':peak['u'],'native_validation_rate':r['rate']}
(p/'comparison.json').write_text(json.dumps(e,indent=2),encoding='utf-8')
text=f'''# 开发人员截图与当前 C++ 对比

截图：起点 (0,0,0°)，终点 (1,1,90°)，五次 B 样条，10 个控制点。曲率上限 5，弧长曲率变化率上限 4（并非此前测试的 5）。

仅将原生测试驱动的 max_curvature_rate 从 5 改为 4 后重新生成；未修改求解器和曲率公式，未修改前端默认参数。测试驱动新增可选末尾参数用于复现。

| 指标 | 开发人员截图 | 本次 C++（上限 4） | 上次 C++（上限 5） |
|---|---:|---:|---:|
| 长度 m | 1.713 | {e['length_dense']:.9f} | 1.690262260 |
| 最大绝对曲率 m⁻¹ | 1.981390 | {k['curvature']:.9f} | 1.595871016 |
| 最大绝对变化率 m⁻² | 4.014490 | {e['max_rate_dense']:.9f} | 5.002310133 |

本次与上次最大值均为 20001 点密集参数采样结果。截图采样方法及全精度数据尚未提供，因此截图末位数值差异不能确定归因。

截图控制点只有三位小数，本次控制点按同样精度逐项吻合：

```text
'''
for i,(x,y) in enumerate(r['control_points']):text+=f'P{i}: ({x:.3f}, {y:.3f})\n'
text+='''```

节点： [0,0,0,0,0,0,0.2,0.4,0.6,0.8,1,1,1,1,1,1]。截图未显示节点序列，无法仅凭截图确认对方使用的节点。

核心结论：本次实际重跑足以说明上限配置差异能够解释主要结果差异，不支持据此认定曲率公式不同。更低的变化率上限约束曲率随弧长变化的快慢，并不保证峰值曲率更低；本例优化结果的曲率峰值反而升高。

原生验收包含 2% 容差，配置 4 时接受阈值为 4.0801。截图最大变化率 4.014490 超过严格 4，但小于用户当前要求的 5；截图最大曲率 1.981390 也小于 5。这说明该截图候选曲线在其显示采样点上满足 5/5。采样检查不等同于连续区间严格认证。

复现命令：

```text
algorithm_review/native_build/Release/native_probe.exe 0 0 0 1 1 1.5707963267948966 10 algorithm_review/cpp_case_rate4/curve 4
```

完整全精度控制点见 curve_controls.csv，原生输出见 curve_arc.csv，20001 点解析导数见 curve_dense.csv。
'''
(p/'COMPARISON.md').write_text(text,encoding='utf-8')
print(json.dumps(e,indent=2))
