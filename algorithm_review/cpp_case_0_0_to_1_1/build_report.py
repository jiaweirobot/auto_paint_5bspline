import csv,json,math,subprocess
from pathlib import Path
out=Path('algorithm_review/cpp_case_0_0_to_1_1')
r=json.loads((out/'result.json').read_text())
rows=[{k:float(v) for k,v in row.items()} for row in csv.DictReader((out/'curve_dense.csv').open())]
# Reuse the independent basis-derivative definition, without executing the old case.
namespace={}
source=Path('algorithm_review/check_user_curvature.py').read_text(encoding='utf-8').split('js=')[0]
exec(source,namespace)
namespace['cp']=r['control_points']
errors=[0.,0.]
for row in rows[::20]:
 k,rate,_=namespace['state'](row['u'])
 errors[0]=max(errors[0],abs(k-row['curvature']))
 errors[1]=max(errors[1],abs(rate-row['curvature_rate']))
js="import {geometrySamples} from './typescript/integration/curve-diagnostics.mjs';console.log(JSON.stringify(geometrySamples("+json.dumps([dict(x=x,y=y) for x,y in r['control_points']])+",5,20001)));"
jrows=json.loads(subprocess.check_output(['node','--input-type=module','-e',js],encoding='utf-8'))
jerrors=[max(abs(a['curvature']-b['curvature']) for a,b in zip(rows,jrows)),max(abs(a['curvature_rate']-b['rate']) for a,b in zip(rows,jrows))]
peakK=max(rows,key=lambda v:abs(v['curvature']))
peakR=max(rows,key=lambda v:abs(v['curvature_rate']))
data=dict(degree=5,knots=namespace['k'],length=rows[-1]['arc_length'],sample_count=len(rows),sampled_max_curvature=peakK,sampled_max_rate=peakR,independent_basis_errors=errors,frontend_errors=jerrors,strict_rate_limit_pass=False)
(out/'verification.json').write_text(json.dumps(data,indent=2),encoding='utf-8')
table='| u | x (m) | y (m) | s (m) | 曲率 (m⁻¹) | dκ/ds (m⁻²) |\n|---:|---:|---:|---:|---:|---:|\n'
for v in rows[::1000]:table+='| '+' | '.join(f'{v[k]:.6f}' for k in ['u','x','y','arc_length','curvature','curvature_rate'])+' |\n'
controls='\n'.join(f'P{i}: ({x:.16g}, {y:.16g})' for i,(x,y) in enumerate(r['control_points']))
report=f'''# 最新 C++ 实际生成结果：起点 (0,0,0°)，终点 (1,1,90°)

## 结论

已重新编译并运行当前 TypeScript 封装使用的原生 C++ 核心。求解器返回 success=true，但该候选曲线不严格满足 |dκ/ds| ≤ 5 m⁻²。未修改优化算法。

- 曲线长度（密集折线近似）：{data['length']:.10f} m。
- 20001 点采样最大 |κ|：{abs(peakK['curvature']):.10f} m⁻¹，u={peakK['u']:.6f}。
- 20001 点采样最大 |dκ/ds|：{abs(peakR['curvature_rate']):.10f} m⁻²，u={peakR['u']:.6f}，s={peakR['arc_length']:.6f} m。
- 原生求解器验证统计：曲率 {r['curvature']:.10f}，变化率 {r['rate']:.10f}，最终输出 {r['sample_count']} 个弧长采样点。
- 采样最大值不是连续区间最大值的严格证明；但已发现超过 5 的点，足以判定严格限制失败。

## 代码与运行配置

核心：typescript/native/core/hermite_quintic_bspline_osqp_generator.cpp 和 quintic_bspline.cpp，与 release 交付目录中的同名核心文件内容一致。

运行：native_probe.exe 0 0 0 1 1 1.5707963267948966 10 algorithm_review/cpp_case_0_0_to_1_1/curve

采用 10 个控制点、五次（degree=5，order=6）均匀夹持 B 样条；曲率与弧长曲率变化率上限均为 5；两端零曲率约束；输出步长 0.01 m。Hermite 切向比例 0.5，走廊半宽 0.5 m，SCP 最多 10 次，约束容差 0.02。其余使用原生默认配置。输出是本次运行的全精度控制点，并非之前提供的四位小数控制点。

生成器第 980 行附近的接受条件为 limit × (1 + tolerance) + 0.0001，所以配置为 5 时实际接受阈值为 5.1001。它能解释 success=true，但不能作为严格 5.0 合格的依据。

## 节点与控制点

节点序列：`{namespace['k']}`

```text
{controls}
```

## 数学定义与复核

u 是样条参数，s 是弧长。v=C′(u)，a=C″(u)，j=C‴(u)，q=v·v，c=vₓaᵧ−vᵧaₓ，z=v·a，w=vₓjᵧ−vᵧjₓ。

- ds/du = √q
- 有符号曲率 κ = c / q^(3/2)
- 弧长曲率变化率 dκ/ds = w/q² − 3cz/q³

变化率不是 dκ/du。约束检查用绝对值，表格保留正负号。两端使用单侧导数。两端零曲率不意味着两端零曲率变化率。

独立 Cox–de Boor 基函数求导在 1001 点复核：曲率最大差 {errors[0]:.3e}，变化率最大差 {errors[1]:.3e}。
前端解析求导与原生 C++ 在全部 20001 点对比：曲率最大差 {jerrors[0]:.3e}，变化率最大差 {jerrors[1]:.3e}。

## 采样表（等参数间隔，s 为累计弧长近似）

{table}

完整结果见 curve_dense.csv（含一至三阶导数）、curve_arc.csv（原生输出采样）、curve_controls.csv（全精度控制点）与 verification.json。overview.html 可直接打开查看曲线和指标图。
'''
(out/'REPORT.md').write_text(report,encoding='utf-8')
# Standalone SVG charts with axes and numeric scales, no external resources.
def chart(xkey,ykey,xmin,xmax,ymin,ymax,title,equal=False):
 W,H=680,440;left,top,pw,ph=75,40,550,330
 if equal:pw=ph=330
 X=lambda v:left+(v-xmin)/(xmax-xmin)*pw
 Y=lambda v:top+ph-(v-ymin)/(ymax-ymin)*ph
 s=f'<svg viewBox="0 0 {W} {H}" role="img" aria-label="{title}"><text x="75" y="22">{title}</text>'
 for i in range(6):
  xv=xmin+(xmax-xmin)*i/5;yv=ymin+(ymax-ymin)*i/5
  s+=f'<path d="M{X(xv)} {top}V{top+ph} M{left} {Y(yv)}H{left+pw}" stroke="#dce3ed" fill="none"/><text x="{X(xv)}" y="{top+ph+25}" text-anchor="middle">{xv:.2f}</text><text x="{left-10}" y="{Y(yv)+4}" text-anchor="end">{yv:.2f}</text>'
 if ykey=='curvature_rate':
  for limit in [-5,5]:s+=f'<path d="M{left} {Y(limit)}H{left+pw}" stroke="#c33" stroke-dasharray="5 4"/>'
 if equal:
  points=' '.join(f'{X(x)},{Y(y)}' for x,y in r['control_points'])
  s+=f'<polyline points="{points}" fill="none" stroke="#aaa" stroke-dasharray="4 4"/>'
  for i,(x,y) in enumerate(r['control_points']):s+=f'<circle cx="{X(x)}" cy="{Y(y)}" r="3" fill="#d87925"/><text x="{X(x)+6}" y="{Y(y)-6}">P{i}</text>'
 points=' '.join(f'{X(v[xkey]):.3f},{Y(v[ykey]):.3f}' for v in rows[::10])
 return s+f'<polyline points="{points}" fill="none" stroke="#1769ac" stroke-width="2.5"/><text x="{left+pw}" y="{top+ph+52}" text-anchor="end">'+('x (m)' if equal else '弧长 s (m)')+'</text></svg>'
html='<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>C++ 五次 B 样条实际输出</title><style>body{font:16px system-ui;margin:32px;background:#f4f7fb;color:#20324b}main{max-width:1100px;margin:auto}section{background:white;padding:20px;margin:18px 0;border-radius:12px}svg{width:100%;max-width:760px}svg text{font:13px system-ui}strong{color:#b12d28}table{border-collapse:collapse}td,th{padding:8px;border:1px solid #ddd}pre{overflow:auto}</style><main><h1>C++ 五次 B 样条实际输出</h1><p>(0,0) 0° → (1,1) 90° · 10 个控制点 · 坐标单位 m</p>'
html+=f'<section>长度 ≈ {data["length"]:.6f} m；最大 |κ| ≈ {abs(peakK["curvature"]):.8f} m⁻¹；最大 |dκ/ds| ≈ {abs(peakR["curvature_rate"]):.8f} m⁻²。<p><strong>生成器返回成功，但变化率超出严格 5.0 上限。</strong>原生验收允许 2% 容差。以上为 20001 点采样结果。</p></section>'
html+='<section>'+chart('x','y',-.1,1.1,-.1,1.1,'曲线形状 · y (m) · 橙点为控制点',True)+'</section>'
html+='<section>'+chart('arc_length','curvature',0,data['length'],0,1.8,'有符号曲率 κ (m⁻¹) · 上限 5 在图外')+'</section>'
html+='<section>'+chart('arc_length','curvature_rate',0,data['length'],-5.5,5.5,'弧长曲率变化率 dκ/ds (m⁻²) · 红虚线 ±5')+'</section>'
html+='<section><h2>采样结果</h2><table><tr>'+''.join('<th>'+h+'</th>' for h in ['u','x (m)','y (m)','s (m)','κ (m⁻¹)','dκ/ds (m⁻²)'])+'</tr>'
for v in rows[::1000]:html+='<tr>'+''.join(f'<td>{v[k]:.6f}</td>' for k in ['u','x','y','arc_length','curvature','curvature_rate'])+'</tr>'
html+='</table><p><a href="curve_dense.csv">完整 20001 点 CSV</a> · <a href="curve_arc.csv">原生弧长采样 CSV</a> · <a href="REPORT.md">技术说明</a></p></section></main></html>'
(out/'overview.html').write_text(html,encoding='utf-8')
print(json.dumps(data,ensure_ascii=False,indent=2))
