import json,subprocess,csv,math
from pathlib import Path
from functools import lru_cache
cp=[(0,0),(.2009,0),(.3941,0),(.5732,.048),(.7309,.1403),(.8597,.2691),(.952,.4268),(1,.6059),(1,.7991),(1,1)]
k=[0]*6+[.2,.4,.6,.8]+[1]*6
# Independent Cox-de Boor basis derivatives, NOT derivative-control-polygon evaluation.
def state(u):
 u=math.nextafter(1,0) if u==1 else u
 @lru_cache(None)
 def B(i,p,d):
  if d>p:return 0.
  if p==0:return float(k[i]<=u<k[i+1]) if d==0 else 0.
  a=k[i+p]-k[i];b=k[i+p+1]-k[i+1]
  if d:return (p/a*B(i,p-1,d-1) if a else 0)-(p/b*B(i+1,p-1,d-1) if b else 0)
  return ((u-k[i])/a*B(i,p-1,0) if a else 0)+((k[i+p+1]-u)/b*B(i+1,p-1,0) if b else 0)
 v,a,j=[tuple(sum(cp[i][axis]*B(i,5,d) for i in range(10)) for axis in range(2)) for d in [1,2,3]]
 q=sum(x*x for x in v);c=v[0]*a[1]-v[1]*a[0];w=v[0]*j[1]-v[1]*j[0];z=sum(x*y for x,y in zip(v,a))
 return c/q**1.5,w/q**2-3*c*z/q**3,math.sqrt(q)
js="import {geometrySamples} from './typescript/integration/curve-diagnostics.mjs';console.log(JSON.stringify(geometrySamples("+json.dumps([dict(x=x,y=y) for x,y in cp])+",5,20001)));"
d=json.loads(subprocess.check_output(['node','--input-type=module','-e',js],text=True,encoding='utf-8'))
errors=[0,0];fd=0
for i in range(0,20001,20):
 u=d[i]['u'];a,b,v=state(u);errors[0]=max(errors[0],abs(a-d[i]['curvature']));errors[1]=max(errors[1],abs(b-d[i]['rate']))
 if 1e-5<u<1-1e-5:fd=max(fd,abs((state(u+1e-6)[0]-state(u-1e-6)[0])/(2e-6*v)-b))
rows=d[::1000];out=Path('algorithm_review/curvature_check_2026_11_26');out.mkdir(exist_ok=True)
with (out/'uniform_clamped_samples.csv').open('w',newline='',encoding='utf-8-sig') as f:
 w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
evidence={'knots':k,'degree':5,'control_points':cp,'independent_max_error_kappa':errors[0],'independent_max_error_rate':errors[1],'finite_difference_max_error':fd,'length_approx':d[-1]['s'],'sampled_max_curvature':max(d,key=lambda p:abs(p['curvature'])),'sampled_max_rate':max(d,key=lambda p:abs(p['rate']))}
(out/'verification.json').write_text(json.dumps(evidence,indent=2),encoding='utf-8')
print(json.dumps(evidence,ensure_ascii=False))
