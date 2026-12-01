/** Cubic or quintic, simple interior knots. Endpoint triples enforce zero curvature.
 * Optimizes a sampled merit function, then independently bounds EVERY span.
 * The interval verifier uses conservative floating-point padding, not a formal
 * exact-arithmetic proof. A failed search is not a proof of infeasibility. */
import { Pose, Vec2, GeneratorResult, BsplineSample } from './types';
import type {HermiteConfigPatch,HermiteGeneratorConfig} from './hermite-config';
import type {NativeResult} from './osqp-generator';

export interface SmoothOptions {
  nativeConfig?: HermiteConfigPatch;
  degree?: 3 | 5;
  maxRate: number; maxCurvature: number;
  sampleStep: number; controlPointCount: number; iterations: number;
  /** Disable the expanded search for interactive drag previews only. */
  expandSearch?: boolean;
  /** Hermite-local stage precedes unrestricted direct/detour fallback. */
  hermiteSeed?: boolean;
  hermiteTangentScale?: number;
  /** Physical metres; applies only to the Hermite stage, not global obstacles. */
  hermiteCorridorMargin?: number;
}
export const defaultSmoothOptions = (): SmoothOptions => ({
  degree: 5, maxRate: 5.0, maxCurvature: 5.0,
  hermiteSeed: true, hermiteTangentScale: 0.5, hermiteCorridorMargin: 0.5,
  sampleStep: 0.01, controlPointCount: 8, iterations: 650,
});
export interface SmoothSample extends BsplineSample { curvature_rate: number; side?: string }
export interface SmoothResult extends GeneratorResult {
  degree?: 3 | 5;
  smooth_mode: true; status: 'verified' | 'not_found' | 'invalid' | 'infeasible';
  maximum_abs_rate: number; rate_bound: number; curvature_bound: number;
  length_upper_bound: number; length_lower_bound: number; verification: string;
  rate_segments: SmoothSample[][]; sampled_points: SmoothSample[];
  backend?: 'cpp-osqp-wasm'; solver_iterations?:number; native_result?:NativeResult; effective_config?:HermiteGeneratorConfig; hermite_samples?:Vec2[];
  search_stage?: 'osqp' | 'hermite' | 'direct' | 'detour'; search_attempts?: number;
  hermite_corridor_bound?: number;
  initial_control_point_count?: number;
}
type V = Vec2;
const add = (a:V,b:V):V => ({x:a.x+b.x,y:a.y+b.y});
const sub = (a:V,b:V):V => ({x:a.x-b.x,y:a.y-b.y});
const mul = (a:V,t:number):V => ({x:a.x*t,y:a.y*t});
const dot = (a:V,b:V):number => a.x*b.x+a.y*b.y;
const cross = (a:V,b:V):number => a.x*b.y-a.y*b.x;
const norm = (a:V):number => Math.hypot(a.x,a.y);
const mix = (a:V,b:V,t:number):V => add(mul(a,1-t),mul(b,t));

export function uniformSplineKnots(n:number,degree:3|5=5):number[] {
  if(!Number.isInteger(n)||n<degree+1||!(degree===3||degree===5))throw new RangeError('Invalid spline degree or control point count');
  return Array.from({length:n+degree+1},(_,i)=>i<=degree?0:i>=n?1:(i-degree)/(n-degree));
}
export function uniformCubicKnots(n:number):number[] {return uniformSplineKnots(n,3);}
// Insert interior knots to multiplicity p: exact algebraic Bezier extraction.
function spanMatrices(n:number,p:3|5):number[][][] {
  let knots=uniformSplineKnots(n,p);
  let rows:number[][]=Array.from({length:n},(_,i)=>Array.from({length:n},(_,j)=>i===j?1:0));
  const interior=knots.slice(p+1,n);
  for(const u of interior)for(let repeat=1;repeat<p;repeat++){
    const k=knots.findIndex(v=>v>u)-1,s=knots.filter(v=>v===u).length;
    const next:number[][]=Array(rows.length+1);
    for(let i=0;i<=k-p;i++)next[i]=rows[i];
    for(let i=k-s;i<rows.length;i++)next[i+1]=rows[i];
    for(let i=k-p+1;i<=k-s;i++){
      const alpha=(u-knots[i])/(knots[i+p]-knots[i]);
      next[i]=rows[i].map((v,j)=>alpha*v+(1-alpha)*rows[i-1][j]);
    }
    knots.splice(k+1,0,u);rows=next;
  }
  return Array.from({length:n-p},(_,i)=>rows.slice(i*p,i*p+p+1));
}
function spansFrom(cp:V[],m:number[][][]):V[][] {
  return m.map(rows=>rows.map(row=>row.reduce((p,b,i)=>add(p,mul(cp[i],b)),{x:0,y:0})));
}
export function cubicSpans(cp:V[]):V[][] {return splineSpans(cp,3);}
export function splineSpans(cp:V[],degree:3|5=5):V[][] {return spansFrom(cp,spanMatrices(cp.length,degree));}
function differences(cp:V[]):V[] {return cp.slice(1).map((p,i)=>mul(sub(p,cp[i]),cp.length-1));}
const derivatives=new WeakMap<V[],V[][]>();
function derivativePolygons(cp:V[]):V[][] {
  let ds=derivatives.get(cp);
  if(!ds){const d=differences(cp),dd=differences(d);ds=[cp,d,dd,differences(dd)];derivatives.set(cp,ds);}
  return ds;
}
function evaluateBezier(cp:V[],t:number):V {
  const n=cp.length-1,u=1-t;let x=0,y=0,choose=1;
  for(let i=0;i<=n;i++){const b=choose*u**(n-i)*t**i;x+=b*cp[i].x;y+=b*cp[i].y;choose=choose*(n-i)/(i+1);}
  return {x,y};
}
function state(cp:V[],t:number):{p:V;v:V;k:number;r:number} {
  if(cp.length!==4){
    const ds=derivativePolygons(cp),p=evaluateBezier(cp,t),v=evaluateBezier(ds[1],t),a=evaluateBezier(ds[2],t),j=evaluateBezier(ds[3],t);
    const q=dot(v,v),c=cross(v,a);
    return {p,v,k:q>1e-24?c/q**1.5:Infinity,r:q>1e-24?cross(v,j)/q**2-3*c*dot(v,a)/q**3:Infinity};
  }
  // Fixed cubic evaluation avoids allocating derivative arrays at every search sample.
  const u=1-t,p0=cp[0],p1=cp[1],p2=cp[2],p3=cp[3];
  const v={x:3*(u*u*(p1.x-p0.x)+2*u*t*(p2.x-p1.x)+t*t*(p3.x-p2.x)),y:3*(u*u*(p1.y-p0.y)+2*u*t*(p2.y-p1.y)+t*t*(p3.y-p2.y))};
  const a={x:6*(u*(p2.x-2*p1.x+p0.x)+t*(p3.x-2*p2.x+p1.x)),y:6*(u*(p2.y-2*p1.y+p0.y)+t*(p3.y-2*p2.y+p1.y))};
  const j={x:6*(p3.x-3*p2.x+3*p1.x-p0.x),y:6*(p3.y-3*p2.y+3*p1.y-p0.y)};
  const p={x:u*u*u*p0.x+3*u*u*t*p1.x+3*u*t*t*p2.x+t*t*t*p3.x,y:u*u*u*p0.y+3*u*u*t*p1.y+3*u*t*t*p2.y+t*t*t*p3.y};
  const q=dot(v,v),c=cross(v,a);
  return {p,v,k:q>1e-24?c/Math.pow(q,1.5):Infinity,
    r:q>1e-24?cross(v,j)/(q*q)-3*c*dot(v,a)/(q*q*q):Infinity};
}
type I=[number,number];
const pad=(lo:number,hi:number):I=>{const e=32*Number.EPSILON*Math.max(Math.abs(lo),Math.abs(hi))+Number.MIN_VALUE;return[lo-e,hi+e];};
const plus=(a:I,b:I):I=>pad(a[0]+b[0],a[1]+b[1]);
const minus=(a:I,b:I):I=>pad(a[0]-b[1],a[1]-b[0]);
const times=(a:I,b:I):I=>{const v=[a[0]*b[0],a[0]*b[1],a[1]*b[0],a[1]*b[1]];return pad(Math.min(...v),Math.max(...v));};
const square=(a:I):I=>pad(a[0]<=0&&a[1]>=0?0:Math.min(a[0]**2,a[1]**2),Math.max(a[0]**2,a[1]**2));
const absMax=(a:I):number=>Math.max(Math.abs(a[0]),Math.abs(a[1]));
function split(cp:V[],t=.5):[V[],V[]]{
  let a=cp.slice();const l=[a[0]],r=[a[a.length-1]];
  while(a.length>1){a=a.slice(0,-1).map((p,i)=>mix(p,a[i+1],t));l.push(a[0]);r.unshift(a[a.length-1]);}return[l,r];
}
function restrict(cp:V[],lo:number,hi:number):V[]{
  const a=hi===1?cp:split(cp,hi)[0];return lo===0?a:split(a,lo/hi)[1];
}
/** Componentwise curve-to-reference bound at matching parameters, in metres. */
export function verifyReferenceCorridor(curve:V[][],reference:V[][],margin:number):{ok:boolean;bound:number}{
  let bound=0,visits=0;
  if(!Number.isFinite(margin)||margin<0||!curve.length||curve.length!==reference.length)return {ok:false,bound:Infinity};
  const walk=(cp:V[],depth:number):boolean=>{
    if(++visits>20000)return false;
    const b=Math.max(...cp.flatMap(p=>[Math.abs(p.x),Math.abs(p.y)]));
    const padded=b*(1+64*Number.EPSILON);
    if(padded<=margin){bound=Math.max(bound,padded);return true;}
    if(depth>=16)return false;
    for(const t of [0,.5,1]){const p=evaluateBezier(cp,t);if(Math.max(Math.abs(p.x),Math.abs(p.y))>margin)return false;}
    return split(cp).every(part=>walk(part,depth+1));
  };
  const ok=curve.every((cp,i)=>cp.length===reference[i].length&&cp.every(p=>Number.isFinite(p.x)&&Number.isFinite(p.y))&&reference[i].every(p=>Number.isFinite(p.x)&&Number.isFinite(p.y))&&walk(cp.map((p,j)=>sub(p,reference[i][j])),0));
  return {ok,bound:ok?bound:Infinity};
}
function bounds(cp:V[],lo:number,hi:number):{rate:number;curvature:number;regular:boolean} {
  const [,d,dd,j]=derivativePolygons(cp);
  const v=restrict(d,lo,hi),a=restrict(dd,lo,hi);
  const range=(p:V[],key:'x'|'y'):I=>pad(Math.min(...p.map(x=>x[key])),Math.max(...p.map(x=>x[key])));
  const vx=range(v,'x'),vy=range(v,'y'),ax=range(a,'x'),ay=range(a,'y');
  const q=plus(square(vx),square(vy));
  if(q[0]<=1e-22)return{rate:Infinity,curvature:Infinity,regular:false};
  const c=minus(times(vx,ay),times(vy,ax)),vj=minus(times(vx,range(restrict(j,lo,hi),'y')),times(vy,range(restrict(j,lo,hi),'x')));
  const va=plus(times(vx,ax),times(vy,ay));
  const numerator=minus(times(vj,q),times([3,3],times(c,va)));
  return {rate:absMax(numerator)/(q[0]**3),curvature:absMax(c)/(q[0]**1.5),regular:true};
}
export function verifySplineSpans(spans:V[][],o:Pick<SmoothOptions,'maxRate'|'maxCurvature'>):{ok:boolean;rate:number;curvature:number;lengthUpper:number;lengthLower:number;reason:string}{
  let rate=0,curvature=0,lengthUpper=0,lengthLower=0,visits=0;
  const walk=(cp:V[],lo:number,hi:number,depth:number):boolean=>{
    if(++visits>100000)return false;
    const b=bounds(cp,lo,hi),part=restrict(cp,lo,hi);
    const lower=norm(sub(part[part.length-1],part[0]));
    const upper=part.slice(1).reduce((s,p,i)=>s+norm(sub(p,part[i])),0);
    // The continuous length lies between chord and control-polygon length.
    if(b.regular&&b.rate<=o.maxRate*(1-1e-10)&&b.curvature<=o.maxCurvature*(1-1e-10)&&upper-lower<1e-7){
      rate=Math.max(rate,b.rate);curvature=Math.max(curvature,b.curvature);
      lengthUpper+=upper*(1+1e-12);lengthLower+=lower*(1-1e-12);return true;
    }
    for(const t of [lo,(lo+hi)/2,hi]){const v=state(cp,t);if(!Number.isFinite(v.r)||Math.abs(v.r)>o.maxRate||Math.abs(v.k)>o.maxCurvature)return false;}
    if(depth>=18)return false;
    const mid=(lo+hi)/2;return walk(cp,lo,mid,depth+1)&&walk(cp,mid,hi,depth+1);
  };
  const ok=spans.length>0&&Number.isFinite(o.maxRate)&&o.maxRate>0&&Number.isFinite(o.maxCurvature)&&o.maxCurvature>0&&spans.every(cp=>(cp.length===4||cp.length===6)&&cp.every(p=>Number.isFinite(p.x)&&Number.isFinite(p.y))&&walk(cp,0,1,0));
  return {ok,rate:ok?rate:Infinity,curvature:ok?curvature:Infinity,
    lengthUpper:ok?lengthUpper:Infinity,lengthLower,
    reason:!ok?'连续区间验证未通过（超限或无法在细分预算内确认）':'每个节点区间及节点两侧均通过数值区间界验证'};
}
export const verifyCubicSpans=verifySplineSpans; // Compatibility alias.
function empty():SmoothResult {return {smooth_mode:true,status:'not_found',variables:[],control_points:[],knot_vector:[],sampled_points:[],maximum_abs_curvature:0,best_path_length:0,best_smoothness_cost:0,best_normalized_path_length:0,best_normalized_smoothness_cost:0,best_cost:0,evaluated_candidate_count:0,feasible_candidate_count:0,curvature_constraint_satisfied:false,error_message:'',maximum_abs_rate:0,rate_bound:Infinity,curvature_bound:Infinity,length_upper_bound:Infinity,length_lower_bound:0,verification:'未验证',rate_segments:[]};}

/** Deterministic multistart Nelder-Mead, no claim of global optimality. */
function nelderMead(seed:number[],score:(x:number[])=>number,iterations:number,accept?:(x:number[])=>boolean):number[]{
  const n=seed.length;let simplex=[seed.slice(),...seed.map((_,i)=>seed.map((v,j)=>v+(i===j?.05:0)))].map(x=>({x,f:score(x)}));
  for(let it=0;it<iterations;it++){
    simplex.sort((a,b)=>a.f-b.f);const best=simplex[0],worst=simplex[n];
    if(it%25===0&&accept?.(best.x))return best.x;
    if(it>70&&Math.abs(worst.f-best.f)<1e-10)break;
    const center=seed.map((_,i)=>simplex.slice(0,n).reduce((s,p)=>s+p.x[i],0)/n);
    const point=(alpha:number)=>center.map((v,i)=>v+alpha*(v-worst.x[i]));
    const xr=point(1),fr=score(xr);
    if(fr<best.f){const xe=point(2),fe=score(xe);simplex[n]=fe<fr?{x:xe,f:fe}:{x:xr,f:fr};}
    else if(fr<simplex[n-1].f)simplex[n]={x:xr,f:fr};
    else{const outside=fr<worst.f,xc=point(outside?.5:-.5),fc=score(xc);
      if(fc<(outside?fr:worst.f))simplex[n]={x:xc,f:fc};
      else simplex=simplex.map((p,i)=>{if(!i)return p;const x=p.x.map((v,j)=>(v+best.x[j])/2);return{x,f:score(x)};});
    }
  }simplex.sort((a,b)=>a.f-b.f);return simplex[0].x;
}
export function generateSmoothPath(start:Pose,goal:Pose,options:Partial<SmoothOptions>={}):SmoothResult{
  const o={...defaultSmoothOptions(),...options},res=empty();
  res.degree=o.degree;
  const fail=(status:SmoothResult['status'],message:string):SmoothResult=>{res.status=status;res.error_message=message;return res;};
  if(![start.x,start.y,start.yaw,goal.x,goal.y,goal.yaw,o.maxRate,o.maxCurvature,o.sampleStep,o.controlPointCount,o.iterations].every(Number.isFinite)||o.maxRate<=0||o.maxCurvature<=0||o.sampleStep<.001||o.sampleStep>1||o.controlPointCount<6||o.controlPointCount>16||!Number.isInteger(o.controlPointCount)||!Number.isInteger(o.iterations)||o.iterations<1||o.iterations>3000||!(o.degree===3||o.degree===5))
    return fail('invalid','请输入有限数值：变化率/曲率上限 > 0，步长 0.001～1 m，控制点 6～16，迭代数 1～3000，次数 degree 只能为 3 或 5。');
  if(!Number.isFinite(o.hermiteTangentScale)||o.hermiteTangentScale!<0||!Number.isFinite(o.hermiteCorridorMargin)||o.hermiteCorridorMargin!<0)return fail('invalid','Hermite 切向比例和局部走廊宽度必须为非负有限数。');
  const delta=sub(goal,start),distance=norm(delta);
  if(distance<1e-6)return fail('invalid','起终点重合，当前演示不求解闭合路径。');
  const sy=start.yaw+(start.forward===false?Math.PI:0),ey=goal.yaw+(goal.forward===false?Math.PI:0);
  const theta=Math.atan2(delta.y,delta.x),cs=Math.cos(theta),sn=Math.sin(theta);
  const ts={x:Math.cos(sy-theta),y:Math.sin(sy-theta)},te={x:Math.cos(ey-theta),y:Math.sin(ey-theta)};
  let evaluations=0,attempts=0;
  const found:{value?:{normalized:V[];local:V[][];knots:number[];z:number[];score:number;check:ReturnType<typeof verifyCubicSpans>}}={};
  const stages:{n:number;detour:boolean;hermite?:boolean}[]=[];
  if(o.hermiteSeed!==false)stages.push({n:o.controlPointCount,detour:false,hermite:true});
  stages.push({n:o.controlPointCount,detour:false});
  if(o.expandSearch!==false)for(const n of [...new Set([Math.max(10,o.controlPointCount),Math.max(12,o.controlPointCount),16])])stages.push({n,detour:true});
  for(const stage of stages){
  const degree=o.degree,n=stage.n,m=spanMatrices(n,degree),h=1/(n-degree),inner=n-6;
  const reference=[{x:0,y:0},mul(ts,o.hermiteTangentScale!/3),sub({x:1,y:0},mul(te,o.hermiteTangentScale!/3)),{x:1,y:0}];
  const referenceSpans=Array.from({length:n-degree},(_,i)=>{
    let cp=restrict(reference,i*h,(i+1)/(n-degree));
    while(cp.length<degree+1){const p=cp.length;cp=[cp[0],...Array.from({length:p-1},(_,j)=>mix(cp[j+1],cp[j],(j+1)/p)),cp[p-1]];}
    return cp;
  });
  // Normalize chord length to one for optimization conditioning.
  const make=(z:number[]):V[]=>{
    const cp=[{x:0,y:0},mul(ts,z[0]),mul(ts,z[0]+z[1])];
    for(let i=0;i<inner;i++)cp.push({x:z[4+i*2],y:z[5+i*2]});
    cp.push(sub({x:1,y:0},mul(te,z[2]+z[3])),sub({x:1,y:0},mul(te,z[2])),{x:1,y:0});return cp;
  };
  const rateScale=distance*distance,curvScale=distance;
  const score=(z:number[]):number=>{
    evaluations++;let penalty=0;
    if(!z.every(Number.isFinite))return 1e100;
    z.slice(0,4).forEach(v=>{penalty+=Math.max(0,.002-v)**2;});
    if(penalty>0)return 1e5+1e7*penalty;
    const control=make(z),spans=spansFrom(control,m);let maxRate=0,energy=0;
    for(let segment=0;segment<spans.length;segment++){const cp=spans[segment];
      for(let i=0;i<=12;i++){const v=state(cp,i/12);
        if(!Number.isFinite(v.r)||norm(v.v)<1e-7)return 1e10;
        const r=Math.abs(v.r)/rateScale,k=Math.abs(v.k)/curvScale;maxRate=Math.max(maxRate,r);
        penalty+=Math.max(0,r/(o.maxRate*.88)-1)**2+Math.max(0,k/(o.maxCurvature*.95)-1)**2;
        energy+=r*r;
        if(stage.hermite){const ref=evaluateBezier(referenceSpans[segment],i/12),offset=mul(sub(v.p,ref),distance),ox=cs*offset.x-sn*offset.y,oy=sn*offset.x+cs*offset.y;penalty+=Math.max(0,Math.abs(ox)-o.hermiteCorridorMargin!)**2+Math.max(0,Math.abs(oy)-o.hermiteCorridorMargin!)**2;}
      }
    }
    // No path-length term: first drive constraint violations down, then seek margin.
    let shape=0,poly=control;
    if(stage.hermite)for(const weight of [1,100,10]){poly=poly.slice(1).map((p,i)=>sub(p,poly[i]));shape+=weight*poly.reduce((sum,p)=>sum+dot(p,p),0);}
    return 1000*penalty+.03*energy/(spans.length*13*o.maxRate**2)+.1*maxRate/o.maxRate+.001*shape;
  };
  const base=[h/degree,2*h/degree,h/degree,2*h/degree];
  const knots=uniformSplineKnots(n,degree);
  for(let i=3;i<n-3;i++){const t=knots.slice(i+1,i+degree+1).reduce((sum,v)=>sum+v,0)/degree;base.push(t,0);}
  const seeds=[base,base.map((v,i)=>i<4?v*.65:v),base.map((v,i)=>i<4?v*1.4:v)];
  if(stage.hermite){
    seeds.length=0;
    for(const factor of [1,.65,1.4]){const z=base.slice();for(let i=0;i<4;i++)z[i]=Math.max(.002,z[i]*o.hermiteTangentScale!*factor);
      for(let i=0;i<inner;i++){const p=evaluateBezier(reference,base[4+2*i]);z[4+2*i]=p.x;z[5+2*i]=p.y;}seeds.push(z);}
  }
  if(stage.detour){
    seeds.length=0;
    // Both loop orientations and increasing spatial scales escape near-chord minima.
    // Curvature scales as 1/length; its arc-length rate scales as 1/length².
    const scale=Math.max(1,1/(o.maxCurvature*distance),1/(Math.sqrt(o.maxRate)*distance));
    for(const size of [1,2,4,8].map(v=>v*scale))for(const sign of [-1,1]){
      const z=base.slice();for(let i=0;i<4;i++)z[i]=size*h;
      for(let i=0;i<inner;i++){const t=(i+1)/(inner+1);z[4+2*i]=.5+size*Math.cos(Math.PI+2*Math.PI*t);z[5+2*i]=sign*size*Math.sin(Math.PI+2*Math.PI*t);}
      seeds.push(z);
    }
  }
  for(const seed of seeds){
    attempts++;
    const accept=(z:number[]):boolean=>{
      if(!z.every(Number.isFinite)||z.slice(0,4).some(v=>v<.002))return false;
      const normalized=make(z),localSpans=spansFrom(normalized,m).map(cp=>cp.map(p=>mul(p,distance)));
      const check=verifySplineSpans(localSpans,o);
      if(!check.ok||check.lengthUpper>50000*o.sampleStep)return false;
      if(stage.hermite){const corridor=verifyReferenceCorridor(localSpans.map(cp=>cp.map(p=>({x:cs*p.x-sn*p.y,y:sn*p.x+cs*p.y}))),referenceSpans.map(cp=>cp.map(p=>({x:distance*(cs*p.x-sn*p.y),y:distance*(sn*p.x+cs*p.y)}))),o.hermiteCorridorMargin!);if(!corridor.ok)return false;res.hermite_corridor_bound=corridor.bound;}
      found.value={normalized,local:localSpans,knots,z,score:score(z),check};
      res.search_stage=stage.hermite?'hermite':stage.detour?'detour':'direct';return true;
    };
    const z=nelderMead(seed,score,stage.detour?Math.max(3000,o.iterations):o.iterations,accept);
    if(found.value||accept(z))break;
  }
  if(found.value)break;
  }
  res.evaluated_candidate_count=evaluations;
  res.search_attempts=attempts;res.initial_control_point_count=o.controlPointCount;
  const solution=found.value;
  if(!solution)return fail('not_found',o.expandSearch===false?'快速预览未找到通过验证的路径；松开鼠标后会尝试绕行和增加控制点。':'已尝试直接连接、双向绕行及自动增加控制点，当前搜索预算内仍未找到通过验证的路径；没有路径长度限制，也不代表全局无解。');
  const {normalized,local,knots,z:best,score:bestScore,check:verified}=solution;
  res.control_points=normalized.map(p=>({x:start.x+distance*(cs*p.x-sn*p.y),y:start.y+distance*(sn*p.x+cs*p.y)}));res.knot_vector=knots;res.variables=best;
  // Arc-length lookup table independent of user output spacing.
  const lookup:{s:number;span:number;t:number}[]=[];let length=0,previous:V|null=null;
  for(let j=0;j<local.length;j++)for(let i=0;i<=160;i++){const t=i/160,p=state(local[j],t).p;
    if(previous)length+=norm(sub(p,previous));lookup.push({s:length,span:j,t});previous=p;
  }
  const sample=(j:number,t:number,s:number,side?:string):SmoothSample=>{const v=state(local[j],t);return{u:(j+t)/local.length,x:start.x+cs*v.p.x-sn*v.p.y,y:start.y+sn*v.p.x+cs*v.p.y,yaw:Math.atan2(sn*v.v.x+cs*v.v.y,cs*v.v.x-sn*v.v.y),curvature:v.k,curvature_rate:v.r,arc_length:s,side};};
  const intervals=Math.max(1,Math.ceil(length/o.sampleStep));let cursor=0;
  if(!Number.isFinite(intervals)||intervals>50000)return fail('not_found','候选已通过曲率验证，但按当前步长输出超过 50001 个点；为避免内存耗尽已停止，请增大采样步长。');
  for(let i=0;i<=intervals;i++){const s=length*i/intervals;while(cursor+1<lookup.length&&lookup[cursor+1].s<s)cursor++;
    const a=lookup[cursor],b=lookup[Math.min(cursor+1,lookup.length-1)],f=b.s>a.s?(s-a.s)/(b.s-a.s):0;
    res.sampled_points.push(sample(b.span,a.span===b.span?a.t+f*(b.t-a.t):f*b.t,s));
  }
  res.rate_segments=local.map((_,j)=>lookup.filter(p=>p.span===j).map(p=>sample(j,p.t,p.s,p.t===0?'右极限':p.t===1?'左极限':undefined)));
  const dense=res.rate_segments.flat();
  res.maximum_abs_rate=Math.max(...dense.map(p=>Math.abs(p.curvature_rate)));
  res.maximum_abs_curvature=Math.max(...dense.map(p=>Math.abs(p.curvature)));
  res.rate_bound=verified.rate;res.curvature_bound=verified.curvature;res.length_upper_bound=verified.lengthUpper;res.length_lower_bound=verified.lengthLower;
  res.verification=verified.reason;res.best_path_length=length;res.best_cost=bestScore;res.status='verified';res.feasible_candidate_count=1;res.curvature_constraint_satisfied=true;return res;
}
