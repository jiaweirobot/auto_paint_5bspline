const assert=require('node:assert/strict');
const {generateSmoothPath,defaultSmoothOptions,uniformSplineKnots,splineSpans,verifySplineSpans}=require('../dist/index');
// Independent de Boor evaluator, not the solver's Bezier extraction/evaluator.
function deBoor(cp,k,p,u){
 let span=u===1?cp.length-1:k.findIndex(v=>v>u)-1;
 const d=cp.slice(span-p,span+1).map(v=>({...v}));
 for(let r=1;r<=p;r++)for(let j=p;j>=r;j--){const i=span-p+j,a=(u-k[i])/(k[i+p-r+1]-k[i]);d[j]={x:(1-a)*d[j-1].x+a*d[j].x,y:(1-a)*d[j-1].y+a*d[j].y};}
 return d[p];
}
function deriv(cp,k,p){return {cp:cp.slice(1).map((v,i)=>{const f=p/(k[i+p+1]-k[i+1]);return{x:f*(v.x-cp[i].x),y:f*(v.y-cp[i].y)};}),k:k.slice(1,-1),p:p-1};}
function geom(cp,k,p,u){
 const d=deriv(cp,k,p),dd=deriv(d.cp,d.k,d.p),ddd=deriv(dd.cp,dd.k,dd.p);
 const v=deBoor(d.cp,d.k,d.p,u),a=deBoor(dd.cp,dd.k,dd.p,u),j=deBoor(ddd.cp,ddd.k,ddd.p,u);
 const q=v.x*v.x+v.y*v.y,c=v.x*a.y-v.y*a.x;
 return {k:c/q**1.5,r:(v.x*j.y-v.y*j.x)/q**2-3*c*(v.x*a.x+v.y*a.y)/q**3,speed:Math.sqrt(q)};
}
function bez(cp,t){let a=cp;while(a.length>1)a=a.slice(1).map((p,i)=>({x:(1-t)*a[i].x+t*p.x,y:(1-t)*a[i].y+t*p.y}));return a[0];}
assert.equal(defaultSmoothOptions().maxCurvature,5);assert.equal(defaultSmoothOptions().maxRate,5);assert.equal(defaultSmoothOptions().degree,5);
for(const p of [3,5])for(const n of [6,8,10,16]){
 const cp=Array.from({length:n},(_,i)=>({x:i+.1*Math.cos(i),y:Math.sin(i*1.7)})),k=uniformSplineKnots(n,p),sp=splineSpans(cp,p);
 assert.equal(k.length,n+p+1);assert.equal(sp.length,n-p);
 for(let i=0;i<sp.length;i++)for(const t of [0,.13,.5,.91,1]){
  const a=bez(sp[i],t),b=deBoor(cp,k,p,(i+t)/sp.length);assert.ok(Math.hypot(a.x-b.x,a.y-b.y)<1e-11);
 }
}
for(const degree of [3,5]){
 const s={x:0,y:0,yaw:-3*Math.PI/180},g={x:.87,y:-.17,yaw:-15*Math.PI/180};
 const r=generateSmoothPath(s,g,{degree,maxRate:2,hermiteSeed:false});assert.equal(r.status,'verified');assert.equal(r.degree,degree);
 assert.ok(r.curvature_bound<5&&r.rate_bound<2);
 for(const [v,pose] of [[r.sampled_points[0],s],[r.sampled_points.at(-1),g]]){assert.ok(Math.hypot(v.x-pose.x,v.y-pose.y)<1e-8);assert.ok(Math.abs(v.yaw-pose.yaw)<1e-8);assert.ok(Math.abs(v.curvature)<1e-8);}
 for(const v of r.sampled_points.filter((_,i)=>i%7===0)){const q=deBoor(r.control_points,r.knot_vector,degree,v.u),a=geom(r.control_points,r.knot_vector,degree,v.u);assert.ok(Math.hypot(q.x-v.x,q.y-v.y)<1e-9);assert.ok(Math.abs(a.k-v.curvature)<1e-8);assert.ok(Math.abs(a.r-v.curvature_rate)<1e-7);}
 for(let i=1;i<1000;i++){const u=(i+.173)/1001,v=geom(r.control_points,r.knot_vector,degree,u);assert.ok(Math.abs(v.k)<=r.curvature_bound+1e-8);assert.ok(Math.abs(v.r)<=r.rate_bound+1e-7);const eps=1e-7,fd=(geom(r.control_points,r.knot_vector,degree,u+eps).k-geom(r.control_points,r.knot_vector,degree,u-eps).k)/(2*eps*v.speed);assert.ok(Math.abs(fd-v.r)<1e-5);}
 if(degree===5)for(let i=1;i<r.rate_segments.length;i++){const l=r.rate_segments[i-1].at(-1),a=r.rate_segments[i][0];assert.ok(Math.abs(l.curvature-a.curvature)<1e-9);assert.ok(Math.abs(l.curvature_rate-a.curvature_rate)<1e-8);}
 assert.equal(verifySplineSpans(splineSpans(r.control_points.map(v=>({x:v.x*.01,y:v.y*.01})),degree),{maxCurvature:5,maxRate:2}).ok,false);
 console.log({degree,length:r.best_path_length,k:r.curvature_bound,rate:r.rate_bound});
}
// A quintic third derivative varies: endpoints alone cannot represent its bound.
const bad=[{x:0,y:0},{x:.2,y:0},{x:.4,y:0},{x:.6,y:1},{x:.8,y:1},{x:1,y:1}];
assert.equal(verifySplineSpans([bad],{maxCurvature:5,maxRate:2}).ok,false);
assert.equal(verifySplineSpans([Array(6).fill({x:0,y:0})],{maxCurvature:5,maxRate:2}).ok,false);
assert.equal(generateSmoothPath({x:0,y:0,yaw:0},{x:1,y:0,yaw:0},{degree:4}).status,'invalid');
for(const degree of [3,5])for(const n of [6,8,16])assert.equal(generateSmoothPath({x:0,y:0,yaw:0},{x:1,y:0,yaw:0},{degree,controlPointCount:n}).status,'verified');
console.log('PASS independent cubic/quintic extraction, de Boor derivatives, finite differences, strict bounds, quintic knot rate continuity, endpoints and rejection tests.');
