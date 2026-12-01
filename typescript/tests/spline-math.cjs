const assert=require('node:assert/strict');
const {defaultSmoothOptions,uniformSplineKnots,splineSpans,verifySplineSpans}=require('../dist/index');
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

const cp=[{x:0,y:0},{x:1,y:0},{x:2,y:0},{x:3,y:1},{x:4,y:1},{x:5,y:1}];
const knots=uniformSplineKnots(cp.length,5),bounds=verifySplineSpans(splineSpans(cp,5),{maxRate:5,maxCurvature:5});
assert.ok(bounds.ok);
for(let i=1;i<1000;i++){const u=i/1001,q=geom(cp,knots,5,u),eps=1e-6;const fd=(geom(cp,knots,5,u+eps).k-geom(cp,knots,5,u-eps).k)/(2*eps*q.speed);assert.ok(Math.abs(fd-q.r)<1e-7);assert.ok(Math.abs(q.k)<bounds.curvature);assert.ok(Math.abs(q.r)<bounds.rate);}
console.log('PASS independent de Boor/B¨¦zier extraction, derivative/rate finite differences, strict interval bounds.');
