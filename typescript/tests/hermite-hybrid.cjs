const assert=require('node:assert/strict');
const {generateSmoothPath,defaultSmoothOptions,verifyReferenceCorridor,splineSpans,verifySplineSpans}=require('../dist');
assert.equal(defaultSmoothOptions().maxRate,5);assert.equal(defaultSmoothOptions().maxCurvature,5);assert.equal(defaultSmoothOptions().degree,5);
const start={x:0,y:0,yaw:0};
function hermite(s,g,u,scale=.5){const d=Math.hypot(g.x-s.x,g.y-s.y),h00=2*u**3-3*u*u+1,h10=u**3-2*u*u+u,h01=-2*u**3+3*u*u,h11=u**3-u*u;return {x:h00*s.x+h01*g.x+scale*d*(h10*Math.cos(s.yaw)+h11*Math.cos(g.yaw)),y:h00*s.y+h01*g.y+scale*d*(h10*Math.sin(s.yaw)+h11*Math.sin(g.yaw))};}
for(const degree of [3,5])for(const n of [6,8,12]){
 const goal={x:2,y:.005,yaw:0};const r=generateSmoothPath(start,goal,{degree,controlPointCount:n});
 assert.equal(r.status,'verified');assert.equal(r.search_stage,'hermite');
 assert.ok(r.rate_bound<5&&r.curvature_bound<5&&r.hermite_corridor_bound<=.5);
 for(const p of r.sampled_points){const ref=hermite(start,goal,p.u);assert.ok(Math.max(Math.abs(p.x-ref.x),Math.abs(p.y-ref.y))<=r.hermite_corridor_bound+1e-9);}
 assert.equal(verifySplineSpans(splineSpans(r.control_points,degree),{maxRate:5,maxCurvature:5}).ok,true);
}
for(const goal of [{x:.87,y:-.17,yaw:-15*Math.PI/180},{x:1,y:1,yaw:Math.PI/2}]){
 const r=generateSmoothPath(start,goal);assert.equal(r.status,'verified');assert.equal(r.degree,5);assert.equal(r.search_stage,'hermite');assert.ok(r.best_path_length<2);
 const first=r.sampled_points[0],last=r.sampled_points.at(-1);
 assert.ok(Math.hypot(last.x-goal.x,last.y-goal.y)<1e-9);assert.ok(Math.abs(last.yaw-goal.yaw)<1e-9);assert.ok(Math.abs(first.curvature)<1e-9&&Math.abs(last.curvature)<1e-9);
 console.log({goal,length:r.best_path_length,k:r.curvature_bound,rate:r.rate_bound,corridor:r.hermite_corridor_bound});
}
const base=generateSmoothPath(start,{x:1,y:0,yaw:0},{hermiteSeed:false});assert.equal(base.search_stage,'direct');assert.equal(base.hermite_corridor_bound,undefined);
const fallback=generateSmoothPath(start,{x:1,y:.02,yaw:0},{hermiteCorridorMargin:0,iterations:100});assert.equal(fallback.status,'verified');assert.notEqual(fallback.search_stage,'hermite');assert.equal(fallback.hermite_corridor_bound,undefined);
for(const options of [{hermiteTangentScale:NaN},{hermiteTangentScale:-1},{hermiteCorridorMargin:-1},{hermiteCorridorMargin:Infinity}])assert.equal(generateSmoothPath(start,{x:1,y:0,yaw:0},options).status,'invalid');
const line=Array.from({length:6},(_,i)=>({x:i/5,y:0}));
assert.equal(verifyReferenceCorridor([line],[line],0).ok,true);
assert.equal(verifyReferenceCorridor([line.map(p=>({x:p.x,y:.6}))],[line],.5).ok,false);
assert.equal(verifyReferenceCorridor([line],[line],-1).ok,false);
// Large interior hump with matching endpoints must not pass the corridor test.
assert.equal(verifyReferenceCorridor([line.map((p,i)=>({x:p.x,y:i===2?4:0}))],[line],.5).ok,false);
console.log('PASS Hermite stage, strict limits, independent reference samples, endpoints, rejection, disabled stage and zero-corridor fallback.');
