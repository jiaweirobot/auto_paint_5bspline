const assert = require('node:assert/strict');
const {generateSmoothPath, BsplineCurve, cubicSpans, verifyCubicSpans} = require('../dist/index.js');
const rawGenerate=generateSmoothPath;
const generateLegacy=(s,g,o={})=>rawGenerate(s,g,{degree:3,maxCurvature:.5,maxRate:2,hermiteSeed:false,...o});
const start={x:0,y:0,yaw:0};
const straight=generateLegacy(start,{x:1,y:0,yaw:0});
assert.equal(straight.status,'verified');assert.ok(straight.maximum_abs_rate<1e-10);
assert.ok(Math.abs(straight.best_path_length-1)<1e-8);
const curved=generateLegacy(start,{x:2,y:.005,yaw:0},{maxRate:.05});
assert.equal(curved.status,'verified');assert.ok(curved.rate_bound<=.05);
assert.ok(curved.length_upper_bound<=2.01);
const curve=new BsplineCurve(.01,3,1,3,0),cp=curved.control_points,k=curved.knot_vector;
// Independent existing B-spline engine agrees with the optimizer's Bézier spans.
for(const p of curved.sampled_points){
  const q=curve.evaluate(cp,k,p.u);assert.ok(Math.hypot(p.x-q.x,p.y-q.y)<1e-10);
  assert.ok(Math.abs(p.curvature-q.curvature)<1e-9);
}
// Central differences of curvature in u divided by |C'(u)| (away from knots).
for(let i=1;i<500;i++){const u=(i+.173)/501,eps=1e-6;
  const before=curve.evaluate(cp,k,u-eps),after=curve.evaluate(cp,k,u+eps);
  const v=curve.evaluateState(cp,k,u);
  const rate=(after.curvature-before.curvature)/(2*eps*Math.hypot(v.dx,v.dy));
  assert.ok(Math.abs(rate)<=curved.rate_bound+1e-7);
}
for(const p of [curved.sampled_points[0],curved.sampled_points.at(-1)]){
  assert.ok(Math.abs(p.curvature)<1e-9);assert.ok(Math.abs(p.yaw)<1e-9);
}
assert.ok(Math.hypot(curved.sampled_points.at(-1).x-2,curved.sampled_points.at(-1).y-.005)<1e-9);
// Shrinking the same curve increases rate by 1/scale²: verification must reject.
assert.equal(verifyCubicSpans(cubicSpans(cp.map(p=>({x:p.x*.1,y:p.y*.1}))),{maxRate:.05,maxCurvature:100}).ok,false);
// Stationary curve / cusp cannot pass as zero curvature.
assert.equal(verifyCubicSpans([[{x:0,y:0},{x:1,y:0},{x:0,y:0},{x:1,y:0}]],{maxRate:.05,maxCurvature:1}).ok,false);
const long=generateLegacy(start,{x:30,y:0,yaw:0});
assert.equal(long.status,'verified');assert.ok(Math.abs(long.best_path_length-30)<1e-7);
const screenshot=generateLegacy({x:-10.2,y:3.1,yaw:2*Math.PI/180},{x:5.7,y:-4.6,yaw:-19*Math.PI/180},{maxRate:.05});
assert.equal(screenshot.status,'verified');assert.ok(screenshot.best_path_length>17);assert.ok(screenshot.rate_bound<=.05);
assert.equal(generateLegacy(start,{x:1,y:0,yaw:0},{maxRate:0}).status,'invalid');
assert.equal(generateLegacy(start,{x:1,y:0,yaw:0},{sampleStep:NaN}).status,'invalid');
const translated=generateLegacy({x:100,y:-3,yaw:Math.PI/2},{x:99.995,y:-1,yaw:Math.PI/2},{maxRate:.05});
assert.equal(translated.status,'verified');
assert.ok(Math.abs(translated.maximum_abs_rate-curved.maximum_abs_rate)<1e-6);
const nearStart={x:0,y:0,yaw:-Math.PI/180},nearGoal={x:1.79,y:-1.19,yaw:-87*Math.PI/180};
// Search outcomes can improve; all successful paths must still validate.
const detour=generateLegacy(nearStart,nearGoal);
assert.equal(detour.status,'verified');assert.equal(detour.search_stage,'detour');
assert.ok(detour.control_points.length>8);assert.ok(detour.curvature_bound<.5&&detour.rate_bound<2);
assert.equal(verifyCubicSpans(cubicSpans(detour.control_points),{maxRate:2,maxCurvature:.5}).ok,true);
for(const [p,pose] of [[detour.sampled_points[0],nearStart],[detour.sampled_points.at(-1),nearGoal]]){
 assert.ok(Math.hypot(p.x-pose.x,p.y-pose.y)<1e-8);
 assert.ok(Math.abs(p.yaw-pose.yaw)<1e-8&&Math.abs(p.curvature)<1e-8);
}
console.log({detourLength:detour.best_path_length,curvatureBound:detour.curvature_bound,rateBound:detour.rate_bound,attempts:detour.search_attempts});
console.log(JSON.stringify({passed:'short straight, curved, endpoints, B-spline equivalence, independent finite difference rates, continuous bounds, cusp rejection, invalid inputs, rigid transform',curvedLength:curved.best_path_length,sampledRate:curved.maximum_abs_rate,intervalRateBound:curved.rate_bound}));
