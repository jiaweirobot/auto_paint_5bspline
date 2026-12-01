const assert=require('node:assert/strict');
const fs=require('node:fs');
const {execFileSync}=require('node:child_process');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
(async()=>{
 const browser=await chromium.launch({headless:true,executablePath:process.env.BROWSER_EXE});
 const evidence=[];
 try {
  const page=await browser.newPage();await page.goto('http://localhost:8000/index.html');
  const cases=[{name:'straight-1m',s:[0,0,0],g:[1,0,0]},
   {name:'gentle',s:[0,0,0],g:[2,.005,0]},
   {name:'short-oblique',s:[0,0,0],g:[.87,-.17,-Math.PI/12]},
   {name:'quarter-turn',s:[0,0,0],g:[1,1,Math.PI/2]},
   {name:'short-reverse',s:[0,0,0],g:[.1,0,Math.PI]},
   {name:'translated',s:[20,-4,0],g:[22,-3.995,0]}];
  for(const c of cases){
   const a=JSON.parse(execFileSync('../algorithm_review/native_build/Release/original_probe.exe',[...c.s,...c.g].map(String),{encoding:'utf8'}));
   const r=await page.evaluate(async c=>{const pose=p=>({x:p[0],y:p[1],yaw:p[2]});return window.cpgen.generateSmoothPath(pose(c.s),pose(c.g));},c);
   assert.equal(r.backend,'cpp-osqp-wasm');assert.equal(r.native_result.success,a.success,c.name);
   let delta=0;for(let i=0;i<a.control_points.length;i++){delta=Math.max(delta,Math.abs(a.control_points[i][0]-r.control_points[i].x),Math.abs(a.control_points[i][1]-r.control_points[i].y));}
   // Native adaptive rho uses elapsed time; compare numerical outcome, not bit identity.
   if(a.success)assert.ok(delta<.002,c.name+' control point drift '+delta);
   assert.ok(r.native_result.qp_trace.length>=1);
   if(r.status==='verified'){assert.ok(r.curvature_bound<5&&r.rate_bound<5);assert.ok(r.sampled_points.length>=2);}
   evidence.push({name:c.name,nativeSuccess:a.success,wasmSuccess:r.native_result.success,status:r.status,cpMaxDelta:delta,curvature:r.maximum_abs_curvature,rate:r.maximum_abs_rate,error:r.error_message,qp:r.native_result.qp_trace});
  }
  const checks=await page.evaluate(async()=>{
   const s={x:0,y:0,yaw:0},g={x:2,y:.005,yaw:0};
   const solve=o=>cpgen.generateSmoothPath(s,g,o);
   const straight=await cpgen.generateSmoothPath(s,{x:1,y:0,yaw:0});
   const invalid=[];for(const o of [{degree:3},{hermiteSeed:false},{maxRate:NaN},{controlPointCount:5},{iterations:1.5},{nativeConfig:{weights:{second_difference:-1}}},{nativeConfig:{osqp:{eps_abs:0}}}])invalid.push((await solve(o)).status);
   const noWorkspace=await solve({nativeConfig:{constraints:{global_position_bounds:{enabled:true,x_min:50,x_max:60,y_min:50,y_max:60}}}});
   const coarse=await solve({sampleStep:.1}),fine=await solve({sampleStep:.01});
   const released=await solve({nativeConfig:{constraints:{enforce_start_curvature:false,enforce_goal_curvature:false}}});
   const nonzero=await solve({nativeConfig:{constraints:{start_curvature_target:.01,goal_curvature_target:-.01}}});
   const failure=await solve({nativeConfig:{osqp:{max_iter:1}}});
   const upstream=[];
   for(const [n,g,c] of [
    [6,{x:6,y:2,yaw:0},{max_curvature:2,max_curvature_rate:20,position_corridor_margin:1}],
    [7,{x:1.6,y:1.6,yaw:Math.PI/2},{max_curvature:3,max_curvature_rate:20,position_corridor_margin:.5}],
    [6,{x:6,y:2,yaw:0},{max_curvature:.5,max_curvature_rate:2,start_curvature_target:.1,goal_curvature_target:-.1,max_sequential_convexification_iterations:20}],
    [6,{x:6,y:2,yaw:0},{max_curvature:1,max_curvature_rate:20,position_corridor_margin:1,enforce_start_curvature:false,enforce_goal_curvature:false}]
   ])upstream.push(await cpgen.generateSmoothPath(s,g,{controlPointCount:n,nativeConfig:{constraints:c}}));
   return {straight,invalid,noWorkspace,coarse,fine,released,nonzero,failure,upstream};
  });
  checks.upstream.forEach(r=>assert.equal(r.native_result.success,true,r.error_message));
  assert.equal(checks.upstream[1].control_points.length,7);
  assert.ok(Math.abs(checks.upstream[2].native_result.start_curvature-.1)<1e-4);
  assert.ok(Math.abs(checks.upstream[3].native_result.start_curvature)>1e-3);
  assert.equal(checks.straight.status,'verified');assert.ok(Math.abs(checks.straight.best_path_length-1)<1e-6);
  checks.invalid.forEach(s=>assert.equal(s,'invalid'));
  assert.equal(checks.noWorkspace.status,'not_found');assert.match(checks.noWorkspace.error_message,/empty constraint interval/);
  assert.ok(checks.coarse.sampled_points.length<checks.fine.sampled_points.length);
  for(let i=0;i<checks.coarse.control_points.length;i++)assert.ok(Math.hypot(checks.coarse.control_points[i].x-checks.fine.control_points[i].x,checks.coarse.control_points[i].y-checks.fine.control_points[i].y)<1e-5);
  assert.equal(checks.released.native_result.endpoint_curvature_constraint_satisfied,true);
  assert.equal(checks.nonzero.native_result.success,true);
  assert.ok(Math.abs(checks.nonzero.native_result.start_curvature-.01)<1e-5);
  assert.ok(Math.abs(checks.nonzero.native_result.goal_curvature+.01)<1e-5);
  assert.equal(checks.failure.status,'not_found');assert.match(checks.failure.error_message,/OSQP failed/);
  fs.writeFileSync('tests/osqp-port-evidence.json',JSON.stringify({cases:evidence,nonzero:checks.nonzero.native_result,upstreamFixtures:checks.upstream.map(r=>({nativeSuccess:r.native_result.success,status:r.status,count:r.control_points.length})),checks:'passed'},null,2));
  console.log('PASS: native/WASM parity, strict bounds, invalid configs, empty corridor, spacing, released/nonzero endpoint curvature, OSQP failure.');
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
