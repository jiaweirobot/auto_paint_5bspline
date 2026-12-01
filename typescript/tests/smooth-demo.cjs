const assert=require('node:assert/strict');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
(async()=>{
 const browser=await chromium.launch({headless:true,...(process.env.BROWSER_EXE?{executablePath:process.env.BROWSER_EXE}:{})});
 try{
  const page=await browser.newPage({viewport:{width:1280,height:1000}}),errors=[];
  page.on('pageerror',e=>errors.push(e.message));
  await page.goto(process.env.DEMO_URL||'http://localhost:8000/index.html');
  assert.equal(Number(await page.locator('#maxRate').inputValue()),5);
  assert.equal(Number(await page.locator('#maxCurvature').inputValue()),5);
  assert.equal(await page.locator('#splineDegree').inputValue(),'5');
  await page.selectOption('#hermiteSeed','false');
  await page.selectOption('#splineDegree','3');
  await page.fill('#maxCurvature','0.5');
  await page.fill('#maxRate','0.05'); // Retain explicit cubic legacy regressions.
  const ready=()=>page.waitForFunction(()=>{const r=window.__cpgen_test.getState().result;return r&&r.status==='verified';});
  await page.click('[data-preset=short]');await ready();
  assert.match(await page.locator('#statGrid').innerText(),/1.000/);
  assert.ok(await page.locator('#rateSvg polyline').count()>0);
  assert.ok(await page.locator('#tableScroll tbody tr').count()>50);
  await page.click('[data-preset=gentle]');await ready();
  assert.ok(await page.evaluate(()=>window.__cpgen_test.getState().result.rate_bound<=.05));
  await page.fill('#sampleStep','0.05');
  await page.waitForFunction(()=>{const r=window.__cpgen_test.getState().result;return r&&r.status==='verified'&&r.sampled_points.length<50;});
  await page.locator('#poseEditor summary').click();
  assert.equal(await page.locator('#maxLength').count(),0);
  for(const [id,value] of Object.entries({poseSX:-10.2,poseSY:3.1,poseSA:2,poseGX:5.7,poseGY:-4.6,poseGA:-19}))await page.fill('#'+id,String(value));
  await page.click('#applyPose');await ready();
  assert.ok(await page.evaluate(()=>{const r=window.__cpgen_test.getState().result;return r.best_path_length>17&&r.rate_bound<=.05;}));
  for(const id of ['poseSX','poseSY','poseSA'])await page.fill('#'+id,'0');
  await page.fill('#poseGA','0');await page.fill('#poseGY','0');await page.fill('#poseGX','1');await page.click('#applyPose');await ready();
  await page.fill('#maxRate','-1');await page.waitForFunction(()=>window.__cpgen_test.getState().result?.status==='invalid');
  await page.fill('#maxRate','0.05');await ready();
  // Actual mouse placement and drag sets both positions and directions.
  await page.click('#resetBtn');await page.locator('#mapSvg').scrollIntoViewIfNeeded();
  const box=await page.locator('#mapSvg').boundingBox();
  for(const frac of [.25,.75]){
   await page.mouse.move(box.x+box.width*frac,box.y+box.height*.5);await page.mouse.down();
   await page.mouse.move(box.x+box.width*(frac+.08),box.y+box.height*.5,{steps:4});await page.mouse.up();
  }
  await ready();
  const drawn=await page.evaluate(()=>window.__cpgen_test.getState());
  assert.ok(drawn.goal.x>drawn.start.x);assert.ok(Math.abs(drawn.start.yaw)<1e-8);assert.ok(Math.abs(drawn.goal.yaw)<1e-8);
  await page.selectOption('#plannerMode','legacy');
  await page.waitForFunction(()=>{const r=window.__cpgen_test.getState().result;return r&&!r.smooth_mode;});
  await page.selectOption('#plannerMode','smooth');await page.click('[data-preset=gentle]');await ready();
  // Rotate the goal arrow using its actual rendered polygon, then restore.
  await page.locator('#mapSvg').scrollIntoViewIfNeeded();
  const tip=await page.evaluate(()=>{const svg=document.getElementById('mapSvg'),p=document.querySelectorAll('#markersG polygon')[1].points.getItem(0),m=svg.getScreenCTM();return{x:m.a*p.x+m.e,y:m.d*p.y+m.f};});
  await page.mouse.move(tip.x,tip.y);await page.mouse.down();await page.mouse.move(tip.x,tip.y-2,{steps:3});await page.mouse.up();
  assert.ok(Math.abs(await page.evaluate(()=>window.__cpgen_test.getState().goal.yaw))>.001);
  await page.click('[data-preset=gentle]');await ready();
  await page.screenshot({path:'tests/smooth-demo.png',fullPage:true});
  await page.fill('#maxRate','2.0');
  for(const [id,value] of Object.entries({poseSX:0,poseSY:0,poseSA:-8,poseGX:1.6,poseGY:-.44,poseGA:-18}))await page.fill('#'+id,String(value));
  await page.click('#applyPose');await ready();
  assert.ok(await page.evaluate(()=>{const r=window.__cpgen_test.getState().result;return r.best_path_length<2&&r.rate_bound<2;}));
  for(const [id,value] of Object.entries({poseSX:0,poseSY:0,poseSA:-1,poseGX:1.79,poseGY:-1.19,poseGA:-87}))await page.fill('#'+id,String(value));
  await page.click('#applyPose');await ready();
  assert.ok(await page.evaluate(()=>{const r=window.__cpgen_test.getState().result;return Math.abs(window.__cpgen_test.getState().start.yaw+Math.PI/180)<1e-9&&r.search_stage==='detour'&&r.control_points.length>8&&r.curvature_bound<.5&&r.rate_bound<2;}));
  await page.screenshot({path:'tests/smooth-detour.png',fullPage:true});
  // A new request cancels the old worker and must retain the new result.
  await page.click('#applyPose');await page.click('[data-preset=short]');await ready();
  assert.ok(await page.evaluate(()=>Math.abs(window.__cpgen_test.getState().result.best_path_length-1)<1e-6));
  await page.fill('#maxCurvature','5');
  for(const degree of ['5','3']){
   await page.selectOption('#splineDegree',degree);await page.click('[data-preset=gentle]');
   await page.waitForFunction(d=>{const r=window.__cpgen_test.getState().result;return r&&r.status==='verified'&&r.degree===Number(d);},degree);
   assert.ok(await page.evaluate(()=>{const r=window.__cpgen_test.getState().result;return r.curvature_bound<5&&r.rate_bound<2;}));
  }
  await page.selectOption('#splineDegree','5');await page.click('[data-preset=gentle]');await ready();
  await page.screenshot({path:'tests/smooth-degree.png',fullPage:true});
  await page.fill('#maxRate','5');await page.selectOption('#hermiteSeed','true');
  for(const [id,value] of Object.entries({poseSX:0,poseSY:0,poseSA:0,poseGX:.87,poseGY:-.17,poseGA:-15}))await page.fill('#'+id,String(value));
  await page.click('#applyPose');await ready();
  assert.ok(await page.evaluate(()=>{const r=window.__cpgen_test.getState().result;return r.degree===5&&r.search_stage==='hermite'&&r.best_path_length<1&&r.curvature_bound<5&&r.rate_bound<5&&r.hermite_corridor_bound<=.5;}));
  await page.screenshot({path:'tests/hermite-hybrid.png',fullPage:true});
  assert.deepEqual(errors,[]);
  console.log('PASS: presets, sample spacing, screenshot-like 18 m route, no length cap, invalid inputs, mouse-drawn poses/headings, mode switching, rate chart/table; real local solver, no mocks.');
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
