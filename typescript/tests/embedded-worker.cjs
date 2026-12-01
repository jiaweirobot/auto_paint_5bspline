const assert=require('node:assert/strict');
const fs=require('node:fs');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
const esbuild=require('esbuild');
(async()=>{
 const bundled=esbuild.buildSync({stdin:{contents:"export {generateSpline} from './release/smooth-bspline-planner/src/planner';",resolveDir:process.cwd(),sourcefile:'consumer.ts',loader:'ts'},bundle:true,write:false,platform:'browser',format:'iife',globalName:'Consumer',target:'es2020'}).outputFiles[0].text;
 const packageBundle=esbuild.buildSync({stdin:{contents:"export {generateSpline} from './release/smooth-bspline-planner/dist/index.mjs';",resolveDir:process.cwd(),sourcefile:'package-consumer.ts',loader:'ts'},bundle:true,write:false,platform:'browser',format:'iife',globalName:'PackageConsumer',target:'es2020'}).outputFiles[0].text;
 const browser=await chromium.launch({headless:true,executablePath:process.env.BROWSER_EXE});
 try{const page=await browser.newPage(),requests=[];
 await page.goto('http://localhost:8001/control-points-example.html');
 await page.route('**/*',r=>{requests.push(r.request().url());return r.abort();});
 await page.setContent('<html><body>Local algorithm test</body></html>');
 await page.addScriptTag({content:bundled});
 await page.addScriptTag({content:packageBundle});
 const evidence=await page.evaluate(async()=>{
  let created=0,revoked=0;const create=URL.createObjectURL.bind(URL),revoke=URL.revokeObjectURL.bind(URL);
  URL.createObjectURL=b=>{created++;return create(b);};URL.revokeObjectURL=u=>{revoked++;return revoke(u);};
  const s={x:0,y:0,yaw:0},g={x:2,y:.005,yaw:0};
  const r=await Consumer.generateSpline(s,g);
  const packaged=await PackageConsumer.generateSpline(s,g);
  const tasks=await Promise.all([Consumer.generateSpline(s,{x:1,y:0,yaw:0}),Consumer.generateSpline(s,g,{controlPointCount:12})]);
  const aborter=new AbortController();const cancelled=Consumer.generateSpline(s,g,{signal:aborter.signal}).then(()=>'',e=>e.name);aborter.abort();
  const timeout=await Consumer.generateSpline(s,g,{timeoutMs:1}).then(()=>'',e=>e.name);
  return {r,packaged,tasks,cancelled:await cancelled,timeout,created,revoked};
 });
 assert.equal(evidence.packaged.success,true);assert.equal(evidence.r.success,true);assert.equal(evidence.r.degree,5);assert.equal(evidence.r.controlPoints.length,10);assert.ok(!('knots' in evidence.r));
 evidence.tasks.forEach(r=>assert.equal(r.success,true));assert.equal(evidence.tasks[1].controlPoints.length,12);
 assert.equal(evidence.cancelled,'AbortError');assert.equal(evidence.timeout,'TimeoutError');assert.equal(evidence.created,evidence.revoked);assert.deepEqual(requests,[]);
 fs.writeFileSync('tests/embedded-worker-evidence.json',JSON.stringify({...evidence,networkRequests:requests},null,2));
 console.log('PASS: direct TypeScript import; no HTTP requests, no public/static assets, concurrent solving, cancellation/timeout and Blob URL cleanup.');
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
