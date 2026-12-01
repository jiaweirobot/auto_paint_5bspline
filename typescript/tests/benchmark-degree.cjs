const fs=require('node:fs');
const path=require('node:path');
const crypto=require('node:crypto');
const os=require('node:os');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
const directOnly=process.env.DIRECT_ONLY==='1';
const output=path.resolve(__dirname,directOnly?'../evaluation/degree-1.1.0-direct':'../evaluation/degree-1.1.0');
fs.mkdirSync(output,{recursive:true});
let seed=20261118;
function rng(){seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;}
const distances=[[.2,.5],[.5,1],[1,2],[2,5]];
const headings=[[0,15],[15,60],[60,180]];
const cases=[];
for(let d=0;d<4;d++)for(let a=0;a<3;a++)for(let i=0;i<10;i++){
 const distance=distances[d][0]+rng()*(distances[d][1]-distances[d][0]);
 const yaw=()=>{const angle=headings[a][0]+rng()*(headings[a][1]-headings[a][0]);return (rng()<.5?-1:1)*angle*Math.PI/180;};
 cases.push({id:cases.length+1,distanceBin:distances[d].join('–'),headingBin:headings[a].join('–'),distance,start:{x:0,y:0,yaw:yaw()},goal:{x:distance,y:0,yaw:yaw()}});
}
// Fixed shuffle avoids running every near-distance sample in one time block.
for(let i=cases.length-1;i>0;i--){const j=Math.floor(rng()*(i+1));[cases[i],cases[j]]=[cases[j],cases[i]];}
const source=path.resolve(__dirname,'../release/smooth-bspline-planner/dist/index.mjs');
const manifest={seed:20261118,caseCount:cases.length,timeoutMs:5000,options:{maxCurvature:5,maxRate:2,sampleStep:.01,controlPointCount:8,iterations:650,expandSearch:!directOnly},sourceSha256:crypto.createHash('sha256').update(fs.readFileSync(source)).digest('hex'),node:process.version,cpu:os.cpus()[0]?.model,logicalCpus:os.cpus().length,date:new Date().toISOString(),cases};
fs.writeFileSync(path.join(output,'cases.json'),JSON.stringify(manifest,null,2));
(async()=>{
 const browser=await chromium.launch({headless:true,executablePath:process.env.BROWSER_EXE});
 try{
  manifest.browser=browser.version();fs.writeFileSync(path.join(output,'cases.json'),JSON.stringify(manifest,null,2));
  const page=await browser.newPage();await page.goto('http://localhost:8001/example.html');
  const results=[];
  for(let i=0;i<cases.length;i++){
   const c=cases[i];
   for(const degree of i%2?[5,3]:[3,5]){
    const r=await page.evaluate(async({c,degree,options})=>{
     const {solveSmoothPath}=await import('./dist/client.mjs');const t=performance.now();
     try{const r=await solveSmoothPath(c.start,c.goal,{...options,degree},{workerUrl:new URL('./dist/smooth-worker.mjs',location.href),timeoutMs:5000});
      const first=r.sampled_points[0],last=r.sampled_points.at(-1);
      const angle=(a,b)=>Math.abs(Math.atan2(Math.sin(a-b),Math.cos(a-b)));
      const accepted=r.status==='verified'&&r.curvature_bound<5&&r.rate_bound<2&&first&&last&&Math.hypot(first.x-c.start.x,first.y-c.start.y)<1e-7&&Math.hypot(last.x-c.goal.x,last.y-c.goal.y)<1e-7&&angle(first.yaw,c.start.yaw)<1e-7&&angle(last.yaw,c.goal.yaw)<1e-7&&Math.abs(first.curvature)<1e-7&&Math.abs(last.curvature)<1e-7;
      return {degree,status:r.status,accepted:!!accepted,ms:performance.now()-t,length:r.best_path_length,k:r.curvature_bound,rate:r.rate_bound,stage:r.search_stage,n:r.control_points.length,attempts:r.search_attempts,evaluations:r.evaluated_candidate_count,error:r.error_message};
     }catch(e){return {degree,status:e.name,accepted:false,ms:performance.now()-t,error:e.message};}
    },{c,degree,options:manifest.options});
    results.push({id:c.id,distanceBin:c.distanceBin,headingBin:c.headingBin,...r});
    fs.writeFileSync(path.join(output,'results.json'),JSON.stringify(results,null,2));
   }
   if((i+1)%10===0)console.log(JSON.stringify({completed:i+1,total:cases.length,success3:results.filter(r=>r.degree===3&&r.accepted).length,success5:results.filter(r=>r.degree===5&&r.accepted).length}));
  }
  console.log('COMPLETE '+output);
 }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
