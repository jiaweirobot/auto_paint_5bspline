const assert=require('node:assert/strict');
const {chromium}=require(process.env.PLAYWRIGHT_MODULE||'playwright');
(async()=>{const browser=await chromium.launch({headless:true,executablePath:process.env.BROWSER_EXE});try{
 const page=await browser.newPage();
 // A silent worker deterministically exercises timeout and cancellation UI.
 await page.route('**/smooth-worker.js',r=>r.fulfill({contentType:'application/javascript',body:'self.onmessage=function(){};'}));
 await page.goto('http://localhost:8000/index.html');
 await page.click('[data-preset=short]');
 await page.click('#stopSolve');
 assert.match(await page.locator('#statusText').innerText(),/搜索已停止/);
 await page.click('[data-preset=short]');
 await page.waitForFunction(()=>document.getElementById('statusText').textContent.includes('5 秒'),{},{timeout:8000});
 assert.ok(await page.locator('#stopSolve').isDisabled());
 // Worker load/runtime errors must never start a synchronous solve on the page.
 await page.unroute('**/smooth-worker.js');
 await page.route('**/smooth-worker.js',r=>r.fulfill({contentType:'application/javascript',body:'throw new Error("test worker failure");'}));
 await page.click('[data-preset=short]');
 await page.waitForFunction(()=>document.getElementById('statusText').textContent.includes('后台计算线程启动失败'));
 console.log('PASS: stop, 5-second timeout, worker failure without main-thread fallback (injected worker faults).');
}finally{await browser.close();}})().catch(e=>{console.error(e);process.exitCode=1;});
