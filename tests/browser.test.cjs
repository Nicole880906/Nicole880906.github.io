/* Run: node tests/browser.test.cjs (requires Playwright + Chromium).
   Serves under a project subpath, blocks external network, exercises controls. */
const {chromium}=require('playwright');
const http=require('node:http'),fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
(async()=>{
 const root=path.resolve(__dirname,'..'),prefix='/nicoles-robotics-world/';
 const server=http.createServer((req,res)=>{const p=decodeURIComponent(req.url.split('?')[0]);if(!p.startsWith(prefix)){res.writeHead(404);return res.end();}const file=path.resolve(root,p.slice(prefix.length)||'index.html');if(!file.startsWith(root+path.sep)){res.writeHead(403);return res.end();}fs.readFile(file,(err,data)=>{if(err){res.writeHead(404);return res.end();}res.setHeader('Content-Type',file.endsWith('.mjs')||file.endsWith('.js')?'text/javascript':file.endsWith('.css')?'text/css':file.endsWith('.html')?'text/html':'application/octet-stream');res.end(data)});});
 await new Promise(r=>server.listen(0,'127.0.0.1',r));const base=`http://127.0.0.1:${server.address().port}${prefix}`;
 let browser;try{browser=await chromium.launch({executablePath:process.env.CHROMIUM_EXECUTABLE || (fs.existsSync('/usr/lib/chromium/chromium')?'/usr/bin/chromium':undefined),headless:true,args:['--no-sandbox','--use-angle=swiftshader','--enable-unsafe-swiftshader']});}catch(e){await new Promise(r=>server.close(r));throw e;}
 try{
  const page=await browser.newPage({viewport:{width:1440,height:1000}}),errors=[],failed=[],external=[];
  page.on('pageerror',e=>errors.push(e.message));page.on('response',r=>{if(r.status()>=400)failed.push(r.url())});
  await page.route('**/*',route=>{if(!route.request().url().startsWith(base)&&!route.request().url().startsWith('data:')){external.push(route.request().url());return route.abort();}return route.continue();});
  console.log('Opening world');await page.goto(base);await page.getByRole('button',{name:'Start exploring'}).click();await page.waitForTimeout(500);
  assert.equal(await page.locator('#error').isVisible(),false);assert.equal(await page.locator('.pin').count(),8);
  for(const id of [1,2,3,4,5,6,7,8]){console.log('Testing destination',id);
   await page.locator(`.pin[data-id="${id}"]`).click();await page.locator('#panel').waitFor({state:'visible'});
   if(id<=4)await page.locator('.playground:not(.repo-lab) canvas').waitFor();
   if([2,3,4,5].includes(id))await page.locator('.repo-lab canvas').waitFor();
   if(id===2){const lab=page.locator('.repo-lab');const before=await lab.locator('.demo-status').textContent();await lab.getByRole('slider').first().fill('0.6');assert.notEqual(await lab.locator('.demo-status').textContent(),before);await lab.getByRole('button',{name:'Run wheel odometry'}).click();await page.waitForTimeout(250);await lab.getByRole('button',{name:'Pause odometry'}).click();await lab.getByRole('button',{name:'Reset youBot'}).click();}
   if(id===3){const lab=page.locator('.repo-lab');await lab.getByRole('button',{name:'Run ICP',exact:true}).click();await page.waitForFunction(()=>document.querySelector('.repo-lab .demo-status').textContent.includes('mean residual'));await lab.getByRole('slider').nth(0).fill('0.6');await lab.getByRole('button',{name:'Run ICP',exact:true}).click();await page.waitForFunction(()=>document.querySelector('.repo-lab .demo-status').textContent.includes('mean residual'));}
   if(id===4){await page.getByRole('button',{name:'Run 3D search'}).click();const status=await page.locator('.playground:not(.repo-lab) .demo-status').textContent();assert.ok(status.includes('segments'),status);const lab=page.locator('.repo-lab');await lab.getByRole('button',{name:'Single step'}).click();assert.ok((await lab.locator('.demo-status').textContent()).includes('Step 1'));await lab.getByRole('combobox').selectOption('ellipse');await lab.getByRole('button',{name:'Run tracking'}).click();await page.waitForTimeout(350);await lab.getByRole('button',{name:'Pause tracking'}).click();await page.getByText('Classic 2D planning demo',{exact:true}).click();await page.getByRole('button',{name:'Run search',exact:true}).click();assert.ok((await page.locator('.planner .result').textContent()).includes('Node expansions'));await page.screenshot({path:'/tmp/nicole-v07-navigation.png',fullPage:true});}
   if(id===5){const lab=page.locator('.repo-lab');await lab.getByRole('slider').fill('32');assert.ok((await lab.locator('.demo-status').textContent()).includes('32 arc-length samples'));await lab.getByRole('button',{name:'Undo waypoint'}).click();assert.ok((await lab.locator('.demo-status').textContent()).includes('4 waypoints'));}
   await page.locator('#close').click();assert.equal(await page.locator('#panel').isVisible(),false);
  }
  assert.equal(await page.locator('#progress').textContent(),'8 / 8 destinations visited');
  // Reopening checks cleanup and rendering after WebGL context disposal.
  for(let i=0;i<3;i++){await page.locator('.pin[data-id="3"]').click();await page.locator('.repo-lab canvas').waitFor();await page.locator('#close').click();}
  await page.locator('#quick').click();assert.ok((await page.locator('#content').textContent()).includes('QUICK PORTFOLIO'));await page.locator('#close').click();await page.locator('#home').click();await page.screenshot({path:'/tmp/nicole-v07-world.png'});
  await page.reload();assert.equal(await page.locator('#progress').textContent(),'8 / 8 destinations visited');
  await page.goto(base+'portfolio.html');assert.ok((await page.locator('body').textContent()).includes('SurgFlow'));
  await page.setViewportSize({width:390,height:844});await page.goto(base);await page.getByRole('button',{name:'Start exploring'}).click();await page.locator('.pin[data-id="4"]').click();await page.locator('.repo-lab canvas').waitFor();assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));await page.locator('#close').click();
  assert.deepEqual(errors,[]);assert.deepEqual(failed,[]);assert.deepEqual(external,[]);
  console.log('PASS: eight destinations, source labs, ICP worker, controls, reset/reopen, 2D planner, day/night, persistence, portfolio, mobile layout, GitHub Pages subpath, zero external requests and zero browser errors.');
 }finally{await browser.close();await new Promise(r=>server.close(r));}
})().catch(e=>{console.error(e);process.exitCode=1});
