// Run actual drawing functions with a recording canvas. No network or commands.
const fs = require('node:fs'), vm = require('node:vm'), path = require('node:path');
const app = process.argv[2] || path.join(__dirname, '../web/app.js');
const calls = [];
const ctx = new Proxy({}, {get: (_, k) => (...args) => calls.push([k, ...args])});
const stub = {getContext: () => ctx, getBoundingClientRect: () => ({width:800,height:400}),
  checked:true, classList:{toggle(){},remove(){}},querySelector:()=>({}),
  style:{},firstElementChild:{replaceChildren(){},append(){}}};
const sandbox = {window:{}, document:{getElementById:()=>({...stub}),querySelectorAll:()=>[],
  createElement:()=>({}),createTextNode:()=>({})}, performance:{now:()=>1000},calls,console};
const code = fs.readFileSync(app,'utf8').replace(/bootstrap\(\);\s*$/, '');
vm.runInNewContext(code + `
  let failed=0;
  function check(name, pass){console.log(name,pass?'PASS':'FAIL');if(!pass)failed++}
  ui.map={width:100,height:40,resolution:.1,originX:1,originY:2,originYaw:Math.PI/2};
  fitMap();
  check('rotated-center', Math.abs(view.cx+1)<1e-6 && Math.abs(view.cy-7)<1e-6);
  check('rotated-bounds',insideMap({x:-1,y:7}) && !insideMap({x:2,y:7}));
  check('upper-bound',!insideMap({x:1,y:12}));
  const pt=worldToScreen(2,3), back=screenToWorld(pt.x,pt.y);
  check('roundtrip',Math.hypot(back.x-2,back.y-3)<1e-6);
  ui.receivedAt=1000;
  ui.sceneAt=1000;
  ui.telemetry={ros_connected:true,pose:{age_ms:0,x:0,y:0},sensor_age_ms:{scan:0},nav:{server_ready:true},map:{width:100}};
  ui.scene={scan_transformed:false,scan_polar:[[90,1],[-90,1]]};
  drawRawScan();
  const dots=calls.filter(c=>c[0]==='fillRect');
  check('left-right',dots.length===2 && dots[0][1]<400 && dots[1][1]>400);
  calls.length=0;
  ui.telemetry.pose.age_ms=2000;
  drawRobot();
  check('hide-stale-pose',calls.length===0);
  ui.telemetry.sensor_age_ms.scan=1000;
  calls.length=0;
  drawRawScan();
  check('hide-stale-scan',calls.length===0);
  updateSafetyButton();
  check('stale-goal-lock',els.sendGoalButton.disabled);
  if(typeof invalidateDisplay==='function'){
    ui.telemetry.pose.age_ms=0; ui.telemetry.sensor_age_ms.scan=0;
    ui.scene.scan_transformed=true;
    check('ready',goalReady());
    ui.sceneAt=300;
    check('stale-scene',!goalReady());
    ui.sceneAt=1000;
    invalidateDisplay();
    check('disconnect',!goalReady() && !ui.scene && !els.safetyConfirm.checked);
  }
  if(failed)throw Error(failed+' display regressions');
`, sandbox);
