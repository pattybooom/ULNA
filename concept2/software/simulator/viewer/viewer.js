import {identity, multiply, transforms, perspective, camera} from './math.js';
const $=id=>document.getElementById(id), canvas=$('scene');
const gl=canvas.getContext('webgl',{antialias:true,alpha:false});
let dirty=true, ready=false, previousTime=0, frameCount=0, meterStart=performance.now();
let state={q:[0,0,0,0,0],moving:false,revision:-1}, rendered=[0,0,0,0,0], dragging=false, pendingPreview=null, previewBusy=false, previewTask=null;
let requestedHead=null,headError=false;
let defaultLimits=[];
let yaw=-.95,elevation=.3,distance=760, pointer=null, sceneParts=[];
function message(text,error=false){$('status').textContent=text;$('status').style.color=error?'#a8352d':'#116f68';}
function shader(type,source){const s=gl.createShader(type);gl.shaderSource(s,source);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));return s;}
let program,loc,gridBuffer,modelBuffer,gridCount,overlayBuffer,trace=[];
function initializeGL(){
  if(!gl)throw Error('WebGL is unavailable. Enable graphics acceleration in your browser and reload.');
  program=gl.createProgram();
  gl.attachShader(program,shader(gl.VERTEX_SHADER,`attribute vec3 position;attribute vec3 normal;uniform mat4 model;uniform mat4 vp;varying vec3 n;void main(){n=mat3(model)*normal;gl_Position=vp*model*vec4(position,1.);}`));
  gl.attachShader(program,shader(gl.FRAGMENT_SHADER,`precision mediump float;uniform vec3 color;uniform float lit;varying vec3 n;void main(){float brightness=1.;if(lit>.5)brightness=.55+.45*abs(dot(normalize(n),normalize(vec3(.3,-.4,.866))));gl_FragColor=vec4(color*brightness,1.);}`));
  gl.linkProgram(program);if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));gl.useProgram(program);
  loc={p:gl.getAttribLocation(program,'position'),n:gl.getAttribLocation(program,'normal'),model:gl.getUniformLocation(program,'model'),vp:gl.getUniformLocation(program,'vp'),color:gl.getUniformLocation(program,'color'),lit:gl.getUniformLocation(program,'lit')};
  overlayBuffer=gl.createBuffer();
  gl.enable(gl.DEPTH_TEST);gl.clearColor(.941,.949,.953,1);
  const grid=[];for(let p=-400;p<=400;p+=50)grid.push(p,-400,0,0,0,1,p,400,0,0,0,1,-400,p,0,0,0,1,400,p,0,0,0,1);
  gridCount=grid.length/6;gridBuffer=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,gridBuffer);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(grid),gl.STATIC_DRAW);
}
function bind(buffer){gl.bindBuffer(gl.ARRAY_BUFFER,buffer);gl.enableVertexAttribArray(loc.p);gl.vertexAttribPointer(loc.p,3,gl.FLOAT,false,24,0);gl.enableVertexAttribArray(loc.n);gl.vertexAttribPointer(loc.n,3,gl.FLOAT,false,24,12);}
function render(now){
  requestAnimationFrame(render);
  if(!ready||document.hidden)return;
  const dt=Math.min(.1,(now-(previousTime||now))/1000);previousTime=now;
  let blending=false;
  rendered=rendered.map((q,i)=>{const d=state.q[i]-q;if(Math.abs(d)<.002)return state.q[i];blending=true;return dragging?state.q[i]:q+d*(1-Math.exp(-dt*70));});
  if(!dirty&&!state.moving&&!blending){if(now-meterStart>1000){$('performance').textContent='GPU view · idle';meterStart=now;frameCount=0;}return;}
  dirty=false;
  const dpr=Math.min(devicePixelRatio||1,2),w=Math.round(canvas.clientWidth*dpr),h=Math.round(canvas.clientHeight*dpr);
  if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h;}
  gl.viewport(0,0,w,h);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  gl.uniformMatrix4fv(loc.vp,false,new Float32Array(multiply(perspective(w/h),camera(yaw,elevation,distance))));
  gl.uniformMatrix4fv(loc.model,false,new Float32Array(identity()));gl.uniform1f(loc.lit,0);gl.uniform3f(loc.color,.76,.80,.82);bind(gridBuffer);gl.drawArrays(gl.LINES,0,gridCount);
  gl.uniform1f(loc.lit,1);bind(modelBuffer);
  const ts=transforms(rendered).map(t=>new Float32Array(t));
  for(const part of sceneParts){gl.uniformMatrix4fv(loc.model,false,ts[part.link]);gl.uniform3fv(loc.color,part.color);gl.drawArrays(gl.TRIANGLES,part.first,part.count);}
  const tipMatrix=ts[5],tip=[tipMatrix[8]*427+tipMatrix[12],tipMatrix[9]*427+tipMatrix[13],tipMatrix[10]*427+tipMatrix[14]];
  if(state.moving&&(!trace.length||Math.hypot(...tip.map((v,i)=>v-trace.at(-1)[i]))>.25)){trace.push(tip);if(trace.length>600)trace.shift();}
  gl.uniform1f(loc.lit,0);gl.uniform3f(loc.color,.07,.44,.41);gl.uniformMatrix4fv(loc.model,false,new Float32Array(identity()));
  bind(overlayBuffer);
  if(trace.length>1){gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(trace.flatMap(p=>[...p,0,0,1])),gl.DYNAMIC_DRAW);gl.drawArrays(gl.LINE_STRIP,0,trace.length);}
  const marker=requestedHead||state.target;
  if(headError)gl.uniform3f(loc.color,.7,.18,.12);
  if(marker){const lines=[];for(let a=0;a<3;a++)for(const sign of [-1,1]){const p=marker.slice();p[a]+=sign*7;lines.push(...p,0,0,1);}gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(lines),gl.DYNAMIC_DRAW);gl.drawArrays(gl.LINES,0,6);}
  frameCount++;
  if(now-meterStart>1000){$('performance').textContent=`GPU view · ${Math.round(frameCount*1000/(now-meterStart))} fps`;meterStart=now;frameCount=0;}
}
function syncHead(point){
  if(!point)return;
  for(let i=0;i<3;i++){$(`head-${i}`).value=point[i].toFixed(2);$(`head-range-${i}`).value=point[i];}
}
function headMessage(text,error=false){$('head-status').textContent=text;$('head-status').style.color=error?'#a8352d':'#44545e';}
function applyState(next){
  if(next.revision<state.revision)return;
  state=next;
  const hardware=next.hardware||{};
  const motorStatus=hardware.fault?`Motor fault: ${hardware.fault}`:hardware.live?(hardware.watchdog_stopped?'Bench control paused · holding positions':'Live bench control · 3 motors · wrist fixed'):hardware.connected?'Three motors connected · read-only':'Simulation · motors disconnected';
  $('hardware-status').textContent=motorStatus;
  $('hardware-status').style.color=hardware.fault?'#a8352d':'#116f68';
  $('jog-mode').textContent=hardware.live?'Live bench control: each step moves its motor and updates the 3D arm.':hardware.connected?'Read-only connection: steps move the simulation. Enable bench control to move servos.':'Simulation preview; no motor commands are sent.';
  $('connect-motors').disabled=!!hardware.connected;
  $('enable-motors').disabled=!hardware.connected||hardware.live||!!hardware.fault;
  $('release-motors').disabled=!hardware.connected;
  $('motor-feedback').textContent=(hardware.feedback||[]).map(r=>`ID${r.id}: ${r.position} ticks · ${r.voltage.toFixed(1)} V · ${r.temperature}°C`).join(' | ');
  $('studio-caption').textContent=hardware.mode==='bench'?'Motor Studio · 3 motors · wrist fixed':'Motor Studio · 3 joint controls · 3D simulation';
  $('mode-caption').textContent=hardware.live?'LIVE BENCH MOTORS.':hardware.connected?'Motors connected read-only.':'Simulation only.';
  const speedLimit=hardware.live?(hardware.max_speed_deg??20):60;
  $('speed').max=speedLimit;
  if(Number($('speed').value)>speedLimit)$('speed').value=speedLimit;
  $('speed-label').value=`${$('speed').value}°/s`;
  $('roll').disabled=!!hardware.live;
  if(hardware.live)$('roll').value=0;
  for(let i=0;i<5;i++){
    const limits=hardware.live?hardware.limits[i]:defaultLimits[i];
    $(`joint-${i}`).min=limits[0];$(`joint-${i}`).max=limits[1];
    $(`joint-${i}`).disabled=!!hardware.live&&(i>=3||limits[0]===limits[1]);
  }
  for(let i=0;i<3;i++){
    $(`jog-angle-${i}`).value=`${next.q[i].toFixed(1)}°`;
    const locked=!!hardware.live&&(i>=hardware.ids.length||!!hardware.fault);
    $(`jog-back-${i}`).disabled=locked||(!!hardware.live&&next.moving);
    $(`jog-forward-${i}`).disabled=locked||(!!hardware.live&&next.moving);
  }
  if(!dragging&&!previewBusy&&!pendingPreview){for(let i=0;i<5;i++){$(`joint-${i}`).value=next.q[i];$(`angle-${i}`).value=`${next.q[i].toFixed(1)}°`;}}
  if(!requestedHead&&!dragging&&!previewBusy&&!pendingPreview)syncHead(next.grip);
  const p=next.grip.map(x=>x.toFixed(1).padStart(7)).join(' ');
  $('readout').textContent=`${next.hardware?.live?'ENCODER GRIP ESTIMATE':'SIMULATED GRIP'} / mm\n${p}\n\n`+next.q.map((q,i)=>`J${i+1} ${q.toFixed(2).padStart(7)}°   ID${next.motors[i]?.[0]??'—'} ${String(next.motors[i]?.[1]??'fixed').padStart(4)}`).join('\n');
}
async function command(data){
  const response=await fetch('/api/command',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({...data,speed:Number($('speed').value)}),signal:AbortSignal.timeout(3000)});
  const result=await response.json();if(!response.ok)throw Error(result.error||'Command failed.');return result;
}
async function act(data){
  try {await flushPreview();if(data.action!=='export'){trace=[];requestedHead=null;headError=false;headMessage('Tool angle adjusts automatically.');}const result=await command(data);applyState(result);message(result.message);dirty=true;}catch(e){message(e.message,true);}
}
function flushPreview(){
  if(previewTask)return previewTask;
  if(!pendingPreview)return Promise.resolve();
  previewBusy=true;
  previewTask=(async()=>{
    try{
      while(pendingPreview){
        const data=pendingPreview;pendingPreview=null;
        try{
          const result=await command(data);
          if(!pendingPreview){
            applyState(result);message(result.message);headError=false;
            if(data.action==='position_preview'){
              headMessage(result.hardware?.live?'Motor target scheduled. The arm view follows encoder feedback.':`Reached X ${result.grip[0].toFixed(1)}, Y ${result.grip[1].toFixed(1)}, Z ${result.grip[2].toFixed(1)} mm.`);
            }
            dirty=true;
          }
        }catch(e){
          if(!pendingPreview){headError=data.action==='position_preview';message(e.message,true);if(headError)headMessage('Target rejected. The previous valid target is unchanged.',true);dirty=true;}
        }
      }
    }finally{previewBusy=false;previewTask=null;}
  })();
  return previewTask;
}
async function poll(){
  const started=performance.now();
  try{
    if(!dragging&&!previewBusy&&!pendingPreview&&!document.hidden){const response=await fetch('/api/state',{signal:AbortSignal.timeout(2000)});if(!response.ok)throw Error('State unavailable.');applyState(await response.json());}
  }catch(e){message('Connection lost. Keep the Python simulator running, then reload.',true);}
  setTimeout(poll,Math.max(4,(state.moving?20:150)-(performance.now()-started)));
}
canvas.addEventListener('pointerdown',e=>{pointer=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId);});
canvas.addEventListener('pointermove',e=>{if(!pointer)return;yaw-=(e.clientX-pointer[0])*.008;elevation=Math.max(-.15,Math.min(1.45,elevation+(e.clientY-pointer[1])*.006));pointer=[e.clientX,e.clientY];dirty=true;});
canvas.addEventListener('pointerup',()=>pointer=null);canvas.addEventListener('pointercancel',()=>pointer=null);
canvas.addEventListener('wheel',e=>{e.preventDefault();distance=Math.max(170,Math.min(1800,distance*Math.exp(e.deltaY*.001)));dirty=true;},{passive:false});
canvas.addEventListener('webglcontextlost',e=>{e.preventDefault();ready=false;message('The graphics context was lost. Reload to restore the view.',true);});
new ResizeObserver(()=>dirty=true).observe(canvas);
$('reset').onclick=()=>{yaw=-.95;elevation=.3;distance=760;dirty=true;};
$('speed').oninput=()=>$('speed-label').value=`${$('speed').value}°/s`;
$('target-form').onsubmit=e=>{e.preventDefault();act({action:'solve',target:[$('x'),$('y'),$('z')].map(e=>Number(e.value)),pitch:Number($('pitch').value),roll:Number($('roll').value)});};
$('sync-head').onclick=async()=>{await flushPreview();requestedHead=null;headError=false;syncHead(state.grip);headMessage('Coordinates matched to the current head position.');message('Head controls matched to the current position.');dirty=true;};
async function refreshPorts(){
  try{const data=await(await fetch('/api/ports')).json();const select=$('motor-port'),chosen=select.value;select.replaceChildren();for(const p of data.ports){const option=document.createElement('option');option.value=p.device;option.textContent=`${p.description} · ${p.device}`;select.append(option);}if(!data.ports.length){const option=document.createElement('option');option.value='';option.textContent='No USB servo adapter detected';select.append(option);}if([...select.options].some(o=>o.value===chosen))select.value=chosen;}catch(e){message('Could not list USB adapters.',true);}
}
$('refresh-ports').onclick=refreshPorts;
$('connect-motors').onclick=()=>act({action:'hardware_connect',device:$('motor-port').value});
$('enable-motors').onclick=()=>act({action:'hardware_enable_bench'});
$('release-motors').onclick=()=>act({action:'hardware_disconnect'});
refreshPorts();
$('home').onclick=()=>act({action:'home'});$('stop').onclick=()=>{pendingPreview=null;act({action:'stop'});};$('export').onclick=()=>act({action:'export'});
async function start(){
  try{
    initializeGL();
    const [metaResponse,geometryResponse]=await Promise.all([fetch('/api/model'),fetch('/geometry.bin')]);
    const meta=await metaResponse.json();sceneParts=meta.parts;defaultLimits=meta.limits;
    const jogNames=['Motor 1 · Base','Motor 2 · Shoulder','Motor 3 · Elbow'];
    for(let i=0;i<3;i++){
      const row=document.createElement('div');row.className='jog-row';
      row.innerHTML=`<span class="jog-name">${jogNames[i]}<output id="jog-angle-${i}">0.0°</output></span><button class="jog-button" id="jog-back-${i}" type="button" aria-label="Step ${jogNames[i]} backward">−</button><button class="jog-button" id="jog-forward-${i}" type="button" aria-label="Step ${jogNames[i]} forward">+</button>`;
      $('jog-controls').append(row);
      $(`jog-back-${i}`).onclick=()=>act({action:'jog',joint:i,delta:-Number($('jog-step').value)});
      $(`jog-forward-${i}`).onclick=()=>act({action:'jog',joint:i,delta:Number($('jog-step').value)});
    }
    for(let i=0;i<3;i++){
      const axis=['X','Y','Z'][i],lo=i===2?0:-357,hi=i===2?427:357;
      const row=document.createElement('div');row.className='coordinate';
      row.innerHTML=`<label for="head-${i}">Head ${axis} / mm<input id="head-${i}" type="number" step="1" value="0"></label><input id="head-range-${i}" aria-label="Head ${axis} slider" type="range" min="${lo}" max="${hi}" step="1" value="0">`;
      $('head-controls').append(row);
      const number=$(`head-${i}`),slider=$(`head-range-${i}`);
      const update=source=>{
        if(source.value===''||!Number.isFinite(Number(source.value)))return;
        const target=requestedHead?requestedHead.slice():state.grip.slice();target[i]=Number(source.value);
        requestedHead=target;number.value=target[i];slider.value=target[i];
        pendingPreview={action:'position_preview',target};trace=[];dirty=true;flushPreview();
      };
      slider.onpointerdown=()=>dragging=true;slider.oninput=()=>update(slider);
      slider.onchange=()=>dragging=false;slider.onpointerup=()=>dragging=false;slider.onpointercancel=()=>dragging=false;slider.onblur=()=>dragging=false;
      number.oninput=()=>update(number);
    }
    for(let i=0;i<5;i++){
      const row=document.createElement('div');row.className='joint';
      row.innerHTML=`<label for="joint-${i}">${meta.names[i]}<output id="angle-${i}">0.0°</output></label><input id="joint-${i}" type="range" min="${meta.limits[i][0]}" max="${meta.limits[i][1]}" step="0.1" value="0">`;
      $('joints').append(row);const slider=$(`joint-${i}`);
      slider.onpointerdown=()=>dragging=true;
      slider.oninput=()=>{requestedHead=null;headError=false;trace=[];dragging=true;const q=state.q.slice();q[i]=Number(slider.value);if(!state.hardware?.live){state={...state,q,moving:false};rendered=q.slice();}pendingPreview={action:'preview',q};$(`angle-${i}`).value=`${q[i].toFixed(1)}°`;dirty=true;flushPreview();};
      slider.onchange=()=>{dragging=false;flushPreview();};slider.onpointerup=()=>dragging=false;slider.onpointercancel=()=>dragging=false;slider.onblur=()=>dragging=false;
    }
    modelBuffer=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,modelBuffer);gl.bufferData(gl.ARRAY_BUFFER,await geometryResponse.arrayBuffer(),gl.STATIC_DRAW);
    applyState(await(await fetch('/api/state')).json());syncHead(state.grip);ready=true;message(state.message);poll();requestAnimationFrame(render);
  }catch(e){message(e.message,true);$('performance').textContent='View unavailable';}
}
start();
