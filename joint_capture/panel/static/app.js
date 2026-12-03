const $ = id => document.getElementById(id);
const joint = document.body.dataset.joint === 'true';
let token='', state={status:'connecting'}, currentView='both', rotation=0, frozen=false, latestImage=null;
let chartHistory=[], sessionId=-1, imageBusy=false, imageTimer=null, controlBusy=false;
let firstBattery=null, controlError='';
let settingsDirty=false;
const colors=['#a2e4b8','#6eafff','#f4b579'];
const number=(value,digits=0)=>Number.isFinite(value)?value.toFixed(digits):'—';
const count=value=>Number.isFinite(value)?value.toLocaleString('en-US'):'0';
function setText(id,text){$(id).textContent=text;}
function duration(seconds){return [Math.floor(seconds/3600),Math.floor(seconds/60)%60,Math.floor(seconds)%60].map(x=>String(x).padStart(2,'0')).join(':');}
function notice(message){$('notice').hidden=!message;setText('notice',message||'');}
function selectedControls(){
  const controlled=$('resolution').value==='2656x1328';
  return {profile:controlled?'controlled':'live',fps:Number($('captureFps').value),exposure_mode:controlled?$('exposureMode').value:'preserve',shutter_denominator:Number($('shutter').value),iso:Number($('captureIso').value)};
}
function renderControls(s){
  if(!settingsDirty&&!controlBusy){
    if(s.resolution)$('resolution').value=s.resolution;
    if(s.controls){
      const c=s.controls;
      $('exposureMode').value=c.exposure_mode==='manual'?'manual':'auto';
      $('shutter').value=String(c.shutter_denominator);$('captureIso').value=String(c.iso);
    }
  }
  const controlled=$('resolution').value==='2656x1328',manual=controlled&&$('exposureMode').value==='manual';
  const locked=controlBusy||Boolean(s.recording?.busy)||s.status==='connecting'||(joint&&(!token||s.status==='stale'));
  $('resolution').disabled=joint||locked;$('exposureMode').disabled=locked||!controlled;
  $('shutter').disabled=locked||!manual;$('captureIso').disabled=locked||!manual;
  $('applySettings').disabled=locked||!settingsDirty;
  setText('settingsBadge',controlBusy?'正在应用':settingsDirty?'尚未应用':s.status==='streaming'?'当前参数':'预览未启动');
  $('settingsBadge').className='badge '+(settingsDirty?'warn':s.status==='streaming'?'ok':'');
  setText('settingsHint',controlled?'可控曝光预览输出 2656 × 1328；手动曝光下同时设置 ISO。':'此实时流模式使用自动曝光；需要指定快门时请选择可控曝光预览。');
  const active=s.controls||{};
  const text=s.status!=='streaming'?'等待实际曝光':active.exposure_mode==='manual'?
    `${s.exposure_verified?'已核验':'等待核验'} · 目标 ${(1000/active.shutter_denominator).toFixed(2)} ms / 实际 ${number(s.exposure_ms,2)} ms`:
    `实际曝光 ${number(s.exposure_ms,2)} ms · 自动调节`;
  setText('exposureCheck',text);
  $('exposureCheck').classList.toggle('warn',s.status==='streaming'&&active.exposure_mode==='manual'&&!s.exposure_verified);
}
function renderState(s){
  state=s;
  const live=s.status==='streaming';
  if(s.session_id!==sessionId||(!live&&latestImage)){
    sessionId=s.session_id;chartHistory=[];latestImage=null;firstBattery=null;drawFeed();
  }
  const rec=s.recording||{}, recordingBusy=Boolean(rec.busy);
  const recNames={opening:'正在打开 MCAP',idle:'未录制',starting:'正在启动',recording:'录制中',stopping:'正在写入剩余数据',finalizing:'正在校验帧索引',complete:'已保存',error:'录制异常',interrupted:'录制中断'};
  if(joint){
    recNames.starting='等待 X5 关键帧';
    recNames.finalizing='正在检查 MCAP';
  }
  setText('recordBadge',recNames[rec.status]||'未录制');
  $('recordBadge').className='badge '+(rec.status==='recording'?'recording':rec.status==='complete'?'ok':['error','interrupted'].includes(rec.status)?'warn':'');
  setText('recordDuration',duration(rec.elapsed_s||0));
  setText('diskFree',Number.isFinite(rec.free_gib)?`可用 ${rec.free_gib.toFixed(1)} GiB`:'');
  $('recordStart').disabled=controlBusy||recordingBusy||!live||(joint&&(!s.joint_capture?.ready||s.devices?.hik?.status!=='streaming'||s.hik_controls?.applying))||settingsDirty||(s.controls?.exposure_mode==='manual'&&!s.exposure_verified);
  $('recordStop').disabled=controlBusy||!rec.can_stop;
  setText('recordPath',rec.path||rec.root||'等待连接服务');
  setText('recordCounts',rec.path?`${rec.resolution?rec.resolution+' · ':''}${count(rec.video_packets)} 个视频包 · ${count(rec.imu_samples)} 条 IMU · ${number((rec.video_bytes||0)/1048576,1)} MiB 视频`:'保存完整分辨率视频、全部 IMU 样本和时间戳');
  const idx=rec.index||{};
  const ev=idx.exposure_validation;
  setText('recordResult',idx.frames?`${count(idx.frames)} 帧已校验 · ${count(idx.invalid_frame_timestamps)} 帧时间戳无效${ev?` · ${count(ev.out_of_tolerance_frames)} 帧曝光不匹配`:''}`:'');
  $('recordResult').classList.toggle('warn',Boolean(ev?.out_of_tolerance_frames));
  const hints={recording:'正在保存原始视频与全部 IMU。预览的缩放、旋转和曲线暂停不影响录制。',stopping:'正在排空写入队列并关闭文件，请等待。',finalizing:'原始数据已写入，正在解码校验并生成 frames.csv；完成前请保持服务运行。',complete:'已保存原始视频、逐帧索引、IMU、曝光与元信息。需要独立 PNG 图像时可使用导出工具。'};
  setText('recordHint',rec.message||hints[rec.status]||'开始时会短暂重启预览；停止后自动校验视频并生成逐帧索引。');
  if(joint){
    renderJoint(s,rec);
    jointTools.render(s,rec,controlBusy);
  }
  const names={streaming:'实时连接',waiting:'等待相机',connecting:'正在连接',stopped:'已手动断开',disconnected:'相机已断开',permission:'USB 权限不足',error:'连接失败',stale:'面板连接中断'};
  $('connection').className='status '+(live?'online':(['error','stale','permission'].includes(s.status)?'error':''));
  $('connection').querySelector('span').textContent=names[s.status]||s.status;
  if(joint){
    const ready=s.joint_capture?.ready&&live&&(s.controls?.exposure_mode!=='manual'||s.exposure_verified);
    $('connection').querySelector('span').textContent=ready?'三设备就绪':'等待设备';
    $('connection').className='status '+(ready?'online':'');
  }
  $('connectBtn').textContent=joint?(live?'重连 X5':'连接 X5'):(live?'重新连接':'连接相机');
  $('disconnectBtn').disabled=controlBusy||recordingBusy||s.status==='stopped'||(joint&&(!token||s.status==='stale'));
  $('connectBtn').disabled=controlBusy||recordingBusy||s.status==='connecting'||(joint&&(!token||s.status==='stale'));
  renderControls(s);
  notice(controlError||(joint&&s.status!=='stale'?'':s.message)||'');
  setText('duration',duration(s.uptime||0));
  setText('firmware',s.firmware?`X5 · ${s.firmware}`:'等待设备信息');
  setText('fps',live?number(s.fps,1):'—');setText('imuHz',live?number(s.imu_hz,0):'—');setText('mbps',live?number(s.mbps,2):'—');
  setText('frameTotal',count(s.frames));setText('imuTotal',count(s.imu_count));
  setText('encoding',s.codec?`${s.codec} · ${s.width||'—'} × ${s.height||'—'}`:'等待视频流');
  const battery=s.battery;
  if(battery){
    // Prefer the SDK scale; fall back only when firmware returns an absent scale.
    const pct=battery.scale>0?battery.level/battery.scale*100:battery.level;
    setText('battery',number(pct,0));$('batteryFill').style.width=`${Math.max(0,Math.min(100,pct))}%`;
    const external=battery.power_type===1;
    setText('powerSource',external?'SDK：外部电源':'SDK：电池供电');
    setText('powerNote',external?'相机报告外部供电。供电不足时，电池仍可能补充功率；请结合电量趋势观察。':'相机当前报告电池供电。USB 数据连接已建立，但不能据此认定电池正在充电。');
    if(firstBattery===null)firstBattery=pct;
    const delta=pct-firstBattery;
    setText('batteryTrend',delta===0?'电量暂未变化 · 每 10 秒更新':`本次连接电量${delta>0?'上升':'下降'} ${Math.abs(delta).toFixed(0)} 个百分点`);
  }else{setText('battery','—');$('batteryFill').style.width='0%';setText('powerSource','供电状态未知');setText('powerNote','等待相机返回电源信息。');setText('batteryTrend','电量每 10 秒更新');}
  setText('videoBadge',live&&s.frames?`${s.width} × ${s.height}`:'等待画面');
  $('videoBadge').className='badge '+(live&&s.frames?'ok':'');
  const fresh=live&&s.image_age_ms>=0&&s.image_age_ms<2000;
  $('liveDot').className='dot '+(fresh?'online':'');
  setText('liveText',fresh?'LIVE · 实时预览':(live?'等待视频':'预览已停止'));
  setText('videoTs',s.video_timestamp_ms>0?String(s.video_timestamp_ms):'—');setText('exposure',number(s.exposure_ms,2));
  setText('videoAge',live&&s.video_age_ms>=0?`${number(s.video_age_ms,0)} ms`:'—');
  setText('imuAge',live&&s.imu_age_ms>=0?`${number(s.imu_age_ms,0)} ms`:'—');
  setText('imuGapMax',Number.isFinite(s.max_imu_gap_ms)?`${number(s.max_imu_gap_ms,0)} ms`:'—');
  setText('imuGaps',number(s.imu_gaps));setText('invalidTs',number(s.invalid_video_ts));setText('backwards',number(s.backwards));
  setText('decodeErrors',Number.isFinite(s.decode_errors)?`${s.decode_errors} / ${s.queue_drops}`:'—');
  for(const [id,value] of [['imuGaps',s.imu_gaps],['invalidTs',s.invalid_video_ts],['backwards',s.backwards],['decodeErrors',(s.decode_errors||0)+(s.queue_drops||0)]])$(id).classList.toggle('warn',value>0);
  const warn=s.imu_gaps||s.backwards||s.invalid_video_ts||s.decode_errors||s.queue_drops;
  setText('qualityBadge',live?(warn?'存在间断':'数据更新中'):'等待数据');$('qualityBadge').className='badge '+(live?(warn?'warn':'ok'):'');
  if(!frozen){chartHistory=s.history||[];for(let i=0;i<6;i++)setText(['ax','ay','az','gx','gy','gz'][i],number(s.imu?.[i],3));drawCharts();}
  if(!fresh){$('feedEmpty').hidden=false;$('feedEmpty').querySelector('strong').textContent=live?'等待相机画面':names[s.status];$('snapshotBtn').disabled=true;}
  else if(latestImage){$('feedEmpty').hidden=true;$('snapshotBtn').disabled=false;}
  if(live&&s.image_id&&(!imageTimer)&&!imageBusy){loadFrame();}
  if(!live&&imageTimer){clearTimeout(imageTimer);imageTimer=null;}
  if(joint&&typeof jointWorkspace!=='undefined')jointWorkspace.render(s,rec,controlBusy,settingsDirty);
}

let hikBusy=false,hikNext=0;
function renderJoint(s,rec){
  const capture=s.joint_capture||{};
  const topics=capture.topics||{};
  const statusNames={streaming:'正在采集',waiting:'待连接',connecting:'等待数据',unsynced:'等待同步',stopped:'已断开',permission:'权限不足',error:'设备异常'};
  for(const name of ['lidar','hik','x5']){
    const device=s.devices?.[name]||{};
    setText(name+'Badge',statusNames[device.status]||'检查中');
    $(name+'Badge').className='badge '+(device.status==='streaming'?'ok':['error','permission','unsynced'].includes(device.status)?'warn':'');
    setText(name+'Info',device.message||(device.status==='streaming'?'视频、IMU 和曝光回调正常。':''));
    $(name+'Info').title=$(name+'Info').textContent;
  }
  setText('lidarCounts',`点云 ${count(topics['/livox/lidar']?.count)} · IMU ${count(topics['/livox/imu']?.count)}`);
  setText('hikCounts',`图像 ${count(topics['/left_camera/image']?.count)} · SDK 跳帧 ${count(capture.hik_sdk_missing)} · 转换失败 ${count(capture.hik_conversion_failures)}`);
  setText('x5Counts',`视频包 ${count(s.video_packets)} · IMU 样本 ${count(s.imu_count)} · 曝光 ${count(s.exposures)}`);

  const counts=rec.checked?rec.readback:rec.written;
  const labels={'/livox/lidar':'点云','/livox/imu':'雷达 IMU','/left_camera/image':'海康图像','/x5/video':'X5 视频包','/x5/imu':'X5 IMU 批','/x5/exposure':'X5 曝光'};
  setText('recordCounts',rec.path&&counts?
    Object.entries(labels).filter(([topic])=>!rec.devices||rec.devices.includes(topic.startsWith('/livox/')?'lidar':topic.startsWith('/left_camera/')?'hik':'x5')).map(([topic,label])=>`${label} ${count(counts[topic])}`).join(' · '):'点云、双路 IMU、海康图像、X5 双鱼眼与曝光');
  const imuGaps=rec.timing_gaps?.['/x5/imu']||0,videoGaps=rec.timing_gaps?.['/x5/video']||0;
  const details=[];
  if(rec.checked)details.push('计数已核验'+(!rec.devices||rec.devices.includes('x5')?` · X5 IMU ${count(rec.readback_imu_samples)} 样本`:''));
  if(imuGaps)details.push(`IMU 时间戳异常 ${imuGaps} 次，最大跨度 ${rec.largest_gap_ms['/x5/imu']} ms`);
  if(videoGaps)details.push(`视频时间戳异常 ${videoGaps} 次`);
  setText('recordResult',details.join(' · '));
  $('recordResult').classList.toggle('warn',Boolean(imuGaps||videoGaps));
  setText('diskFree',Number.isFinite(rec.disk_free)?`可用 ${(rec.disk_free/1073741824).toFixed(1)} GiB`:'');
  const hints={starting:'正在等待可独立解码的 X5 关键帧。',opening:'正在打开 MCAP 并接收传感器数据。',
    recording:'正在保存所选设备的原始数据。',stopping:'正在排空队列并关闭 MCAP。',
    finalizing:'正在读回 MCAP 并核对计数。',complete:'MCAP 已保存，消息计数一致。'};
  setText('recordHint',rec.message||hints[rec.status]||(capture.ready?'三设备数据已就绪。':capture.unavailable||'等待录制进程。'));

  const live=s.status!=='stale'&&['streaming','unsynced'].includes(s.devices?.hik?.status);
  setText('hikPreviewSize',live?`${capture.hik_width} × ${capture.hik_height}`:'等待画面');
  if(!live){
    $('hikPreview').hidden=true;
    $('hikEmpty').hidden=false;
  }else if(!hikBusy&&Date.now()>=hikNext){
    hikBusy=true;
    const image=$('hikPreview');
    image.onload=()=>{
      hikBusy=false;hikNext=Date.now()+100;
      if(state.status!=='stale'&&['streaming','unsynced'].includes(state.devices?.hik?.status)){
        image.hidden=false;$('hikEmpty').hidden=true;
      }
    };
    image.onerror=()=>{hikBusy=false;hikNext=Date.now()+500;};
    image.src=`/api/hik-frame?t=${Date.now()}`;
  }
}
function loadFrame(){
  imageTimer=null;
  if(state.status!=='streaming'||imageBusy)return;
  imageBusy=true;
  const expectedSession=sessionId;
  const image=new Image();
  image.onload=()=>{
    imageBusy=false;
    if(expectedSession===sessionId&&state.status==='streaming'){
      latestImage=image;drawFeed();$('feedEmpty').hidden=false;
      if(state.image_age_ms>=0&&state.image_age_ms<2000){$('feedEmpty').hidden=true;$('snapshotBtn').disabled=false;}
    }
    if(state.status==='streaming')imageTimer=setTimeout(loadFrame,67);
  };
  image.onerror=()=>{imageBusy=false;if(state.status==='streaming')imageTimer=setTimeout(loadFrame,300);};
  image.src=`/api/frame?t=${Date.now()}`;
}
function drawFeed(){
  const c=$('feedCanvas'),ctx=c.getContext('2d');
  const w=Math.max(1,Math.floor(c.clientWidth*devicePixelRatio)),h=Math.max(1,Math.floor(c.clientHeight*devicePixelRatio));
  if(c.width!==w||c.height!==h){c.width=w;c.height=h;}
  ctx.fillStyle='#05080c';ctx.fillRect(0,0,w,h);
  if(!latestImage)return;
  const indices=currentView==='both'?[0,1]:[currentView==='front'?0:1];
  const sw=latestImage.naturalWidth/2,sh=latestImage.naturalHeight;
  const size=Math.min(w/indices.length,h),left=(w-size*indices.length)/2,top=(h-size)/2;
  indices.forEach((index,i)=>{ctx.save();ctx.translate(left+(i+.5)*size,top+size/2);ctx.rotate(rotation*Math.PI/180);ctx.drawImage(latestImage,index*sw,0,sw,sh,-size/2,-size/2,size,size);ctx.restore();});
}
function chart(canvas,offset,minRange){
  const width=canvas.clientWidth,height=canvas.clientHeight,dpr=devicePixelRatio||1;
  if(!width||!height)return;
  if(canvas.width!==Math.round(width*dpr)||canvas.height!==Math.round(height*dpr)){canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);}
  const ctx=canvas.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,width,height);
  const pad={l:43,r:12,t:8,b:24},pw=width-pad.l-pad.r,ph=height-pad.t-pad.b;
  let bound=minRange;for(const row of chartHistory)for(let j=0;j<3;j++)bound=Math.max(bound,Math.abs(row[offset+j])*1.1);
  ctx.font='10px monospace';ctx.textBaseline='middle';
  for(let i=0;i<=4;i++){const y=pad.t+i*ph/4;ctx.strokeStyle=i===2?'#384b5a':'#263440';ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(pad.l,y);ctx.lineTo(width-pad.r,y);ctx.stroke();ctx.fillStyle='#738a9b';ctx.textAlign='right';ctx.fillText((bound*(1-i/2)).toFixed(bound<.1?3:2),pad.l-8,y);}
  ctx.textAlign='center';for(let i=0;i<=5;i++){const x=pad.l+i*pw/5;ctx.fillStyle='#738a9b';ctx.fillText(i===5?'现在':`${-10+i*2}s`,x,height-9);}
  if(chartHistory.length<2){ctx.fillStyle='#647b8e';ctx.textAlign='center';ctx.fillText('等待 IMU 数据',width/2,height/2);return;}
  const end=chartHistory[chartHistory.length-1][0],start=end-10000;
  ctx.save();ctx.beginPath();ctx.rect(pad.l,pad.t,pw,ph);ctx.clip();
  for(let j=0;j<3;j++){ctx.beginPath();ctx.strokeStyle=colors[j];ctx.lineWidth=1.35;let started=false,lastT=null;for(const row of chartHistory){const x=pad.l+(row[0]-start)/10000*pw,y=pad.t+ph/2-row[offset+j]/bound*ph/2;if(!started||(lastT!==null&&row[0]-lastT>60)){ctx.moveTo(x,y);started=true;}else ctx.lineTo(x,y);lastT=row[0];}ctx.stroke();}ctx.restore();
}
function drawCharts(){chart($('accelChart'),1,1.2);chart($('gyroChart'),4,.05);}
async function panelFetch(url, options={}){
  const controller=new AbortController();
  const timeout=setTimeout(()=>controller.abort(),5000);
  try{return await fetch(url,{...options,signal:controller.signal});}
  finally{clearTimeout(timeout);}
}
async function control(action, fields={}){
  const payload={action,resolution:$('resolution').value,controls:selectedControls(),...fields};
  if(controlBusy)return;controlBusy=true;controlError='';renderState(state);
  try{const r=await panelFetch('/api/control',{method:'POST',headers:{'Content-Type':'application/json','X-Panel-Token':token},body:JSON.stringify(payload)});if(!r.ok)throw new Error((await r.json()).error||'操作失败');if(['start','configure'].includes(action))settingsDirty=false;await pollOnce();return true;}
  catch(error){controlError=error.message;return false;}finally{controlBusy=false;renderState(state);}
}
async function pollOnce(){
  if(state.status==='stale'){
    const config=await panelFetch('/api/config');
    if(!config.ok)throw new Error('面板配置加载失败');
    token=(await config.json()).token;
  }
  const r=await panelFetch('/api/state');if(!r.ok)throw new Error('面板服务未响应');renderState(await r.json());}
async function poll(){try{await pollOnce();}catch(error){renderState({...state,status:'stale',message:'无法连接本机面板服务，请检查启动终端。'});}setTimeout(poll,200);}
$('connectBtn').addEventListener('click',()=>control('start'));
$('disconnectBtn').addEventListener('click',()=>control('stop'));
$('recordStart').addEventListener('click',()=>control('record_start',joint?{devices:jointWorkspace.selection()}:{} ));
$('recordStop').addEventListener('click',()=>control('record_stop'));
$('applySettings').addEventListener('click',()=>control('configure'));
for(const id of ['resolution','exposureMode','shutter','captureIso'])$(id).addEventListener('change',()=>{if(id==='resolution'&&$('resolution').value!=='2656x1328')$('exposureMode').value='auto';settingsDirty=true;renderState(state);});
document.querySelectorAll('[data-view]').forEach(button=>button.addEventListener('click',()=>{currentView=button.dataset.view;document.querySelectorAll('[data-view]').forEach(b=>b.classList.toggle('active',b===button));$('lensCaption').textContent=currentView==='both'?'LENS 0 ＋ LENS 1':currentView==='front'?'LENS 0':'LENS 1';drawFeed();}));
$('rotation').addEventListener('change',()=>{rotation=Number($('rotation').value);drawFeed();});
$('freezeBtn').addEventListener('click',()=>{frozen=!frozen;$('freezeBtn').textContent=frozen?'继续曲线':'暂停曲线';if(!frozen){chartHistory=state.history||[];drawCharts();}});
$('snapshotBtn').addEventListener('click',()=>{if(!latestImage)return;const c=document.createElement('canvas');c.width=latestImage.naturalWidth;c.height=latestImage.naturalHeight;c.getContext('2d').drawImage(latestImage,0,0);c.toBlob(blob=>{if(!blob)return;const a=document.createElement('a');a.href=URL.createObjectURL(blob);a.download=`x5-preview-${Date.now()}.jpg`;a.click();setTimeout(()=>URL.revokeObjectURL(a.href),2000);},'image/jpeg',.95);});
window.addEventListener('resize',()=>{drawFeed();drawCharts();});
drawFeed();drawCharts();
async function connectPanel(){
  try{
    const r=await panelFetch('/api/config');
    if(!r.ok)throw new Error('面板配置加载失败');
    const c=await r.json();token=c.token;poll();
  }catch(error){
    renderState({...state,status:'stale',message:'无法连接面板服务，正在自动重试。'});
    setTimeout(connectPanel,2000);
  }
}
connectPanel();
