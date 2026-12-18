"use strict";
const el = id => document.getElementById(id);
const snapshot = new URLSearchParams(location.search).get("snapshot")==="1";
const view = el("view"), v = view.getContext("2d");
const cloud = el("cloud"), c = cloud.getContext("2d");
const palette = {valid:"#51c7a8", unverified_ground:"#3686ab", outside_intrinsics:"#806786", blind:"#445266"};
const sideLabels = {front:"前",right:"右",rear:"后",left:"左"};
let saved = {};
try { saved=JSON.parse(localStorage.getItem("parking-display-v1") || "{}") || {}; } catch (_) {}
const cfg = {frame:saved.frame==="body"?"body":"sensor",
             radius:[2,4,8].includes(saved.radius)?saved.radius:4,
             color:saved.color==="intensity"?"intensity":"height"};
let status={}, frame=null, preview=null, coverage=null, pointPacket=null, mode="live", frozen=false;
const launchView = new URLSearchParams(location.search);
let fusionScene=["inside","outside"].includes(launchView.get("scene"))?launchView.get("scene"):"live";
let fusion=null, fusionImage=null, fusionRequest=0;
let imageKey=null, recentPair=null;
let cloudMode="3d", theta=-.28, elevation=.64, drag=null, replayRuler=[], rulerActive=false;
let reportKey="", maskKey="";
let simKey="", simTime=0, simPaused=false, simTick=0, simPaintAt=0, simShown="", simWasDrawn=false;
let simStarted=false, replayPlan=null;
let startReadiness=null, startBlockersKey="";
let parkingMode=launchView.get("mode")==="radar_assisted"||fusionScene!=="live"?"radar_assisted":"vision_supervised";
let parkingHeading="auto";
const phaseLabel={start:"当前车身",approach_turn:"调整车头",approach_forward:"前进至对正位",
  approach_reverse:"倒出至对正位",pull_out_forward:"前移腾位",pull_out_reverse:"倒出腾位",
  escape_forward:"前移脱线",escape_reverse:"后移脱线",align:"转向对正",reverse:"倒车入位"};
let records=[];
try { const parsed=JSON.parse(localStorage.getItem("parking-ruler-v1")); if(Array.isArray(parsed)) records=parsed.slice(0,8); } catch (_) {}

function remember() {
  try { localStorage.setItem("parking-display-v1", JSON.stringify(cfg)); } catch (_) {}
}
function value(id,text) { el(id).textContent=text; }
function chip(id,label,state,dot=false) {
  const node=el(id);
  node.className="chip"+(state?" "+state:"");
  node.replaceChildren();
  if (dot) { const light=document.createElement("span"); light.className="dot"; node.append(light); }
  node.append(document.createTextNode(label));
}
function toggle(group, choice) {
  for(const b of document.querySelectorAll("[data-"+group+"]"))
    b.setAttribute("aria-pressed",String(b.dataset[group]===choice));
}
function display(m, places=1, suffix="") {
  return Number.isFinite(m)?m.toFixed(places)+suffix:"—";
}
function mm(m) { return display(Number.isFinite(m)?1000*m:null,1," mm"); }
function pct(p) { return display(p,2,"%"); }

function drawView() {
  if(mode==="fusion"){drawFusion();return;}
  v.fillStyle="#0d1621"; v.fillRect(0,0,600,600);
  if (mode==="coverage" && coverage) v.drawImage(coverage,0,0,600,600);
  if (mode==="live" && preview) v.drawImage(preview,0,0,600,600);
  if ((mode==="coverage"?!coverage:!preview)) {
    v.fillStyle="#9cabbe";v.textAlign="center";v.font="16px system-ui";
    v.fillText(mode==="coverage"?"等待米制覆盖掩码":"等待 Jetson 相机画面",300,304);
    return;
  }
  if (mode==="live" && frame) {
    v.strokeStyle="#f8f1a8";v.fillStyle="#f8f1a8";v.lineWidth=2.5;
    if(replayRuler.length===2){v.beginPath();v.moveTo(...replayRuler[0]);v.lineTo(...replayRuler[1]);v.stroke();}
    replayRuler.forEach(([x,y],i)=>{v.beginPath();v.arc(x,y,5,0,Math.PI*2);v.fill();label(x+10,y-10,i?"B":"A");});
  }
}
function label(x,y,text) {
  v.font="12px system-ui";v.textAlign="left";
  v.fillStyle="#0b1923ee";v.fillRect(x-4,y-13,v.measureText(text).width+8,18);
  v.fillStyle="#d7f5ec";v.fillText(text,x,y);
}
function liveParkingPreview(){
  return mode==="fusion"&&fusion?.source==="live"&&fusion.image_live?fusion.parking_preview:null;
}
function resetPlayback(){
  replayPlan=null;simStarted=false;simPaused=false;simTime=0;simTick=0;simKey="";
}
function positionAt(sim,elapsed){
  const poses=sim.poses;
  if(!poses?.length)return null;
  const t=elapsed/1000;
  let lo=0,hi=poses.length-1;
  while(hi-lo>1){
    const i=(lo+hi)>>1;
    if(poses[i].t_s<=t)lo=i;else hi=i;
  }
  const a=poses[lo],b=poses[hi],span=b.t_s-a.t_s;
  const portion=span>0?Math.max(0,Math.min(1,(t-a.t_s)/span)):0;
  const da=Math.atan2(Math.sin(b.heading_rad-a.heading_rad),Math.cos(b.heading_rad-a.heading_rad));
  return {px:[a.center_px[0]+portion*(b.center_px[0]-a.center_px[0]),
              a.center_px[1]+portion*(b.center_px[1]-a.center_px[1])],
          heading:a.heading_rad+portion*da,phase:t<.03?"start":b.phase};
}
function paintVehicle(px,heading,L,W,isLive){
  v.save();v.translate(...px);v.rotate(Math.atan2(-Math.cos(heading),-Math.sin(heading)));
  v.strokeStyle=isLive?"#d7e9f5":"#6ffbe2";
  v.lineWidth=isLive?1.7:2;v.setLineDash(isLive?[]:[4,3]);
  const shell=v.createLinearGradient(0,-W/2,0,W/2);
  shell.addColorStop(0,isLive?"#8195a6":"#163b3caa");
  shell.addColorStop(.46,isLive?"#465f74":"#1d5452b0");
  shell.addColorStop(1,isLive?"#27374c":"#163b3caa");
  v.fillStyle=shell;v.beginPath();v.roundRect(-L/2,-W/2,L,W,8);v.fill();v.stroke();
  v.setLineDash([]);
  for(const y of [-W*.41,W*.29]){
    v.fillStyle="#101822";v.fillRect(-L*.36,y,L*.20,W*.12);v.fillRect(L*.19,y,L*.20,W*.12);
    v.fillStyle=isLive?"#a9fcfb":"#6ffbe2";v.fillRect(L*.40,y,L*.055,W*.12);
    v.fillStyle="#ef8d88";v.fillRect(-L*.455,y,L*.04,W*.12);
  }
  v.fillStyle=isLive?"#182d3e":"#1e4146";v.beginPath();v.roundRect(-L*.27,-W*.27,L*.47,W*.54,6);v.fill();
  v.strokeStyle="#a6e7ee";v.lineWidth=1.7;v.beginPath();v.moveTo(-L*.24,0);v.lineTo(L*.34,0);v.stroke();
  v.fillStyle="#c9fffb";v.beginPath();v.moveTo(L*.42,0);v.lineTo(L*.26,-W*.125);
  v.lineTo(L*.26,W*.125);v.closePath();v.fill();
  v.restore();
}
function paintSlot(slot){
  const corners=slot.slot_corners_px;
  const observed=slot.observed_corner_indices||[0,1];
  v.save();v.beginPath();v.moveTo(...corners[0]);
  for(const point of corners.slice(1))v.lineTo(...point);
  v.closePath();
  v.fillStyle="#c787ff20";v.fill();
  v.shadowColor="#151025";v.shadowBlur=4;
  if(observed.length===1)v.setLineDash([8,5]);
  v.strokeStyle="#e7adff";v.lineWidth=3;v.stroke();v.restore();
  if(Number.isFinite(slot.goal_heading_rad)){
    const [cx,cy]=corners.reduce(([x,y],[a,b])=>[x+a/4,y+b/4],[0,0]);
    const h=slot.goal_heading_rad;
    v.save();v.translate(cx,cy);v.rotate(-Math.PI/2-h);
    v.strokeStyle="#8ff6dd";v.fillStyle="#8ff6dd";v.lineWidth=3;
    v.beginPath();v.moveTo(-15,0);v.lineTo(22,0);v.stroke();
    v.beginPath();v.moveTo(27,0);v.lineTo(16,-6);v.lineTo(16,6);v.closePath();v.fill();
    v.restore();label(cx-24,cy+22,"入位车头");
  }
  for(const i of observed){
    const [x,y]=slot.back_corners_px[i];
    v.save();v.fillStyle="#f6d1ff";v.strokeStyle="#311740";v.lineWidth=1.6;
    v.beginPath();v.arc(x,y,4.6,0,2*Math.PI);v.fill();v.stroke();v.restore();
  }
}
function paintParkingPreview(sim){
  v.save();
  const poses=sim.poses||[];
  if(poses.length>1){
    v.lineCap="round";
    for(const reverse of [false,true]){
      v.strokeStyle=reverse?"#53ebc3":"#f1bd72";
      v.lineWidth=reverse?2.6:6;v.setLineDash(reverse?[]:[5,5]);
      v.beginPath();
      for(let i=1;i<poses.length;i++){
        const step=poses[i];
        if((step.phase==="reverse")!==reverse)continue;
        v.moveTo(...poses[i-1].center_px);v.lineTo(...step.center_px);
      }
      v.stroke();
    }
    v.setLineDash([]);
    const end=poses.at(-1).center_px, stage=sim.prepark_center_px;
    if(stage){
      v.fillStyle="#e8b96c";v.beginPath();v.arc(...stage,4.7,0,Math.PI*2);v.fill();
      label(stage[0]+7,stage[1]+14,"对正点");
    }
    v.fillStyle="#76f5d6";v.beginPath();v.arc(...end,4.5,0,Math.PI*2);v.fill();
    label(end[0]>85?end[0]-83:end[0]+9,end[1]-8,"泊入终点");
  }
  const ghost=simStarted&&simTime>60?positionAt(sim,simTime):null;
  if(ghost){
    paintVehicle(ghost.px,ghost.heading,sim.body_length_px,sim.body_width_px,false);
    label(ghost.px[0]-82,ghost.px[1]+22,"预演车身");
  }
  v.restore();
}
function drawFusion(){
  v.fillStyle="#101c29";v.fillRect(0,0,600,600);
  if(fusionImage){
    v.drawImage(fusionImage,0,0,600,600);
    const dimensions=fusion?.vehicle_dimensions_m||status.vehicle_dimensions_m;
    const showBody=fusionScene==="live"&&dimensions;
    const bodyPose=fusion?.parking_preview?.current_pose;
    const inBodyFrame=bodyPose?.frame_id==="base_footprint";
    const bodyCenter=inBodyFrame?bodyPose.center_px:[300,300];
    const bodyHeading=inBodyFrame?bodyPose.heading_rad:0;
    if(showBody)paintVehicle(bodyCenter,bodyHeading,dimensions[0]*150,dimensions[1]*150,true);
    const paints=["#6fb8faaf","#55f8d0e8","#ffc463","#a2a9b8c0"];
    for(const [x,y,,kind] of fusion?.overlay?.dots||[]){
      const r=kind===2?2.6:kind===0?1.5:1.8;
      v.fillStyle=paints[kind];v.fillRect(x-r,y-r,r*2,r*2);
    }
    const slot=fusion?.parking_preview||replayPlan;
    if(slot)paintSlot(slot);
    const maneuver=replayPlan||liveParkingPreview();
    if(maneuver?.status==="ready")paintParkingPreview(maneuver);
    if(showBody){
      label(bodyCenter[0]+dimensions[1]*75+7,bodyCenter[1],"实车 · 车头 ↑");
      label(bodyCenter[0]+dimensions[1]*75+7,bodyCenter[1]+19,
        dimensions.slice(0,2).map(size=>Math.round(size*100)).join(" × ")+" cm");
    }
  }else{
    v.fillStyle="#9cabbe";v.textAlign="center";v.font="16px system-ui";
    v.fillText("等待 Jetson 相机画面",300,304);
  }
  if(fusion?.box_center_px){
    const [x,y]=fusion.box_center_px;v.strokeStyle="#ffcc80";v.lineWidth=1.5;v.setLineDash([4,3]);
    v.strokeRect(x-10.5,y-10.5,21,21);v.setLineDash([]);label(x-12,y+38,"模拟纸箱");
  }
  const counts=fusion?.held?null:fusion?.overlay?.counts;
  const demo=fusion?.source==="demo";
  const slotWidth=fusion?.source==="live"&&fusion.image_live?fusion.parking_preview?.width_from_bev_m:null;
  value("slot-bev-width",Number.isFinite(slotWidth)?display(slotWidth*100,1," cm"):"—");
  const widthError=slotWidth-.67;
  value("slot-width-error",Number.isFinite(slotWidth)?(widthError>=0?"+":"")+display(widthError*1000,0," mm"):"—");
  const ray=fusion?.held?null:fusion?.diagnostic?.path_cells;
  let rayNote="点云地面投影上限 1.0 m。";
  if(ray)rayNote+=" 路线诊断 · 双高度已观测 "+ray.visible_clear+" 格 · 未知 "+ray.unknown+
    " 格 · 有障碍回波 "+ray.obstacle+" 格。";
  value("ray-evidence",rayNote);
  value("fusion-ground",counts?String(counts.ground):"—");
  value("fusion-raised",counts?String(counts.raised):"—");
  value("fusion-occupancy",demo?(counts?.raised?"模拟有障碍":"模拟无障碍"):"未知");
  value("path-clearance","未知");
  value("noise-count",fusion?.filter?.isolated_near??"—");
  value("self-count",fusion?.filter?.vehicle??"—");
  let note="等待 Jetson 数据。";
  if(demo) note="实拍回放 "+fusion.capture_time.slice(0,19).replace("T"," ")+" · 车位深度为设定值 · 点云为模拟生成。";
  else if(fusion){
    if(!fusionImage)note="正在等待相机画面。";
    else if(!fusion.image_live)note="相机暂时停帧，正在保留最后一张实拍。";
    else if(fusion.mode==="vision_supervised")note="视觉泊车 · BEV #"+fusion.frame_seq+
      (fusion.parking_preview?.reference_applied?" · 左右用现场参考，前后用原 BEV 参考。":" · 使用原车身投影参考。");
    else if(fusion.held)note="正在等待下一帧匹配点云，暂留最近的点云叠加。";
    else if(fusion.lidar_online===false)note="雷达离线 · 只显示视觉。";
    else if(!fusion.overlay)note="BEV 继续实时显示，等待可叠加的点云。";
    else{
      note="BEV #"+fusion.frame_seq+" · 点云 #"+fusion.cloud_seq;
      if(fusion.pairing==="stationary")note+=" · 车辆静止对照";
      if(!fusion.parking_preview)note+=" · 正在识别车位";
    }
    if(fusion.parking_preview?.observed_corner_indices?.length===1)note+=" 单角可见，按 67 × 67 cm 补全。";
    note+=fusion.mode==="vision_supervised"?" 视觉米制待验收。":" 米制与现场对齐待验收。";
  }
  value("fusion-note",note);
}
function setParkingPreview(f){
  if(replayPlan)return;
  const p=f?.parking_preview;
  const key=p?p.track_id+"-"+p.depth_assumed_m+"-"+p.source_revision+"-"+p.heading_choice:"";
  if(key!==simKey){
    simKey=key;simTime=0;simTick=0;simPaused=false;simStarted=false;
  }
}
const routeReasons={insufficient_width_or_depth:"框尺寸不足",
  already_in_slot:"车辆已在车位内",
  vision_region_outside:"轨迹超出配置的规划范围",
  current_pose_intersects_slot_boundary:"当前车体与框边重叠",
  straight_target_not_behind:"车尾未朝向车位，请先摆到入口一侧",
  straight_align_conflict:"原地对正时车身会碰到框边",
  straight_no_reverse_distance:"当前位置已过直倒目标",
  straight_footprint_conflict:"直倒时车身投影会超出车位框",
  no_initial_clearance:"当前压线，近场内没有足够直线脱离空间",
  no_slot_geometry_path:"近场内没有可先脱线再倒入的路线"};
function simControls(now){
  const p=replayPlan||liveParkingPreview(),before=simTime;
  const duration=Math.max(400,p?.duration_ms||0);
  if(p?.status==="ready"&&simStarted&&!simPaused&&simTick)
    simTime=Math.min(duration,simTime+Math.min(now-simTick,90));
  simTick=now;
  const pctDone=Math.round(100*simTime/duration);
  const ghost=p?positionAt(p,simTime):null;
  const stage=!p?"等待角点":p.status!=="ready"?routeReasons[p.status]||"等待规划":
    !simStarted?"轨迹已生成":simPaused?"已暂停":pctDone>=100?"预演完成":phaseLabel[ghost?.phase]||"准备";
  const cornerCount=p?.observed_corner_indices?.length;
  const distance=p?.reverse_distance_m==null?"":" · "+(p.segments?.some(s=>s[3].startsWith("approach")||s[3].startsWith("pull_out")||s[3].startsWith("escape_"))?"多段调整 · ":"")+"入位倒车 "+Math.round(p.reverse_distance_m*100)+" cm";
  const key=[stage,pctDone,cornerCount,p?.entry_heading_error_deg,distance].join("|");
  if(key!==simShown){
    simShown=key;
    chip("sim-state",stage,["ready","already_in_slot"].includes(p?.status)?"good":"warn");
    value("sim-corners",p?String(cornerCount??2):"—");
    value("sim-percent",pctDone+"%");el("sim-progress").value=pctDone;
    value("sim-source",p?cornerCount===1?"单角可见 · 遮挡部分按实测尺寸补全":
      "双角可见 · 对正角 "+p.entry_heading_error_deg.toFixed(1)+"°"+distance:"正在寻找匹配的黑线角点");
    el("sim-replay").disabled=p?.status!=="ready";el("sim-pause").disabled=p?.status!=="ready"||!simStarted||pctDone>=100;
    value("sim-replay",simStarted?"重播预演":"播放预演");
    value("sim-pause",simPaused?"继续":"暂停");
  }
  const shouldAnimate=p?.status==="ready"&&simStarted&&!simPaused&&simTime<duration;
  const completedNow=before<duration&&simTime>=duration;
  if((mode==="live"&&frame||mode==="fusion"&&fusion)&&(completedNow||Boolean(p)!==simWasDrawn||shouldAnimate&&now-simPaintAt>32)){
    simPaintAt=now;drawView();simWasDrawn=Boolean(p);
  }
  requestAnimationFrame(simControls);
}
el("sim-replay").addEventListener("click",()=>{
  const next=liveParkingPreview();
  if(next?.status==="ready")replayPlan=next;
  if(!replayPlan)return;
  simTime=0;simTick=0;simPaused=false;simStarted=true;drawView();
});
el("sim-pause").addEventListener("click",()=>{
  if(replayPlan){simPaused=!simPaused;simTick=0;}
});
requestAnimationFrame(simControls);

function updateCounts(){
  value("frame-seq",frame?String(frame.seq):"—");
}
function setFrozen(next) {
  frozen=next;
  if(!next){rulerActive=false;replayRuler=[];updateRuler();}
  value("freeze",frozen?"继续播放":"定格画面");
  el("freeze").setAttribute("aria-pressed",String(frozen));
  updateLabels();drawView();
}
function updateLabels() {
  const online=status.bev?.online;
  value("video-label",mode==="fusion"?(fusionScene==="live"?(fusionImage?(fusion?.image_live?"实时 BEV":"最后实拍"):"等待相机"):"实拍回放 · 模拟点云"):
    mode==="coverage"?"验收覆盖掩码":snapshot?"单帧快照":frozen?"已定格":online?"实时预览":frame?"最后一帧":"等待图像");
  const legend=el("bev-legend");
  legend.hidden=mode!=="coverage";
  if(mode==="coverage"&&!legend.childElementCount){
    for(const [color,labelText] of [["#93bf5b","已验证"],["#398ebe","地面未验证"],["#374e5b","超出标定域"],["#232219","盲区"]]){
      const item=document.createElement("span"),swatch=document.createElement("i");
      swatch.style.backgroundColor=color;item.append(swatch,document.createTextNode(labelText));legend.append(item);
    }
  }
}
async function loadCoverage(){
  if(mode!=="coverage"||!status.qa)return;
  const key=status.qa.id+"-"+status.qa.revision;if(key===maskKey&&coverage)return;
  try {
    const img=new Image();img.src="/api/coverage.png?rev="+encodeURIComponent(key);await img.decode();
    coverage=img;maskKey=key;drawView();
  }catch(_){}
}
function selectMode(next){
  if(next!=="fusion")resetPlayback();
  mode=next;toggle("scene",mode);
  el("fusion-details").hidden=mode!=="fusion";
  for(const id of ["vision-metrics","vision-controls"])el(id).hidden=mode!=="live";
  updateLabels();drawView();loadCoverage();
}
for(const button of document.querySelectorAll("[data-scene]"))
  button.addEventListener("click",()=>{
    selectMode(button.dataset.scene);
    if(mode==="fusion")refreshFusion().catch(()=>{});
  });
for(const button of document.querySelectorAll("[data-fusion]"))
  button.addEventListener("click",()=>{
    resetPlayback();
    fusionScene=button.dataset.fusion;fusion=fusionImage=imageKey=recentPair=null;
    toggle("fusion",fusionScene);updateLabels();drawView();refreshFusion().catch(()=>{});
  });
if(snapshot){
  value("freeze","打开实时");
  el("freeze").addEventListener("click",()=>location.assign("/"));
}else{
  el("freeze").addEventListener("click",()=>setFrozen(!frozen));
}
function updateRuler() {
  const result=el("ruler-result");
  const truth=Number(el("truth-mm").value);
  el("ruler-save").disabled=true;
  if(replayRuler.length===2){
    const [a,b]=replayRuler;
    const d=Math.hypot(a[0]-b[0],a[1]-b[1]);
    const projected=d*4000/600;
    if(truth>0&&truth<=6000){
      const error=projected-truth;
      result.textContent="名义投影 "+projected.toFixed(1)+" mm · 卷尺 "+truth+" mm · 差值 "+(error>=0?"+":"")+error.toFixed(1)+" mm";
      el("ruler-save").disabled=false;
      return {pixels:+d.toFixed(2), projected_mm:+projected.toFixed(1), truth_mm:truth,
              error_mm:+error.toFixed(1),seq:frame.seq, revision:status.qa?.revision, recorded:new Date().toISOString()};
    }
    result.textContent="名义投影 "+projected.toFixed(1)+" mm。填写卷尺实测值可比较。";
  } else if(rulerActive) result.textContent=replayRuler.length===1?"已选 A，请在同一平面点 B。":"请在定格 BEV 上点击参考点 A。";
  else result.textContent="定格当前 BEV 后，在同一平面选两个实测参考点。";
  return null;
}
el("truth-mm").addEventListener("input",updateRuler);
el("ruler-start").addEventListener("click",()=>{
  if(!frame){value("ruler-result","等待实时画面。");return;}
  selectMode("live");setFrozen(true);replayRuler=[];rulerActive=true;drawView();updateRuler();
  view.scrollIntoView({block:"nearest",behavior:"smooth"});
});
view.addEventListener("click",e=>{
  if(!rulerActive||mode!=="live"||replayRuler.length>=2)return;
  const rect=view.getBoundingClientRect();
  replayRuler.push([600*(e.clientX-rect.x)/rect.width,600*(e.clientY-rect.y)/rect.height]);
  drawView();updateRuler();
});
function showRecords(){
  const target=el("measurements");target.replaceChildren();
  for(const row of records){
    if(!row||!Number.isFinite(row.truth_mm))continue;
    const item=document.createElement("li");
    item.textContent="帧 "+row.seq+" · 实测 "+row.truth_mm+" mm · 画面 "+row.projected_mm+" mm · 差 "+row.error_mm+" mm";
    target.append(item);
  }
}
el("ruler-save").addEventListener("click",()=>{
  const row=updateRuler();if(!row)return;
  records=[row,...records].slice(0,8);
  try{localStorage.setItem("parking-ruler-v1",JSON.stringify(records));}catch(_){}
  showRecords();el("ruler-save").disabled=true;
});
showRecords();

function toBody(p, t){
  const [x,y,z]=p,[a,b,c,d]=t.quaternion_xyzw,[u,v,w]=t.translation_m;
  const i=2*(b*z-c*y),j=2*(c*x-a*z),k=2*(a*y-b*x);
  return [u+x+d*i+b*k-c*j,v+y+d*j+c*i-a*k,w+z+d*k+a*j-b*i,p[3]];
}
function bodyFrame(){
  const mount=status.lidar?.mount_tf;
  return cfg.frame==="body"&&mount?.matches_profile===true?mount:null;
}
function drawCloud(){
  const W=640,H=340;
  c.fillStyle="#0a111a";c.fillRect(0,0,W,H);
  const radius=cfg.radius, scale=145/radius;
  const top=cloudMode==="top", angle=top?0:theta;
  const pitch=top?Math.PI/2:elevation, co=Math.cos(angle),si=Math.sin(angle);
  const project=(x,y,z)=>[W*.50+(-y*co+x*si)*scale,H*.48-((x*co+y*si)*Math.sin(pitch)+z*Math.cos(pitch))*scale];
  c.lineWidth=1;c.strokeStyle="#223548";
  const step=radius>=8?2:1;
  for(let i=-radius;i<=radius;i+=step){
    c.beginPath();c.moveTo(...project(i,-radius,0));c.lineTo(...project(i,radius,0));
    c.moveTo(...project(-radius,i,0));c.lineTo(...project(radius,i,0));c.stroke();
  }
  const origin=project(0,0,0);
  for(const [point,text,color] of [[[radius,0,0],"X","#72bfb7"],[[0,radius,0],"Y","#84a9e0"]]){
    const end=project(...point);c.strokeStyle=color;c.beginPath();c.moveTo(...origin);c.lineTo(...end);c.stroke();
    c.fillStyle=color;c.font="12px monospace";c.fillText(text,end[0]+4,end[1]-4);
  }
  c.fillStyle="#d1e4f4";c.beginPath();c.arc(...origin,4,0,Math.PI*2);c.fill();
  if(!pointPacket?.points?.length||status.lidar?.online===false)return;
  const colorInt=cfg.color==="intensity"&&pointPacket.has_intensity;
  const colors=["#4c7ef0","#45b3e8","#43d4d2","#71f0a5","#dbf285","#ffc479","#f09488"];
  const groups=colors.map(()=>[]);
  const mount=bodyFrame();
  for(const p of pointPacket.points){
    const [x,y,z,intensity]=mount?toBody(p,mount):p;
    if(x*x+y*y>radius*radius)continue;
    const index=Math.min(6,Math.max(0,Math.floor(colorInt?intensity/37:(z+.53)*7)));
    const xy=project(x,y,z);
    if(xy[0]>0&&xy[0]<W&&xy[1]>0&&xy[1]<H)groups[index].push(xy);
  }
  groups.forEach((g,i)=>{
    c.fillStyle=colors[i];c.beginPath();
    for(const [x,y] of g)c.rect(x,y,1.7,1.7);
    c.fill();
  });
}
for(const b of document.querySelectorAll("[data-cloud]"))b.addEventListener("click",()=>{
  cloudMode=b.dataset.cloud;toggle("cloud",cloudMode);drawCloud();
});
for(const k of ["radius","color","frame"]){
  const input=el("opt-"+k);input.value=cfg[k];
  input.addEventListener("change",()=>{cfg[k]=k==="radius"?Number(input.value):input.value;remember();drawCloud();updateCloudLabel();});
}
el("reset-cloud").addEventListener("click",()=>{theta=-.28;elevation=.64;cloudMode="3d";toggle("cloud",cloudMode);drawCloud();});
cloud.addEventListener("pointerdown",e=>{
  if(cloudMode!=="3d")return;
  drag={x:e.clientX,y:e.clientY};cloud.setPointerCapture(e.pointerId);
});
cloud.addEventListener("pointermove",e=>{
  if(!drag)return;
  theta+=(e.clientX-drag.x)*.012;elevation=Math.max(.27,Math.min(1.34,elevation-(e.clientY-drag.y)*.009));
  drag={x:e.clientX,y:e.clientY};drawCloud();
});
for(const name of ["pointerup","pointercancel","lostpointercapture"])cloud.addEventListener(name,()=>{drag=null;});

function updateQa(qa){
  if(!qa)return;
  const key=JSON.stringify(qa);if(reportKey===key)return;reportKey=key;
  value("qa-revision","现有四角会话 · 修订 "+qa.revision);
  chip("qa-chip",qa.accepted?"米制通过":"米制未通过",qa.accepted?"good":"warn");
  value("coverage-num",pct(qa.coverage?.valid));
  value("unknown-num","缺失或未验证 "+pct(qa.unobserved_pct));
  value("preview-num","可视预览 "+pct(qa.preview_pct));
  const bar=el("coverbar");bar.replaceChildren();
  for(const k of Object.keys(palette)){
    const ratio=qa.coverage?.[k];if(!Number.isFinite(ratio))continue;
    const block=document.createElement("div");block.style.width=ratio+"%";block.style.background=palette[k];bar.append(block);
  }
  const table=el("qa-rows");table.replaceChildren();
  for(const row of qa.sides){
    const tr=document.createElement("tr"),a=Object.values(row.absolute_m||{}).filter(Number.isFinite);
    const vals=[sideLabels[row.side]||row.side,mm(a.length?Math.max(...a):null),
      pct(Number.isFinite(row.scale_error)?row.scale_error*100:null),mm(row.seam_m),
      row.passed?"通过":row.independent?"未通过":"待测"];
    vals.forEach((show,i)=>{
      const cell=document.createElement("td");cell.textContent=show;
      if(i===4)cell.className=row.passed?"good-text":"warn-text";
      if(i===1&&a.length)cell.title=Object.entries(row.absolute_m).map(([cam,num])=>cam+" "+mm(num)).join(" · ");
      tr.append(cell);
    });table.append(tr);
  }
  const replay=el("offline-checks");replay.replaceChildren();
  for(const row of qa.replay?.sides||[]){
    const item=document.createElement("li");
    item.textContent=(sideLabels[row.side]||row.side)+"侧 P95  "+row.raw_p95_mm+" → "+row.replay_p95_mm+" mm · 旋转 "+row.yaw_deg+"°";
    replay.append(item);
  }
  value("qa-limits","工作台门槛  ·  绝对/拼缝 ≤ 30 mm  ·  比例 ≤ 2%  ·  未验证覆盖 < 5%");
  loadCoverage();
}
function updateCloudLabel(){
  const xyz=status.lidar?.mount_tf;
  const coord=bodyFrame();
  value("cloud-label",status.lidar?.online?(coord?coord.parent+" · 安装配置":status.lidar.frame+" · 原始坐标"):"等待点云");
  value("mount-note",xyz?.matches_profile?"实测安装平移  ·  X "+(100*xyz.translation_m[0]).toFixed(1)+
    " cm  ·  Y "+(100*xyz.translation_m[1]).toFixed(1)+" cm  ·  Z "+(100*xyz.translation_m[2]).toFixed(1)+
    " cm。角度沿用原设定，待现场复核。":"等待匹配安装配置的实际 TF。");
  el("opt-frame").options[1].disabled=xyz?.matches_profile!==true;
}
function updateStatus(next){
  status=next;
  if(replayPlan&&next.pose?.wheel_fresh&&next.pose.stationary===false){resetPlayback();drawView();}
  const up=next.bev?.online===true;
  chip("live-chip",up?(snapshot?"源在线 · 单帧":frozen?"源在线 · 已定格":"实时在线"):"画面离线",up?"good":"warn",true);
  chip("top-bev",up?"BEV 在线":"BEV 等待数据",up?"good":"warn",true);
  const cams=Object.values(next.bev?.cameras||{}), online=cams.filter(o=>o.online);
  value("video-detail",up?"600 × 600 · 四路在线 "+online.length+"/4":(next.bev?.error||"等候工作台实时帧"));
  const rr=online.map(o=>o.fps).filter(Number.isFinite);
  value("camera-rate",rr.length?display(rr.reduce((a,b)=>a+b,0)/rr.length,1," FPS"):"—");
  updateLabels();updateQa(next.qa);
  const lidarLive=next.lidar?.online===true;
  chip("top-lidar",lidarLive?"MID-360 在线":"MID-360 等待数据",lidarLive?"good":"warn",true);
  value("cloud-info",lidarLive?next.lidar.frame+" · "+display(next.lidar.hz,1," Hz")+" · "+next.lidar.count.toLocaleString()+" 点/帧":(next.lidar?.error||"等待 /livox/lidar"));
  updateCloudLabel();
  const fit=next.floor;
  const pose=next.pose, tilt=pose?.tilt_roll_pitch_deg;
  value("body-yaw",display(pose?.yaw_deg,1,"°"));
  value("body-tilt",tilt?tilt.map(x=>display(x,1,"°")).join(" / "):"—");
  if(next.vehicle_dimensions_m)value("body-size",next.vehicle_dimensions_m.map(x=>Math.round(x*100)).join(" × "));
  value("body-source",pose?.wheel_fresh?(pose.gyro_aiding_ready?"轮式里程计 · MID-360 陀螺辅助已就绪":"轮式里程计 · 等待陀螺复核")+
    (tilt?" · 静止重力估计":"") : "等待 ROS 2 轮式里程计和 MID-360 IMU。");
  value("floor-height",mm(fit?.height_z_m));value("floor-tilt",display(fit?.tilt_deg,2,"°"));value("floor-residual",mm(fit?.p95_m));
  const floorNote=fit?.usable?
     "平面拟合覆盖 "+fit.support_cells+" 格 · 与原安装高度差 "+mm(fit.height_delta_m)+"。"+
    (fit.agrees_with_reference_height?"X/Y 和航向待实测。":"疑似其他水平面，需现场确认地面和安装高度。"):
    fit?"地面拟合覆盖不足；需在平坦开阔地面复测。":"地面诊断等待点云。安装角度仍需独立复核。";
  const priorFloor=fit?.mount_height_candidate;
  value("floor-note",floorNote+(priorFloor?.usable?" 安装高度附近还有 "+mm(priorFloor.height_z_m)+" 的平面候选，待现场确认。":""));
  drawCloud();
}

async function data(path){
  const r=await fetch(path,{cache:"no-store",signal:AbortSignal.timeout(4400)});
  if(r.status===204||r.status===503)return null;
  if(!r.ok)throw Error("HTTP "+r.status);
  return r.json();
}
const startReasons={slot_or_route_unverified:"等待双角确认和可用路线",straight_route_unverified:"等待双角和可用近场路线",metric_bev_unverified:"BEV 米制待验收",
  projected_footprint_already_inside:"车辆已在车位内，无需再次倒车",
  wheel_feedback_unverified:"等待新鲜轮式里程计",vehicle_not_stationary:"等待车辆静止",
  lidar_offline:"雷达离线",
  slot_occupancy_cluster:"车位内有持续成簇回波，本次退出",
  lidar_ground_unverified:"雷达地面对齐待验收",clearance_unverified:"车位与全程净空待确认",
  supervisor_unavailable:"泊车监督状态暂不可用",chassis_estop_active:"底盘处于急停",
  parking_control_required:"请先接管泊车控制权",parking_not_ready:"请复位急停或等当前任务结束",
  execution_unavailable:"泊车后端尚未接通实车底盘"};
function showStartGate(next){
  startReadiness=next;
  if(next?.drive)renderParkingControl(next.drive);
  const ready=next?.can_start===true&&Boolean(parkingSession);
  el("parking-start").disabled=!ready||!el("confirm-clear").checked;
  chip("start-gate-state",ready?"可确认启动":"启动锁定",ready?"good":"warn");
  const codes=next?.blockers||["supervisor_unavailable"];
  const routeReason=routeReasons[next?.route_status];
  const key=[...codes,routeReason].join("|");
  if(key===startBlockersKey)return;
  startBlockersKey=key;
  const list=el("start-blockers");list.replaceChildren();
  for(const code of codes){
    const row=document.createElement("li");
    row.textContent=(code==="straight_route_unverified"&&routeReason)||startReasons[code]||code;
    list.append(row);
  }
}
const parkingSessionKey="parking-operator";
let parkingSession=sessionStorage.getItem(parkingSessionKey)||"",parkingPing=false,parkingBusy=false;
function setParkingSession(session){
  parkingSession=session;
  if(session)sessionStorage.setItem(parkingSessionKey,session);
  else sessionStorage.removeItem(parkingSessionKey);
}
let jogSeq=Date.now()*1000,jogTimer=0,jogBusy=false;
function stopJog(){
  if(!jogTimer)return;
  clearInterval(jogTimer);jogTimer=0;
  if(parkingSession)parkingControl("jog",{direction:"stop",seq:++jogSeq}).catch(()=>{});
}
for(const b of document.querySelectorAll("[data-jog]")){
  b.style.touchAction="none";
  b.addEventListener("pointerdown",event=>{
    if(event.button!==0||jogTimer||!parkingSession||!el("confirm-clear").checked)return;
    event.preventDefault();
    b.setPointerCapture(event.pointerId);
    const move=async()=>{
      if(jogBusy)return;
      jogBusy=true;
      try{await parkingControl("jog",{direction:b.dataset.jog,seq:++jogSeq,confirm_clear:true});}
      catch(e){stopJog();value("parking-control-status",e.message);}
      finally{jogBusy=false;}
    };
    jogTimer=setInterval(move,110);
    move();
  });
  for(const type of ["pointerup","pointercancel","lostpointercapture"])b.addEventListener(type,stopJog);
}
window.addEventListener("blur",stopJog);
document.addEventListener("visibilitychange",()=>{if(document.hidden)stopJog();});
let lastParkingLog="";
function renderParkingControl(drive){
  if(!drive.owned&&parkingSession)setParkingSession("");
  const own=Boolean(parkingSession);
  el("parking-acquire").disabled=drive.available===false||drive.owned||parkingBusy;
  el("parking-reset").disabled=!own||!["owned","stopped","fault"].includes(drive.phase)||parkingBusy;
  el("parking-estop").disabled=!own;
  el("parking-heading").disabled=Boolean(drive.owned&&[...Object.keys(phaseLabel),"recovering","adjusting"].includes(drive.phase)&&drive.phase!=="start");
  for(const b of document.querySelectorAll("[data-jog]")){
    b.disabled=!own||!["ready","manual","complete"].includes(drive.phase)||!el("confirm-clear").checked;
  }
  el("parking-release").disabled=!own||parkingBusy;
  const phases={owned:"已接管",ready:"等待启动",align:"正在对正",reverse:"正在倒车",
    approach_turn:"正在转向",approach_forward:"前移至对正位",approach_reverse:"倒向对正位",
    pull_out_forward:"前移退出车位",pull_out_reverse:"后移退出车位",
    escape_forward:"正在前移脱线",escape_reverse:"正在后移脱线",
    recovering:"暂停重连",adjusting:"压线调整",verify:"检查终点",complete:"泊车完成",fault:"停车检查",stopped:"已停车"};
  value("parking-control-status",[phases[drive.phase],drive.message].filter(Boolean).join(" · "));
  const events=drive.events||[];
  const log=JSON.stringify(events);
  if(log!==lastParkingLog){
    lastParkingLog=log;
    const rows=events.map(event=>{
      const row=document.createElement("li");
      row.textContent=[event.time,phases[event.phase]||event.phase,event.message].join(" · ");
      return row;
    });
    if(!rows.length){const row=document.createElement("li");row.textContent="等待泊车任务";rows.push(row);}
    el("parking-execution-log").replaceChildren(...rows);
  }
}
async function parkingControl(action,payload={}){
  const r=await fetch("/api/parking/control/"+action,{method:"POST",
    headers:{"Content-Type":"application/json"},body:JSON.stringify({session:parkingSession,...payload}),
    signal:AbortSignal.timeout(750)});
  const result=await r.json();
  if(!r.ok)throw Error(result.error||"底盘请求失败");
  return result;
}
for(const action of ["acquire","reset","estop","release"]){
  el("parking-"+action).addEventListener("click",async()=>{
    if(action==="reset"&&!el("confirm-clear").checked){
      value("parking-control-status","请先勾选现场安全确认");
      return;
    }
    parkingBusy=true;
    let error="";
    try{
      const result=await parkingControl(action,action==="acquire"?{code:el("parking-code").value}:{confirm_clear:el("confirm-clear").checked});
      if(action==="acquire"){setParkingSession(result.session);el("parking-code").value="";}
      if(action==="release")setParkingSession("");
    }catch(e){error=e.message;}
    finally{parkingBusy=false;await refreshStartGate();if(error)value("parking-control-status",error);}
  });
}
setInterval(async()=>{
  if(!parkingSession||parkingPing)return;
  parkingPing=true;
  try{await parkingControl("heartbeat");}
  catch(_){value("parking-control-status","控制连接暂时中断，车端会暂停等待恢复");}
  finally{parkingPing=false;}
},220);
window.addEventListener("pagehide",()=>{
  if(parkingSession)navigator.sendBeacon("/api/parking/control/pause",
    new Blob([JSON.stringify({session:parkingSession})],{type:"application/json"}));
});
el("confirm-clear").addEventListener("change",()=>{if(!el("confirm-clear").checked)stopJog();showStartGate(startReadiness);});
function showPreflight(result){
  const detail=" · 采集 "+(result?.scans??0)+" 帧";
  const unavailable={busy:"已有预检在运行",visual_unavailable:"等待双角稳定可见",slot_moved:"车位位置在采集期间变化",
    vehicle_not_stationary:"等待车身静止",pose_unavailable:"车身反馈中断，等待静止确认",
    insufficient_clouds:"新鲜雷达帧不足"};
  const text=result?.state==="occupied_candidate"?
    "车位内有持续成簇回波，本次退出 · "+result.supporting_scans+" 帧支持":
    result?.state==="no_cluster"?"未发现持续障碍簇，车位净空待确认":
    unavailable[result?.reason]||"有零散或不连续回波，车位净空待确认";
  value("slot-preflight-result",text+detail);
}
el("slot-preflight").addEventListener("click",async()=>{
  const button=el("slot-preflight");button.disabled=true;
  value("slot-preflight-result","正在采集新的雷达帧…");
  try{
    const reply=await fetch("/api/parking/preflight",{method:"POST",headers:{"Content-Type":"application/json"},
      body:"{}",signal:AbortSignal.timeout(4400)});
    if(!reply.ok)throw Error("预检请求失败");
    showPreflight(await reply.json());
  }catch(_){value("slot-preflight-result","预检暂未完成，请重试。");}
  finally{button.disabled=false;}
});
el("parking-start").addEventListener("click",async()=>{
  if(!el("confirm-clear").checked)return;
  el("parking-start").disabled=true;
  try {
    const reply=await fetch("/api/parking/start",{method:"POST",headers:{"Content-Type":"application/json"},
      body:JSON.stringify({confirm_clear:true,mode:parkingMode,session:parkingSession,heading:parkingHeading}),signal:AbortSignal.timeout(4400)});
    const result=await reply.json();
    if(result.preflight)showPreflight(result.preflight);
    await refreshStartGate();
    if(result.error)value("parking-control-status",result.error);
  }catch(_){showStartGate(null);}
});
function loop(delay,action){
  async function tick(){try{await action();}catch(_){}if(!snapshot)setTimeout(tick,delay);}
  tick();
}
async function refreshFrame(force=false){
  if(!force&&(frozen||mode!=="live"))return;
  const key=force?0:(frame?.seq||0);
  const f=await data("/api/frame?after="+key);if(!f)return;
  const img=new Image();img.src="data:image/jpeg;base64,"+f.jpeg_b64;await img.decode();
  if(frozen&&!force)return;
  if(frame&&f.seq<frame.seq&&f.time<=frame.time)return;
  frame=f;preview=img;
  setParkingPreview(f);drawView();updateCounts();
  value("video-detail",f.image_pixels<600?"Wi‑Fi 低带宽画面 · 600×600 检测坐标":"600×600 相机图像");
  value("sync-time",new Date(f.time*1000).toLocaleTimeString("zh-CN",{hour12:false})+" · 已收到实时帧");
}
async function refreshFusion(){
  if(mode!=="fusion"||(fusionScene!=="live"&&fusion?.source==="demo"))return;
  const scene=fusionScene, selected=parkingMode, token=++fusionRequest;
  try {
    const next=await data("/api/fusion?scene="+scene+"&mode="+selected+"&heading="+parkingHeading);
    const key=next?.image_time??next?.capture_time;
    let img=null;
    if(next?.jpeg_b64&&key!==imageKey){
      img=new Image();img.src="data:image/jpeg;base64,"+next.jpeg_b64;await img.decode();
    }
    if(token!==fusionRequest||scene!==fusionScene||selected!==parkingMode||mode!=="fusion")return;
    if(img){fusionImage=img;imageKey=key;}
    if(!next?.image_live&&scene==="live"){
      const sameImage=recentPair?.imageKey===imageKey;
      fusion={...(next||fusion),image_live:false,overlay:sameImage?recentPair?.overlay:null,held:true};
    }else{
      fusion=next;
      const now=performance.now();
      if(next?.overlay&&scene==="live"){
        recentPair={overlay:next.overlay,imageKey,cloudSeq:next.cloud_seq,now};
      }else if(scene==="live"&&next?.stationary&&recentPair&&now-recentPair.now<1500){
        fusion={...next,overlay:recentPair.overlay,cloud_seq:recentPair.cloudSeq,held:true};
      }
    }
    if(scene==="live"&&next?.image_time){
      const time=new Date(next.image_time*1000).toLocaleTimeString("zh-CN",{hour12:false});
      value("sync-time",time+(next.image_live?" · 实拍 BEV":" · 最后实拍"));
    }
    setParkingPreview(fusion?.image_live?fusion:null);updateLabels();drawView();
  }catch(error){
    if(token===fusionRequest&&mode==="fusion"){
      if(scene==="live")fusion={...fusion,image_live:false,held:true};
      updateLabels();drawView();value("fusion-note",fusionImage?"连接暂时中断，正在保留最后一张实拍。":"暂时无法连接相机。");
    }
  }
}
function syncParkingMode(){
  const radar=parkingMode==="radar_assisted";
  for(const id of ["slot-preflight","slot-preflight-result","top-lidar","radar-panel","radar-metrics","radar-stats","radar-legend","ray-evidence","fusion-demo-menu"])
    el(id).hidden=!radar;
  el("vision-mode-note").hidden=radar;
  el("parking-heading-label").hidden=radar;
  value("parking-view-heading",radar?"环视与雷达":"视觉环视");
  value("parking-intro",radar?"车位框和雷达点云叠在实拍 BEV 上。":"车位框和倒车路线叠在实拍 BEV 上。");
}
async function refreshStartGate(){
  const selected=parkingMode;
  try{
    const heading=parkingHeading;
    const next=await data("/api/parking/readiness?mode="+selected+"&heading="+heading);
    if(selected===parkingMode&&heading===parkingHeading)showStartGate(next);
  }catch(_){if(selected===parkingMode)showStartGate(null);}
}
el("parking-heading").addEventListener("change",event=>{
  parkingHeading=event.target.value;
  fusionRequest++;
  resetPlayback();
  showStartGate(null);
  refreshFusion();
  refreshStartGate();
});
el("parking-mode").value=parkingMode;
el("parking-mode").addEventListener("change",e=>{
  parkingMode=e.target.value;fusionRequest++;resetPlayback();
  fusion=fusionImage=imageKey=recentPair=null;
  fusionScene="live";toggle("fusion",fusionScene);
  el("confirm-clear").checked=false;showStartGate(null);syncParkingMode();drawView();
  refreshFusion();refreshStartGate();
});
syncParkingMode();
selectMode(launchView.get("view")==="raw"||snapshot?"live":"fusion");
el("fusion-demo-menu").open=fusionScene!=="live";
toggle("fusion",fusionScene);
loop(124,()=>refreshFrame());
loop(390,refreshFusion);
loop(260,async()=>{
  if(parkingMode!=="radar_assisted")return;
  const points=await data("/api/points?after="+(pointPacket?.seq||0));
  if(points){pointPacket=points;drawCloud();}
});
loop(850,async()=>{
  try{const next=await data("/api/state");if(next)updateStatus(next);}
  catch(_){updateStatus({bev:{online:false,error:"Jetson 暂时不可达"},lidar:{online:false},qa:status.qa});}
});
loop(1100,refreshStartGate);
drawView();drawCloud();updateCounts();
