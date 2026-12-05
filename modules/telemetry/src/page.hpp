#pragma once

namespace rdk::telemetry {

inline constexpr const char* kPage = R"HTML(<!doctype html>
<html lang="zh"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>rdk 监控</title>
<style>
 body{margin:0;font:14px/1.5 system-ui,sans-serif;background:#111;color:#ddd;display:flex;flex-wrap:wrap}
 #view{flex:1 1 520px;min-width:320px;padding:8px}
 #c{width:100%;height:82vh;background:#555;cursor:crosshair;border-radius:6px;display:block}
 #side{flex:0 0 360px;padding:8px 12px;box-sizing:border-box}
 #dwrap{margin:8px 0;background:#1a1a1a;border:1px solid #333;border-radius:6px;padding:6px}
 #dhead{display:flex;justify-content:space-between;align-items:center;font-size:12px;color:#aaa;margin-bottom:4px}
 #dc{width:100%;aspect-ratio:4/3;background:#000;border-radius:4px;cursor:crosshair;display:block}
 button{background:#2b6cb0;color:#fff;border:0;border-radius:4px;padding:6px 10px;margin:0 5px 6px 0;cursor:pointer;font-size:13px}
 button.stop{background:#c53030}
 button.on{background:#2f855a;box-shadow:0 0 0 1px #68d391}
 .k{color:#888}.bad{color:#fc8181}.ok{color:#9ae6b4}.warn{color:#f6ad55}.auto{color:#63b3ed}
 #msg{color:#f6e05e;min-height:1.4em;font-size:13px}
</style></head><body>
<div id="view"><canvas id="c"></canvas></div>
<div id="side">
 <div>
  <button id="bexp" onclick="toggleAuto('自动建图','/explore')">自动建图</button>
  <button id="bpat" onclick="toggleAuto('巡航刷新','/patrol')">活地图巡航</button>
  <button class="stop" onclick="post('/cancel')">停止/取消</button>
  <button onclick="post('/save')">保存地图</button>
  <button onclick="post('/clear')">清记忆</button>
 </div>
 <div id="msg">点地图下目标, 或点「自动建图 / 活地图巡航」自主建图刷新</div>
 <div id="dwrap">
  <div id="dhead"><span>深度相机 (红=障碍 橙=坑 绿=地面)</span><span id="dprobe">悬停测距</span></div>
  <canvas id="dc"></canvas>
 </div>
 <div id="info"></div>
 <p class="k" style="font-size:12px">黑 障碍 / 灰紫 车身膨胀 / 红点 低矮悬空(自动淡出) / 青圈 未探索边界 / 黄点 雷达 / 绿线 路径</p>
</div>
<script>
const c=document.getElementById('c'),x=c.getContext('2d');
const dc=document.getElementById('dc'),dx=dc.getContext('2d');
let G=null,D=null,S=null,V=null,hover=null;
function post(u){fetch(u,{method:'POST',headers:{'X-RDK':'1'}}).then(r=>r.text()).then(t=>msg(t)).catch(e=>msg(e))}
function toggleAuto(m,u){post(S&&S.auto&&S.auto.mode==m?'/auto_off':u)}
function msg(t){document.getElementById('msg').textContent=t}
async function poll(){try{
 const sr=await fetch('/state');S=await sr.json();
 const gr=await fetch('/grid');const b=await gr.arrayBuffer();
 if(b.byteLength>32){const h=new TextDecoder().decode(new Uint8Array(b,0,64)),n=h.indexOf('\n'),p=h.slice(0,n).split(' ').map(Number);
  G={w:p[0],h:p[1],res:p[2],ox:p[3],oy:p[4],d:new Uint8Array(b,n+1)}}
 const dr=await fetch('/depth');const db=await dr.arrayBuffer();
 if(db.byteLength>16){const h=new TextDecoder().decode(new Uint8Array(db,0,64)),n=h.indexOf('\n'),p=h.slice(0,n).split(' ').map(Number);
  D={w:p[0],h:p[1],min:p[2],max:p[3],d:new Uint16Array(db.slice(n+1))}}
 draw();drawDepth();info()}catch(e){msg('连接不上: '+e)}setTimeout(poll,300)}
function draw(){const W=c.width=c.clientWidth,H=c.height=c.clientHeight;if(!S||!G)return;
 const img=new ImageData(G.w,G.h);
 for(let j=0;j<G.h;j++)for(let i=0;i<G.w;i++){const v=G.d[j*G.w+i],k=((G.h-1-j)*G.w+i)*4;let r,g,b;
  if(v==254){r=g=b=20}else if(v==253){r=g=150;b=180}else if(v==255){r=g=b=95}else{r=g=240-v/4;b=245}
  img.data.set([r,g,b,255],k)}
 const o=document.createElement('canvas');o.width=G.w;o.height=G.h;o.getContext('2d').putImageData(img,0,0);
 const gw=G.w*G.res,gh=G.h*G.res,span=12,cx=S.pose[0],cy=S.pose[1];
 const fit=Math.min(W/gw,H/gh),s=Math.max(fit,Math.min(W,H)/span);
 const midx=fit>=s?G.ox+gw/2:cx,midy=fit>=s?G.oy+gh/2:cy;
 V={s,midx,midy,W,H};const P=(a,b)=>[W/2+(a-midx)*s,H/2-(b-midy)*s];
 x.imageSmoothingEnabled=false;const tl=P(G.ox,G.oy+gh);x.drawImage(o,tl[0],tl[1],gw*s,gh*s);
 x.fillStyle='#ecc94b';for(const q of S.scan){const p=P(q[0],q[1]);x.fillRect(p[0]-1.2,p[1]-1.2,2.4,2.4)}
 for(const q of S.low){const a=q.length>2?q[2]:1,p=P(q[0],q[1]);x.fillStyle=`rgba(229,62,62,${a.toFixed(2)})`;x.fillRect(p[0]-2,p[1]-2,4,4)}
 if(S.auto&&S.auto.pts){x.strokeStyle='#38bdf8';x.lineWidth=1.8;for(const q of S.auto.pts){const p=P(q[0],q[1]);x.beginPath();x.arc(p[0],p[1],5,0,7);x.stroke()}}
 if(S.path.length){x.strokeStyle='#38a169';x.lineWidth=2.5;x.beginPath();S.path.forEach((q,i)=>{const p=P(q[0],q[1]);i?x.lineTo(...p):x.moveTo(...p)});x.stroke()}
 if(S.goal){const p=P(S.goal[0],S.goal[1]);x.strokeStyle='#38a169';x.lineWidth=3;x.beginPath();x.arc(p[0],p[1],8,0,7);x.stroke()}
 const p=P(S.pose[0],S.pose[1]),a=-S.pose[2],R=0.18*s;x.fillStyle='#3182ce';x.beginPath();x.arc(p[0],p[1],R,0,7);x.fill();
 x.strokeStyle='#fff';x.lineWidth=2;x.beginPath();x.moveTo(...p);x.lineTo(p[0]+R*Math.cos(a),p[1]+R*Math.sin(a));x.stroke()}
function drawDepth(){const W=dc.width=dc.clientWidth||320,H=dc.height=dc.clientHeight||240;
 dx.fillStyle='#141414';dx.fillRect(0,0,W,H);if(!D||!D.w||!D.h)return;
 const img=new ImageData(D.w,D.h),maxmm=Math.max(4000,D.max*1200);
 for(let i=0;i<D.d.length;i++){const v=D.d[i],mm=v&0x3fff,lbl=v>>14,k=i*4;
  if(!mm){img.data.set([18,20,24,255],k);continue}
  const t=Math.max(0.18,Math.min(1,1-(mm-400)/maxmm)),g=Math.round(40+175*t);
  if(lbl==2){img.data.set([Math.round(130+125*t),Math.round(28*t),Math.round(28*t),255],k)}
  else if(lbl==3){img.data.set([Math.round(140+115*t),Math.round(90+80*t),20,255],k)}
  else if(lbl==1){img.data.set([Math.round(g*0.35),Math.round(g*0.72),Math.round(g*0.58),255],k)}
  else{img.data.set([g,g,Math.round(g*1.05),255],k)}}
 const o=document.createElement('canvas');o.width=D.w;o.height=D.h;o.getContext('2d').putImageData(img,0,0);
 dx.imageSmoothingEnabled=false;dx.drawImage(o,0,0,W,H);
 const sx=W/D.w,sy=H/D.h;dx.font='bold 12px system-ui,sans-serif';dx.textBaseline='top';
 if(S&&S.dboxes){for(const b of S.dboxes){
  const x0=b[0]*sx,y0=b[1]*sy,bw=Math.max(6,(b[2]-b[0]+1)*sx),bh=Math.max(6,(b[3]-b[1]+1)*sy);
  const col=b[6]?'#ed8936':'#ff4d4f';
  dx.strokeStyle=col;dx.lineWidth=1.8;dx.strokeRect(x0,y0,bw,bh);
  const txt=b[6]?`坑 ${b[4].toFixed(2)}m`:`${b[4].toFixed(2)}m 高${Math.round(b[5]*100)}cm`;
  const tw=dx.measureText(txt).width+8,tx=Math.min(Math.max(2,x0),W-tw-2),ty=y0>18?y0-18:Math.min(H-18,y0+2);
  dx.fillStyle='rgba(0,0,0,0.72)';dx.fillRect(tx,ty,tw,16);dx.fillStyle='#fff';dx.fillText(txt,tx+4,ty+2)}}
 if(hover){const u=Math.floor(hover.x*D.w),v=Math.floor(hover.y*D.h);
  if(u>=0&&v>=0&&u<D.w&&v<D.h){const val=D.d[v*D.w+u],mm=val&0x3fff,lbl=val>>14;
   const names=['背景','地面','障碍','坑'];
   document.getElementById('dprobe').textContent=mm?`${(mm/1000).toFixed(2)} m (${names[lbl]})`:'无深度';
   const px=hover.x*W,py=hover.y*H;dx.strokeStyle='rgba(255,255,255,0.65)';dx.lineWidth=1;
   dx.beginPath();dx.moveTo(px-8,py);dx.lineTo(px+8,py);dx.moveTo(px,py-8);dx.lineTo(px,py+8);dx.stroke()}}}
function info(){const e=s=>String(s).replace(/[&<>]/g,m=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[m]));
 const am=S.auto?S.auto.mode:'关闭';
 document.getElementById('bexp').className=am=='自动建图'?'on':'';
 document.getElementById('bpat').className=am=='巡航刷新'?'on':'';
 let h=`<p style="margin:6px 0"><span class="k">导航</span> ${e(S.nav.state)} ${e(S.nav.detail)}<br>`;
 if(S.auto)h+=`<span class="k">自动</span> <span class="${am!='关闭'?'auto':''}">${e(am)}</span> (${e(S.auto.state)}) · 边界 ${S.auto.frontiers} · ${S.auto.area.toFixed(1)}m²<br>`;
 if(S.waiting)h+=`<span class="bad">停车: ${e(S.waiting)}</span><br>`;
 h+=`<span class="k">位姿</span> ${S.pose[0].toFixed(2)}, ${S.pose[1].toFixed(2)}, ${(S.pose[2]*57.3).toFixed(0)}°<br>`;
 h+=`<span class="k">指令</span> v ${S.cmd[0].toFixed(2)} w ${S.cmd[1].toFixed(2)}<br>`;
 h+=`<span class="k">定位</span> <span class="${S.loc.tracking?'ok':'bad'}">${S.loc.tracking?'跟踪中':'不可信'}</span> 匹配 ${(S.loc.score*100).toFixed(0)}%<br>`;
 h+=`<span class="k">地面</span> ${S.ground.mismatch?'<span class="bad">和相机安装参数对不上</span>':S.ground.fitted?'拟合正常':'未拟合'} 俯仰差 ${S.ground.tilt.toFixed(2)}°<br>`;
 const near=S.dboxes&&S.dboxes.length?`${S.dboxes[0][4].toFixed(2)} m (高${Math.round(S.dboxes[0][5]*100)}cm)`:'无';
 h+=`<span class="k">深度障碍</span> <span class="${S.dboxes&&S.dboxes.length?'warn':'ok'}">${near}</span> · 记忆 ${S.low.length} 格<br>`;
 h+=`<span class="k">处理耗时</span> ${S.step_ms.toFixed(1)} ms</p><p style="margin:4px 0">`;
 for(const d of S.devices)h+=`${e(d[0])}: <span class="${d[1]=='ok'?'ok':'bad'}">${e(d[1])}</span> <span class="k">${e(d[2])}</span><br>`;
 document.getElementById('info').innerHTML=h+'</p>'}
c.onclick=e=>{if(!V)return;const r=c.getBoundingClientRect();const a=V.midx+(e.clientX-r.left-V.W/2)/V.s,b=V.midy-(e.clientY-r.top-V.H/2)/V.s;
 post(`/goal?x=${a.toFixed(2)}&y=${b.toFixed(2)}`)};
dc.onmousemove=e=>{const r=dc.getBoundingClientRect();hover={x:(e.clientX-r.left)/r.width,y:(e.clientY-r.top)/r.height};drawDepth()};
dc.onmouseleave=()=>{hover=null;document.getElementById('dprobe').textContent='悬停测距';drawDepth()};
poll();
</script></body></html>)HTML";

}  // namespace rdk::telemetry
