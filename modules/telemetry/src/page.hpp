#pragma once

namespace rdk::telemetry {

inline constexpr const char* kPage = R"HTML(<!doctype html>
<html lang="zh"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>rdk 监控</title>
<style>
 body{margin:0;font:14px/1.5 system-ui,sans-serif;background:#111;color:#ddd;display:flex;flex-wrap:wrap}
 #view{flex:1 1 520px;min-width:320px;padding:8px}
 canvas{width:100%;height:78vh;background:#555;cursor:crosshair;border-radius:6px}
 #side{flex:0 0 280px;padding:8px 12px}
 button{background:#2b6cb0;color:#fff;border:0;border-radius:4px;padding:6px 12px;margin:0 6px 6px 0;cursor:pointer}
 button.stop{background:#c53030}
 .k{color:#888}.bad{color:#fc8181}.ok{color:#9ae6b4}
 #msg{color:#f6e05e;min-height:1.5em}
</style></head><body>
<div id="view"><canvas id="c"></canvas></div>
<div id="side">
 <div><button class="stop" onclick="post('/cancel')">取消目标</button><button onclick="post('/save')">保存地图</button><button onclick="post('/clear')">清低矮记忆</button></div>
 <div id="msg">点地图下目标</div>
 <div id="info"></div>
 <p class="k">黑 障碍 / 灰紫 车身膨胀 / 红点 低矮或悬空障碍 / 黄点 雷达 / 绿线 路径</p>
</div>
<script>
const c=document.getElementById('c'),x=c.getContext('2d');let G=null,S=null,V=null;
function post(u){fetch(u,{method:'POST',headers:{'X-RDK':'1'}}).then(r=>r.text()).then(t=>msg(t)).catch(e=>msg(e))}
function msg(t){document.getElementById('msg').textContent=t}
async function poll(){try{
 S=await (await fetch('/state')).json();
 const b=await (await fetch('/grid')).arrayBuffer();
 if(b.byteLength>32){const h=new TextDecoder().decode(new Uint8Array(b,0,64)),n=h.indexOf('\n'),p=h.slice(0,n).split(' ').map(Number);
  G={w:p[0],h:p[1],res:p[2],ox:p[3],oy:p[4],d:new Uint8Array(b,n+1)}}
 draw();info()}catch(e){msg('连接不上: '+e)}setTimeout(poll,300)}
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
 const dots=(l,col,r)=>{x.fillStyle=col;for(const q of l){const p=P(q[0],q[1]);x.fillRect(p[0]-r,p[1]-r,2*r,2*r)}};
 dots(S.scan,'#ecc94b',1.2);dots(S.low,'#e53e3e',2);
 if(S.path.length){x.strokeStyle='#38a169';x.lineWidth=2.5;x.beginPath();S.path.forEach((q,i)=>{const p=P(q[0],q[1]);i?x.lineTo(...p):x.moveTo(...p)});x.stroke()}
 if(S.goal){const p=P(S.goal[0],S.goal[1]);x.strokeStyle='#38a169';x.lineWidth=3;x.beginPath();x.arc(p[0],p[1],8,0,7);x.stroke()}
 const p=P(S.pose[0],S.pose[1]),a=-S.pose[2],R=0.18*s;x.fillStyle='#3182ce';x.beginPath();x.arc(p[0],p[1],R,0,7);x.fill();
 x.strokeStyle='#fff';x.lineWidth=2;x.beginPath();x.moveTo(...p);x.lineTo(p[0]+R*Math.cos(a),p[1]+R*Math.sin(a));x.stroke()}
function info(){const e=s=>String(s).replace(/[&<>]/g,m=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[m]));
 let h=`<p><span class="k">导航</span> ${e(S.nav.state)} ${e(S.nav.detail)}<br>`;
 if(S.waiting)h+=`<span class="bad">停车: ${e(S.waiting)}</span><br>`;
 h+=`<span class="k">位姿</span> ${S.pose[0].toFixed(2)}, ${S.pose[1].toFixed(2)}, ${(S.pose[2]*57.3).toFixed(0)}°<br>`;
 h+=`<span class="k">指令</span> v ${S.cmd[0].toFixed(2)} w ${S.cmd[1].toFixed(2)}<br>`;
 h+=`<span class="k">定位</span> <span class="${S.loc.tracking?'ok':'bad'}">${S.loc.tracking?'跟踪中':'不可信'}</span> 匹配 ${(S.loc.score*100).toFixed(0)}% 关键帧 ${S.loc.keyframes} 闭环 ${S.loc.loops}<br>`;
 h+=`<span class="k">地面</span> ${S.ground.mismatch?'<span class="bad">和相机安装参数对不上</span>':S.ground.fitted?'拟合正常':'未拟合'} 俯仰差 ${S.ground.tilt.toFixed(2)}°<br>`;
 h+=`<span class="k">处理耗时</span> ${S.step_ms.toFixed(1)} ms</p><p>`;
 for(const d of S.devices)h+=`${e(d[0])}: <span class="${d[1]=='ok'?'ok':'bad'}">${e(d[1])}</span> <span class="k">${e(d[2])}</span><br>`;
 document.getElementById('info').innerHTML=h+'</p>'}
c.onclick=e=>{if(!V)return;const r=c.getBoundingClientRect();const a=V.midx+(e.clientX-r.left-V.W/2)/V.s,b=V.midy-(e.clientY-r.top-V.H/2)/V.s;
 post(`/goal?x=${a.toFixed(2)}&y=${b.toFixed(2)}`)};
poll();
</script></body></html>)HTML";

}  // namespace rdk::telemetry
