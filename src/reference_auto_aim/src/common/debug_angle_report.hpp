#ifndef AUTO_AIM_DEBUG_ANGLE_REPORT_HPP
#define AUTO_AIM_DEBUG_ANGLE_REPORT_HPP

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>

namespace debug_angle_plot {
// A self-contained local report: no CDN, server or file:// fetch permissions.
inline constexpr const char *report_head = R"REPORT(<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>云台曲线离线查看</title>
<style>
:root{color-scheme:dark;font:15px system-ui,"Noto Sans CJK SC",sans-serif;background:#17191d;color:#e8edf5}
*{box-sizing:border-box}body{margin:0;padding:26px 28px}main{max-width:1760px;margin:auto}
h1{font-size:25px;margin:0 0 8px}h2{font-size:17px;margin:0;font-weight:550}
.sub,.hint{color:#9daabd;font-size:13px}.sub{margin-bottom:20px;overflow-wrap:anywhere}
.toolbar,.legend,.metrics{display:flex;gap:12px;align-items:center;flex-wrap:wrap}
.toolbar{padding:14px;background:#20242b;border:1px solid #343b47;border-radius:10px}
label{display:flex;align-items:center;gap:7px}input[type=number]{width:140px;padding:9px;background:#15181e;border:1px solid #424b5b;border-radius:5px;color:#e8edf5;font:inherit}
button,a.download{padding:9px 13px;border:1px solid #465167;border-radius:5px;background:#2a3342;color:#eef4ff;font:inherit;cursor:pointer;text-decoration:none}
button:hover,a.download:hover{background:#38465b}button:focus-visible,input:focus-visible{outline:2px solid #71b5ff}
.legend{margin:16px 0}.legend label{cursor:pointer;padding:7px 11px;border:1px solid #343b47;border-radius:6px}
.legend input{accent-color:var(--c)}.dot{width:9px;height:9px;border-radius:50%;background:var(--c);display:inline-block}
.metrics{margin:14px 0}.metric{background:#20242b;border:1px solid #343b47;border-radius:7px;padding:10px 14px;min-width:180px}
.metric small{color:#9daabd;display:block;margin-bottom:5px}.metric output{font-variant-numeric:tabular-nums}
.chart{border:1px solid #343b47;background:#191c21;border-radius:9px;padding:14px 14px 5px;margin:14px 0}
.chart-header{display:flex;gap:14px;justify-content:space-between;align-items:center;flex-wrap:wrap;padding:0 5px 3px}
.readout{display:flex;gap:15px;flex-wrap:wrap;font-size:13px;font-variant-numeric:tabular-nums}
.stack{height:285px;position:relative}.stack canvas{position:absolute;inset:0;width:100%;height:100%}
.base{touch-action:none;cursor:crosshair}.overlay{pointer-events:none}
.navigation{display:flex;gap:14px;align-items:center;padding:10px 4px}#navigator{flex:1;accent-color:#76a7e5;min-width:100px}
#message{min-height:20px;color:#ffb9a1;font-size:13px;margin:8px 0}.hint{line-height:1.8;margin-top:10px}
.empty{color:#ffce79}.badge{color:#a8d3ff} @media(max-width:700px){body{padding:14px 10px}.stack{height:260px}.metric{min-width:140px}.toolbar{gap:8px}}
</style></head><body><main>
<h1>云台曲线 · 离线查看</h1>
<div class="sub" id="session-name"></div>
<div class="toolbar">
 <label>起始时间（秒）<input id="start" type="number" step="0.001" aria-label="起始时间"></label>
 <label>结束时间（秒）<input id="end" type="number" step="0.001" aria-label="结束时间"></label>
 <button id="apply">查看区间</button><button id="all">查看全程</button>
 <button id="zoom-in">放大 +</button><button id="zoom-out">缩小 −</button>
 <a class="download" href="data.csv" download>原始 CSV</a>
</div>
<div id="message" role="status" aria-live="polite"></div>
<div class="legend">
 <label style="--c:#78dc64"><input type="checkbox" data-source="0" checked><span class="dot"></span>IMU · 回传姿态</label>
 <label style="--c:#ffc332"><input type="checkbox" data-source="1" checked><span class="dot"></span>Image · 图像解算</label>
 <label style="--c:#dc87ff"><input type="checkbox" data-source="2" checked><span class="dot"></span>Sent · 发送目标角</label>
</div>
<div class="metrics">
 <div class="metric"><small>完整记录</small><output id="summary"></output></div>
 <div class="metric"><small>当前区间宽度</small><output id="span"></output></div>
 <div class="metric"><small>游标时间</small><output id="cursor-time">—</output></div>
 <div class="metric"><small>Yaw：Sent − IMU</small><output id="yaw-delta">—</output></div>
 <div class="metric"><small>Pitch：Sent − IMU</small><output id="pitch-delta">—</output></div>
</div>
<section class="chart"><div class="chart-header"><h2>Yaw 偏航角（°）</h2><div class="readout" id="yaw-values"></div></div><div class="stack"><canvas class="base" id="yaw"></canvas><canvas class="overlay" id="yaw-overlay"></canvas></div></section>
<section class="chart"><div class="chart-header"><h2>Pitch 俯仰角（°）</h2><div class="readout" id="pitch-values"></div></div><div class="stack"><canvas class="base" id="pitch"></canvas><canvas class="overlay" id="pitch-overlay"></canvas></div></section>
<div class="navigation"><span class="sub">时间导航</span><input type="range" id="navigator" min="0" max="1000" value="1000" aria-label="时间导航"><span class="badge" id="range-label"></span></div>
<div class="hint">滚轮缩放横轴 · 左键拖动平移 · 悬停查看原始采样值 · 双击图形查看全程 · 两张图的时间轴同步。<br>
单位：度；yaw 左转正、pitch 低头正。差值为 Sent − IMU，yaw 使用最短角差；两路均有效、距游标不超过 250 ms 且采样相差不超过 50 ms 时显示。<br>
本页包含本次记录的完整数据，可断网打开。曲线在无效数据、目标变化、长间隔或 yaw 跨界处断开。</div>
</main><script id="telemetry-data" type="application/json">[)REPORT";

inline constexpr const char *report_tail = R"REPORT(]</script><script>
(()=>{'use strict';
const rows=JSON.parse(document.getElementById('telemetry-data').textContent);
const colors=['#78dc64','#ffc332','#dc87ff'],names=['IMU','Image','Sent'];
const series=[[],[],[]],shown=[true,true,true];
for(const r of rows)series[r[0]].push(r);
for(const s of series)s.sort((a,b)=>a[1]-b[1]);
const $=id=>document.getElementById(id);
const endpoints=series.filter(s=>s.length);
const dataMin=endpoints.length?Math.min(...endpoints.map(s=>s[0][1])):0;
const dataMax=endpoints.length?Math.max(...endpoints.map(s=>s[s.length-1][1])):1;
const minTime=dataMin,maxTime=Math.max(dataMax,dataMin+.001),duration=maxTime-minTime;
const minSpan=Math.min(.001,duration);
let start=minTime,end=maxTime,cursor=null,drag=null,scheduled=false;
const charts=[{id:'yaw',column:2},{id:'pitch',column:3}].map(c=>({...c,
 canvas:$(c.id),overlay:$(c.id+'-overlay'),ctx:$(c.id).getContext('2d'),over:$(c.id+'-overlay').getContext('2d')}));
$('session-name').textContent=decodeURIComponent(location.pathname.split('/').slice(-2,-1)[0]||'本次记录')+' · 时间从程序启动开始计时';
$('summary').textContent=rows.length.toLocaleString()+' 行 / '+(rows.length?dataMax-dataMin:0).toFixed(3)+' 秒';
if(!rows.length)$('message').textContent='本次没有采样数据；CSV 保留了表头。';
function lower(s,t){let a=0,b=s.length;while(a<b){let m=(a+b)>>>1;if(s[m][1]<t)a=m+1;else b=m;}return a;}
function valid(r){return !!r&&r[4]===1&&Number.isFinite(r[2])&&Number.isFinite(r[3]);}
function nearest(s,t){const i=lower(s,t);let r=s[i];if(i>0&&(!r||t-s[i-1][1]<=r[1]-t))r=s[i-1];return valid(r)&&Math.abs(r[1]-t)<=.25?r:null;}
function bounds(a,b){let width=Math.max(minSpan,Math.min(duration,b-a));a=Math.min(maxTime-width,Math.max(minTime,a));return[a,a+width];}
function setRange(a,b){[start,end]=bounds(a,b);$('start').value=start.toFixed(6);$('end').value=end.toFixed(6);
 $('span').textContent=(end-start).toFixed(6)+' 秒';$('range-label').textContent=start.toFixed(3)+' — '+end.toFixed(3)+' s';
 $('navigator').disabled=end-start>=duration-1e-9;$('navigator').value=duration>end-start?Math.round((start-minTime)/(duration-(end-start))*1000):1000;
 if(cursor!==null)cursor=Math.min(end,Math.max(start,cursor));schedule();}
function nice(range,target=5){const raw=Math.max(range,1e-12)/target,p=10**Math.floor(Math.log10(raw));for(const m of[1,2,2.5,5,10])if(m*p>=raw)return m*p;return 10*p;}
function decimals(step){return Math.max(0,Math.min(6,-Math.floor(Math.log10(step))+1));}
function schedule(){if(!scheduled){scheduled=true;requestAnimationFrame(()=>{scheduled=false;draw();});}}
function setup(c){const box=c.canvas.parentElement.getBoundingClientRect(),dpr=devicePixelRatio||1;
 c.width=box.width;c.height=box.height;c.plot={x:80,y:16,w:Math.max(1,box.width-100),h:Math.max(1,box.height-60)};
 for(const el of[c.canvas,c.overlay]){el.width=Math.round(box.width*dpr);el.height=Math.round(box.height*dpr);}
 c.ctx.setTransform(dpr,0,0,dpr,0,0);c.over.setTransform(dpr,0,0,dpr,0,0);}
function visible(s){return[Math.max(0,lower(s,start)-1),Math.min(s.length,lower(s,end)+1)];}
function scale(c){let low=Infinity,high=-Infinity;for(let k=0;k<3;k++)if(shown[k]){
 const s=series[k],[a,b]=visible(s);for(let i=a;i<b;i++)if(valid(s[i])){low=Math.min(low,s[i][c.column]);high=Math.max(high,s[i][c.column]);}}
 if(!Number.isFinite(low)){low=-1;high=1;}const mid=(low+high)/2,span=Math.max(.02,(high-low)*1.15),step=nice(span);
 c.low=Math.floor((mid-span/2)/step)*step;c.high=Math.ceil((mid+span/2)/step)*step;c.yStep=step;}
function point(c,t,y){const p=c.plot;return[p.x+(t-start)/(end-start)*p.w,p.y+(c.high-y)/(c.high-c.low)*p.h];}
function trace(c,k){const ctx=c.ctx,s=series[k],[a,b]=visible(s);let previous=null,bucket=null;
 ctx.strokeStyle=colors[k];ctx.lineWidth=1.6;ctx.lineCap='round';ctx.beginPath();
 function flush(){if(!bucket)return;ctx.lineTo(bucket.x,bucket.min);if(bucket.max!==bucket.min)ctx.lineTo(bucket.x,bucket.max);ctx.lineTo(bucket.x,bucket.last);bucket=null;}
 for(let i=a;i<b;i++){const r=s[i];if(!valid(r)){flush();previous=null;continue;}
  const split=!previous||r[1]-previous[1]>.25||(k!==0&&r[5]!==previous[5])||(c.column===2&&Math.abs(r[2]-previous[2])>180);
  const [x,y]=point(c,r[1],r[c.column]),pixel=Math.floor(x);
  if(split){flush();ctx.moveTo(x,y);}
  if(!bucket||bucket.pixel!==pixel){flush();if(!split)ctx.lineTo(x,y);bucket={pixel,x,min:y,max:y,last:y};}
  bucket.min=Math.min(bucket.min,y);bucket.max=Math.max(bucket.max,y);bucket.last=y;previous=r;
 }flush();ctx.stroke();}
function drawChart(c){setup(c);scale(c);const ctx=c.ctx,p=c.plot;
 ctx.clearRect(0,0,c.width,c.height);ctx.font='13px system-ui,sans-serif';ctx.lineWidth=1;
 ctx.textAlign='right';ctx.textBaseline='middle';
 for(let y=c.low;y<=c.high+c.yStep*1e-6;y+=c.yStep){const py=point(c,start,y)[1];ctx.strokeStyle=Math.abs(y)<1e-10?'#596273':'#303641';
  ctx.beginPath();ctx.moveTo(p.x,py);ctx.lineTo(p.x+p.w,py);ctx.stroke();ctx.fillStyle='#d7dfec';ctx.fillText((Math.abs(y)<1e-10?0:y).toFixed(Math.max(2,decimals(c.yStep))),p.x-12,py);}
 const step=nice(end-start);ctx.textAlign='center';ctx.textBaseline='top';
 for(let t=Math.ceil((start-1e-10)/step)*step;t<=end+step*1e-6;t+=step){const px=point(c,t,0)[0];ctx.strokeStyle='#303641';ctx.beginPath();ctx.moveTo(px,p.y);ctx.lineTo(px,p.y+p.h);ctx.stroke();ctx.fillText(t.toFixed(decimals(step))+' s',px,p.y+p.h+9);}
 ctx.fillStyle='#9daabd';ctx.fillText('时间（秒，自程序启动）',p.x+p.w/2,c.height-17);
 ctx.save();ctx.beginPath();ctx.rect(p.x,p.y,p.w,p.h);ctx.clip();for(let k=0;k<3;k++)if(shown[k])trace(c,k);ctx.restore();}
function readout(t){const values=series.map(s=>nearest(s,t));for(const c of charts){const box=$(c.id+'-values');box.replaceChildren();
 for(let k=0;k<3;k++){if(!shown[k])continue;const span=document.createElement('span');span.style.color=colors[k];span.textContent=names[k]+': '+(values[k]?values[k][c.column].toFixed(4)+'°':'—');box.append(span);}}
 $('cursor-time').textContent=t.toFixed(6)+' 秒';let imu=values[0],sent=values[2],ok=imu&&sent&&Math.abs(imu[1]-sent[1])<=.05;
 const yaw=ok?((sent[2]-imu[2]+540)%360)-180:0,pitch=ok?sent[3]-imu[3]:0;
 $('yaw-delta').textContent=ok?(yaw>=0?'+':'')+yaw.toFixed(4)+'°':'—';$('pitch-delta').textContent=ok?(pitch>=0?'+':'')+pitch.toFixed(4)+'°':'—';return values;}
function overlay(){const t=cursor===null?end:cursor,values=readout(t);for(const c of charts){const ctx=c.over,p=c.plot;ctx.clearRect(0,0,c.width,c.height);if(cursor===null)continue;
 const x=point(c,t,0)[0];ctx.save();ctx.beginPath();ctx.rect(p.x,p.y,p.w,p.h);ctx.clip();ctx.strokeStyle='#91a7c3';ctx.setLineDash([4,4]);ctx.beginPath();ctx.moveTo(x,p.y);ctx.lineTo(x,p.y+p.h);ctx.stroke();ctx.setLineDash([]);
 for(let k=0;k<3;k++)if(shown[k]&&values[k]){const [px,py]=point(c,values[k][1],values[k][c.column]);ctx.fillStyle=colors[k];ctx.beginPath();ctx.arc(px,py,3.5,0,2*Math.PI);ctx.fill();}ctx.restore();}}
function draw(){for(const c of charts)drawChart(c);overlay();}
function zoom(factor,anchor){const width=end-start,newWidth=Math.max(minSpan,Math.min(duration,width*factor)),fraction=(anchor-start)/width;setRange(anchor-newWidth*fraction,anchor+newWidth*(1-fraction));}
for(const c of charts){const el=c.canvas;
 el.addEventListener('wheel',e=>{e.preventDefault();const rect=el.getBoundingClientRect(),p=c.plot,ratio=Math.max(0,Math.min(1,(e.clientX-rect.left-p.x)/p.w));zoom(Math.exp(Math.max(-300,Math.min(300,e.deltaY))*.003),start+ratio*(end-start));},{passive:false});
 el.addEventListener('pointerdown',e=>{if(e.button!==0)return;drag={id:e.pointerId,x:e.clientX,start,end,width:c.plot.w};el.setPointerCapture(e.pointerId);el.style.cursor='grabbing';});
 el.addEventListener('pointermove',e=>{const rect=el.getBoundingClientRect(),p=c.plot;if(drag&&drag.id===e.pointerId){let shift=-(e.clientX-drag.x)/drag.width*(drag.end-drag.start);setRange(drag.start+shift,drag.end+shift);}else{cursor=start+Math.max(0,Math.min(1,(e.clientX-rect.left-p.x)/p.w))*(end-start);overlay();}});
 for(const event of['pointerup','pointercancel','lostpointercapture'])el.addEventListener(event,()=>{drag=null;el.style.cursor='crosshair';});
 el.addEventListener('pointerleave',()=>{if(!drag){cursor=null;overlay();}});el.addEventListener('dblclick',()=>setRange(minTime,maxTime));}
$('apply').onclick=()=>{let a=Number($('start').value),b=Number($('end').value);if(!Number.isFinite(a)||!Number.isFinite(b)||b<=a){$('message').textContent='结束时间需要大于起始时间。';return;}$('message').textContent='';setRange(a,b);};
$('all').onclick=()=>setRange(minTime,maxTime);$('zoom-in').onclick=()=>zoom(.5,(start+end)/2);$('zoom-out').onclick=()=>zoom(2,(start+end)/2);
$('navigator').oninput=()=>{const span=end-start,a=minTime+Number($('navigator').value)/1000*(duration-span);setRange(a,a+span);};
for(const input of document.querySelectorAll('[data-source]'))input.onchange=()=>{shown[Number(input.dataset.source)]=input.checked;schedule();};
new ResizeObserver(schedule).observe(document.querySelector('main'));setRange(start,end);
})();
</script></body></html>)REPORT";

inline std::filesystem::path write_angle_report(const std::filesystem::path &csv_path) {
    std::ifstream csv(csv_path);
    if (!csv) throw std::runtime_error("could not read session CSV for HTML report");
    std::string line;
    std::getline(csv,line);
    if (!line.empty() && line.back()=='\r') line.pop_back();
    if (line!="source,time_seconds,yaw_deg,pitch_deg,valid,target_id")
        throw std::runtime_error("unexpected session CSV columns");
    const auto destination=csv_path.parent_path()/"plot.html";
    const auto temporary=csv_path.parent_path()/"plot.html.part";
    std::ofstream html;
    html.exceptions(std::ios::badbit | std::ios::failbit);
    html.open(temporary);
    html.imbue(std::locale::classic());
    html << report_head << std::setprecision(17);
    bool first=true;
    while (std::getline(csv,line)) {
        if (line.empty()) continue;
        if (line.back()=='\r') line.pop_back();
        std::istringstream fields(line);
        std::array<std::string,6> values;
        for (auto &value:values)
            if (!std::getline(fields,value,',')) throw std::runtime_error("incomplete session CSV row");
        std::string extra;
        if (std::getline(fields,extra,',')) throw std::runtime_error("too many session CSV columns");
        const int source=values[0]=="IMU"?0:values[0]=="Image"?1:values[0]=="Sent"?2:-1;
        if (source<0) throw std::runtime_error("unknown session CSV source");
        auto number=[](const std::string &value) {
            std::size_t consumed=0;
            const double result=std::stod(value,&consumed);
            if (consumed!=value.size()) throw std::runtime_error("invalid session CSV number");
            return result;
        };
        const double time=number(values[1]),yaw=number(values[2]),pitch=number(values[3]);
        const double valid=number(values[4]),id=number(values[5]);
        if (!std::isfinite(time) || !std::isfinite(id) || (valid!=0 && valid!=1))
            throw std::runtime_error("invalid session CSV time / metadata");
        if (!first) html << ',';
        first=false;
        html << '[' << source << ',' << time << ',';
        if (std::isfinite(yaw)) html << yaw; else html << "null";
        html << ',';
        if (std::isfinite(pitch)) html << pitch; else html << "null";
        html << ',' << (valid==1 && std::isfinite(yaw) && std::isfinite(pitch)?1:0) << ',' << id << ']';
    }
    if (csv.bad()) throw std::runtime_error("could not finish reading session CSV");
    html << report_tail;
    html.close();
    std::filesystem::rename(temporary,destination);
    return destination;
}
} // namespace debug_angle_plot
#endif
