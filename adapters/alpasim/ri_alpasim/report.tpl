<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Runtime Integrity · AlpaSim</title>
<style>
*{box-sizing:border-box}body{--ink:#122d40;--muted:#506779;--green:#08695e;--dark:#102c3f;--line:#dbe5e8;--red:#ac4822;background:#edf2f4;color:var(--ink);margin:0;font:14px/1.65 system-ui,"Segoe UI","Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}header{background:var(--dark);color:#fff;padding:14px max(3%,(100% - 1130px)/2);display:flex;align-items:center;gap:12px;font-size:17px;letter-spacing:.4px}header strong{font-weight:680}header span{color:#b8d2de;font-size:13px}.badge{margin-left:auto;letter-spacing:1px;font:600 12px monospace;color:#9bebe0;border:1px solid #52717a;padding:3px 9px;border-radius:6px}
main{width:min(1130px,94%);margin:22px auto 45px}
h1,h2,h3,p{margin:0}h1{font-size:clamp(22px,3vw,29px);letter-spacing:-.7px;margin:2px 0}h2{font-size:17px}h3{font-size:14px}.cap{font-size:12px;font-weight:650;color:var(--green);letter-spacing:1.2px}small,.dim{font-size:13px;color:var(--muted)}
.box{background:white;border-radius:12px;border:1px solid var(--line);padding:18px 20px;min-width:0}.notice{margin:13px 0;padding:10px 14px;border-left:3px solid #c07e38;background:#fff6e9;color:#73421d}.notice strong{display:block}#note:empty{display:none}#note{color:#82441d;margin-top:4px;overflow-wrap:anywhere}
.stats{display:grid;grid-template-columns:repeat(4,1fr);gap:1px;background:var(--line);overflow:hidden;border:1px solid var(--line);border-radius:12px}.stats div{background:white;padding:14px 18px}.stats b{font-size:21px;display:block;overflow-wrap:anywhere}.stats label{color:var(--muted);font-size:13px}
.row{display:flex;align-items:center;gap:9px;flex-wrap:wrap}.split{justify-content:space-between}.mt{margin-top:15px}button,select{border:1px solid #c8d6dc;border-radius:7px;background:white;color:var(--ink);padding:6px 11px;font:inherit;cursor:pointer}button:hover,button:focus{border-color:var(--green)}button.primary{background:var(--green);color:white;border-color:var(--green)}button:disabled{opacity:.48;cursor:default}
#stripe{display:flex;gap:2px;margin:14px 0 6px;height:34px;align-items:center}
#stripe button{min-width:0;flex:1;padding:0;background:#97c8c3;height:17px;border:0;border-radius:2px}#stripe .changed{height:29px;background:#d87943}#stripe .unknown{background:#adbdc7}#stripe .focus{outline:2px solid var(--dark);outline-offset:1px}
.grid{display:grid;grid-template-columns:1.12fr 1fr;gap:15px;margin-top:15px}table{width:100%;border-collapse:collapse;white-space:nowrap;text-align:right}th{color:var(--muted);font-weight:550;background:#f4f8f9;font-size:13px}th,td{border-bottom:1px solid #e4ebed;padding:8px 10px}th:first-child,td:first-child{text-align:left}td{font-size:13px}tr:last-child td{border-bottom:0}.scroll{max-width:100%;overflow:auto;margin-top:9px}
.hot{color:var(--red);font-weight:650;background:#fff4e9}.ok{color:var(--green)}.hint{padding:10px;background:#edf7f5;color:var(--green);margin-top:10px;border-radius:6px}.plot{height:186px}.plot svg{width:100%;height:100%;display:block}.plot .empty{padding:40px 10px;color:var(--muted)}summary{cursor:pointer;font-weight:600}pre{overflow:auto;white-space:pre-wrap;word-break:break-all;max-height:420px;background:#f3f7f8;font-size:12px;padding:12px}.end{line-height:1.8;margin:14px 2px;overflow-wrap:anywhere;font-size:13px;color:var(--muted)}
@media(max-width:810px){.grid{grid-template-columns:1fr}.stats{grid-template-columns:1fr 1fr}.stats b{font-size:18px}.stats div{padding:9px 13px}.box{padding:14px}header{gap:7px;font-size:15px}header span:nth-child(3){display:none}#stripe{gap:1px}button,select{font-size:13px;padding:5px 8px}}
</style></head><body><header><svg width="29" height="29" viewBox="0 0 30 30" fill="none" stroke="#66dac5" stroke-width="2"><path d="M2 10h8l6 10h12M2 20h8l6-10h12"/><circle cx="3" cy="10" r="2"/><circle cx="27" cy="10" r="2"/></svg><strong>Runtime Integrity</strong><span>AlpaSim · 离线回放</span><span class="badge" id="version"></span></header>
<main><div id="cap" class="cap"></div><h1 id="title"></h1><div id="lead" class="dim"></div><p id="note"></p>
<div class="notice"><strong>仅核对日志可见字段。模型实际用帧、缓存决策与 Cosmos 最终提交版本均未观测。</strong>FAIL 仅表示约定检查未通过。首个可见差异无法直接证明模型错误或定位代码提交。</div>
<div class="stats" id="stats"></div>
<section id="navigator" class="box mt"><div class="row split"><div><h2 id="now"></h2><div id="clock" class="dim"></div></div>
<div class="row"><button id="prev">上一步</button><select id="jump" aria-label="选择决策"></select><button id="next">下一步</button><button id="first" class="primary">首处差异</button></div></div>
<div id="stripe"></div><div class="row split dim"><span id="lo"></span><span>青色 · 已比较　橙色 · 差异或复核　灰色 · 不可观测</span><span id="hi"></span></div>
<div id="explain" class="hint"></div></section>
<div class="grid" id="grid"><section class="box"><div class="row split"><h2>链路对照</h2><span class="dim">位置取最大三维距离</span></div><div class="scroll" id="stages"></div><p class="dim mt" id="candidate"></p></section>
<section class="box"><h2 id="plotTitle">Driver 轨迹逐点差异</h2><div class="plot" id="plot"></div><div class="dim" id="legend"></div></section></div>
<section class="box mt" id="details"><h2>证据索引</h2><div class="scroll" id="loc"></div><p class="dim mt">日志序号、候选及航点从 0 开始。决策序号从 1 开始。位置差的单位为毫米。对齐只使用仿真时间。</p><details class="mt"><summary>当前决策的检查结果与记录偏移</summary><pre id="raw"></pre></details></section>
<section class="box mt"><h2>各项检查的证据覆盖</h2><div class="scroll" id="coverage"></div><details class="mt"><summary>输入文件、时间配置、检查限制与完整性摘要</summary><pre id="meta"></pre></details></section>
<p class="end">同一时刻按链路阶段排列，不能据此判断因果先后。重复字节可能来自合法静止场景。几何匹配不能证明内部选择索引，后处理也可能改变输出。短回放无法说明长期漂移。所有计算结果已嵌入本页，浏览与筛选均在本地完成。</p></main>
<script type="application/json" id="data">@@DATA@@</script>
<script>
'use strict'
const x=JSON.parse(document.getElementById("data").textContent),d=x.pair,rows=x.items,f=x.first,$=k=>document.getElementById(k),put=(k,v)=>$(k).textContent=v,fmt=(v,n=3)=>v==null?'—':v.toFixed(n),sec=n=>fmt(n/1e6,3)+' s'
const labels={candidate_set:'候选轨迹集合',driver_output:'Driver 返回轨迹',controller_reference:'控制器参考轨迹',ego_estimate:'自车估计位姿',controller_state:'控制器起始状态',controller_feedback:'控制器执行反馈',ego_actor_rig:'目标时刻自车位姿',camera_bytes:'相机字节',camera_time:'相机时间',decision_coverage:'决策记录缺口',driver_availability:'返回轨迹有无',route_request:'导航路线',ego_time:'自车状态时间',interval:'决策间隔',content:'内容重复',ego:'自车位姿时间',frame_time:'相机时间',selection_time:'计划时刻',transform:'坐标变换',tracking:'执行偏差标定',model_consumed_frames:'模型实际用帧',model_internal_selection:'模型内部选择',actual_buffer_id:'内部缓冲编号',cosmos_commit_version:'Cosmos 提交版本',network_latency:'网络延迟',driver_samples:'返回与候选匹配',driver_response:'Driver 有效返回',samples_when_emitted:'已返回轨迹的候选匹配'}
const label=s=>Object.hasOwn(labels,s)?labels[s]:s.startsWith('camera_bytes/')?'内嵌图像 · '+s.slice(13):s.startsWith('repeat/')?'重复 · '+s.slice(7):s.startsWith('freshness/')?'帧龄 · '+s.slice(10):s
function table(id,head,list){const t=document.createElement('table');[head,...list].forEach((cells,i)=>{const r=t.insertRow();cells.forEach(c=>{const v=document.createElement(i?'td':'th');v.textContent=c??'—';r.append(v)});if(i&&cells.some(s=>['REVIEW','差异','FAIL'].includes(s)))r.className="hot"});$(id).replaceChildren(t)}
const index0=f?.index??Math.max(0,rows.findIndex(r=>['REVIEW','FAIL'].includes(r.status)))
put('cap',d?'TWO-ROLLOUT DIFF　 /　双回放对照':'SINGLE ROLLOUT　 /　单次回放')
put('version','v'+x.version)
put('title',f?'首处可见差异 · '+label(f.stage):d?(d.comparable?'已比较字段内未见超差':'无法进行有效对照'):'命令与观测核对')
put('lead',d&&!d.comparable?'核对场景标识和时间基准 · '+d.reason:'A　'+x.runs[0].metadata.file+(d?'　　 B　'+x.runs[1].metadata.file:'')+'　 ·　'+x.status+'　 ·　CLI '+x.exit_code)
put('note',[x.note,x.required_missing.length?'必查项缺少证据　'+x.required_missing.join(', '):'',d?.config_changes?.length?'配置差异　'+d.config_changes.join(', '):'',d?.metadata_changes?.length?'元数据差异　'+d.metadata_changes.join(', '):''].filter(Boolean).join(' ｜ '))
const base=x.runs[0],nsteps=base.metadata.decisions
const stats=d?[['对齐决策',d.aligned_count],['有差异的决策',d.comparable?d.changed_steps:'—'],['首处差异时间',f?sec(f.elapsed_us):'—'],['首处 A / B 决策',f?(f.a??'—')+' / '+(f.b??'—'):'—']]:[['决策',nsteps],['坐标复算通过',base.coverage.transform.PASS||0],['唯一候选匹配',base.coverage.driver_samples.PASS||0],['待复核或失败',rows.filter(r=>['REVIEW','FAIL'].includes(r.status)).length]]
for(const [k,v] of stats){let el=document.createElement('div'),l=document.createElement('label'),b=document.createElement('b');l.textContent=k;b.textContent=v;el.append(l,b);$('stats').append(el)}
let current=index0
function chart(r){
 const data=r.curve
 if(!data?.length){$('plot').replaceChildren();const p=document.createElement("div");p.className="empty";p.textContent=d?'缺少两组同时间网格的 Driver 返回轨迹，无法绘制逐点距离。':'本步参考轨迹的最大复算残差为 '+fmt(r.detail[0]?.checks.transform.pos_mm,5)+' mm。单次核对不计算两次计划的空间距离。';$('plot').append(p);put('legend','详见当前决策的结构化记录。');return}
 const hi=Math.max(...data.map(y=>y[1])),scale=Math.max(0.001,hi),t0=data[0][0],ts=data[data.length-1][0]
 const xy=data.map(([s,y])=>[63+(s-t0)/Math.max(0.000001,ts-t0)*380,151-125*y/scale])
 const path=xy.map(([a,b])=>a+','+b).join(' ')
 let v='<svg viewBox="0 0 470 183" role="img" aria-label="未来航点三维距离，单位毫米" font-size="12" fill="#526579">'
 for(let j=0;j<3;j++){let y=26+62.5*j;v+='<path d="M63 '+y+'H443" stroke="#d9e5e7"/><text x="56" y="'+(y+4)+'" text-anchor="end">'+fmt(scale*(1-j/2),scale>100?1:3)+'</text>'}
 v+='<polygon points="63,151 '+path+' 443,151" fill="#d7efeb" opacity=".75"/><polyline points="'+path+'" fill="none" stroke="#057769" stroke-width="3"/>'
 for(let i=0;i<5;i++)v+='<text x="'+(63+95*i)+'" y="174" text-anchor="middle">'+fmt(t0+(ts-t0)*i/4,2)+' s</text>'
 $('plot').innerHTML=v+'</svg>';put('legend','横轴为规划时距。纵轴为两条计划的三维距离，最大 '+fmt(hi)+' mm。实际车辆是否到达这些位置不在本图的测量范围内。')
}
function render(i){
 current=i;const r=rows[i],a=r.detail[0],b=r.detail[1],chg=r.changes
 put('now','决策 '+(r.a??'—')+(d?' / '+(r.b??'—'):'')+'　 ·　'+sec(r.elapsed_us))
 put('clock','仿真相对时间　 ·　'+r.status)
 $('jump').value=i;$('prev').disabled=!i;$('next').disabled=i===rows.length-1
 const from=Math.max(0,Math.min(i-40,rows.length-80)),subset=rows.slice(from,from+80)
 $('stripe').replaceChildren()
 subset.forEach((item,j)=>{let z=document.createElement("button");z.title='决策 '+(item.a??item.b)+' · '+sec(item.elapsed_us);z.setAttribute('aria-label',z.title);z.className=(item.status==='PASS'?'':item.status==='UNOBSERVABLE'?'unknown':'changed')+(j+from===i?' focus':'');z.onclick=()=>render(j+from);$('stripe').append(z)})
 put('lo',sec(subset[0].elapsed_us));put('hi',sec(subset.at(-1).elapsed_us))
 const which=chg.find(c=>c.subtype==="same_set_different_return")
 put("explain",which?'候选集合在容差内相同。A 返回轨迹匹配候选 '+which.match_a+'，B 匹配候选 '+which.match_b+'。两次返回的几何轨迹不同。':chg.length?'本时刻可见变化　'+chg.map(c=>label(c.stage)).join('、'):d?'本时刻没有记录到超出容差的差异。缺失项见明细。':'以下状态按当前记录可见性和配置计算。')
 let list=[]
 if(d){
  const keys=new Set(['ego_estimate','candidate_set','driver_output','controller_state','controller_reference','controller_feedback','ego_actor_rig',...chg.map(e=>e.stage)])
  for(const k of keys){const c=chg.find(z=>z.stage===k),m=r.metrics[k]||c||{};list.push([label(k),fmt(m.pos_mm),fmt(m.angle_deg,5),c?'差异':r.compared.includes(k)?'容差内':'—'])}
  table('stages',['阶段','mm','角度 °','结果'],list)
 }else{table('stages',['检查','位置 mm','结果'],Object.entries(a.checks).map(([k,v])=>[label(k),fmt(v.pos_mm,5),v.status]));put("plotTitle","参考轨迹复算")}
 put('candidate',d?'候选按几何一对一匹配。横线表示本项缺少可比记录。':'缺少基线时仅展示原始跟踪误差。')
 chart(r)
 table("loc",['记录','决策时间 μs','请求号','返回号','控制器请求号','候选数','匹配索引','复算差 mm'],r.detail.map((v,k)=>[k?'B':'A',v?.time_us,v?.records.driver_request.index,v?.records.driver_return?.index,v?.records.controller_request?.index,v?.checks.driver_samples.count,v?.checks.driver_samples.matches?.join(' / ')||'—',fmt(v?.checks.transform.pos_mm,5)]))
 put("raw",JSON.stringify(r,null,2))
}
if(rows.length){
 rows.forEach((r,i)=>$('jump').add(new Option('#'+(r.a??'—')+(d?' / '+(r.b??'—'):'')+'　'+sec(r.elapsed_us),i)))
 $('jump').onchange=e=>render(+e.target.value);$('prev').onclick=()=>render(current-1);$('next').onclick=()=>render(current+1);$('first').onclick=()=>render(index0)
 if(!d)put('first','首处复核');$('first').disabled=d?!f:!rows.some(v=>['REVIEW','FAIL'].includes(v.status))
 render(index0)
}else for(const key of ['navigator','grid','details'])$(key).style.display='none'
let cv=[]
x.runs.forEach((run,k)=>{for(const [z,v] of Object.entries(run.coverage))cv.push([label(z),k?'B':'A',v.PASS||0,v.REVIEW||0,v.FAIL||0,v.UNOBSERVABLE||0]);for(const [z,v] of Object.entries(run.trends))cv.push(['长期趋势 '+z,k?'B':'A',...['PASS','REVIEW','FAIL','UNOBSERVABLE'].map(s=>+(s===v.status))])})
table('coverage',['检查','记录','PASS','REVIEW','FAIL','UNOBSERVABLE'],cv)
const {items,...meta}=x;put('meta',JSON.stringify(meta,null,2))
</script></body></html>
