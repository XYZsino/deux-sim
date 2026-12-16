const navy='#526780',blue='#245fce',green='#087e72',purple='#7545bd',red='#ba4548',amber='#b36416'
function text(x,y,s,size=15,color=navy,bold=500,anchor='middle'){
 return '<text x="'+x+'" y="'+y+'" text-anchor="'+anchor+'" style="font-size:'+size+'px;fill:'+color+';font-weight:'+bold+'">'+s+'</text>'
}
function box(x,y,w,h,bg,stroke,r=10,sw=1){
 return '<rect x="'+x+'" y="'+y+'" width="'+w+'" height="'+h+'" rx="'+r+'" fill="'+bg+'" stroke="'+stroke+'" stroke-width="'+sw+'"/>'
}
function line(d,c=navy,both=false,width=1.8){
 return '<path d="'+d+'" fill="none" stroke="'+c+'" stroke-width="'+width+'" marker-end="url(#end)" '+(both?'marker-start="url(#end)"':'')+'/>'
}
function clickable(id,content){
 return '<g role="button" tabindex="0" data-id="'+id+'">'+content+'</g>'
}
function svgMarkup(body,h){
 return '<svg viewBox="0 0 960 '+h+'"><defs><marker id="end" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M0 0L10 5L0 10Z" fill="context-stroke"/></marker></defs>'+body+'</svg>'
}
function saveSvg(element,name){
 const svg=element.cloneNode(true)
 svg.removeAttribute('style')
 svg.setAttribute('width',960)
 svg.setAttribute('height',svg.viewBox.baseVal.height)
 svg.setAttribute('font-family','Arial, Noto Sans CJK KR, sans-serif')
 const a=document.createElement('a')
 a.download=name+'.svg'
 a.href=URL.createObjectURL(new Blob([new XMLSerializer().serializeToString(svg)],{type:'image/svg+xml'}))
 a.click()
 setTimeout(()=>URL.revokeObjectURL(a.href),1000)
}
// Each route keeps its event label beside the arrow, including reverse transitions.
const diagrams={
 Plan:{
  title:'Plan FSM',source:'ros2/plan_executor.py · TRANSITIONS / register / run / complete_cancel',
  note:'계획 ID 하나에 적용되는 13개 전이입니다. 정지 명령은 pending에서 바로 succeeded로 갈 수 있습니다. 종료된 계획은 다시 실행되지 않습니다.',
  start:[26,238,'M34 238H77'],
  nodes:{pending:[150,238],running:[480,238],preempting:[810,238],superseded:[150,64],succeeded:[480,64],preempted:[810,64],interrupted:[480,400],failed:[480,548]},
  edges:[
   ['pending','superseded','실행 전 교체','M150 214V88',150,150],
   ['pending','succeeded','정지 처리 완료','M196 214V112H428V88',301,112],
   ['pending','running','실행 등록 · 첫 틱','M223 238H407',315,238],
   ['running','succeeded','모든 단계 완료','M480 214V88',480,153],
   ['running','preempted','목표 없이 교체','M531 214V112H755V88',637,112],
   ['running','preempting','목표 교체 · 정지 요청','M553 238H737',645,238],
   ['preempting','preempted','목표 종료 후 교체','M810 214V88',810,150],
   ['pending','interrupted','정지 · 재시작','M199 262V400H407',304,400],
   ['running','interrupted','정지 · 재시작','M480 262V376',480,319],
   ['preempting','interrupted','정지 · 복구 중단','M761 262V400H553',684,400],
   ['pending','failed','등록 실패','M105 262V548H407',245,548],
   ['running','failed','실행 오류 · 기한 초과','M535 262V316H609V478H522V524',555,478],
   ['preempting','failed','인계 중 실행 실패','M854 262V548H553',724,548]
  ]},
 Manager:{
  title:'Manager 상태',source:'ros2/behavior_manager.py · heartbeat<br>ros2/manager_node.py · tick / publish',
  note:'Heartbeat가 계획과 장애 정보에서 계산하는 주요 상태 변화입니다. 대기 중 재진열하면 새 에피소드가 시작됩니다. Manager는 계속 실행되므로 종료점이 없습니다.',
  start:[20,270,'M28 270H67'],
  nodes:{idle:[140,270],pending:[465,100],running:[465,270],preempting:[803,270],recovering:[465,455],faulted:[803,455]},
  edges:[
   ['idle','pending','새 revision','M110 246V80H392',235,80],
   ['pending','idle','계획 정지','M392 116H159V246',267,116],
   ['idle','running','GUI 실행','M213 258H392',300,258],
   ['running','idle','완료 · 정지 · GUI 실패','M392 283H213',292,283],
   ['pending','running','첫 실행 틱','M435 124V246',421,170],
   ['running','pending','목표 없이 교체','M499 246V124',523,209],
   ['running','preempting','목표 교체 · 정지','M538 270H730',635,270],
   ['preempting','pending','교체 계획 등록','M778 246V100H538',665,100],
   ['preempting','idle','정지 완료','M730 285H683V373H187V294',283,373],
   ['running','recovering','revision 실행 실패','M465 294V431',465,333],
   ['recovering','pending','접촉 확인 후 재요청','M397 431V406H373V143H415V124',288,406],
   ['recovering','idle','정지 명령 완료','M392 455H143V294',257,455],
   ['idle','faulted','프로세스 변경 · 저널 장애','M89 294V556H844V479',392,556],
   ['pending','faulted','저널 장애','M465 76V34H932V455H876',697,34],
   ['running','faulted','세션 변경 · 저널 장애','M527 294V414H757V431',631,414],
   ['preempting','faulted','종료 확인 3초 초과','M808 294V431',809,344],
   ['recovering','faulted','복구 검사 실패','M538 455H730',633,455],
   ['faulted','idle','점검 후 새 에피소드','M763 479V510H115V294',391,510]
  ]},
 Skill:{
  title:'Skill 실행 이벤트',source:'ros2/plan_executor.py · run<br>ros2/behavior_manager.py · write',
  note:'한 단계의 시작과 종료를 나타내는 SQLite 저널 이벤트입니다. 성공하면 다음 단계가 새로 시작됩니다. 별도로 실행되는 FSM은 없습니다.',
  start:[52,290,'M60 290H120'],
  nodes:{skill_started:[220,290],skill_succeeded:[731,80],skill_failed:[731,220],skill_preempted:[731,360],skill_interrupted:[731,500]},
  edges:[
   ['skill_started','skill_succeeded','단계 실행 성공','M220 266V80H631',483,80],
   ['skill_started','skill_failed','실행 오류 · 기한 초과','M286 266V220H631',483,220],
   ['skill_started','skill_preempted','목표 종료 후 계획 교체','M286 314V360H631',483,360],
   ['skill_started','skill_interrupted','정지 · 재시작으로 중단','M220 314V500H631',483,500]
  ]},
 Worker:{
  title:'Planner Worker 상태',source:'ros2/planner_worker.py · _exchange / _phase / status',
  note:'시뮬레이터가 관측하는 Worker 상태입니다. 취소된 요청의 응답을 폐기한 뒤 ready로 돌아갑니다. failed 이후에는 다음 요청에서 재시작할 수 있습니다.',
  start:[36,68,'M44 68H62'],
  nodes:{idle:[135,68],starting:[454,68],warming_up:[454,230],ready:[454,425],planning:[801,425],draining:[801,230],failed:[135,425]},
  edges:[
   ['idle','starting','첫 요청','M208 68H381',297,68],
   ['starting','warming_up','초기화 요청 전송','M506 92V206',528,128],
   ['starting','failed','시작 실패','M399 92V130H99V401',250,130],
   ['warming_up','ready','워밍업 완료','M418 254V401',401,310],
   ['ready','warming_up','새 팔 · 형상 초기화','M497 401V254',481,354],
   ['ready','starting','장면 변경','M389 401V377H356V169H444V92',400,169],
   ['warming_up','draining','초기화 중 취소','M527 230H728',628,230],
   ['warming_up','failed','초기화 오류 · 기한 초과','M381 230H185V401',272,230],
   ['failed','starting','다음 요청에서 재시작','M62 425H21V24H454V44',299,24],
   ['ready','failed','프로세스 종료','M381 425H208',295,425],
   ['ready','planning','목표 전송','M527 413H728',625,413],
   ['planning','ready','계산 응답 수신','M728 438H527',625,438],
   ['planning','draining','계산 중 취소','M801 401V254',801,329],
   ['draining','ready','이전 응답 폐기','M747 254V297H602V385H515V401',674,297],
   ['planning','failed','통신 · CUDA 오류 · 기한 초과','M801 449V497H175V449',486,497],
   ['draining','failed','종료 · 기한 초과','M874 230H925V562H108V449',486,562]
  ]}
}
function color(k){k=k.replace(/^skill_/,'');return ['failed','faulted','interrupted'].includes(k)?red:['ready','succeeded','running'].includes(k)?green:['preempting','draining','recovering'].includes(k)?amber:blue}
function stateDiagram(model,selected){
 const {title,nodes,edges,start,source,note}=diagrams[model]
 const incoming=edges.filter(e=>e[1]===selected),outgoing=edges.filter(e=>e[0]===selected)
 const half=model==='Skill'?100:73
 const tools=Object.keys(diagrams).map(k=>'<button data-model="'+k+'" aria-pressed="'+(model===k)+'">'+k+'</button>').join('')+
  '<button id="allStates" '+(selected?'':'disabled')+'>전체 보기</button><small>● 시작　◎ 종료　·　전이 '+edges.length+'개</small>'
 let s='<circle cx="'+start[0]+'" cy="'+start[1]+'" r="8" fill="#203655"/>'+line(start[2])
 let labels=''
 for(const [from,to,event,d,x,y] of edges){
  const related=from===selected||to===selected
  const c=selected?(related?(from===selected?blue:purple):'#a9b6c8'):navy
  s+='<g data-from="'+from+'" data-to="'+to+'">'+line(d,c,false,related?2.8:1.8)+'</g>'
  labels+='<text x="'+x+'" y="'+(y+5)+'" text-anchor="middle" fill="'+c+'" style="fill:'+c+';font-size:14px;font-weight:'+(related?700:500)+';paint-order:stroke;stroke:white;stroke-width:7;stroke-linejoin:round">'+event+'</text>'
 }
 s+=labels
 for(const [id,[x,y]] of Object.entries(nodes)){
  const on=selected===id,c=color(id),terminal=!edges.some(e=>e[0]===id)
  const mark=terminal?'<circle cx="'+(x+half-14)+'" cy="'+y+'" r="8" fill="none" stroke="'+(on?'white':c)+'" stroke-width="1.5"/><circle cx="'+(x+half-14)+'" cy="'+y+'" r="4.5" fill="'+(on?'white':c)+'"/>':''
  s+=clickable(id,box(x-half,y-24,half*2,48,on?c:'white',c,13,on?2.5:1.6)+text(x-(terminal?8:0),y+6,id,16,on?'white':c,700)+mark)
 }
 const list=(links,index)=>links.map(e=>'<div style="margin:6px 0;font-size:13px"><b>'+e[index]+'</b> · '+e[2]+'</div>').join('')
 const details=selected?'<b style="color:'+purple+'">들어오는 전이</b>'+(list(incoming,0)||'<br>시작점')+'<br><b style="color:'+blue+'">나가는 전이</b>'+(list(outgoing,1)||'<br>종료 · 추가 전이 없음'):'상태를 선택하면 들어오는 전이는 보라색, 나가는 전이는 파란색으로 강조됩니다.'
 const tag=model==='Skill'?'JOURNAL · SKILL':model==='Plan'?'STATE MACHINE · PLAN':'RUNTIME · '+model.toUpperCase()
 return {tag,title:selected||title,details,source,note,tools,body:s}
}
