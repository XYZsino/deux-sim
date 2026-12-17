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
   ['pending','running','일반 등록 · 첫 틱','M223 238H407',315,238],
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
  note:'Heartbeat가 계획과 장애 정보에서 계산하는 주요 상태 변화입니다. 별도 FSM이 아닙니다. revision 계획이 실패하면 recovering입니다. 정지 명령만으로 실패한 계획이 바뀌지는 않습니다. 점검을 통과한 새 revision 또는 Reset으로 복구합니다. 미완료 계획이 있는 재시작은 faulted로 시작합니다.',
  start:[20,270,'M28 270H67'],
  nodes:{idle:[140,270],pending:[465,100],running:[465,270],preempting:[803,270],recovering:[465,455],faulted:[803,455]},
  edges:[
   ['idle','pending','새 revision','M110 246V80H392',235,80],
   ['pending','idle','계획 정지','M392 116H159V246',267,116],
   ['idle','running','일반 계획 · GUI Run','M213 258H392',300,258],
   ['running','idle','완료 · 정지 · 일반 실패','M392 283H213',292,283],
   ['pending','running','첫 실행 틱','M435 124V246',421,170],
   ['running','pending','목표 없이 교체','M499 246V124',523,209],
   ['running','preempting','교체 · 정지 요청','M538 285H730',635,302],
   ['preempting','pending','교체 계획 등록','M778 246V100H538',665,100],
   ['preempting','running','일반 계획 인계','M730 253H538',636,238],
   ['preempting','idle','정지 완료','M757 294V373H187V294',283,373],
   ['running','recovering','revision 실행 실패','M465 294V431',465,333],
   ['recovering','pending','접촉 확인 후 재요청','M397 431V406H373V143H415V124',288,406],
   ['recovering','idle','Reset · 재진열','M392 455H143V294',257,455],
   ['idle','faulted','프로세스 변경 · 저널 장애','M89 294V556H844V479',392,556],
   ['pending','faulted','저널 장애','M465 76V34H932V455H876',697,34],
   ['running','faulted','세션 변경 · 저널 장애','M527 294V414H757V431',631,414],
   ['preempting','faulted','종료 미확인 3초','M808 294V431',809,344],
   ['recovering','faulted','복구 검사 실패','M538 455H730',633,455],
   ['faulted','idle','점검 후 새 에피소드','M763 479V510H115V294',391,510]
  ]},
 Skill:{
  title:'Skill 실행 이벤트',source:'ros2/plan_executor.py · run<br>ros2/behavior_manager.py · write',
  note:'상위 단계의 SQLite 이벤트입니다. 복합 단계는 skill_expanded로 펼치고 하위 단계에는 skill_child_* 이벤트를 같은 방식으로 기록합니다. 성공하면 다음 단계가 새로 시작됩니다. 별도로 실행되는 FSM은 없습니다.',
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
  note:'첫 요청에서 생성되는 Worker의 주요 상태입니다. 요청이 없어도 생성 후에는 tool_status를 거쳐 관측할 수 있습니다. 취소된 요청의 응답을 폐기한 뒤 ready로 돌아갑니다. failed 이후에는 다음 요청에서 재시작할 수 있습니다.',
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

const nodes={
 intake:['요청 접수','sync_skill_list · GUI 단계 목록','ManagerNode.sync가 submit_plan과 sync_skill_list로 계획과 정지 요청을 받습니다. Task Manager Simulator는 브리지에서 sync_skill_list를 호출합니다. 기존 Run 요청은 tool_status에서 읽고 에피소드, revision, 세션, 2초 이내의 요청인지 확인한 뒤 같은 계획 처리 경로로 넘깁니다.','ros2/manager_node.py · sync / tick<br>ros2/plan_executor.py · submit_gui_steps'],
 validation:['계획 검증','Revision · 중복 · 전체 Skill','오래된 revision과 충돌하는 계획 ID를 거절합니다. 같은 에피소드의 동일 요청은 중복 실행하지 않습니다. 이미 지난 revision은 재전송해도 거절합니다. 전체 단계를 바인딩하고 제어권과 피드백을 확인한 후 등록합니다.','ros2/plan_executor.py · _submit<br>ros2/deux_execution.py · prepare'],
 session:['세션 감시와 복구','세션 · 제어권 · 피드백','대기 중이거나 작업 실패 후 같은 프로세스에서 Reset 또는 재진열하면 미확인 목표, 대기 계획, 장애가 없는지와 제어 상태를 확인하고 새 에피소드를 엽니다. 실행 도중 세션 변경이나 취소 확인 실패는 faulted로 차단합니다. 재시작할 때 미완료 계획을 자동 실행하지 않습니다.','ros2/manager_node.py · tick<br>ros2/deux_execution.py · reset_after_inspection'],
 owner:['BehaviorManager','Plan FSM · 현재 계획 · 대기 계획','한 스레드가 에피소드, revision, 현재 계획과 대기 계획을 관리합니다. 활성 목표가 있는 revision 교체는 취소 후 종료를 확인합니다. replaces_plan_id를 쓰는 일반 계획 교체는 체크포인트 또는 단계 종료를 기다립니다. 대기 계획은 최대 하나입니다.','ros2/behavior_manager.py · BehaviorManager<br>ros2/plan_executor.py · register / run / complete_cancel'],
 tick:['DeuxExecution.tick','실행 진행 · 취소 확인','20 ms 타이머가 활성 Generator를 진행합니다. 새 revision, 정지 또는 단계 기한 만료 시 활성 목표의 취소를 요청하고 틱마다 종료를 확인합니다. 3초 기한에 도달하면 다음 목표를 차단합니다.','ros2/deux_execution.py · tick<br>ros2/manager_node.py · RosSkills.stop'],
 client:['RosSkills','ROS 2 Action Client × 2','팔 전용 move_joints와 execute_trajectory는 FollowJointTrajectory로 보냅니다. 리프트가 포함된 이동과 다른 시뮬레이터 단계는 RunSimSkill을 사용합니다. 두 클라이언트가 한 개의 활성 요청을 공유합니다. 목표 UUID로 피드백을 구분하고 최종 상태와 오류 코드를 확인합니다.','ros2/manager_node.py · dispatch / feedback / poll'],
 output:['상태 발행과 조회','Heartbeat · get_plan','100 ms마다 behavior_status를 발행하고 계획이 바뀌면 plan_status도 갱신합니다. get_plan은 episode ID와 plan ID로 계획 상태를 조회합니다. Heartbeat에는 현재 목표의 UUID와 피드백 상태가 포함됩니다.','ros2/manager_node.py · publish / lookup<br>ros2/behavior_manager.py · heartbeat / result'],
 task:['Task Manager','sync_skill_list · get_plan','외부 클라이언트가 episode, plan ID, revision, Skill 목록을 독립 Manager에 제출합니다. get_plan으로 취소와 실행의 최종 결과를 확인합니다.','ros2/manager_node.py · sync / lookup'],
 plan:['Plan FSM','Revision · Recovery','전체 목록을 검증하고 교체와 정지를 직렬화합니다. 활성 목표가 있으면 기존 계획은 preempting, 새 계획은 pending으로 함께 기록합니다. 시작 전 교체된 대기 계획은 superseded로 종료됩니다.','ros2/plan_executor.py · _submit / complete_cancel'],
 runtime:['Common Skill Runtime','시작 · 기한 · 취소 · 결과','Manager가 deliver_order와 grasp를 분해하고 하위 단계마다 목표 하나를 실행합니다. DeuxExecution.tick이 20 ms마다 진행하며 RosSkills가 두 ROS 2 액션 중 하나로 목표를 보냅니다. 종료를 3초 안에 확인하지 못하면 다음 목표를 차단합니다.','ros2/deux_execution.py · tick<br>ros2/manager_node.py · RosSkills<br>ros2/skill_runtime.py · execute_step<br>ros2/composites.py · delivery_steps'],
 db:['SQLite Journal','계획 · 단계별 이벤트','Manager가 단일 스레드에서 스냅샷과 이벤트를 함께 커밋합니다. 미완료 계획은 재시작 시 interrupted로 기록하며 자동 재생하지 않습니다.','ros2/behavior_manager.py · save'],
 dash:['관제 웹','상태 구독 · 이력 조회','behavior_status를 구독하고 plans.sqlite3에서 실행 이력을 읽습니다. 같은 에피소드에서 2초 넘게 벌어진 수신 간격은 dashboard.sqlite3에 별도로 기록합니다.','ros2/dashboard.py · Monitor / read_history'],
 status:['상태 · 계획 요청','tool_status · sync_skill_list','GUI Run 요청과 세션, 손 접촉, Worker 상태는 tool_status로 전달합니다. GUI의 revision 제출과 정지는 브리지가 sync_skill_list로 요청합니다. Manager는 관절과 도구 상태가 1초 이내인지 확인합니다.','ros2/node.py · publish_sample<br>ros2/manager_node.py · status'],
 action:['Action Server × 2','실행 슬롯 1개','FollowJointTrajectory는 팔 관절 이동과 궤적에 사용합니다. 시뮬레이터 전용 RunSimSkill은 리프트 포함 이동, 손목, 그리퍼, 내비게이션, cuRobo, GR00T, 카페 도구 20종과 GUI 루틴을 담당합니다.','ros2/arm_action.py · ArmAction<br>ros2/manager_node.py · start_skill'],
 guard:['목표 소유권 검사','UUID · 세션 · Heartbeat','Manager의 behavior_status에서 세션과 목표 UUID를 확인합니다. 1초 넘게 신호가 끊기면 목표를 중단합니다. 시뮬레이터도 브리지 갱신이 2초 넘게 끊기면 중단합니다.','ros2/arm_action.py · command<br>ros2/deux_sim_io.py · _skill / _follow'],
 gui:['Web GUI','Run · 재진열 · Reset','Run 버튼은 일반 계획을 제출합니다. Task Manager Simulator는 새 revision을 제출하며 전송 전 실행보다 정지를 우선합니다. GUI와 ROS는 모두 상위 작업을 제출합니다. Manager가 트레이 상태를 조회해 부족한 품목당 7단계와 최종 검증을 구성합니다.','ros2/task_panel.py · TaskPanel<br>ros2/node.py · submit_revision<br>scene.py · play_gui<br>delivery.py · delivery_session<br>ros2/deux_sim_io.py · submit_gui'],
 control:['Generator Runtime','관절 제어 · 물리 시뮬레이션','메인 스레드가 목표 하나를 진행하고 측정 결과를 반환합니다. 복합 작업의 하위 단계 사이에는 물리 진행과 그리퍼 패널 갱신을 보류합니다.','ros2/deux_sim_io.py · Adapter<br>robosimstudio_real2sim_agent/page.py'],
 watch:['Planner Watchdog','백그라운드 스레드 1개','별도 스레드가 Pipe 통신과 기한을 감시합니다. 취소된 계산의 응답은 폐기하고 다음 계산과 섞이지 않게 합니다.','ros2/planner_worker.py · _exchange'],
 gpu:['cuRobo Worker','Warm-up · IK · 경로 계산','첫 요청 시 별도 프로세스를 시작합니다. 시뮬레이터가 초기화 완료 후 장면을 다시 읽어 계산을 요청합니다. 시뮬레이터가 반환된 궤적을 검증하고 적용합니다.','ros2/planner_worker.py<br>ros2/curobo_planner.py'],
 vla:['VLA Server','GR00T 추론','외부 서버와 실행별 ZeroMQ 소켓으로 통신합니다. 대기 중에는 시뮬레이터에 제어를 돌려주며 취소 시 소켓을 닫아 늦은 응답을 폐기합니다.','run_gr00t.py · live_request / live_pick']
}
function block(id,x,y,w,c,selected,tech){
  const [name,sub]=nodes[id],on=selected===id
  if(tech)return clickable(id,box(x,y-10,w,82,on?c:'white',c,9,on?2:1.2)+text(x+w/2,y+11,tech,12,on?'white':c,600)+text(x+w/2,y+34,name,16,on?'white':c,700)+text(x+w/2,y+56,sub,13,on?'white':navy))
  return clickable(id,box(x,y,w,62,on?c:'white',c,9,on?2:1.2)+text(x+w/2,y+25,name,16,on?'white':c,700)+text(x+w/2,y+46,sub,13,on?'white':navy))
 }
function systemDiagram(selected){
 let s=''
 function group(x,w,title,sub,c,bg){
  s+=box(x,95,w,338,bg,c+'55',14)+text(x+18,123,title,18,c,700,'start')+text(x+18,145,sub,13,navy,500,'start')
 }
 group(16,294,'01   Behavior Manager','실행 틱 20 ms · 상태 발행 100 ms',blue,'#eef4ff')
 group(362,236,'02   ROS 2 Bridge','ROS 콜백 풀 · 5개 스레드',green,'#e9f8f5')
 group(650,294,'03   Simulator','물리 메인 스레드 · 계획 시 감시 1개',purple,'#f5f0ff')
 s+=block('task',36,14,254,navy,selected)
 s+=line('M163 76V95',blue)
 for(const [ids,x,w,c] of [[['plan','runtime','db'],36,254,blue],[['status','action','guard'],378,204,green],[['gui','control','watch'],670,254,purple]]){
  ids.forEach((id,i)=>s+=block(id,x,163+i*95,w,c,selected))
 }
 s+=line('M163 225V258',blue)+line('M163 320V353',blue)+line('M480 353V320',green)
 s+=line('M670 194H582',purple)+line('M378 194H290',green)
 s+=line('M290 289H378',blue,true)+line('M582 289H670',green,true)
 s+=text(334,280,'ROS 2',12,blue,700)+text(626,280,'ctl.sock',12,green,700)
 s+=line('M797 320V353',purple,true)+line('M797 415V490',purple,true)
 s+=line('M36 194H8V521H36',blue)+text(26,455,'상태',12,blue,600,'start')
 s+=line('M290 308H331V384H378',green)+text(333,405,'UUID',12,green,600)
 s+=line('M163 415V490',blue)+line('M670 307H626V459H480V490',purple,true)
 s+=text(178,464,'이력 조회',13,blue,600,'start')+text(550,451,'ZeroMQ',13,purple,600)+text(813,464,'Pipe',13,purple,600,'start')
 s+=block('dash',36,490,254,navy,selected)+block('vla',378,490,204,purple,selected)+block('gpu',670,490,254,purple,selected)
 s+=text(163,576,'독립 관제 프로세스',13,navy,600)+text(480,576,'외부 추론 서버',13,navy,600)+text(797,576,'별도 GPU 프로세스',13,navy,600)
 s+=text(378,36,'←  Run · 상태 · revision 요청',14,green,700,'start')+text(378,63,'↔  목표 · 취소 · 결과 · 상태 발행',14,blue,700,'start')
 s+=text(670,36,'FollowJointTrajectory',15,blue,600,'start')+text(670,63,'RunSimSkill',15,blue,600,'start')
 return s
}

const architectureHashes=['#system','#manager','#activity','#states','#sequence','#timing']
function createArchitecture(){
 $('views').innerHTML=`<button><small>01</small>시스템 구조</button><button><small>02</small>Manager 내부</button><button><small>03</small>실행 로직</button><button><small>04</small>상태 전이</button><button><small>05</small>실행 순서</button><button><small>06</small>동시성</button>`
 $('canvas').innerHTML=`<div id="tools" class="controls"></div><div id="drawing"></div><div id="bar"><span id="key">현재 구현 · 블록 선택으로 코드 확인</span><button id="out" aria-label="축소">−</button><button id="fit" aria-label="기본 배율로 복원">100%</button><button id="in" aria-label="확대">+</button><button id="save">SVG 저장</button></div><div id="caption"></div>`
 let tab=-1,selected='runtime',model='Plan',scenario=0,step=0,timer
 let scale=1,live,statusLabel='실시간'
 function zoom(value){
  scale=Math.min(2.5,Math.max(.5,value))
  const svg=$('drawing').firstElementChild
  svg.style.width=scale*100+'%'
  svg.style.minWidth=780*scale+'px'
  $('fit').textContent=Math.round(scale*100)+'%'
 }
 $('in').onclick=()=>zoom(scale+.25)
 $('out').onclick=()=>zoom(scale-.25)
 $('fit').onclick=()=>zoom(1)
 $('save').onclick=()=>saveSvg($('drawing').firstElementChild,'deux-'+architectureHashes[tab].slice(1)+(views[tab]===lifecycle?'-'+model:''))
 function highlight(){
  const map=$('drawing')
  map.querySelectorAll('.liveMark').forEach(el=>el.remove())
  const active=new Set()
  if(tab===0||tab===1){
   if(['pending','running','preempting'].includes(live?.plan?.state))active.add(tab?'owner':'plan')
   if(live?.runtime?.request_id){active.add('runtime');if(tab)active.add('client')}
   if(!tab&&['warming_up','planning','draining'].includes(live?.runtime?.planner_state))active.add('gpu')
   $('key').textContent=active.size?'● '+statusLabel+' · 활성 구성 요소':''
  }else if(views[tab]===lifecycle){
   const position={Manager:live?.manager_state,Plan:live?.plan?.state,Worker:live?.runtime?.planner_state,Skill:live?.skill}[model]
   if(Object.hasOwn(diagrams[model].nodes,position))active.add(position)
   const estimated=model==='Manager'&&statusLabel!=='실시간'
   $('key').textContent=active.size?'● '+statusLabel+(estimated?' 추정':'')+' · '+position:
    !live?'실시간 상태 수신 대기':model==='Worker'&&statusLabel!=='실시간'?'Worker 상태는 이력에 저장되지 않습니다.':'해당 시점의 상태 정보가 없습니다.'
  }else{
   $('key').textContent='구현 기반 예시 · 제어 명령 없음'
   return
  }
  for(const g of map.querySelectorAll('g[data-id]')){
   if(!active.has(g.dataset.id))continue
   const b=g.getBBox()
   g.insertAdjacentHTML('beforeend','<circle class="liveMark" cx="'+(b.x+b.width-4)+'" cy="'+(b.y+4)+'" r="6" fill="#069b72" stroke="white" stroke-width="2"/>')
  }
 }
 function draw(body,h=556){
  $('drawing').innerHTML=svgMarkup(body,h)
  zoom(scale);highlight()
 }
 function info(tag,title,desc,source){
  $('info').innerHTML='<div class="tag">'+tag+'</div><h2>'+title+'</h2><div class="detail">'+desc+'</div><h3>관련 코드</h3><code>'+source+'</code>'
 }
 function architecture(){
  $('tools').innerHTML='<b>독립 실행 모드</b><small>블록을 선택하면 책임과 구현 파일을 확인할 수 있습니다.</small>'
  draw(systemDiagram(selected),596)
  const [name,sub,desc,file]=nodes[selected]
  info('COMPONENT',name,desc,file)
  $('caption').textContent='Manager가 계획을 소유하고 시뮬레이터가 한 단계씩 수행합니다. 관제 웹은 Manager의 behavior_status도 구독합니다. 직접 제어 서비스는 이 그림에서 제외했습니다.'
 }
 function managerView(){
  $('tools').innerHTML='<b>C4 · 컴포넌트 구조</b><small>각 블록을 선택하면 호출 경로를 확인할 수 있습니다.</small>'
  const tech={intake:'ManagerNode.sync / tick',session:'ManagerNode.tick',output:'ManagerNode.publish / lookup',validation:'plan_executor._submit',owner:'behavior_manager.py',db:'SQLite · plans.sqlite3',tick:'deux_execution.py',runtime:'skill_runtime.execute_step',client:'rclpy · ActionClient'}
  let s=box(15,16,930,528,'#f8fafc','#839bb9',16).replace('<rect','<rect stroke-dasharray="6 4"')
  s+=text(39,51,'Behavior Manager  ·  Python / rclpy',19,navy,700,'start')+text(921,49,'실행 스레드 1개   /   계획 저널 작성자 1개',14,navy,600,'end')
  for(const [x,c,bg,title,ids] of [
   [32,navy,'#edf1f7','01   ROS 2 입출력',['intake','session','output']],
   [356,blue,'#eaf2ff','02   계획과 상태',['validation','owner','db']],
   [680,green,'#e6f6f2','03   Skill 실행',['tick','runtime','client']]
  ]){
   s+=box(x,75,248,448,bg,c+'35',12)+text(x+16,105,title,16,c,700,'start')
   ids.forEach((id,i)=>s+=block(id,x+10,126+i*150,228,c,selected,tech[id]))
  }
  function edge(path,x,y,label,c,both=false){
   s+=line(path,c,both)+text(x,y,label,13,c,600)
  }
  edge('M270 157H366',318,145,'제출',navy)
  s+=line('M480 198V266',blue)
  edge('M270 307H366',318,295,'복구',navy)
  edge('M594 319H690',642,310,'단계',green,true)
  s+=line('M804 198V266',green)
  s+=line('M804 348V416',green,true)
  s+=line('M480 348V416',blue)
  edge('M366 457H270',318,445,'조회',navy)
  edge('M366 324H318V385H156V416',225,375,'계획 상태',navy)
  s+=line('M594 282H642V157H690',blue)+text(652,222,'등록',13,blue,600,'start')
  for(const [x,y,label,c] of [[480,232,'검증 통과',blue],[480,382,'상태 · 이벤트',blue],[804,232,'20 ms 주기',green],[804,382,'목표 · 결과',green]]){
   s+=box(x-53,y-14,106,28,'white',c+'45',14)+text(x,y+5,label,13,c,600)
  }
  draw(s,560)
  const [name,,desc,file]=nodes[selected]
  info('C4 · COMPONENT',name,desc,file)
  $('caption').textContent='점선은 독립 Manager의 프로세스 경계입니다. 화살표는 호출과 데이터 흐름을 나타냅니다. SQLite 블록은 저널을 기록하고 조회하는 코드입니다.'
 }
 const examples=['정상 실행','Revision 교체','정지','종료 확인 실패']
 let example=1
 function chooseExample(){
  $('tools').innerHTML=examples.map((name,i)=>'<button data-example="'+i+'" aria-pressed="'+(i===example)+'">'+name+'</button>').join('')+'<small>실행 예시</small>'
 }
 function explain(){
  const [name,,desc,file]=nodes[selected]
  info('IMPLEMENTATION',name,desc,file)
 }
 function activity(){
  chooseExample()
  const cancel=example!==0,stop=example===2,fault=example===3
  const lanes=['요청 · 응답','계획 관리','Skill Runtime','ROS 2 액션']
  let s=''
  lanes.forEach((name,i)=>{
   const x=10+i*236,c=[navy,blue,green,purple][i]
   s+=box(x,12,230,609,c+'09',c+'30')+text(x+115,42,name,16,c,700)
  })
  function item(id,x,y,label,c,decision=false){
   const on=id===selected,bg=on?c:'white'
   const shape=decision?'<path d="M'+x+' '+(y-33)+'l106 33 -106 33 -106 -33Z" fill="'+bg+'" stroke="'+c+'" stroke-width="1.5"/>':box(x-94,y-21,188,42,bg,c,9,1.4)
   s+=clickable(id,shape+text(x,y+5,label,14,on?'white':c,600))
  }
  function arrow(path,label,x,y,c=navy){
   s+=line(path,c)
   if(label)s+=text(x,y,label,13,c,600)
  }
  item('intake',125,90,stop?'clear_and_stop':'계획 B 제출',navy)
  arrow('M219 90H255')
  item('validation',361,90,'유효한가?',blue,true)
  arrow('M284 99H248V172H219','아니요',189,140,red)
  item('validation',125,172,'거절 · 기존 계획 유지',red)
  arrow('M361 123V151','예',380,141,blue)
  item('db',361,172,cancel?(stop?'A 선점 중 · 정지 대기':'A preempting · B 대기'):'B pending 저장',blue)
  arrow('M267 182H250V244H219')
  item('intake',125,244,'접수 응답',navy)
  arrow('M455 172H491')
  item('tick',597,172,'활성 목표?',green,true)
  if(cancel){
   arrow('M703 172H739','있음',721,159,green)
   item('client',833,172,'A 취소 요청',purple)
   arrow('M833 193V237')
   item('client',833,270,'종료 확인?',purple,true)
   arrow('M727 270H691','3초 도달',709,235,red)
   item('session',597,270,'faulted · 실행 차단',red)
   if(!fault){
    arrow('M833 303V351H455','확인됨',733,340,green)
    item('owner',361,351,stop?'A interrupted':'A preempted',blue)
    arrow('M361 372V404')
   }else{
    arrow('M597 291V351H455')
    item('owner',361,351,'교체 계획 시작 금지',red)
    arrow('M361 372V404')
    item('session',361,425,'상태 점검 · 복구',amber)
   }
  }else{
   arrow('M597 205V303H361V404','없음',480,291,green)
  }
  if(!fault && stop){
   item('owner',361,425,'정지 요청 succeeded',green)
   arrow('M267 425H219')
   item('output',125,425,'get_plan 확인',navy)
  }
  if(!fault && !stop){
   item('owner',361,425,'B running',blue)
   arrow('M455 425H503')
   item('runtime',597,425,'다음 Skill 시작',green)
   arrow('M691 425H739')
   item('client',833,425,'목표 전송 · 결과 수신',purple)
   arrow('M833 446V512H703')
   item('runtime',597,512,'단계 성공?',green,true)
   arrow('M597 545V571','아니요',634,563,red)
   item('db',597,592,'B failed',red)
   arrow('M491 512H467','예',479,501,green)
   item('owner',361,512,'남은 단계?',blue,true)
   arrow('M361 545V571','없음',392,562,green)
   item('db',361,592,'B succeeded',green)
   arrow('M412 495V466H550V446','있음',476,455,blue)
  }else{
   s+=text(480,535,fault?'기한이 지난 뒤 결과가 도착해도 B는 시작하지 않습니다.':'정지 명령의 성공은 기존 목표의 종료를 확인한 뒤 기록합니다.',16,navy,600)
  }
  draw(s,634)
  explain()
  $('caption').textContent='선택한 경로를 따라 화살표를 읽으세요. 각 레인은 역할을 나타냅니다. 접수 응답 이후에도 목표 종료를 기다릴 수 있습니다.'
 }
 function timing(){
  chooseExample()
  const events=[
   ['계획 접수','목표 전송','결과 수신','완료 기록'],
   ['B 접수','A 취소 요청','A 종료 확인','B 실행'],
   ['정지 접수','A 취소 요청','A 종료 확인','정지 완료'],
   ['B 접수','A 취소 요청','종료 미확인','3초 기한 도달']
  ][example]
  const normal=example===0,stop=example===2,fault=example===3
  let s=text(26,38,'이벤트 순서',14,navy,700,'start')+line('M182 33H930')
  events.forEach((e,i)=>{
   const x=184+i*188
   s+=text(x+92,72,e,15,blue,700)+'<path d="M'+x+' 86V457" stroke="#bdcbe0" stroke-dasharray="4 5"/>'
  })
  function track(i,id,label,spans){
   const y=108+i*75
   s+=text(24,y+26,label,14,navy,700,'start')
   for(const [start,end,value,c] of spans){
    const x=188+start*188,w=(end-start)*188-8,on=id===selected
    s+=clickable(id,box(x,y,w,43,on?c:c+'12',c,7)+text(x+w/2,y+27,value,14,on?'white':c,600))
   }
  }
  track(0,'owner','Plan A',normal?[[0,4,'활성 계획 없음',navy]]:fault?[[0,3,'preempting',amber],[3,4,'종료 불명',red]]:[[0,2,'preempting',amber],[2,4,stop?'interrupted':'preempted',navy]])
  track(1,'db',stop?'정지 명령':'Plan B',normal?[[0,1,'pending',navy],[1,3,'running',green],[3,4,'succeeded',green]]:fault?[[0,3,'pending',navy],[3,4,'interrupted',red]]:[[0,3,'pending',navy],[3,4,stop?'succeeded':'running',green]])
  track(2,'client','액션 목표',normal?[[1,2,'B 실행',green],[2,4,'목표 없음',navy]]:fault?[[0,1,'A',blue],[1,3,'취소 결과 대기',amber],[3,4,'확인 실패',red]]:[[0,1,'A',blue],[1,2,'취소 결과 대기',amber],[2,3,'목표 없음',navy],[3,4,stop?'목표 없음':'B',stop?navy:green]])
  track(3,'tick','실행 타이머',[[0,4,'20 ms마다 실행 상태와 취소 기한 확인',blue]])
  track(4,'output','Heartbeat',fault?[[0,3,'100 ms 주기 · 상태 발행',purple],[3,4,'faulted 발행',red]]:[[0,4,'100 ms 주기 · 명령 접수 시에도 발행',purple]])
  s+=box(24,486,912,58,'#f0f5fc','#d4e1ef')+text(480,521,[
   '목표 한 개의 결과를 확인한 뒤 계획을 완료합니다.',
   'B가 대기하는 동안 A만 목표를 소유합니다. 두 계획의 동작이 겹치지 않습니다.',
   '정지 접수와 정지 완료는 서로 다른 이벤트입니다.',
   '취소 처리 시작 후 3초 안에 종료를 확인하지 못하면 새 목표를 차단합니다.'
  ][example],15,navy,600)
  draw(s,565)
  explain()
  $('caption').textContent='구현에 따른 논리적 순서입니다. 칸의 길이는 실제 경과 시간을 의미하지 않습니다. 타이머는 같은 스레드에서 처리되므로 주기는 지연될 수 있습니다.'
 }

 function lifecycle(){
  const view=stateDiagram(model,selected)
  $('tools').innerHTML=view.tools
  $('allStates').onclick=()=>{selected='';lifecycle()}
  draw(view.body,594)
  info(view.tag,view.title,view.details,view.source)
  $('caption').textContent=view.note
 }
 const scenes={
  '목표 실행':[[0,1,'sync_skill_list'],[1,2,'pending 기록'],[1,2,'running · 단계 시작'],[1,3,'ROS 2 목표 전송'],[1,3,'Heartbeat · 목표 UUID'],[3,4,'소유권 확인 후 시작'],[4,3,'단계 결과'],[3,1,'종료 결과 확인'],[1,2,'최종 성공 기록']],
  'GUI 배달':[[0,4,'Run deliver_order'],[4,3,'단계 이름 · 세션'],[3,1,'tool_status · GUI 요청'],[1,2,'계획 등록'],[1,3,'delivery/snapshot'],[3,4,'상태 조회'],[4,3,'주문 · 재고 · 트레이'],[3,1,'스냅샷 반환'],[1,2,'하위 목록 기록'],[1,3,'하위 목표'],[3,4,'개별 동작 실행'],[4,3,'측정 결과'],[3,1,'목표 종료'],[1,2,'단계 성공 기록'],[1,3,'다음 단계 요청']],
  'Revision 교체':[[0,1,'Revision B 제출'],[1,2,'A preempting · B pending'],[1,0,'접수 응답'],[1,3,'A 목표 취소'],[3,4,'Generator 종료 요청'],[4,3,'A 실행 종료'],[3,1,'종료 결과 확인'],[1,2,'A preempted'],[1,2,'B 등록 · pending'],[1,2,'다음 틱 · B running'],[1,3,'B 목표 시작']],
  '정지':[[0,1,'clear_and_stop'],[1,2,'정지 요청 저장'],[1,0,'접수 응답'],[1,3,'목표 취소'],[3,4,'실행 중단'],[4,3,'목표 종료'],[3,1,'종료 확인'],[1,2,'기존 계획 interrupted'],[1,2,'정지 명령 succeeded']],
  '종료 확인 실패':[[0,1,'교체 요청'],[1,2,'교체 계획 저장'],[1,3,'기존 목표 취소'],[3,4,'중단 요청'],[1,2,'대기 계획 interrupted'],[1,3,'상태 발행 · faulted']],
  '대기 중 재진열':[[0,4,'선택 수량으로 다시 진열'],[4,3,'같은 PID · 새 장면 세대'],[3,1,'세션 · 관절 · 모드 전달'],[1,2,'저널 다시 열기'],[1,3,'새 에피소드 · idle'],[3,4,'GUI 실행 가능']],
  '실행 중 재진열':[[0,4,'장면 변경'],[4,3,'세션 변경'],[3,1,'새 세션 감지'],[1,3,'faulted · 실행 차단']],
  'Worker 장애':[[1,3,'move_to_pose'],[3,4,'계산 요청'],[4,3,'Worker 장애 보고'],[3,1,'목표 실패'],[1,2,'계획 failed'],[0,1,'새 revision 제출'],[1,3,'상태 확인 후 새 목표'],[3,4,'Worker 재시작 · 초기화']]
 }
 function sequence(){
  const names=Object.keys(scenes),name=names[scenario],rows=scenes[name],x=[88,278,465,662,864]
  $('tools').innerHTML='<select aria-label="시나리오" id="scenario">'+names.map((n,i)=>'<option '+(i===scenario?'selected':'')+'>'+n+'</option>').join('')+'</select><button id="scene-prev">이전</button><button id="scene-play">'+(timer?'일시정지':'재생')+'</button><button id="scene-next">다음</button><small>예시 · '+(step+1)+' / '+rows.length+'</small>'
  $('scenario').onchange=e=>{scenario=e.target.selectedIndex;step=0;pause();sequence()}
  $('scene-prev').disabled=!step;$('scene-next').disabled=step===rows.length-1
  $('scene-prev').onclick=()=>seek(step-1);$('scene-next').onclick=()=>seek(step+1)
  $('scene-play').onclick=()=>{
   if(timer)pause()
   else{if(step===rows.length-1)step=0
    timer=setInterval(()=>{step++;if(step===rows.length-1)pause();sequence()},1400)}
   sequence()
  }
  const actors=[[1,5,6].includes(scenario)?'Web GUI':'Task Manager','Manager','SQLite','ROS 2 Bridge','Simulator']
  const height=88+rows.length*47
  let s=box(6,79+step*47,948,45,'#e6efff','#c6dbfe')
  actors.forEach((a,i)=>{s+=box(x[i]-80,16,160,48,'white',navy)+text(x[i],46,a,15,blue,700)+'<path d="M'+x[i]+' 64V'+(height-8)+'" stroke="#aab9cd" stroke-dasharray="5 4"/>'})
  rows.forEach(([a,b,event],i)=>{
   const y=113+i*47,c=i===step?blue:i<step?green:navy
   s+=clickable(i,box(8,y-32,944,41,'transparent','transparent')+line('M'+x[a]+' '+y+'H'+x[b],c)+text((x[a]+x[b])/2,y-9,event,14,c,600)+text(28,y-5,String(i+1).padStart(2,'0'),13,c,700))
  })
  draw(s,height)
  const [a,b,event]=rows[step]
  info('SCENARIO · '+(step+1),event,actors[a]+' → '+actors[b]+'<br><br>'+name+' 흐름을 단계별로 보여줍니다. 실제 로봇 명령은 전송하지 않습니다.','ros2/manager_node.py<br>ros2/plan_executor.py<br>ros2/arm_action.py')
  $('caption').textContent='독립 모드의 예시입니다. 명령 접수와 기존 목표의 종료 확인은 별개입니다. 액션 종료만으로 물리적 정지를 보장하지 않습니다.'
 }
 function pause(){clearInterval(timer);timer=null}
 function seek(i){pause();step=i;sequence()}
 const views=[architecture,managerView,activity,lifecycle,sequence,timing]
 const buttons=$('views').querySelectorAll('button')
 console.assert(views.length===architectureHashes.length&&views.length===buttons.length,'구조도 메뉴와 연결된 화면 수를 확인하세요.')
 function show(i){
  pause()
  if(tab!==i){scale=1;$('drawing').scrollTo(0,0)}
  tab=i
  selected=i===0?'runtime':i===1?'owner':views[i]===activity?'validation':views[i]===timing?'tick':''
  buttons.forEach((b,j)=>b.setAttribute('aria-pressed',i===j))
  $('intro').textContent=['Task Manager와 GUI가 제출한 계획을 독립 Manager가 관리하고, ROS 2를 통해 시뮬레이터에 실행을 요청합니다.','한 스레드에서 계획을 검증하고 실행을 진행합니다. 각 블록은 같은 프로세스 안에서 수행하는 역할입니다.','요청에서 실행까지 역할별로 읽어 보세요. 마름모에서 조건을 판단하고, 선택한 예시에 따라 경로가 바뀝니다.','Plan, Skill, Manager, Worker를 선택해 상태 변화와 단계별 실행 이벤트를 확인하세요.','시나리오를 선택하고 요청과 응답을 순서대로 살펴보세요.','하나의 실행 슬롯에서 기존 목표와 새 계획의 상태가 언제 달라지는지 비교하세요.'][i]
  views[i]()
 }
 buttons.forEach((b,i)=>b.onclick=()=>{location.hash=architectureHashes[i]})
 $('tools').addEventListener('click',e=>{
  if(e.target.dataset.model){
   model=e.target.dataset.model
   show(views.indexOf(lifecycle))
   $('tools').querySelector('[aria-pressed=true]').focus({preventScroll:true})
  }
  if(e.target.dataset.example){example=Number(e.target.dataset.example);selected=example?'client':'runtime';views[tab]()}
 })
 function selectNode(e){
  const g=e.target.closest('g[data-id]');if(!g)return
  const id=g.dataset.id
  if(views[tab]===sequence)seek(Number(id))
  else{selected=views[tab]===lifecycle&&selected===id?'':id;views[tab]()}
  if(e.type==='keydown')$('drawing').querySelector('g[data-id="'+id+'"]')?.focus()
 }
 $('drawing').onclick=selectNode
 $('drawing').onkeydown=e=>{if(['Enter',' '].includes(e.key)){e.preventDefault();selectNode(e)}}
 return {
  show(hash){
   const i=architectureHashes.indexOf(hash)
   if(i<0){pause();tab=-1}
   else if(tab!==i)show(i)
  },
  update(sample,label='실시간'){
   live=sample
   statusLabel=label
   if(tab>=0)highlight()
  }
 }
}
