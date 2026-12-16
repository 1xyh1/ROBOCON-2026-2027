/* Pure, deterministic competition model. No DOM or network dependencies. */
(function(root){
'use strict';
const TEAMS=['red','blue'], other=t=>t==='red'?'blue':'red', copy=x=>JSON.parse(JSON.stringify(x));
const POS={redStart:[450,10300],blueStart:[10550,10300],redStore:[950,500],blueStore:[10050,500],tops:[5500,9750],stone:[5500,1250],redTransfer:[2000,6800],blueTransfer:[9000,6800],redGate:[3100,6800],blueGate:[7900,6800],redRetry:[3650,2850],blueRetry:[7350,2850],redL2:[4300,5500],blueL2:[6700,5500]};
const SITES=[['R1',2750,2750,1,'red'],['R2',2750,8250,1,'red'],['B1',8250,2750,1,'blue'],['B2',8250,8250,1,'blue'],['C1',5500,2750,1,null],['C2',5500,8250,1,null],['H1',4250,4250,2,null],['H2',6750,4250,2,null],['H3',4250,6750,2,null],['H4',6750,6750,2,null]].map(([id,x,y,level,owner])=>({id,x,y,level,owner,base:null,mid:null,cap:null}));
const DEFAULTS={speedTR:1100,speedBR:800,trCapacity:3,brCapacity:2,pick:3,handoff:3,place:5,flip:7,climb:5,stonePick:4,stonePlace:6,success:0.95,stoneSuccess:0.9,retry:8,risk:0.3,canL2:true,canFlip:true,canStone:true};
function make(){const s={version:1,time:0,seed:2701,towers:copy(SITES),tops:12,stoneWinner:null,teams:{},robots:{},log:[],params:{red:copy(DEFAULTS),blue:copy(DEFAULTS)},policy:{red:'balanced',blue:'balanced'}};for(const t of TEAMS){s.teams[t]={stock:20,inventory:{block:0,cap:0},delivered:0,unlocked:false};for(const role of ['TR','BR'])s.robots[t+role]={team:t,role,pos:POS[t+'Start'].slice(),job:null,disabled:false,enteredL1:false,held:{block:0,cap:0},stone:false};}return s;}
function rng(s){s.seed=(Math.imul(s.seed,1664525)+1013904223)>>>0;return s.seed/4294967296;}
function log(s,text){s.log.unshift({time:s.time,text});s.log=s.log.slice(0,150);}
function full(t){return !!(t.base&&t.mid&&(t.cap==='red'||t.cap==='blue'));}
function latch(s){for(const t of TEAMS){const a=s.towers.filter(x=>full(x)&&x.cap===t);if(a.length>=2&&a.some(x=>!x.owner)&&!s.teams[t].unlocked){s.teams[t].unlocked=true;log(s,(t==='red'?'红':'蓝')+'方满足保护法则，永久解锁五色石');}}}
function score(s){const out={red:{total:0,transport:0,build:0,stone:0,caps:0,l1:0,l2:0},blue:{total:0,transport:0,build:0,stone:0,caps:0,l1:0,l2:0}};for(const t of TEAMS)out[t].transport=s.teams[t].delivered*5;for(const a of s.towers){const k=a.level===2?2:1;for(const [key,v] of [['base',10],['mid',20],['cap',40]]){if((key==='mid'&&!a.base)||(key==='cap'&&(!a.base||!a.mid)))continue;const t=a[key];if(!TEAMS.includes(t))continue;out[t].build+=v*k;out[t][a.level===2?'l2':'l1']++;if(key==='cap')out[t].caps++;}}if(s.stoneWinner)out[s.stoneWinner].stone=250;for(const t of TEAMS)out[t].total=out[t].transport+out[t].build+out[t].stone;return out;}
function result(s){const sc=score(s);for(const k of ['total','stone','caps','l2','l1']){if(sc.red[k]!==sc.blue[k])return {winner:sc.red[k]>sc.blue[k]?'red':'blue',reason:({total:'总分',stone:'五色石',caps:'同色塔顶数量',l2:'L2 有效方块数',l1:'L1 有效方块数'})[k]};}return {winner:null,reason:'需裁判评估技术与体育精神'};}
function dist(a,b){return Math.hypot(a[0]-b[0],a[1]-b[1]);}
function route(s,r,a){const t=r.team,transfer=POS[t+'Transfer'],p=s.params[t],points=[r.pos.slice()];if(r.role==='TR'){// Ground-side corridor avoids the entire raised platform.
 const dest=a.kind==='supplyBlock'?POS[t+'Store']:a.kind==='supplyCap'?POS.tops:POS.stone;
 const side=t==='red'?1500:9500;if(!a.fromHeld)points.push([side,r.pos[1]],[side,dest[1]],dest.slice(),[side,dest[1]]);points.push([side,6800],transfer.slice());
 }else if(a.kind==='build'||a.kind==='placeStone'){
 if(!r.enteredL1)points.push(transfer.slice(),POS[t+'Gate'].slice());
 if(a.kind==='build'&&!a.fromHeld||a.kind==='placeStone'&&!r.stone)points.push(POS[t+'Gate'].slice(),transfer.slice(),POS[t+'Gate'].slice());
 if(a.kind==='placeStone')points.push(POS[t+'L2'].slice(),[5500,5500]);
 else {const z=s.towers.find(x=>x.id===a.target);if(z.level===2)points.push(POS[t+'L2'].slice());points.push([z.x,z.y]);}
 }else if(a.kind==='flip'){if(!r.enteredL1)points.push(transfer.slice(),POS[t+'Gate'].slice());const z=s.towers.find(x=>x.id===a.target);if(z.level===2)points.push(POS[t+'L2'].slice());points.push([z.x,z.y]);}
 return points;
}
function timing(s,r,a){const p=s.params[r.team],pts=route(s,r,a);let travel=0;for(let i=1;i<pts.length;i++)travel+=dist(pts[i-1],pts[i])/(r.role==='TR'?p.speedTR:p.speedBR);let work=p.place,climb=r.role==='BR'&&!r.enteredL1?p.climb:0;if(a.kind.startsWith('supply'))work=(a.fromHeld?0:p.pick*(a.count||1))+p.handoff;else if(a.kind==='build'){work=p.place+(a.fromHeld?0:p.pick);const z=s.towers.find(x=>x.id===a.target);if(z.level===2)climb+=p.climb;}else if(a.kind==='flip')work=p.flip;else if(a.kind==='placeStone')work=p.stonePlace+p.climb;else if(a.kind==='getStone'){work=(r.stone?0:p.stonePick)+p.handoff;const br=s.robots[r.team+'BR'];travel=Math.max(travel,dist(br.pos,POS[r.team+'Transfer'])/p.speedBR+(br.enteredL1?0:p.climb));}return Math.max(1,Math.ceil(travel+work+climb));}
function candidates(s,id){const r=s.robots[id],t=r.team,p=s.params[t],ts=s.teams[t];if(r.disabled||r.job||s.time>=180)return [];const list=[];const add=a=>{a.seconds=timing(s,r,a);a.prob=a.kind.includes('Stone')?p.stoneSuccess:p.success;list.push(a);};
 if(r.role==='TR'){
  if(!r.stone&&!r.held.cap&&(r.held.block||ts.stock>0&&ts.inventory.block<6)){const count=r.held.block||Math.min(p.trCapacity,ts.stock);add({kind:'supplyBlock',count,fromHeld:r.held.block>0,label:'搬运 '+count+' 块塔基/中段',gain:5*count,reason:'补充传递区材料，让 BR 持续建塔'});}
  if(!r.stone&&!r.held.block&&(r.held.cap||s.tops>0&&ts.inventory.cap<3)){const count=r.held.cap||Math.min(p.trCapacity,s.tops);add({kind:'supplyCap',count,fromHeld:r.held.cap>0,label:'搬运 '+count+' 个塔顶',gain:5*count,reason:'争取公共塔顶并补充封顶材料'});}
  const br=s.robots[t+'BR'];if(ts.unlocked&&!s.stoneWinner&&p.canStone&&p.canL2&&!br.stone&&!br.disabled&&!br.job&&!r.held.block&&!r.held.cap&&!br.held.block&&!br.held.cap){add({kind:'getStone',fromHeld:r.stone,label:'获取并直接交接五色石',gain:5,reason:'保护法则已解锁；BR 前往传递区，与 TR 直接交接'});}
 }else if(r.stone){if(!s.stoneWinner&&p.canStone&&p.canL2)add({kind:'placeStone',label:'将五色石安放中央基座',gain:250,reason:'持球期间必须优先完成安放，不能进行其他得分活动'});
 }else{
 for(const z of s.towers){if(z.owner&&z.owner!==t||z.level===2&&!p.canL2)continue;const piece=!z.base?'base':!z.mid?'mid':!z.cap?'cap':null;if(piece){const item=piece==='cap'?'cap':'block';if(r.held[item]>0||ts.inventory[item]>0&&r.held.block+r.held.cap<p.brCapacity)add({kind:'build',target:z.id,piece,item,fromHeld:r.held[item]>0,label:z.id+' · 放置'+({base:'塔基',mid:'中段',cap:'塔顶'})[piece],gain:({base:10,mid:20,cap:40})[piece]*(z.level===2?2:1),reason:piece==='cap'?'封顶形成全塔，参与保护法则判定':!z.owner?'公共建塔处可参与保护法则解锁':'专属区域稳定累积分数'});}
 if(z.base&&z.mid&&z.cap&&z.cap!==t&&p.canFlip)add({kind:'flip',target:z.id,label:z.id+' · 翻转塔顶',gain:(z.level===2?80:40)*(z.cap===other(t)?2:1),reason:'塔顶分数由对方转移给本方，按分差收益评估'});
 }
 }
 for(const a of list){let value=a.gain*a.prob;const own=s.towers.filter(z=>full(z)&&z.cap===t),z=s.towers.find(x=>x.id===a.target);if(!ts.unlocked&&z){value+=a.kind==='flip'||a.piece==='cap'?45:18;if(!z.owner&&!own.some(x=>!x.owner))value+=25;}
 if(a.kind==='getStone'){const br=copy(s.robots[t+'BR']);br.pos=POS[t+'Transfer'].slice();br.enteredL1=true;br.stone=true;a.chainSeconds=a.seconds+timing(s,br,{kind:'placeStone'});a.reason+='；含后续安放共约 '+a.chainSeconds+' 秒';if(s.time+a.chainSeconds<=180)value+=170;else a.reason+='（剩余时间不足以完成安放）';}if(a.kind==='placeStone')value+=s.stoneWinner?0:170;
 if(a.kind==='supplyBlock')value+=ts.inventory.block===0?50:5;
 if(a.kind==='supplyCap')value+=s.towers.some(z=>z.base&&z.mid&&!z.cap&&(!z.owner||z.owner===t))?65:10;
 if(s.policy[t]==='build'&&a.kind==='flip')value*=0.25;if(s.policy[t]==='flip'&&a.kind==='flip')value*=1.8;if(s.policy[t]==='stone'&&(a.kind.includes('Stone')||!ts.unlocked))value*=1.6;
 a.utility=value/a.seconds-p.risk*(1-a.prob)*3;a.feasible=s.time+a.seconds<=180;if(!a.feasible)a.utility=-1000;
 }return list.sort((a,b)=>b.utility-a.utility);
}
function start(s,id,a){const r=s.robots[id];const legal=candidates(s,id).find(x=>x.kind===a.kind&&x.target===a.target&&x.piece===a.piece);if(!legal||!legal.feasible)return false;a=legal;const ts=s.teams[r.team];if(a.kind==='supplyBlock'){if(a.fromHeld)r.held.block=0;else ts.stock-=a.count;}if(a.kind==='supplyCap'){if(a.fromHeld)r.held.cap=0;else s.tops-=a.count;}if(a.kind==='build'){if(a.fromHeld)r.held[a.item]--;else ts.inventory[a.item]--;}
 const pts=route(s,r,a);r.job={...copy(a),start:s.time,end:s.time+a.seconds,path:pts,origin:r.pos.slice()};if(a.kind==='getStone'){r.stone=true;const br=s.robots[r.team+'BR'];br.job={kind:'receiveStone',label:'前往传递区等待直接接球',start:s.time,end:r.job.end,path:[br.pos.slice(),POS[r.team+'Gate'].slice(),POS[r.team+'Transfer'].slice()]};}log(s,(r.team==='red'?'红':'蓝')+r.role+' 开始：'+a.label);return true;}
function finish(s,id){const r=s.robots[id],j=r.job,t=r.team,ts=s.teams[t];r.pos=j.path[j.path.length-1].slice();r.job=null;if(j.kind==='retry'){r.disabled=false;log(s,id+' 重试完成，可重新行动');return;}
 if(j.kind==='wait'){log(s,id+' 等待结束，重新观察局面');return;}if(j.kind==='receiveStone'){r.enteredL1=true;return;}if(r.role==='BR')r.enteredL1=true;
 if(rng(s)>j.prob){r.stone=false;log(s,id+' '+j.label+'失败：物品失效/五色石回到源基座');return;}
 if(j.kind==='supplyBlock'||j.kind==='supplyCap'){ts.inventory[j.kind==='supplyBlock'?'block':'cap']+=j.count;ts.delivered+=j.count;}
 else if(j.kind==='build'){const z=s.towers.find(x=>x.id===j.target);const valid=!z[j.piece]&&(j.piece==='base'||z.base)&&(j.piece!=='cap'||z.mid);if(valid)z[j.piece]=t;else {r.held[j.item]++;log(s,id+' 目标已改变，保留材料并重新规划');}}
 else if(j.kind==='flip'){const z=s.towers.find(x=>x.id===j.target);if(z.base&&z.mid&&z.cap)z.cap=t;}
 else if(j.kind==='getStone'){const br=s.robots[t+'BR'];if(!s.stoneWinner&&!br.disabled&&br.job?.kind==='receiveStone'&&!br.held.block&&!br.held.cap){br.stone=true;br.pos=POS[t+'Transfer'].slice();br.enteredL1=true;ts.delivered++;r.stone=false;}else{r.stone=false;log(s,id+' 到达交接区，但 BR 尚未就绪，五色石回源；请重新安排');}}
 else if(j.kind==='placeStone'){if(!s.stoneWinner)s.stoneWinner=t;r.stone=false;}
 log(s,id+' 完成：'+j.label);latch(s);
}
function position(r,time){if(!r.job)return r.pos;const j=r.job,f=Math.max(0,Math.min(1,(time-j.start)/(j.end-j.start))),points=j.path;const lengths=[];let sum=0;for(let i=1;i<points.length;i++){sum+=dist(points[i-1],points[i]);lengths.push(sum);}let target=f*sum,prev=0;for(let i=0;i<lengths.length;i++){if(target<=lengths[i]){const g=(target-prev)/(lengths[i]-prev||1);return [points[i][0]+g*(points[i+1][0]-points[i][0]),points[i][1]+g*(points[i+1][1]-points[i][1])];}prev=lengths[i];}return points.at(-1);}
function advance(s,seconds,auto=false,activeTeams=TEAMS){for(let n=0;n<seconds&&s.time<180;n++){
 if(auto){for(const t of ((s.seed+s.time)%2?[...activeTeams].reverse():activeTeams)){const tr=s.robots[t+'TR'],br=s.robots[t+'BR'];if(!tr.job){const a=candidates(s,t+'TR').find(x=>x.feasible);if(a)start(s,t+'TR',a);}if(!br.job){const a=candidates(s,t+'BR').find(x=>x.feasible);if(a)start(s,t+'BR',a);}}}
 s.time++;const ready=t=>['TR','BR'].some(role=>s.robots[t+role].job?.end<=s.time),both=ready('red')&&ready('blue'),order=both&&rng(s)<.5?[...TEAMS].reverse():TEAMS;for(const t of order)for(const role of ['TR','BR'])if(s.robots[t+role].job?.end<=s.time)finish(s,t+role);
 }return s;}
function interrupt(s,id,type){if(s.time>=180)return false;const r=s.robots[id],j=r.job;if(j?.kind==='getStone'||j?.kind==='receiveStone'){const partner=s.robots[r.team+(r.role==='TR'?'BR':'TR')];partner.pos=position(partner,s.time).slice();partner.job=null;partner.stone=false;log(s,'接球流程被中断，五色石回源');}r.pos=position(r,s.time).slice();if(j?.kind==='build'&&type!=='drop')r.held[j.item]++;if(j?.kind==='supplyBlock'&&type!=='drop')r.held.block+=j.count;if(j?.kind==='supplyCap'&&type!=='drop')r.held.cap+=j.count;r.job=null;r.stone=false;if(type==='drop'){r.held={block:0,cap:0};log(s,id+' 掉落：当前载荷失效，已获得的搬运分保留');}
 else if(type==='replan'){log(s,id+' 保留当前载荷，取消原行动并重新规划');}
 else if(type==='fault'){r.disabled=true;log(s,id+' 故障停机，等待重试');}
 else {const wait=s.params[r.team].retry+(type==='forced'?15:0);r.pos=POS[r.team+(r.role==='BR'&&r.enteredL1?'Retry':'Start')].slice();r.disabled=true;r.job={kind:'retry',label:type==='forced'?'强制重试':'主动重试',start:s.time,end:s.time+wait,path:[r.pos.slice(),r.pos.slice()]};log(s,id+' '+r.job.label+'，需 '+wait+' 秒（模拟复位 '+s.params[r.team].retry+' 秒'+(type==='forced'?' + 规则罚时 15 秒':'')+'）');}}
function alternatives(s,id){
 const r=s.robots[id];if(r.disabled||s.time>=180)return [];
 const waiting={kind:'wait',label:'等待 5 秒，重新观察',gain:0,seconds:5,prob:1,utility:-1,feasible:s.time+5<=180,reason:'保留材料与位置，让对手先行动；不额外得分'};
 if(!r.job){const list=candidates(s,id);if(r.role==='BR'&&!r.stone){const a=candidates(s,r.team+'TR').find(x=>x.kind==='getStone'&&x.feasible);if(a)list.unshift({...a,kind:'coordinateStone',label:'配合 TR，前往传递区接球',reason:'BR 同步到传递区等待；'+a.reason,utility:s.time+a.chainSeconds<=180?100:.05});}return [...list.sort((a,b)=>b.utility-a.utility),...(r.stone?[]:[waiting])];}
 const j=r.job,keep={kind:'keep',sourceKind:j.kind,label:'保持：'+j.label,seconds:Math.max(0,j.end-s.time),gain:j.gain||0,prob:j.prob||1,utility:999,feasible:j.end<=180,reason:'继续原定行动，不浪费已经投入的时间'};
 if(!['build','flip','supplyBlock','supplyCap'].includes(j.kind))return [keep];
 const c=copy(s);interrupt(c,id,'replan');return [keep,...candidates(c,id).map(a=>({...a,replan:true,reason:'中断原行动，保留载荷；'+a.reason})),{...waiting,replan:true}];
}
function applyDecision(s,id,a){const r=s.robots[id];if(a.kind==='keep')return !!r.job;if(a.kind==='coordinateStone'){if(r.job)return false;const tr=r.team+'TR',ball=candidates(s,tr).find(x=>x.kind==='getStone'&&x.feasible);return ball?start(s,tr,ball):false;}if(a.replan){if(!r.job||!['build','flip','supplyBlock','supplyCap'].includes(r.job.kind))return false;interrupt(s,id,'replan');}if(a.kind==='wait'){if(r.job||r.disabled||r.stone||s.time+5>180)return false;r.job={kind:'wait',label:a.label,start:s.time,end:s.time+5,path:[r.pos.slice(),r.pos.slice()]};log(s,id+' 等待 5 秒');return true;}return start(s,id,a);}
function estimate(s,id,n=60){const all=alternatives(s,id).filter(x=>x.feasible),wait=all.find(x=>x.kind==='wait'),actions=all.slice(0,wait?4:5);if(wait)actions.push(wait);const team=s.robots[id].team;return actions.map((a,index)=>{let wins=0,ties=0,diff=0;for(let k=0;k<n;k++){const c=copy(s);c.seed=(s.seed+k*7919)>>>0;applyDecision(c,id,a);advance(c,180-c.time,true);const sc=score(c),res=result(c);wins+=res.winner===team?1:0;ties+=res.winner===null?1:0;diff+=sc[team].total-sc[other(team)].total;}const win=wins/n,z=1.96,den=1+z*z/n,center=(win+z*z/(2*n))/den,half=z*Math.sqrt(win*(1-win)/n+z*z/(4*n*n))/den;return {...a,win,ties:ties/n,margin:diff/n,samples:n,low:Math.max(0,center-half),high:Math.min(1,center+half),rank:index};}).sort((a,b)=>b.win-a.win||b.margin-a.margin);}
function validate(s){if(!s||s.version!==1)throw Error('不支持的场景版本');if(!Number.isFinite(s.time)||s.time<0||s.time>180)throw Error('比赛时间必须在 0–180 秒之间');if(!Number.isInteger(s.seed)||s.seed<0)throw Error('随机种子无效');if(!Array.isArray(s.towers)||s.towers.length!==10)throw Error('需要完整的 10 个建塔处');for(const ref of SITES){const z=s.towers.find(x=>x.id===ref.id);if(!z||z.x!==ref.x||z.y!==ref.y||z.level!==ref.level||z.owner!==ref.owner)throw Error('建塔处几何定义不匹配');for(const k of ['base','mid','cap'])if(![null,'red','blue',...(k==='cap'?['neutral']:[])].includes(z[k]))throw Error('塔颜色无效');if(z.mid&&!z.base||z.cap&&!z.mid)throw Error('建塔顺序必须为塔基→中段→塔顶');}
 for(const t of TEAMS){const a=s.teams?.[t],p=s.params?.[t];if(!a||!p)throw Error('缺少队伍配置');for(const x of [a.stock,a.inventory?.block,a.inventory?.cap,a.delivered])if(!Number.isInteger(x)||x<0||x>1000)throw Error('库存与搬运数必须为非负整数');if(a.stock>20||typeof a.unlocked!=='boolean')throw Error('库存或保护法则状态无效');for(const [k,v] of Object.entries(DEFAULTS)){if(typeof v==='number'&&(!Number.isFinite(p[k])||p[k]<(k==='risk'?0:0.01)||p[k]>10000))throw Error('能力参数无效：'+k);if(typeof v==='boolean'&&typeof p[k]!=='boolean')throw Error('能力开关无效');}if(p.trCapacity>3||p.brCapacity>2||p.trCapacity%1||p.brCapacity%1||p.success>1||p.stoneSuccess>1||p.risk>1)throw Error('容量或概率超出范围');if(!['balanced','build','flip','stone'].includes(s.policy[t]))throw Error('策略类型无效');for(const role of ['TR','BR']){const r=s.robots?.[t+role];if(!r||r.team!==t||r.role!==role||!Array.isArray(r.pos)||r.pos.length!==2||r.pos.some(x=>!Number.isFinite(x)||x<0||x>11000))throw Error('机器人状态无效');for(const k of ['block','cap'])if(!Number.isInteger(r.held?.[k])||r.held[k]<0||r.held[k]>3)throw Error('载荷无效');if(r.job){if(!Number.isFinite(r.job.end)||r.job.end<=s.time||!Array.isArray(r.job.path)||r.job.path.some(pt=>!Array.isArray(pt)||pt.length!==2||pt.some(x=>!Number.isFinite(x))))throw Error('行动时间或路径无效');if(!['retry','wait','build','flip','getStone','receiveStone','placeStone','supplyBlock','supplyCap'].includes(r.job.kind))throw Error('未知行动');if(['build','flip'].includes(r.job.kind)&&!SITES.some(z=>z.id===r.job.target))throw Error('行动目标无效');}}}
 if(![null,'red','blue'].includes(s.stoneWinner)||!Number.isInteger(s.tops)||s.tops<0||s.tops>12)throw Error('五色石或塔顶库存无效');if(!Array.isArray(s.log)||s.log.some(x=>typeof x.text!=='string'||!Number.isFinite(x.time)))throw Error('日志格式无效');return true;}
function preset(name){const s=make();if(name==='opening')return s;s.time=name==='endgame'?140:65;for(const t of TEAMS){s.teams[t].stock=12;s.teams[t].inventory={block:4,cap:1};s.teams[t].delivered=11;for(const role of ['TR','BR']){s.robots[t+role].pos=POS[t+(role==='TR'?'Transfer':'Gate')].slice();s.robots[t+role].enteredL1=role==='BR';}}
 s.tops=6;for(const [id,t] of [['R1','red'],['B1','blue'],['C1','red'],['H2','blue']]){const z=s.towers.find(x=>x.id===id);z.base=t;z.mid=t;z.cap=t;}
 if(name==='endgame'){s.towers.find(x=>x.id==='H1').base='red';s.towers.find(x=>x.id==='H1').mid='red';s.teams.red.inventory.cap=1;s.teams.red.inventory.block=2;}latch(s);log(s,'加载教学局面；可自由修改库存与塔状态');return s;}
function compareNext(snapshot, samples=32) {
 const actions=alternatives(snapshot,'redBR').filter(action=>action.feasible);
 const scores=score(snapshot), initialMargin=scores.red.total-scores.blue.total;
 return actions.flatMap(action=>{
  let red=0, margin=0, stress=0;
  for(let sample=0;sample<samples;sample++){
   const branch=copy(snapshot);
   branch.seed=(snapshot.seed+Math.imul(sample,2654435761))>>>0;
   branch.robots.blueTR.job=null;
   branch.robots.blueBR.job=null;
   if(!applyDecision(branch,'redBR',action))return [];
   advance(branch,180-branch.time,true,['red']);
   const final=score(branch), difference=final.red.total-final.blue.total;
   const largestFlip=Math.max(0,...branch.towers.filter(t=>!t.owner&&t.base&&t.mid&&t.cap==='red').map(t=>t.level===2?160:80));
   red+=final.red.total;
   margin+=difference;
   stress+=difference-largestFlip;
  }
  return [{...action,red:red/samples,margin:margin/samples,stress:stress/samples,improvement:margin/samples-initialMargin}];
 });
}
const api={make,copy,POS,SITES,DEFAULTS,TEAMS,other,latch,score,result,candidates,start,advance,interrupt,alternatives,applyDecision,estimate,compareNext,validate,preset,position,log};if(typeof module!=='undefined'&&module.exports)module.exports=api;root.Nuwa=api;
})(typeof globalThis!=='undefined'?globalThis:this);
