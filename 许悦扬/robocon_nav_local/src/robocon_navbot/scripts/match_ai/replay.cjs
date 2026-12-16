const fs = require('node:fs');
const path = require('node:path');
const E = require('./engine');
const {features} = require('./generate.cjs');
const {predict} = require('./predict.cjs');

const ids = {R1:'L1_1', R2:'L1_2', B1:'L1_5', B2:'L1_6', C1:'L1_3', C2:'L1_4',
             H1:'L2_1', H2:'L2_3', H3:'L2_2', H4:'L2_4'};
const tower = (state,id) => state.towers.find(t=>ids[t.id]===id);
function activeTargetValid(state,action) {
  const t=tower(state,action.towerId);
  if(action.kind==='build')return !t[action.piece] &&
    (action.piece==='base'||t.base)&&(action.piece!=='cap'||t.mid);
  if(action.kind==='flip')return Boolean(t.base&&t.mid&&t.cap&&t.cap!=='red');
  return !['coordinateStone','placeStone'].includes(action.kind)||!state.stoneWinner;
}

function initial(scenario) {
  const state = E.make();
  state.seed = scenario.seed;
  state.tops = 0;
  state.teams.red.stock = 0;
  state.robots.blueBR.disabled = state.robots.blueTR.disabled = true;
  return state;
}

function applyEvent(state,event) {
  switch(event.kind) {
    case 'tower': {
      const t = tower(state,event.target);
      if(!t) throw Error('Unknown tower: '+event.target);
      if(event.when==='red_cap'&&t.cap!=='red'||event.when==='has_cap'&&!t.cap)return;
      if('base' in event&&event.base==='blue'&&!event.mid&&t.base)return;
      if(event.mid==='blue'&&(!t.base||t.mid&&t.mid!=='blue'))return;
      if(event.cap==='blue'&&'mid' in event&&(!t.mid||t.cap&&t.cap!=='blue'))return;
      for(const key of ['base','mid','cap']) if(key in event)t[key]=event[key];
      if((t.mid&&!t.base)||(t.cap&&!t.mid)) throw Error('Invalid tower stack: '+event.target);
      break;
    }
    case 'supply':
      state.teams.red.inventory.block+=event.block||0;
      state.teams.red.inventory.cap+=event.cap||0;
      state.teams.red.delivered+=(event.block||0)+(event.cap||0);
      break;
    case 'enemy_delivery': state.teams.blue.delivered+=event.count;break;
    case 'stone_offer': state.stoneOffered=true;break;
    case 'stone_placed':
      if(!state.teams.blue.unlocked)return;
      if(!state.stoneWinner)state.stoneWinner='blue';
      state.stoneOffered=false;
      break;
    default: throw Error('Unknown event: '+event.kind);
  }
  E.latch(state);
  E.log(state,'场景事件 '+JSON.stringify(event));
  return true;
}

function rank(state) {
  if(state.robots.redBR.job) return [];
  const br=state.robots.redBR, team=state.teams.red;
  const options=E.alternatives(state,'redBR').filter(a=>a.feasible &&
    (a.kind!=='coordinateStone'||state.stoneOffered&&a.chainSeconds<=180-state.time) &&
    (a.kind!=='build'||a.fromHeld||team.inventory[a.item]>0) &&
    (!br.stone||a.kind==='placeStone'));
  return options.map(a=>({...a,towerId:ids[a.target]||null,prediction:predict(features(state,a))}))
    .sort((a,b)=>b.prediction-a.prediction||a.seconds-b.seconds);
}

function invalidated(state) {
  const job=state.robots.redBR.job;
  if(!job)return false;
  const t=state.towers.find(x=>x.id===job.target);
  if(job.kind==='build')return Boolean(t[job.piece]) ||
    (job.piece!=='base'&&!t.base)||(job.piece==='cap'&&!t.mid);
  if(job.kind==='flip')return !t.base||!t.mid||!t.cap||t.cap==='red';
  return ['receiveStone','placeStone'].includes(job.kind)&&Boolean(state.stoneWinner);
}

function run(scenario,policy='model') {
  const state=initial(scenario), trace=[];
  for(let second=0;second<=180;second++){
    const events=scenario.events.filter(e=>e.at===second);
    for(const event of events)applyEvent(state,event);
    if(events.length&&state.robots.redBR.job?.kind==='wait')state.robots.redBR.job=null;
    if(second===180)break;
    if(invalidated(state)){
      E.interrupt(state,'redBR','replan');
      trace.push({at:second,invalidated:true});
    }
    const ranked=rank(state);
    if(ranked.length){
      const action=policy==='rules'
        ? [...ranked].sort((a,b)=>b.utility-a.utility)[0] : ranked[0];
      if(E.applyDecision(state,'redBR',action)){
        if(action.kind==='coordinateStone')state.stoneOffered=false;
        trace.push({at:second,action:action.label,tower:action.towerId,prediction:action.prediction,candidates:ranked.length});
      }
    }
    E.advance(state,1,false);
  }
  return {id:scenario.id,summary:scenario.summary,policy,score:E.score(state),result:E.result(state),
          trace,events:scenario.events,log:state.log};
}

function main() {
  if(process.argv[2]==='--rpc'){
    const rl=require('node:readline').createInterface({input:process.stdin});
    rl.on('line',line=>{
      try{
        const {op,state,scenario,events,action,skipRank}=JSON.parse(line);
        if(op==='init')console.log(JSON.stringify(initial(scenario)));
        else if(op==='update'){
          const eventResults=events.map(event=>({event,applied:applyEvent(state,event)===true}));
          E.latch(state);
          console.log(JSON.stringify({state,ranked:skipRank?[]:rank(state),
            eventResults,valid:action?Boolean(activeTargetValid(state,action)):true,score:E.score(state),result:E.result(state)}));
        }else throw Error('Unknown op '+op);
      }catch(e){console.log(JSON.stringify({error:e.message}));}
    });
    return;
  }
  const scenarios=require('./scenarios.json').scenarios;
  const selector=process.argv[2]||'all';
  const policy=process.argv[4]||'model';
  if(!['model','rules'].includes(policy))throw Error('Policy must be model or rules');
  const results=scenarios.filter(s=>selector==='all'||selector===s.id).map(s=>run(s,policy));
  if(!results.length)throw Error('Unknown scenario '+selector);
  const dest=path.resolve(process.argv[3]||'match_results.json');
  fs.writeFileSync(dest,JSON.stringify(results,null,2));
  console.table(results.map(r=>({id:r.id,red:r.score.red.total,blue:r.score.blue.total,
    winner:r.result.winner||'referee',decisions:r.trace.length})));
  console.log(dest);
}
if(require.main===module)main();
module.exports={ids,initial,applyEvent,rank,run,tower};
