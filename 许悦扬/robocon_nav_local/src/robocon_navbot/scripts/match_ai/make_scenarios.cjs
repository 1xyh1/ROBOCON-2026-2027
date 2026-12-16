const fs=require('node:fs');
const path=require('node:path');
const scenarios=[];
let rng=20271130;
function between(min,max){
  rng=(Math.imul(rng,1664525)+1013904223)>>>0;
  return min+Math.floor(rng/4294967296*(max-min+1));
}
const tower=(at,target,base,mid,cap)=>({at,kind:'tower',target,base,mid,cap});
for(let family=0;family<8;family++){
  for(let variant=0;variant<8;variant++){
    const offset=between(0,20), first=24+offset;
    const events=[{at:0,kind:'supply',block:2,cap:1}];
    for(let i=0;i<4;i++)events.push({at:22+i*30+between(0,9),kind:'supply',block:2,cap:i%2===0?1:0});
    events.push({at:first-4,kind:'enemy_delivery',count:3});
    const build=(at,id)=>{
      const middle=at+between(4,7);
      events.push(tower(at,id,'blue',null,null),
                  tower(middle,id,'blue','blue',null),
                  tower(middle+between(4,8),id,'blue','blue','blue'));
    };
    const firstPrivate=between(0,1)?'L1_5':'L1_6';
    build(first,firstPrivate);
    let summary;
    switch(family){
      case 0: summary='对手先完成专属塔，随后完成第二座';build(75+offset,firstPrivate==='L1_5'?'L1_6':'L1_5');break;
      case 1: summary='对手抢建公共 L1 塔并在后段翻向蓝面';build(53+offset,'L1_3');events.push({at:118+offset,kind:'tower',target:'L1_3',cap:'blue',when:'red_cap'});break;
      case 2: summary='对手优先争夺 L2 同侧公共塔';build(46+offset,between(0,1)?'L2_3':'L2_4');break;
      case 3: summary='对手在两处共享塔产生交叉压力';build(43+offset,'L2_1');build(84+offset,'L1_4');break;
      case 4: summary='对手在残局封顶并争取最后一次得分';build(125+offset,'L2_4');break;
      case 5: summary='对手取得资格后安放五色石';build(39+offset,'L1_3');events.push({at:110+offset,kind:'stone_placed'});break;
      case 6: summary='共享塔冠出现双色面，可重新争取';build(45+offset,'L2_2');events.push({at:88+offset,kind:'tower',target:'L2_2',cap:'neutral',when:'has_cap'});break;
      case 7: summary='双方争取五色石，我方接球机会由场景提供';build(55+offset,'L2_3');events.push({at:92+offset,kind:'stone_offer'},{at:142+offset,kind:'stone_placed'});break;
    }
    if(family!==0) events.push({at:35+offset,kind:'enemy_delivery',count:3});
    scenarios.push({id:'S'+String(scenarios.length+1).padStart(2,'0'),summary,seed:between(1,2147483647),events:events.sort((a,b)=>a.at-b.at)});
  }
}
fs.writeFileSync(path.join(__dirname,'scenarios.json'),JSON.stringify({duration:180,scenarios},null,2)+'\n');
