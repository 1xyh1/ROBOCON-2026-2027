const E = require('./engine');
const fs = require('node:fs');
const kinds = ['build', 'flip', 'wait', 'coordinateStone', 'placeStone', 'keep'];
const colors = [null, 'red', 'blue', 'neutral'];
function features(s, a) {
  const r = s.robots.redBR, t = s.teams.red, p = s.params.red;
  const sc = E.score(s);
  return [
    (180-s.time)/180, (sc.red.total-sc.blue.total)/500,
    ...r.pos.map(x=>x/11000), r.held.block/2, r.held.cap/2,
    t.inventory.block/6,t.inventory.cap/4,t.stock/20,s.tops/12,
    +t.unlocked,+r.stone,+r.enteredL1,+Boolean(s.stoneWinner),
    p.success,p.stoneSuccess,p.speedBR/2000,p.place/10,p.flip/10,
    ...s.towers.flatMap(z=>[z.base,z.mid,z.cap].map(v=>colors.indexOf(v)/3)),
    ...kinds.map(k=>+(a.kind===k)), ...s.towers.map(z=>+(a.target===z.id)),
    ...['base','mid','cap'].map(k=>+(a.piece===k)),
    a.seconds/180,a.prob,(a.gain||0)/250,(a.chainSeconds||0)/180,+Boolean(a.replan),
  ];
}
module.exports={features};