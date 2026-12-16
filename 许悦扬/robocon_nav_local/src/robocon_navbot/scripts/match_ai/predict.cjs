const {features} = require('./generate.cjs');
const E = require('./engine');
const bundle = require('./br_weights.json');

function dense(input, layer, relu) {
  const {weights} = bundle;
  return weights[layer+'.weight'].map((row,i)=>{
    const value = row.reduce((sum,w,j)=>sum+w*input[j],weights[layer+'.bias'][i]);
    return relu ? Math.max(0,value) : value;
  });
}

function predict(input) {
  if(input.length!==bundle.weights['0.weight'][0].length || !input.every(Number.isFinite))
    throw new Error('Invalid model input');
  return dense(dense(dense(input,'0',true),'2',true),'4',false)[0]*bundle.output_scale;
}

if(require.main===module){
  const snapshot=E.preset(process.argv[2]||'endgame');
  const options=E.alternatives(snapshot,'redBR').filter(a=>a.feasible);
  console.table(options.map(a=>({action:a.label,seconds:a.seconds,
    predicted_margin:+predict(features(snapshot,a)).toFixed(1)}))
    .sort((a,b)=>b.predicted_margin-a.predicted_margin));
}
module.exports={predict};
