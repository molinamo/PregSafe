
for(const version of ['v4']){
const mod=new WebAssembly.Module(require('fs').readFileSync('build/'+version+'.wasm'));
const cases=['base','closed','isolation','tare','restore','abort','unstable','offClosed','offOpen','offAlert','relative','independent'];
for(let i=0;i<(cases.length);i++){
  const textAt=p=>{const buf=Buffer.from(inst.exports.memory.buffer);return buf.toString('utf8',p,buf.indexOf(0,p));};
  const inst=new WebAssembly.Instance(mod,{env:{
    puts:p=>{console.log(textAt(p));return 0;},fail:(l,t,p)=>{throw Error('Line '+l+' time '+t+' '+textAt(p));},
    exit:v=>{throw Error('status '+v);}
  }});
  const res=inst.exports.simulate(i); if(res) throw Error(cases[i]+' exited '+res);
  console.log('OK '+version+' '+cases[i]);
}
}
