'use strict';
const $=id=>document.getElementById(id);
(async()=>{
const {norm,T,add,rad}=Algebra;
const Robot=await request({init:true});
Algebra.lengths=Robot.lengths;
Robot.defaults=()=>structuredClone(config.o);
Robot.initial=()=>config.q.slice();
const {methods}=config;
let snapshot,busy=false,pending=0;
const {dt,figure}=Robot;
const fmt=(v,n=3)=>Number.isFinite(v)?v.toFixed(n):'∞';
const vec=v=>'['+v.map(x=>fmt(x,4)).join(', ')+']';
const matrix=M=>'<div class="matrix" style="grid-template-columns:repeat('+M[0].length+',1fr)">'+
  M.flat().map(v=>'<span>'+fmt(Math.abs(v)<.0005?0:v)+'</span>').join('')+'</div>';
const block=(label,M)=>'<div class="block">'+label+matrix(M)+'</div>';
let dirty=true;
for(const event of ['input','change','click','pointermove','resize'])window.addEventListener(event,()=>dirty=true);
let m,drag=null,topic=0,lastTrial,frameTime=0,bank=0;
const sliders=[];
function slider(parent,label,min,max,step,read,write,digits=2,unit=''){
  const row=document.createElement('label');
  row.className='row';
  row.innerHTML='<span>'+label+'</span><input aria-label="'+label+'" type="range" min="'+min+'" max="'+max+'" step="'+step+'"><output></output>';
  $(parent).append(row);
  const el=row.querySelector('input');
  el.oninput=()=>write(+el.value);
  sliders.push(()=>{
    const v=read();
    el.value=v;
    el.style.setProperty('--fill',(v-min)/(max-min)*100+'%');
    row.lastChild.textContent=fmt(v,digits)+unit;
  });
}
$('solver').innerHTML=methods.map(x=>'<option>'+x+'</option>').join('');
$('solver').onchange=()=>m.o.method=$('solver').selectedIndex;
for(const [parent,label,key,min,max,step] of [
  ['basic','Gain K','gain',1,25,.5],['basic','Path m/s','rate',.02,.65,.01],
  ['advanced','Damping λ','damping',.01,.75,.01],['advanced','Max rad/s','speed',.1,6,.1],
  ['advanced','Weight','weight',0,3,.05],['advanced','Posture','posture',-2,2,.05]
]){
  const obj=()=>key==='rate'?m:m.o;
  slider(parent,label,min,max,step,()=>obj()[key],x=>obj()[key]=x);
}
function pose(q){
  m.q=q;m.full=true;mode('point');m.pose=true;m.running=false;
}
for(let i=0;i<4;i++)slider('joints','J'+(i+1),-170,170,.1,()=>m.q[i]/rad,x=>{
  const q=m.q.slice();q[i]=x*rad;pose(q);
},1,'°');
function mode(name){
  m.pose=false;
  if(name==='orbit'){m.target=figure[0];m.full=false}
  m.mode=name;m.distance=0;m.path=name==='orbit'?figure:[];
  for(const key of ['point','orbit','draw'])$(key).classList.toggle('active',name===key);
}
for(const key of ['point','orbit','draw'])$(key).onclick=()=>mode(key);
for(const key of ['avoid','limits'])$(key).onchange=()=>m.o[key]=$(key).checked;
function reset(){
  $('grid').checked=true;
  m={hover:-1,q:Robot.initial(),o:Robot.defaults(),running:true,rate:.21,history:[],ticks:0,
    target:figure[0],full:false};
  bank=0;pending=0;drag=null;mode('orbit');
  $('solver').selectedIndex=3;
  for(const key of ['avoid','limits','ellipse','trail','ghost','reach'])$(key).checked=!['ghost','reach','ellipse'].includes(key);
}
reset();
$('reset').onclick=reset;
$('straight').onclick=()=>{pose([0,0,0,0]);m.full=true};
$('play').onclick=()=>m.running=!m.running;
$('step').onclick=()=>{m.running=false;pending++;dirty=true};
$('zoom').onclick=()=>m.full=!m.full;
$('tune').onclick=()=>$('settings').showModal();
$('done').onclick=()=>$('settings').close();
$('remove').onclick=()=>m.o.obstacles.pop();
$('clear').onclick=()=>m.o.obstacles=[];
$('add').onclick=()=>{
  const n=m.o.obstacles.length;
  m.o.obstacles.push({p:[-.25+(n%5)*.15,-.12+Math.floor(n/5)*.18],r:.07});
};
const arm=$('arm');
if(innerWidth>880)toggleController();
function toggleController(){
  const side=document.querySelector('.side');
  side.hidden=!side.hidden;
  $('controller').setAttribute('aria-expanded',!side.hidden);
  $('controller').textContent=side.hidden?'Controller':'Hide controller';
  if(!side.hidden && innerWidth<=880)side.scrollIntoView({behavior:'smooth'});
  if(side.hidden && innerWidth<=880)arm.scrollIntoView({block:'center'});
}
$('controller').onclick=$('hide').onclick=toggleController;
$('theme').onclick=()=>document.body.classList.toggle('dark');
arm.onpointerleave=()=>{m.hover=-1;dirty=true};
function position(e){
  const box=arm.getBoundingClientRect();
  return View.world([Algebra.clamp(e.clientX-box.left,0,box.width),Algebra.clamp(e.clientY-box.top,0,box.height)]);
}
arm.onpointerdown=e=>{
  if(drag)return;
  m.hover=-1;
  arm.setPointerCapture(e.pointerId);
  if(!snapshot)return;
  const p=position(e);
  const obstacle=m.o.obstacles.findLast(x=>norm(add(x.p,p,-1))<=x.r);
  if(obstacle && norm(add(m.target,p,-1))>.045)drag=obstacle;
  else if(m.mode==='draw'){drag='draw';m.path=[p];m.distance=0;m.target=p}
  else {mode('point');drag='target';m.target=p}
};
arm.onpointermove=e=>{
  if(!snapshot)return;
  const p=position(e);
  if(!drag){
    if(!snapshot)return;
    m.hover=snapshot.points.slice(0,4).findIndex((v,i)=>norm(add(v,p,-1))<.08-i*.008);
    arm.style.cursor=m.hover>=0?'help':m.o.obstacles.some(o=>norm(add(o.p,p,-1))<o.r)?'grab':'crosshair';
    return;
  }
  if(drag==='target')m.target=p;
  else if(drag==='draw'){
    if(norm(add(m.path.at(-1),p,-1))>.012)m.path.push(p);
  }else drag.p=p;
};
arm.onlostpointercapture=()=>drag=null;
function panel(name){
  $('lab').hidden=name!=='learn';$('experiment').hidden=name!=='compare';
  for(const id of ['sim','learn','compare'])$(id).classList.toggle('active',id===name);
  if(name==='compare')trial(false);
  if(name==='sim')window.scrollTo({top:0,behavior:'smooth'});
  else $(name==='learn'?'lab':'experiment').scrollIntoView({behavior:'smooth'});
}
for(const id of ['sim','learn','compare'])$(id).onclick=()=>panel(id);
document.querySelectorAll('.close').forEach(b=>b.onclick=()=>panel('sim'));
const topics=['IK step','Transforms','Rank & spaces','SVD & ellipse','Null space'];
topics.forEach((name,i)=>{
  const b=document.createElement('button');b.textContent=name;
  b.onclick=()=>{topic=i;if(snapshot)inspect(snapshot)};$('topics').append(b);
});
function inspect(s){
  Array.from($('topics').children).forEach((b,i)=>b.classList.toggle('active',i===topic));
  const code=x=>'<code>'+x+'</code>';
  const algorithms=[
    ['q̇ = Jᵀ b','For half the squared error, the chain rule gives gradient −Jᵀe. Moving downhill reduces the error locally. A small singular value slows that direction because the tool responds with σ².'],
    ['q̇ = J⁺ b','Resolve b along each independent tool direction and divide by its stretch. This minimizes ‖Jq̇ − b‖². Setting every unused joint component to zero gives the shortest least-squares solution.'],
    ['q̇ = (JᵀJ + λ²I)⁻¹ Jᵀ b','Minimize ‖Jq̇ − b‖² + λ²‖q̇‖². Setting its derivative to zero gives these regularized normal equations. Each inverse stretch becomes σ/(σ² + λ²), bounding amplification. λ = '+fmt(m.o.damping)],
    ['q̇ = J⁺ b + (I − J⁺J) z','J⁺J projects onto the row space. Subtracting it leaves only joint motion invisible to J. This lets a second objective move the elbow without changing first-order tool velocity. Finite steps can still drift.']
  ][m.o.method];
  let html='';
  if(topic===0){
    html=methods[m.o.method]+code(algorithms[0])+algorithms[1]+code('e = target − tool = '+vec(s.e)+' m  ·  b = K e = '+vec(s.b))
      +block('J',s.J)+block('J⁺',s.pinv)+block('Active linear map',s.active)
      +code('Primary = '+vec(s.primary)+' rad/s'+(m.o.method===3?'   +   Nz = '+vec(s.projected):''))
      +code('Jq̇ = '+vec(s.velocity)+' m/s  ·  speed scale = '+fmt(s.factor))
      +'After uniform speed scaling and clipping at ±170°, the next step adds '+vec(s.degrees)+' degrees.'+(s.escape?' A kernel perturbation initiates a bend at rank loss.':'');
  }else if(topic===1){
    html='A joint rotates its local frame and advances along the rotated x-axis. Homogeneous coordinates turn translation into matrix multiplication. Each entry of a product is a row dotted with a column.'
      +code('T₀ᵢ = T₀,ᵢ₋₁ Aᵢ  ·  Aᵢ = R(θᵢ) Tx(Lᵢ)  ·  p = T₀₄ [0, 0, 1]ᵀ')
      +s.local.map((a,i)=>block('A'+(i+1)+' · '+Algebra.lengths[i]+' m',a)+block('T₀'+(i+1),s.frames[i])+'<br>').join('');
  }else if(topic===2){
    const P=s.P;
    html='Each column is the instantaneous tool velocity from one joint turning at 1 rad/s. Its lever arm rotates by 90°. The four columns lie in ℝ², so they are dependent. Their span contains all attainable tool velocities.'
      +code('J : ℝ⁴ → ℝ²    rank = '+s.rank+'    nullity = 4 − rank = '+(4-s.rank))
      +block('J',s.J)+block('Independent column-space basis',T(s.u.slice(0,s.rank)))+block('P = JJ⁺',P)
      +code('Pb = '+vec(s.pb)+'   ·   b − Pb = '+vec(s.residual))
      +'The residual is orthogonal to the column space. Try Straighten, place a closer goal on the horizontal axis while paused, and watch the radial component disappear.';
  }else if(topic===3){
    html='The symmetric matrix JJᵀ has orthonormal eigenvectors uᵢ. Their eigenvalues are σᵢ². Applying J to a unit joint-velocity ball gives an ellipse with axes σᵢuᵢ. The purple drawing uses a 0.235 s scale.'
      +code('J = UΣVᵀ   ·   JJᵀuᵢ = σᵢ²uᵢ   ·   J⁺ = VΣ⁺Uᵀ')
      +block('JJᵀ',s.G)+block('U',T(s.u))+block('Σ',[[s.sigma[0],0,0,0],[0,s.sigma[1],0,0]])+block('Vᵀ',s.v)
      +code('Eigenvalues = '+vec(s.eigen)+'   ·   κ = σ₁ / σ₂ = '+fmt(s.condition))
      +'Near a straight pose σ₂ shrinks. Its reciprocal can amplify tiny errors into large joint rates. Compare damping and the pseudoinverse near this pose.';
  }else{
    html='The last '+(4-s.rank)+' columns of V form an orthonormal basis for the kernel. The cyan ghost follows the first of these directions with position correction. Enable Null space below the diagram to see it.'
      +code('N = I − J⁺J    ·    N² = N    ·    JN = 0')
      +block('Kernel basis',T(s.v.slice(s.rank)))+block('N',s.N)
      +code('z = '+vec(s.z)+'   ·   Nz = '+vec(s.projected)+'   ·   JNz = '+vec(s.nullVelocity))
      +'The controller pushes the closest point of each link away from nearby obstacles and penalizes joint angles beyond 72% of their range. Select null-space optimization and change Posture in Parameters to bias J1. Other solvers ignore z.';
  }
  $('detail').innerHTML=html;
}
const palette=[View.red,'#168473',View.purple,View.lime];
async function trial(current){
  const start=current?m.q:Robot.initial(), goal=current?m.target:[.67,.46];
  lastTrial=await benchmark({trial:true,q:start,target:goal,o:current?m.o:Robot.defaults()});
  $('results').innerHTML='<p>'+ (current?'Snapshot':'Reference')+' · q₀ = '+vec(start)+' rad · goal = '+vec(goal)+' m</p>'+
    '<table><tr><th>Method</th><th>First hit (s)</th><th>Final (mm)</th><th>Travel (rad)</th><th>Peak (rad/s)</th><th>Cap</th><th>Max κ</th></tr>'+
    lastTrial.map((r,i)=>'<tr style="color:'+palette[i]+'"><td>'+r.method+'</td>'+
      [r.time===null?'Miss':fmt(r.time),fmt(1000*r.error,5),fmt(r.travel),fmt(r.peak),r.clipped,fmt(r.worst,2)].map(x=>'<td>'+x+'</td>').join('')+'</tr>').join('')+'</table>';
  plotTrial();
}
function plotTrial(){if(!lastTrial)return;
  const data=lastTrial.map(r=>r.trace.map(e=>Math.log10(1+1000*e)));
  View.graph($('plot'),data,palette,Math.max(1,Math.ceil(Math.max(...data.flat()))),181,true);
}
$('standard').onclick=()=>trial(false);
$('current').onclick=()=>trial(true);
window.onresize=()=>{if(!$('experiment').hidden)plotTrial()};
function show(){
  const s=snapshot;
  for(const key of ['trail','ellipse','ghost','reach','grid'])m[key]=$(key).checked;
  View.scene(arm,s,m);
  sliders.forEach(update=>update());
  $('play').textContent=m.running?'Ⅱ   Pause':'▶   Run';
  $('state').textContent=m.running?'Running':'Paused';
  document.querySelector('i').style.background=m.running?View.lime:'#e8ad54';
  $('time').textContent=fmt(m.ticks*dt,2)+' s';
  $('nulls').classList.toggle('off',m.o.method!==3);
  for(const key of ['avoid','limits'])$(key).disabled=m.o.method!==3;
  const warnings=[];
  if(s.rank<2)warnings.push('Singular');
  else if(s.condition>30)warnings.push('Near singularity');
  if(norm(m.target)>1.100001)warnings.push('Outside reach');
  if(s.clearance<0)warnings.push('Obstacle contact');
  if(m.q.some(x=>Math.abs(x)>=Robot.limit))warnings.push('Joint limit');
  $('warn').textContent=warnings.join(' · ');
  $('hint').textContent=m.mode==='draw'?'Draw a closed path · release to track':'Drag the target or an obstacle';
  $('coords').innerHTML='<span></span><small>X</small><small>Y</small><span>Tool</span>'+s.tip.map(x=>'<div>'+fmt(x)+'</div>').join('')+'<span>Target</span>'+m.target.map(x=>'<b>'+fmt(x)+'</b>').join('');
  $('jac').innerHTML=matrix(s.J);
  $('stats').innerHTML='<span>Rank &nbsp;<b>'+s.rank+'</b></span><span>Nullity &nbsp;<b>'+(4-s.rank)+'</b></span><span>κ &nbsp;<b>'+fmt(s.condition,2)+'</b></span>';
  $('err').innerHTML=fmt(1000*s.error,2)+' <small>mm</small>';
  $('sig').innerHTML='σ₁ '+fmt(s.sigma[0])+'<span>σ₂ '+fmt(s.sigma[1])+'</span>';
  const errors=m.history.map(d=>1000*d.error);
  View.graph($('errorGraph'),[errors],[View.lime],Math.max(2,Math.ceil(Math.max(0,...errors)/10)*10),180);
  View.graph($('singularGraph'),[0,1].map(i=>m.history.map(d=>d.sigma[i])),[View.blue,View.purple],1.6,180);
  if(!$('lab').hidden)inspect(s);
}

async function refresh(steps){
 busy=true;dirty=false;
 const state=m,{q,target,ticks,distance,mode,rate,o,pose}=m;
 const path=mode==='draw'&&drag!=='draw'?m.path:[];
 try{
  const r=await request({steps,q,target,ticks,distance,mode,rate,o,pose,path,ghost:$('ghost').checked});
  if(state!==m||q!==m.q||mode!==m.mode)return;
  m.q=r.q;m.ticks=r.ticks;m.distance=r.distance;m.pose=false;
  if(target===m.target)m.target=r.target;
  m.history=m.history.concat(r.history).slice(-180);
  snapshot=r.s;show();
 }finally{busy=false}
}
function loop(now){
 if(m.running)bank+=Math.min(.1,(now-frameTime)/1000);
 frameTime=now;
 if(!busy){
  const steps=m.running?Math.min(12,Math.floor(bank/dt)):pending;
  if(m.running)bank-=steps*dt;
  pending=0;
  if(steps||dirty)refresh(steps);
 }
 requestAnimationFrame(loop);
}
await refresh(0);requestAnimationFrame(loop);
})();
