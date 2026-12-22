'use strict';
const Robot = (A=>{
  const {dot,add,scale,norm,mv,T,rad,forward,svd,clamp}=A;
  const dt=1/120, limit=170*rad;
  const methods=['Jacobian transpose','Pseudoinverse','Damped least squares','Null-space optimization'];
  const initial=()=>[112,-77,-75,25].map(x=>x*rad);
  const defaults=()=>({method:3,gain:9,damping:.12,speed:2.4,posture:0,
    avoid:true,limits:true,weight:1,obstacles:[{p:[.19,.19],r:.085},{p:[-.38,.57],r:.105}]});

  // The envelope derivative of point-to-segment distance only needs the
  // velocity of the closest material point with its segment fraction fixed.
  function secondary(q,points,o){
    const z=q.map((x,i)=>(i===0?o.posture:0) -
      (o.limits?Math.sign(x)*4*Math.max(0,(Math.abs(x)/limit-.72)/.28)**2:0));
    let clearance=Infinity;
    for(const {p,r} of o.obstacles){
      for(let i=0;i<4;i++){
        const a=points[i], d=add(points[i+1],a,-1);
        const closest=add(a,d,clamp(dot(add(p,a,-1),d)/dot(d,d),0,1));
        const delta=add(closest,p,-1), dist=norm(delta), gap=dist-r-.035;
        clearance=Math.min(clearance,gap);
        if(!o.avoid || gap>=.12) continue;
        const n=dist<1e-10?scale([-d[1],d[0]],1/norm(d)):scale(delta,1/dist);
        for(let j=0;j<=i;j++){
          const [x,y]=add(closest,points[j],-1);
          z[j]+=90*(.12-gap)*dot(n,[-y,x]);
        }
      }
    }
    return {z:scale(z,o.weight),clearance};
  }
  function solve(q,target,o){
    const f=forward(q), S=svd(f.J), e=add(target,f.tip,-1);
    const b=scale(e,o.gain);
    const M=[T(f.J),S.pinv,o.method===2?S.inverse(o.damping):null,S.pinv][o.method];
    const primary=mv(M,b);
    const {z,clearance}=secondary(q,f.points,o);
    const projected=mv(S.N,z);
    let raw=o.method===3?add(primary,projected):primary;
    // A straight arm cannot initiate radial contraction at first order.
    // Seed a small bend in its kernel only when the desired radius is smaller.
    const escape=S.rank===1 && norm(target)<norm(f.tip)-1e-5 && norm(raw)<.001;
    if(escape) raw=scale(S.v[1],.35);
    const factor=Math.min(1,o.speed/Math.max(1e-14,...raw.map(Math.abs)));
    const next=add(q,raw,dt*factor).map(x=>clamp(x,-limit,limit));
    return {...f,...S,e,b,primary,projected,raw,next,z,clearance,escape,factor,error:norm(e)};
  }
  function benchmark(start,target,options){
    return methods.map((method,i)=>{
      let q=start.slice(), travel=0, peak=0, clipped=0, time=null, worst=0;
      const opts={...options,method:i}, trace=[];
      for(let k=0;k<=6/dt;k++){
        const s=solve(q,target,opts);
        if(k%4===0) trace.push(s.error);
        if(s.error<=.001) time??=k*dt;
        worst=Math.max(worst,s.condition);
        if(k===6/dt) return {method,time,travel,peak,clipped,worst,error:s.error,trace};
        travel+=norm(add(s.next,q,-1));
        peak=Math.max(peak,...s.raw.map(Math.abs));
        clipped+=+(s.factor<1);
        q=s.next;
      }
    });
  }
  function pathAt(path,distance){
    const sizes=path.map((p,i)=>norm(add(path[(i+1)%path.length],p,-1)));
    const length=sizes.reduce((a,b)=>a+b,0);
    if(!length)return path[0];
    let t=distance%length;
    for(let i=0;i<path.length;i++){
      if(t<sizes[i])return add(path[i],add(path[(i+1)%path.length],path[i],-1),t/sizes[i]);
      t-=sizes[i];
    }
    return path[0];
  }
  return {dt,limit,initial,methods,defaults,solve,benchmark,pathAt};
})(typeof module==='undefined'?Algebra:require('./math.js'));
if(typeof module!=='undefined') module.exports=Robot;
