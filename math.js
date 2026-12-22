'use strict';
const Algebra = (() => {
  const dot = (a,b) => a.reduce((s,x,i)=>s+x*b[i],0);
  const scale = (a,k)=>a.map(x=>x*k);
  const add = (a,b,k=1)=>a.map((x,i)=>x+k*b[i]);
  const norm = a=>Math.hypot(...a);
  const T = A=>A[0].map((_,i)=>A.map(row=>row[i]));
  const mv = (A,x)=>A.map(r=>dot(r,x));
  const mul = (A,B)=>T(T(B).map(c=>mv(A,c)));
  const eye = n=>Array.from({length:n},(_,i)=>Array.from({length:n},(_,j)=>+(i===j)));
  const clamp = (x,a,b)=>Math.min(b,Math.max(a,x));
  const lengths = [.36,.31,.25,.18];
  const rad = Math.PI/180;

  function forward(q){
    let H=eye(3);
    const points=[[0,0]], local=[], frames=[];
    q.forEach((angle,i)=>{
      const c=Math.cos(angle), s=Math.sin(angle), l=lengths[i];
      const A=[[c,-s,l*c],[s,c,l*s],[0,0,1]];
      local.push(A);
      H=mul(H,A);
      frames.push(H);
      points.push([H[0][2],H[1][2]]);
    });
    const tip=points[4];
    const J=T(points.slice(0,4).map(([x,y])=>[y-tip[1],tip[0]-x]));
    return {points,tip,J,local,frames};
  }

  // Rotate the two rows until they are orthogonal, then measure their
  // lengths directly to avoid subtracting nearly equal eigenvalues.
  function svd(J){
    const G=mul(J,T(J));
    const theta=.5*Math.atan2(2*G[0][1],G[0][0]-G[1][1]);
    const c=Math.cos(theta), s=Math.sin(theta);
    const u=[[c,s],[-s,c]], rows=mul(u,J);
    const sigma=rows.map(norm);
    const rank=sigma.filter(x=>x>1e-9*sigma[0]).length;
    const v=rows.slice(0,rank).map((r,i)=>scale(r,1/sigma[i]));
    // Complete V with a pivoted Gram-Schmidt basis for ker J.
    while(v.length<4){
      const candidates=eye(4).map(x=>v.reduce((a,b)=>add(a,b,-dot(a,b)),x));
      const best=candidates.sort((a,b)=>norm(b)-norm(a))[0];
      v.push(scale(best,1/norm(best)));
    }
    const inverse=(lambda=0)=>mul(T(v.slice(0,rank)),u.slice(0,rank).map((r,i)=>
      scale(r,sigma[i]/(sigma[i]**2+lambda**2))));
    const pinv=inverse(), P=mul(pinv,J);
    const N=eye(4).map((r,i)=>add(r,P[i],-1));
    return {G,theta,u,v,sigma,rank,inverse,pinv,N,condition:rank<2?Infinity:sigma[0]/sigma[1]};
  }
  return {dot,scale,add,norm,T,mv,mul,eye,clamp,lengths,rad,forward,svd};
})();
if(typeof module!=='undefined') module.exports=Algebra;
