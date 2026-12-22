'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const {add,norm,mul,T,eye,mv,forward,svd,scale,rad}=require('./math');
const R=require('./controller');
const home=R.initial(), straight=[0,0,0,0];
function close(a,b,tol=1e-9){
  const diff=norm(add(a.flat(),b.flat(),-1));
  assert.ok(diff<tol,'residual '+diff);
}
test('rectangular product and homogeneous frame composition',()=>{
  close(mul([[1,2],[3,4]],[[5],[6]]),[[17],[39]]);
  close(forward(straight).tip,[1.1,0]);
  close(forward([Math.PI/2,-Math.PI/2,0,0]).tip,[.74,.36]);
});
test('all four Jacobian columns match central differences',()=>{
  for(const q of [home,straight,[1,-2,.3,1.5]]){
    eye(4).forEach((e,i)=>{
      const a=forward(add(q,e,1e-6)), b=forward(add(q,e,-1e-6));
      close(scale(add(a.tip,b.tip,-1),5e5),T(forward(q).J)[i]);
    });
  }
});
for(const [name,q,rank] of [['bent',home,2],['straight',straight,1],['rotated',[1,0,0,0],1]]){
  const {J}=forward(q), {u,v,N,pinv,rank:r,sigma,G}=svd(J);
  test(name+' SVD, eigenpairs, rank and complete basis',()=>{
    assert.equal(r,rank);
    close(mul(v,T(v)),eye(4));
    close(mul(T(u),v.slice(0,2).map((x,i)=>scale(x,sigma[i]))),J);
    u.forEach((x,i)=>close(mv(G,x),scale(x,sigma[i]**2)));
    v.slice(rank).forEach(x=>close(mv(J,x),[0,0]));
  });
  test(name+' Penrose identities and null projector',()=>{
    const P=mul(J,pinv),Q=mul(pinv,J);
    close(mul(P,J),J);close(mul(Q,pinv),pinv);
    close(P,T(P));close(Q,T(Q));close(mul(N,N),N);
    close(mul(J,N),[straight,straight]);
  });
}
test('damped normal equations and bounded amplification near rank loss',()=>{
  const q=[0,.00001,0,0], o=R.defaults();
  const d=R.solve(q,[.8,.1],{...o,method:2});
  close(mv(T(d.J),add(mv(d.J,d.primary),d.b,-1)),scale(d.primary,-(o.damping**2)));
  assert.ok(norm(d.primary)<norm(mv(d.pinv,d.b))/100);
});
test('singular radial error initiates a bend',()=>{
  const s=R.solve(straight,[.7,0],{...R.defaults(),method:1});
  assert.ok(s.escape);assert.equal(svd(forward(s.next).J).rank,2);
});
test('joint limits and speed caps bound all methods on unreachable goals',()=>{
  for(let method=0;method<4;method++){
    let q=[R.limit,-R.limit,0,.1];
    const o={...R.defaults(),method};
    for(let k=0;k<300;k++){
      const s=R.solve(q,[2,2],o);
      assert.ok(s.next.every((x,i)=>Math.abs(x)<=R.limit && Math.abs(x-q[i])<=o.speed*R.dt+1e-12));
      q=s.next;
    }
  }
});
test('soft limit drives a redundant joint inward',()=>{
  const q=[165*rad,-1,1,.2], goal=forward(q).tip;
  const s=R.solve(q,goal,{...R.defaults(),avoid:false});
  assert.ok(s.next[0]<q[0]);
});
test('obstacle optimization restores clearance while holding tip',()=>{
  let q=home;
  const goal=forward(q).tip,o={...R.defaults(),obstacles:[{p:[-.18,.22],r:.07}]};
  assert.ok(R.solve(q,goal,o).clearance<0);
  for(let i=0;i<120;i++)q=R.solve(q,goal,o).next;
  const s=R.solve(q,goal,o);
  assert.ok(s.clearance>.07 && s.error<.00001);
});
test('closed path samples constant arc length through repeated vertices',()=>{
  const p=[[0,0],[1,0],[1,0],[1,1]];
  close(R.pathAt(p,1.5),[1,.5]);
  close(R.pathAt(p,2+Math.SQRT2+.4),[.4,0]);
});
test('all controllers converge on the reference goal',()=>{
  for(const r of R.benchmark(home,[.67,.46],R.defaults())){
    assert.ok(r.time!==null && r.error<.001 && Number.isFinite(r.peak));
  }
});
