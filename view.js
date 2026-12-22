'use strict';
const View=(()=>{
  const lime='#bcf56a', blue='#64d7f6', purple='#b399ff', red='#ff926f';
  const {add,norm,scale,forward}=Algebra;
  const tau=Math.PI*2;
  function surface(el){
    const w=el.clientWidth,h=el.clientHeight,d=window.devicePixelRatio||1;
    if(el.width!==Math.round(w*d)||el.height!==Math.round(h*d)){
      el.width=Math.round(w*d); el.height=Math.round(h*d);
    }
    const c=el.getContext('2d');
    c.setTransform(d,0,0,d,0,0);
    c.clearRect(0,0,w,h);
    return {c,w,h};
  }
  function graph(el,lines,colors,top,count,labels=false){
    const {c,w,h}=surface(el);
    c.font='10px Consolas,monospace';
    const left=labels?49:32,H=h-16;
    for(let i=0;i<=2;i++){
      let y=7+H*i/2, value=top*(1-i/2);
      c.fillStyle='#8995a3';
      c.fillText(labels?Math.round(10**value-1):+value.toFixed(2),0,y+3);
      c.fillStyle='#273039'; c.fillRect(left,y,w-left,1);
    }
    lines.forEach((data,j)=>{
      c.beginPath();
      let x,y;
      data.forEach((v,i)=>{
        x=left+(w-left-4)*(count-data.length+i)/(count-1);
        y=7+H*(1-v/top);
        c.lineTo(x,y);
      });
      c.strokeStyle=colors[j]; c.lineWidth=1.8;c.stroke();
      if(data.length){
        c.lineTo(x,H+7); c.lineTo(left+(w-left-4)*(count-data.length)/(count-1),H+7);
        const g=c.createLinearGradient(0,0,0,h);
        g.addColorStop(0,colors[j]+'36');g.addColorStop(1,colors[j]+'02');
        c.fillStyle=g;c.fill();
        c.beginPath();c.arc(x,y,2.8,0,tau);c.fillStyle=colors[j];c.fill();
      }
    });
  }

  let inverse;
  function scene(el,s,m){
    const {c,w,h}=surface(el);
    const k=m.full?Math.min(w,h)/2.36:Math.min(w/1.75,h/1.21);
    const ox=m.full?w/2:Math.max(.32*w,w/2-.245*k),oy=m.full?h/2:h*.79;
    const at=([x,y])=>[ox+k*x,oy-k*y];
    inverse=([x,y])=>[(x-ox)/k,(oy-y)/k];
    const line=(points,color,width=1,dash=[])=>{
      c.beginPath();points.forEach(p=>c.lineTo(...p));c.setLineDash(dash);
      c.lineWidth=width;c.strokeStyle=color;c.stroke();c.setLineDash([]);
    };
    const circle=(p,r,fill,stroke,width=1)=>{
      c.beginPath();c.arc(...p,r,0,tau);
      if(fill){c.fillStyle=fill;c.fill()}
      if(stroke){c.lineWidth=width;c.strokeStyle=stroke;c.stroke()}
    };
    const text=(p,str,color,size=11)=>{
      c.fillStyle=color;c.font=size+'px Consolas,monospace';c.fillText(str,...p);
    };
    const spacing=k<220?.2:.1;
    for(let i=-Math.ceil(w/k/spacing);i<=Math.ceil(w/k/spacing);i++){
      const x=ox+i*k*spacing;
      line([[x,0],[x,h]],i===0?'#495866':i%2?'#202831':'#28323b');
      if(i%2===0 && Math.abs(i)>0)text([x-9,oy+17],(i*spacing).toFixed(1),'#687787',10);
    }
    for(let i=-Math.ceil(h/k/spacing);i<=Math.ceil(h/k/spacing);i++){
      const y=oy-i*k*spacing;
      line([[0,y],[w,y]],i===0?'#495866':i%2?'#202831':'#28323b');
      if(i%2===0 && i)text([ox-30,y+4],(i*spacing).toFixed(1),'#73808c',10);
    }
    text([w-40,oy-9],'X (m)','#93a3b2');text([ox+9,18],'Y (m)','#93a3b2');
    if(m.reach){c.setLineDash([7,6]);circle([ox,oy],1.1*k,'#a4d4ff05','#6a8297');c.setLineDash([])}
    m.o.obstacles.forEach(({p,r},i)=>{
      const a=at(p),R=r*k;
      c.save();circle(a,R,'#ff775521',red,1.4);c.clip();
      for(let t=-2*R;t<2*R;t+=7)line([add(a,[t-R,R]),add(a,[t+R,-R])],'#ff926f55');
      c.restore();
      circle(a,3,'#321f1c',red);
      text(add(a,[-16,R+16]),'OBS '+(i+1),red,10);
    });
    const pts=s.points.map(at),end=pts[4],goal=at(m.target);
    if(m.path.length)line([...m.path,m.path[0]].map(at),'#c7f68da8',1.6,[5,5]);
    if(m.trail)line(m.history.map(d=>at(d.tip)),lime,2);
    if(m.ellipse){
      c.save();c.translate(...end);c.rotate(-s.theta);
      const [a,b]=scale(s.sigma,k*.235);
      c.beginPath();c.ellipse(0,0,a,b,0,0,tau);
      c.fillStyle='#ad87ff19';c.fill();c.strokeStyle=purple;c.lineWidth=1.5;c.stroke();
      line([[-a,0],[a,0]],'#b399ff9a',1,[4,4]);line([[0,-b],[0,b]],purple,1,[4,4]);c.restore();
    }
    if(m.ghost && s.condition<100){
      // Follow a kernel direction with a Newton correction at each substep.
      let q=m.q;
      for(let i=0;i<14;i++){
        const f=forward(q), d=Algebra.svd(f.J);
        if(d.condition>100)break;
        q=add(q,Algebra.mv(d.N,s.v[s.rank]),.04);
        q=add(q,Algebra.mv(d.pinv,add(s.tip,forward(q).tip,-1)));
      }
      const shadow=forward(q).points.map(at);
      line(shadow,blue,2,[6,4]);shadow.forEach(p=>circle(p,6,'#102635',blue));
    }
    const size=Math.min(1.3,k/325);
    if(m.ghost && s.condition>=100)text([15,43],'Posture preview unavailable near full extension',blue);
    c.lineCap='round';
    // Draw machined links in local coordinates with recessed slots.
    for(let i=0;i<4;i++){
      const [x,y]=pts[i], d=add(pts[i+1],pts[i],-1),L=norm(d)/size;
      c.save();c.translate(x,y);c.rotate(Math.atan2(d[1],d[0]));c.scale(size,size);
      const r=12-i*1.35;
      const metal=c.createLinearGradient(0,-r,0,r);
      ['#f7fcff','#ced8df','#98a7b6','#627386'].forEach((v,j)=>metal.addColorStop(j/3,v));
      line([[0,2],[L,2]],'#020509aa',2*r+6);
      line([[0,0],[L,0]],metal,2*r);
      line([[16,0],[L-15,0]],'#495a6c',r*.72);
      line([[17,0],[L-16,0]],'#24303c',r*.43);
      line([[16,-r*.73],[L-15,-r*.73]],'#ffffffae',1);
      c.restore();
    }
    for(let i=0;i<4;i++){
      const a=pts[i],r=(21-1.6*i)*size;
      if(!i){
        line([add(a,[-r*1.4,r]),add(a,[r*1.4,r])],'#97a8b7',6*size);
        for(let j=-2;j<=2;j++)line([add(a,[j*r*.55,r+4]),add(a,[j*r*.55-5,r+10])],'#7c8997',2);
      }
      circle(a,r,'#182128','#071017',3);circle(a,r*.86,'#344453','#cbd7df',2);
      circle(a,r*.67,'#0c141c','#05090d',1.5);
      c.beginPath();c.arc(...a,r*.67,-Math.PI/2,-Math.PI/2-m.q[i],m.q[i]>0);
      c.strokeStyle=blue;c.lineWidth=2.5;c.stroke();
      circle(a,r*.35,'#9bb0c2','#dae5ef');circle(a,r*.17,'#293747');
      const offset=[[-44,0],[-42,-12],[-8,-33],[-13,38]][i];
      text(add(a,scale(offset,size)),'J'+(i+1),blue,12);
    }
    circle(end,9*size,'#0a1216','#f5fbff',3);circle(end,4*size,lime);
    line([goal,end],lime,1,[3,3]);
    circle(goal,15,'#b9ff6120',lime,1.6);circle(goal,3,lime);
    for(const dir of [[1,0],[-1,0],[0,1],[0,-1]])line([add(goal,dir,10),add(goal,dir,21)],lime,1.5);
    text(add(goal,[goal[0]>w-90?-69:19,goal[1]<30?28:-18]),'TARGET',lime);
  }
  return {graph,scene,world:p=>inverse(p),lime,blue,purple,red};
})();
