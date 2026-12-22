'use strict';
const View=(()=>{
  const lime='#0076ed', blue='#0054b6', purple='#8751c6', red='#bc4e27';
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
      c.fillStyle='#777777';
      c.fillText(labels?Math.round(10**value-1):+value.toFixed(2),0,y+3);
      c.fillStyle='#88888845'; c.fillRect(left,y,w-left,1);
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
    const k=m.full?Math.min(w,h)/2.36:Math.min(w/1.65,h/1.12);
    const ox=m.full?w/2:w/2-.155*k,oy=m.full?h/2:h*.733;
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
    if(m.grid){
    const spacing=k<220?.2:.1;
    for(let i=-Math.ceil(w/k/spacing);i<=Math.ceil(w/k/spacing);i++){
      const x=ox+i*k*spacing;
      line([[x,0],[x,h]],i===0?'#8495a5':i%2?'#edf1f3':'#dfe7ef');
      if(i%2===0 && Math.abs(i)>0)text([x-9,oy+17],(i*spacing).toFixed(1),'#687787',10);
    }
    for(let i=-Math.ceil(h/k/spacing);i<=Math.ceil(h/k/spacing);i++){
      const y=oy-i*k*spacing;
      line([[0,y],[w,y]],i===0?'#8495a5':i%2?'#edf1f3':'#dfe7ef');
      if(i%2===0 && i)text([ox-30,y+4],(i*spacing).toFixed(1),'#73808c',10);
    }
    text([w-40,oy-9],'X (m)','#93a3b2');text([ox+9,18],'Y (m)','#93a3b2');
    }
    if(m.reach){c.setLineDash([7,6]);circle([ox,oy],1.1*k,'#a4d4ff05','#6a8297');c.setLineDash([])}
    m.o.obstacles.forEach(({p,r},i)=>{
      const a=at(p),R=r*k;
      c.save();circle(a,R,'#fff',red,1.4);c.clip();
      for(let t=-2*R;t<2*R;t+=7)line([add(a,[t-R,R]),add(a,[t+R,-R])],'#bb552c70');
      c.restore();
      circle(a,3,'#fff',red);
      text(add(a,[-16,R+16]),'OBS '+(i+1),red,10);
    });
    const pts=s.points.map(at),end=pts[4],goal=at(m.target);
    if(m.path.length)line([...m.path,m.path[0]].map(at),'#0078ea95',1.6,[5,5]);
    if(m.trail)line(m.history.map(d=>at(d.tip)),lime,2);
    if(m.ellipse){
      c.save();c.translate(...end);c.rotate(-s.theta);
      const [a,b]=scale(s.sigma,k*.235);
      c.beginPath();c.ellipse(0,0,a,b,0,0,tau);
      c.fillStyle='#925cf514';c.fill();c.strokeStyle=purple;c.lineWidth=1.5;c.stroke();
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
      line(shadow,blue,2,[6,4]);shadow.forEach(p=>circle(p,6,'#fff',blue));
    }
    Hardware.draw(c,pts,k,m.tilt,m.lift);
    if(m.grid || m.hover>=0){
      pts.slice(0,4).forEach((p,i)=>{
        const offset=[[-.12,-.065],[-.11,-.08],[.05,-.11],[.06,.082]][i];
        if(m.grid || m.hover===i)text(add(p,offset,k),'J'+(i+1)+'  '+(m.q[i]/Algebra.rad).toFixed(1)+'°',blue,12);
      });
    }
    circle(end,6,'#fff',lime,2);
    line([goal,end],lime,1,[3,3]);
    circle(goal,15,'#0076ed14',lime,1.6);circle(goal,3,lime);
    for(const dir of [[1,0],[-1,0],[0,1],[0,-1]])line([add(goal,dir,10),add(goal,dir,21)],lime,1.5);
    text(add(goal,[goal[0]>w-90?-69:19,goal[1]<30?28:-18]),'TARGET',lime);
  }
  return {graph,scene,world:p=>inverse(p),lime,blue,purple,red};
})();
