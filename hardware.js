'use strict';
// Cabinet projection. Front faces share the solver's exact x/y coordinates.
// Screen-aligned threshold tiles keep engraved tones crisp at any zoom.
const Hardware=(()=>{
  const order=[0,8,2,10,12,4,14,6,3,11,1,9,15,7,13,5];
  const ink='#171614',paper='#ffffff';
  const textures=new Map();
  function shade(ctx,n){
    if(n===0)return paper;
    if(n===16)return ink;
    if(!textures.has(n)){
      const tile=document.createElement('canvas');
      tile.width=tile.height=8;
      const g=tile.getContext('2d');
      g.fillStyle=paper;g.fillRect(0,0,8,8);
      g.fillStyle=ink;
      order.forEach((b,i)=>{if(b<n)g.fillRect(i%4*2,Math.floor(i/4)*2,2,2)});
      textures.set(n,ctx.createPattern(tile,'repeat'));
    }
    return textures.get(n);
  }
  function draw(c,pts,k,tilt,lift){
    const size=k/600;
    const point=([x,y])=>[x/size,y/size];
    const pivots=pts.map(point);
    const [bx,by]=pivots[0];
    const depth=[.57+.18*tilt,-.38];
    const shift=([x,y],d)=>[x+d*depth[0],y+d*depth[1]];
    const path=(points,fill,width=1.7,stroke=16)=>{
      c.beginPath();
      for(const p of points)c.lineTo(p[0]*size,p[1]*size);
      finish(fill,width,stroke);
    };
    function finish(fill,width,stroke){
      if(fill!==null){c.closePath();c.fillStyle=shade(c,fill);c.fill()}
      if(width){c.lineWidth=Math.max(.75,width*size);c.strokeStyle=shade(c,stroke);c.stroke()}
    }
    const disc=([x,y],r,n,width=1.6,ry=r)=>{
      c.beginPath();c.ellipse(x*size,y*size,r*size,ry*size,0,0,Math.PI*2);finish(n,width,16);
    };
    function bolt(p,r=3){
      disc(p,r,0,1.3);disc(p,r*.46,16,0);
    }
    function prism(face,d,top=0,side=9){
      const back=face.map(p=>shift(p,d));
      path(back,side);
      face.forEach((p,i)=>{
        const j=(i+1)%face.length;
        const dx=face[j][0]-p[0],dy=face[j][1]-p[1];
        if(dx*depth[1]-dy*depth[0]<0)
          path([p,back[i],back[j],face[j]],dy>0?side:3);
      });
      path(face,top);
    }
    const rect=(x,y,w,h)=>[[x,y],[x+w,y],[x+w,y+h],[x,y+h]];
    const box=(x,y,w,h,d,n=0)=>prism(rect(bx+x,by+y,w,h),d,n);
    c.save();c.lineJoin='round';c.lineCap='round';
    // Footplate, isolation feet, drive electronics and cooling stack.
    const base=(x,y,z=0)=>shift([bx+x,by+y],z);
    path([base(-205,122),base(181,122),base(226,116,124),base(-146,116,124)],2,0);
    for(const x of [-180,106])box(x,101,39,14,35,13);
    box(-196,82,358,21,126,6);
    for(let j=0;j<4;j++){
      const a=base(-194,86+4*j);path([a,[a[0]+353,a[1]]],null,1);
    }
    for(const x of [-177,143])for(const z of [13,107])disc(base(x,82,z),7,16,1,3.3);
    for(let x=-152;x<130;x+=20)for(let z=15;z<125;z+=22)
      disc(base(x,82,z),2.8,16,0,1.5);
    box(-93,59,178,19,91,10);
    box(-83,47,163,14,87,1);
    for(let i=0;i<6;i++)box(-70-i*1.4,9+i*6,133+i*2.8,4,63,6);
    box(-66,-4,125,16,68,1);
    prism([base(-54,-3),base(-41,-36),base(35,-36),base(52,-3)],50,2);
    // Ribbed motor driver with two connector rows.
    box(-177,18,79,61,66,1);
    for(let i=0;i<9;i++)box(-173+i*8,11,4,14,60,4);
    for(let i=0;i<6;i++){
      const x=-171+i*11;
      path([base(x,32),base(x,48)],null,4);
      disc(base(x,65),4,i%2?0:16);
    }
    for(let i=0;i<3;i++){
      const a=base(-174+i*8,56);
      c.beginPath();c.moveTo(a[0]*size,a[1]*size);
      c.bezierCurveTo((bx-260-i*11)*size,(by+48)*size,(bx-197)*size,(by-53-i*10)*size,(bx-26)*size,(by-4-i*6)*size);
      c.strokeStyle=ink;c.lineWidth=5*size;c.stroke();
      c.strokeStyle=paper;c.lineWidth=1.25*size;c.stroke();
    }
    // Extruded link plates with milled recesses and vent slots.
    for(let i=0;i<4;i++){
      const [x,y]=pivots[i],end=pivots[i+1];
      const a=Math.atan2(end[1]-y,end[0]-x),u=Math.cos(a),v=Math.sin(a);
      const l=Math.hypot(end[0]-x,end[1]-y), r=[32,28,24,16][i];
      const loc=(s,t)=>[x+s*u-t*v,y+s*v+t*u];
      const plate=(start,stop,b,bevel)=>[[start,-b+bevel],[start+bevel,-b],[stop-bevel,-b],[stop,-b+bevel],[stop,b-bevel],[stop-bevel,b],[start+bevel,b],[start,b-bevel]].map(p=>loc(...p));
      const d=32-i*5;
      const body=plate(0,l,r,12);
      prism(body,d,0,11);
      path(plate(12,l-10,r-4,8),1,1);
      path(plate(r+5,l-r-1,r*.51,7),15,2);
      path(plate(r+10,l-r-6,r*.36,5),6,1);
      for(let t=r+18;t<l-r-11;t+=10)path([loc(t,-r*.32),loc(t-3,r*.32)],null,3);
      for(const sign of [-1,1]){
        path([loc(21,sign*(r-6)),loc(l-19,sign*(r-6))],null,1);
        for(const t of [r+4,l-r-4])bolt(loc(t,sign*r*.71),2.4);
      }
      // Strain-relieved parallel cables.
      if(i<3)for(let j=0;j<2;j++){
        const wire=[loc(0,-r*.8),loc(30,-r-7-j*5),loc(l-39,-r-7-j*5),loc(l,-r*.7)];
        path(wire,null,4);path(wire,null,1,0);
      }
      if(i===3){
        for(const side of [-1,1]){
          const finger=[[l-40,side*15],[l-9,side*15],[l+4,side*6],[l-2,side*4],[l-14,side*9],[l-40,side*9]];
          path(finger.map(p=>loc(...p)),3);
        }
      }
    }
    // Coaxial gearbox, knurled collar and floating inspection cover.
    for(let i=0;i<4;i++){
      const p=pivots[i],r=[48,42,36,29][i],d=38-i*5;
      for(let z=d;z>=0;z-=2)disc(shift(p,z),r,z%6===0?14:6,1.2);
      disc(p,r,1,2.5);disc(p,r*.91,0);disc(p,r*.78,11);
      const cap=shift(p,-lift[i]*38);
      if(lift[i]>.01){
        disc(p,r*.63,0);disc(p,r*.38,9);
        for(const side of [-1,1])path([[p[0]+side*r*.6,p[1]],[cap[0]+side*r*.6,cap[1]]],null,1.2);
      }
      disc(cap,r*.72,0,2);disc(cap,r*.56,4);
      const theta=Math.atan2(pivots[i+1][1]-p[1],pivots[i+1][0]-p[0]);
      for(let j=0;j<10;j++){
        const a=theta+j*Math.PI/5;
        bolt([p[0]+r*.843*Math.cos(a),p[1]+r*.843*Math.sin(a)],r*.062);
      }
      disc(cap,r*.43,16);disc(cap,r*.34,0);
      const ring=Array.from({length:6},(_,j)=>[cap[0]+r*.22*Math.cos(theta+j*Math.PI/3),cap[1]+r*.22*Math.sin(theta+j*Math.PI/3)]);
      path(ring,10);
      path([cap,[cap[0]+r*.54*Math.cos(theta),cap[1]+r*.54*Math.sin(theta)]],null,3);
    }
    c.restore();
  }
  return {draw};
})();
