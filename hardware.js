'use strict';
// Draw the four links directly between their projected joint centres.
const Hardware={
  draw(c,points,k){
    const ink='#202c3b',width=Math.max(6,Math.min(12,k*.025));
    c.save();
    c.lineJoin=c.lineCap='round';
    c.strokeStyle=ink;
    c.lineWidth=width;
    c.beginPath();
    points.forEach(([x,y])=>c.lineTo(x,y));
    c.stroke();
    for(let i=0;i<4;i++){
      const [x,y]=points[i];
      c.beginPath();
      c.arc(x,y,width*(i===0?1.2:.92),0,2*Math.PI);
      c.fillStyle='white';
      c.fill();
      c.lineWidth=width*.32;
      c.stroke();
      if(i===0){
        c.beginPath();
        c.arc(x,y,width*.48,0,2*Math.PI);
        c.fillStyle=ink;
        c.fill();
      }
    }
    c.restore();
  }
};
