// One ordered, persistent command stream per simulation.
function channel(){
 const socket=new WebSocket((location.protocol==='https:'?'wss://':'ws://')+location.host+'/ws');
 const waiting=[];
 const ready=new Promise((resolve,reject)=>{
  socket.onopen=resolve;socket.onerror=reject;
 });
 socket.onmessage=event=>{
  const data=JSON.parse(event.data),job=waiting.shift();
  if(data.errorMessage)job.reject(Error(data.errorMessage));else job.resolve(data);
 };
 socket.onclose=()=>{
  for(const job of waiting.splice(0))job.reject(Error('Connection closed'));
  document.body.insertAdjacentHTML('afterbegin','<p>Simulator disconnected. Restart the server and reload.</p>');
 };
 return async data=>{
  const message=JSON.stringify(data);
  await ready;
  return new Promise((resolve,reject)=>{
   socket.send(message);waiting.push({resolve,reject});
  });
 };
}
const request=channel();
let benchmarkChannel;
const benchmark=data=>(benchmarkChannel??=channel())(data);
window.addEventListener('unhandledrejection',e=>{console.error(e.reason);alert(e.reason.message||'Check simulator connection')});

const Algebra={
 add:(a,b,k=1)=>a.map((x,i)=>x+k*b[i]),scale:(v,k)=>v.map(x=>x*k),
 norm:v=>Math.hypot(...v),T:A=>A[0].map((_,i)=>A.map(r=>r[i])),
 clamp:(x,a,b)=>Math.max(a,Math.min(x,b)),rad:Math.PI/180
};
