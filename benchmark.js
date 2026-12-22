const R=require('./controller');
for(const [q,goal] of [[R.initial(),[.67,.46]],[[0,.00001,0,0],[.8,.1]]]){
  console.log({q,goal});
  console.table(R.benchmark(q,goal,R.defaults()).map(({trace,...metrics})=>metrics));
}
