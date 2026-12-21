import { createInterface } from 'node:readline';

console.log(JSON.stringify({type:'environment_ready'}));
for await (const line of createInterface({input:process.stdin})) {
  const request = JSON.parse(line);
  console.log(JSON.stringify({type:'sent',payload:request}));
  console.log(JSON.stringify({type:'received',payload:{
    requestId:request.requestId, command:request.command,
    status:request.route === 'demo-loop' ? 'accepted' : 'rejected',
  }}));
}
