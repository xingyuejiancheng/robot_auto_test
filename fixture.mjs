let input = '';
for await (const chunk of process.stdin) input += chunk;
const request = JSON.parse(input);
const transport = process.argv[2];
console.log(JSON.stringify({ type: 'sent', transport, payload: request }));
await new Promise(done => setTimeout(done, 100));
const payload = {
  requestId: request.requestId, command: request.command,
  status: request.command === 'start' && request.route === 'demo-loop' ? 'accepted' : 'rejected',
};
console.log(JSON.stringify({ type: 'received', transport, payload }));
