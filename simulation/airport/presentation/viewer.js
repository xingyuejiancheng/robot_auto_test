const surface=$('scene'),gl=surface.getContext('webgl',{antialias:true})
let tailView=false
let sceneView=!!gl,render3,az=-1.1,el=.54,dist=53,closeup=false,anchor
function displayMode(){
 surface.style.display=sceneView?'block':'none'
 $('map').style.display=sceneView?'none':'block'
 $('switch').textContent=sceneView?'切换俯视图':gl?'切换三维图':'当前设备仅支持俯视图'
}
displayMode()
for(const id of ["front","whole","switch","path"])$(id).disabled=!gl
$('switch').onclick=()=>{sceneView=gl&&!sceneView;displayMode();draw()}
$('rear').onclick=()=>{tailView=true;closeup=false;dist=32;el=.95;az=.35;sceneView=!!gl;displayMode();draw()}
$('front').onclick=()=>{tailView=false;closeup=true;dist=11;el=.26;az=-1.82;sceneView=!!gl;displayMode();draw()}
$('whole').onclick=()=>{tailView=false;closeup=false;dist=53;el=.54;az=-1.1;sceneView=!!gl;displayMode();draw()}
surface.onpointerdown=e=>{surface.setPointerCapture(e.pointerId);anchor=[e.clientX,e.clientY]}
surface.onpointerup=surface.onpointercancel=()=>anchor=null
surface.onpointermove=e=>{if(anchor){az-=(e.clientX-anchor[0])*.009;el=Math.max(.07,Math.min(1.56,el+(e.clientY-anchor[1])*.009));anchor=[e.clientX,e.clientY];draw()}}
surface.onwheel=e=>{e.preventDefault();dist=Math.max(6,Math.min(160,dist*Math.exp(.001*e.deltaY)));draw()}
if(gl){
 const prog=gl.createProgram()
 function shader(type,src){
  let s=gl.createShader(type);gl.shaderSource(s,src);gl.compileShader(s)
  if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s))
  gl.attachShader(prog,s)
 }
 shader(gl.VERTEX_SHADER,`attribute vec3 pos,n;
 uniform vec3 offset,size,target,right,up,eye;
 uniform vec2 turn;
 uniform float distanceCam,shadow;
 varying vec3 normal;varying float depth;
 void main(){
 mat3 rot=mat3(turn.x,turn.y,0.,-turn.y,turn.x,0.,0.,0.,1.);
 vec3 v=rot*(pos*size)+offset-target;normal=rot*n;
 if(shadow>.5){v.xy-=vec2(.32,-.5)*(v.z+target.z);v.z=.022-target.z;normal=vec3(0.,0.,1.);}
 depth=distanceCam-dot(v,eye);
 gl_Position=vec4(1.36*dot(v,right),2.42*dot(v,up),1.001*depth-.4,depth);
 }`)
 shader(gl.FRAGMENT_SHADER,`precision mediump float;
 uniform vec3 color; varying vec3 normal; varying float depth;
 void main(){float sun=dot(normalize(normal),normalize(vec3(.35,-.65,1.)));
 vec3 c=color*(.69+.33*max(sun,0.)+.09*normal.z);
 gl_FragColor=vec4(mix(c,vec3(.66,.8,.89),smoothstep(45.,230.,depth)*.68),1.);}`)
 gl.linkProgram(prog);gl.useProgram(prog);gl.enable(gl.DEPTH_TEST)
 const u=Object.fromEntries(['shadow','offset','size','color','target','right','up','eye','distanceCam','turn'].map(n=>[n,gl.getUniformLocation(prog,n)]))
 const a=gl.getAttribLocation(prog,'pos'),b=gl.getAttribLocation(prog,'n')
 gl.enableVertexAttribArray(a);gl.enableVertexAttribArray(b)
 function upload(data){
  const buf=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buf);gl.bufferData(gl.ARRAY_BUFFER,data,gl.STATIC_DRAW)
  return [buf,data.byteLength/24]
 }
 const cube=[]
 for(let i=0;i<3;i++)for(let sign of [-1,1])for(let j of [0,1,2,1,2,3]){
  const v=[0,0,0],n=[0,0,0];n[i]=sign;v[i]=sign*.5;v[(i+1)%3]=(j&1)-.5;v[(i+2)%3]=(j>>1)-.5;cube.push(...v,...n)
 }
 const block=upload(new Float32Array(cube)),parts=data.apron
 const assets=Object.entries(data.meshes).map(([name,[bytes,color]])=>[name,upload(Uint8Array.from(atob(bytes),c=>c.charCodeAt(0))),color])
 const C=Math.cos,S=Math.sin
 const tire=[]
 for(let j=0;j<32;j++){
  const a=j*Math.PI/16,b=(j+1)*Math.PI/16
  for(let [u,i] of [[a,1],[b,1],[a,-1],[a,-1],[b,1],[b,-1]])tire.push(C(u),i,S(u),C(u),0,S(u))
  for(let i of [-1,1])tire.push(0,i,0,0,i,0,C(a),i,S(a),0,i,0,C(b),i,S(b),0,i,0)
 }
 const wheelMesh=upload(new Float32Array(tire))
 function item([buf,count],offset,size,color,yaw=0){
  gl.bindBuffer(gl.ARRAY_BUFFER,buf);gl.vertexAttribPointer(a,3,gl.FLOAT,false,24,0);gl.vertexAttribPointer(b,3,gl.FLOAT,false,24,12)
  gl.uniform3fv(u.offset,offset);gl.uniform3fv(u.size,size);gl.uniform3fv(u.color,color);gl.uniform2f(u.turn,C(yaw),S(yaw));gl.drawArrays(gl.TRIANGLES,0,count)
 }
 render3=(p,f)=>{
  const [x,y,t,hx,hy,cupYaw,nx,ny,jet]=p
  const dir=az+jet
  gl.clearColor(.66,.8,.89,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT)
  gl.uniform3f(u.eye,C(el)*C(dir),C(el)*S(dir),S(el))
  gl.uniform3f(u.right,-S(dir),C(dir),0)
  gl.uniform3f(u.up,-S(el)*C(dir),-S(el)*S(dir),C(el))
  gl.uniform1f(u.distanceCam,dist)
  gl.uniform3fv(u.target,tailView?[nx-33*C(jet),ny-33*S(jet),1]:closeup?[x,y,1.15]:[nx-11*C(jet),ny-11*S(jet),2])
  for(let args of parts[r.case])item(block,...args)
  if($('path').checked){
   gl.uniform1f(u.shadow,0)
   for(let i=1;i<reference.length;i+=2){
    const [x0,y0]=reference[i-1], [x1,y1]=reference[i]
    item(block,[(x0+x1)/2,(y0+y1)/2,.035],[Math.hypot(x1-x0,y1-y0),.19,.01],[.17,.96,.84],Math.atan2(y1-y0,x1-x0))
   }
  }
  if(r.pushback&&f){
   gl.uniform1f(u.shadow,0)
   const color=f.hold?[1,.22,.12]:[.15,.78,.9]
   const mark=(dx,dy,length,width)=>item(block,
    [nx+dx*C(jet)-dy*S(jet),ny+dx*S(jet)+dy*C(jet),.055],
    [length,width,.04],color,jet)
   for(const [cx,cy,length,width] of protectionAreas){
    for(const side of [-1,1]){
     mark(cx+side*length/2,cy,.14,width)
     mark(cx,cy+side*width/2,length,.14)
    }
   }
   if($('path').checked){
    for(const [gx,gy] of r.gearReference)item(block,[gx,gy,.05],[.24,.24,.04],[.42,.55,1])
    for(const [gx,gy] of f.prediction)item(block,[gx,gy,.09],[.32,.32,.06],[1,.58,.04])
   }
  }
  const dark=[.055,.07,.08],yellow=[1,.58,.04]
  for(const shadow of [1,0]){
  gl.uniform1f(u.shadow,shadow)
  for(let [name,buf,color] of assets){
   item(buf,[nx+5*C(jet),ny+5*S(jet),0],[1,1,1],shadow?[.085,.12,.15]:color,Math.PI+jet)
  }
  const local=(dx,dy,z)=>[x+dx*C(t)-dy*S(t),y+dx*S(t)+dy*C(t),z]
  for(const [pos,size,color] of data.body)item(block,local(...pos),size,shadow?[.085,.12,.15]:color,t)
  for(const side of [-1,1]){
   for(const dx of [0,2.36]){
    const yaw=t+(dx&&f?(f.frontAngles?.[side===1?0:1]??f.steering):0)
    item(wheelMesh,local(dx,side*1.06,.445),[.445,.155,.445],dark,yaw)
    item(wheelMesh,local(dx,side*1.06,.445),[.26,.16,.26],[.55,.66,.7],yaw)
   }
   item(wheelMesh,local(-1.64,side*.425,.51),[.33,.11,.33],dark,t)
  }
  }
  if(f)for(const [px,py] of f.people){
   item(block,[px,py,1.14],[.42,.52,.65],[1,.4,.04])
   item(block,[px,py,1.62],[.28,.28,.31],yellow)
   for(let j of [-1,1]){
     const swing=r.case==='crossing'&&px>0&&p[0]>94&&py<r.goal[1]+26?Math.sin(f.time*7):0
     item(block,[px+j*.13,py+.13*j*swing,.4],[.18,.28,.8],dark)
     item(block,[px+j*.28,py-.12*j*swing,1.13],[.11,.17,.52],[.98,.66,.34])
   }
  }
 }
}
