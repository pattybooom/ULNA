// Column-major matrices for the view only. Python owns IK and motor commands.
export const identity = () => [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1];
export function multiply(a,b) {
  const c = new Array(16).fill(0);
  for (let j=0;j<4;j++) for(let i=0;i<4;i++) for(let k=0;k<4;k++) c[j*4+i]+=a[k*4+i]*b[j*4+k];
  return c;
}
export function transforms(q) {
  const ts=[identity()], zs=[44,70,210,330,396.5];
  for(let i=0;i<5;i++) {
    const a=q[i]*Math.PI/180,c=Math.cos(a),s=Math.sin(a),z=zs[i];
    const m=i===0||i===4 ? [c,s,0,0,-s,c,0,0,0,0,1,0,0,0,0,1] : [c,0,-s,0,0,1,0,0,s,0,c,0,-s*z,0,z-c*z,1];
    ts.push(multiply(ts.at(-1),m));
  }
  return ts;
}
export function perspective(aspect) {
  const f=1/Math.tan(Math.PI/8),n=1,r=4000;
  return [f/aspect,0,0,0,0,f,0,0,0,0,(r+n)/(n-r),-1,0,0,2*r*n/(n-r),0];
}
const norm=v=> {const l=Math.hypot(...v);return v.map(x=>x/l);};
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
export function camera(yaw,elevation,distance) {
  const target=[30,0,205], eye=[target[0]+distance*Math.cos(elevation)*Math.cos(yaw),distance*Math.cos(elevation)*Math.sin(yaw),target[2]+distance*Math.sin(elevation)];
  const z=norm(eye.map((v,i)=>v-target[i])),x=norm(cross([0,0,1],z)),y=cross(z,x),dot=v=>-v.reduce((a,b,i)=>a+b*eye[i],0);
  return [x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,dot(x),dot(y),dot(z),1];
}
