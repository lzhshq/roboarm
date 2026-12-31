// Row-major matrices; all Cartesian vectors are expressed in world axes.
export const identity = [1,0,0, 0,1,0, 0,0,1];
export const zero3 = () => [0,0,0];
export const dot = (a,b) => a.reduce((sum,x,i)=>sum+x*b[i],0);
export const difference = (a,b) => a.map((x,i)=>x-b[i]);
export const norm = (a) => Math.hypot(...a);
const cross = ([x,y,z],[a,b,c]) => [y*c-z*b,z*a-x*c,x*b-y*a];
const T = (A) => A.map((_,i)=>A[(i%3)*3+Math.floor(i/3)]);
export const multiply = (A,B) => A.map((_,i)=>{
  const r=Math.floor(i/3)*3, c=i%3;
  return A[r]*B[c]+A[r+1]*B[c+3]+A[r+2]*B[c+6];
});
export function rotationLog(Rd,R) {
  const M=multiply(Rd,T(R));
  // A quaternion formed from the largest component stays well conditioned at π.
  const d=[1+M[0]+M[4]+M[8],1+M[0]-M[4]-M[8],
    1-M[0]+M[4]-M[8],1-M[0]-M[4]+M[8]];
  const k=d.indexOf(Math.max(...d)), s=2*Math.sqrt(d[k]);
  let [w,x,y,z]=[
    [s/4,(M[7]-M[5])/s,(M[2]-M[6])/s,(M[3]-M[1])/s],
    [(M[7]-M[5])/s,s/4,(M[1]+M[3])/s,(M[2]+M[6])/s],
    [(M[2]-M[6])/s,(M[1]+M[3])/s,s/4,(M[5]+M[7])/s],
    [(M[3]-M[1])/s,(M[2]+M[6])/s,(M[5]+M[7])/s,s/4],
  ][k];
  if (w<0) { w=-w; x=-x; y=-y; z=-z; }
  const n=Math.hypot(x,y,z), scale=n<1e-12 ? 2 : 2*Math.atan2(n,w)/n;
  return [x*scale,y*scale,z*scale];
}
export function station(data, siteId) {
  const p=Array.from(data.site_xpos.slice(siteId*3,siteId*3+3));
  const R=Array.from(data.site_xmat.slice(siteId*9,siteId*9+9));
  const axes=data.xaxis, anchors=data.xanchor, qvel=data.qvel;
  const Jw=Array.from({length:7},(_,i)=>Array.from(axes.slice(i*3,i*3+3)));
  const Jv=Jw.map((axis,i)=>cross(axis,difference(p,anchors.subarray(i*3,i*3+3))));
  const velocity=(J)=>zero3().map((_,a)=>J.reduce((s,col,j)=>s+col[a]*qvel[j],0));
  return {p,R,Jv,Jw,v:velocity(Jv),w:velocity(Jw)};
}
export const wrenchTorque = (s,F,M) => s.Jv.map((col,j)=>dot(col,F)+dot(s.Jw[j],M));
export function directional(C,g,x) {
  const local=T(C);
  const scaled=g.map((v,i)=>v*dot(local.slice(i*3,i*3+3),x));
  return scaled.map((_,i)=>dot(C.slice(i*3,i*3+3),scaled));
}
export const elasticEnergy=0.04;
export const ellipsoidRadii=K=>K.map(k=>Math.sqrt(2*elasticEnergy/k));
export const idealDisplacement=(C,K,F)=>directional(C,K.map(k=>1/k),F);
export const principalComponents=(C,x)=>[0,1,2].map(i=>dot([C[i],C[i+3],C[i+6]],x));
export function worldRotation(axis,radians){
  const c=Math.cos(radians),s=Math.sin(radians);
  if(axis===0)return [1,0,0,0,c,-s,0,s,c];
  if(axis===1)return [c,0,s,0,1,0,-s,0,c];
  return [c,-s,0,s,c,0,0,0,1];
}
export const worldZAxes=degrees=>worldRotation(2,degrees*Math.PI/180);
export function cartesianControl(s,{target,Rd,C=identity,K,D,kr,dr}) {
  const e=difference(target,s.p), eR=rotationLog(Rd,s.R);
  const spring=directional(C,K,e), damping=directional(C,D,s.v).map(x=>-x);
  const F=spring.map((x,i)=>x+damping[i]), M=eR.map((x,i)=>kr*x-dr*s.w[i]);
  return {e,eR,F,M,spring,damping,torque:wrenchTorque(s,F,M)};
}
// Pivots of the 6x6 Gram matrix; used to stop an invalid experiment, not to invert J.
export function independentDirections({Jv,Jw}) {
  const columns=Jv.map((v,i)=>[...v,...Jw[i]]);
  const A=Array.from({length:6},(_,i)=>Array.from({length:6},(_,j)=>
    columns.reduce((s,c)=>s+c[i]*c[j],0)));
  for(let k=0;k<6;k++){
    if (!(A[k][k]>1e-8)) return false;
    for(let i=k+1;i<6;i++) {
      const q=A[i][k]/A[k][k];
      for(let j=k+1;j<6;j++) A[i][j]-=q*A[k][j];
    }
  }
  return true;
}
