import * as THREE from 'three';

const axisVector=i=>new THREE.Vector3().setComponent(i,1);
const colors=[0xc34951,0x288275,0x5365bb];
const signedAngle=(a,b,n)=>Math.atan2(n.dot(a.clone().cross(b)),a.dot(b));
const clamp=(n,l)=>Math.max(-l,Math.min(l,n));
const makeLine=(points,color,material,extra)=>{
  const line=new THREE.Line(new THREE.BufferGeometry().setFromPoints(points),
    new material({color,depthTest:false,depthWrite:false,toneMapped:false,...extra}));
  line.computeLineDistances();
  return line;
};
export function createAttitudeHandles(parent){
  const group=new THREE.Group(),actual=new THREE.Group(),desired=new THREE.Group();
  const ringRadius=.085, ring=new THREE.Group(),matrix=new THREE.Matrix4();
  const segments=64;
  const points=Array.from({length:segments+1},(_,i)=>{
    const a=i*2*Math.PI/segments;return new THREE.Vector3(Math.cos(a)*ringRadius,Math.sin(a)*ringRadius,0);
  });
  const ringLine=makeLine(points,0xc87520,THREE.LineBasicMaterial,{});
  ringLine.renderOrder=22;ring.add(ringLine);
  const arrow=makeLine([new THREE.Vector3(.012,ringRadius-.012,0),points[16],new THREE.Vector3(.012,ringRadius+.012,0)],
    0xc87520,THREE.LineBasicMaterial,{});
  arrow.renderOrder=23;ring.add(arrow);
  function axes(object,len,dashed){
    colors.forEach((color,i)=>{
      const axis=makeLine([new THREE.Vector3(),axisVector(i).multiplyScalar(len)],color,
        dashed?THREE.LineDashedMaterial:THREE.LineBasicMaterial,dashed?{dashSize:.009,gapSize:.005}:{});
      axis.renderOrder=dashed?23:24;
      object.add(axis);
    });
  }
  axes(actual,.068,false);axes(desired,.10,true);
  group.add(actual,desired,ring);group.visible=false;parent.add(group);
  const pose=(object,p,[a,b,c,d,e,f,g,h,i])=>{
    object.position.fromArray(p);
    matrix.set(a,b,c,0,d,e,f,0,g,h,i,0,0,0,0,1);
    object.quaternion.setFromRotationMatrix(matrix);
  };
  function projectedRing(c,camera,index){
    const rect=c.getBoundingClientRect();
    const v=points[index%segments].clone().applyQuaternion(ring.quaternion).add(ring.position).project(camera);
    return {x:rect.left+(v.x+1)*rect.width/2,y:rect.top+(1-v.y)*rect.height/2};
  }
  return {
    update(rt,tool,visible){
      group.visible=visible;
      if(!group.visible)return;
      pose(actual,rt.pose.p,rt.pose.R);pose(desired,rt.target,rt.Rd);
      ring.visible=tool==='target'||tool==='couple';
      if(!ring.visible)return;
      ring.position.fromArray(tool==='target'?rt.target:rt.pose.p);
      ring.quaternion.setFromUnitVectors(axisVector(2),axisVector(rt.attitudeAxis));
      const color=tool==='target'?0xc87520:0x057f8e;
      ringLine.material.color.setHex(color);arrow.material.color.setHex(color);
    },
    sample:(c,camera,index)=>projectedRing(c,camera,index),
    preview:(drag)=>drag?.kind==='cartesian-couple'&&drag.active?drag.compute().M:null,
    begin(e,c,camera,ray,tool,rt,say){
      if(e.button!==0||!ring.visible)return null;
      const threshold=e.pointerType==='touch'?18:12;
      if(!points.some((_,i)=>{const p=projectedRing(c,camera,i);return Math.hypot(p.x-e.clientX,p.y-e.clientY)<=threshold;}))return null;
      const n=axisVector(rt.attitudeAxis);
      if(Math.abs(ray.direction.dot(n))<.14){
        say('旋转环接近侧视。旋转相机使环张开，或用角度按钮设置目标。');return null;
      }
      const center=new THREE.Vector3().fromArray(tool==='target'?rt.target:rt.pose.p);
      const plane=new THREE.Plane().setFromNormalAndCoplanarPoint(n,center),hit=new THREE.Vector3();
      if(!ray.intersectPlane(plane,hit))return null;
      const rayStart=hit.sub(center);
      if(rayStart.length()<ringRadius*.24)return null;
      return {kind:tool==='target'?'cartesian-rotation':'cartesian-couple',id:e.pointerId,
        center,plane,n,lastDirection:rayStart.normalize(),angle:0,axis:rt.attitudeAxis,base:rt.Rd,
        x:e.clientX,y:e.clientY};
    },
    move(d,e,ray,rt,running,say){
      const hit=new THREE.Vector3();
      if(!ray.intersectPlane(d.plane,hit))return;
      const v=hit.sub(d.center);
      if(v.length()<ringRadius*.20||(!d.active&&Math.hypot(e.clientX-d.x,e.clientY-d.y)<3))return;
      d.active=true;v.normalize();
      d.angle=clamp(d.angle+signedAngle(d.lastDirection,v,d.n),d.kind==='cartesian-rotation'?Math.PI/9:Math.PI/2);
      d.lastDirection=v;
      if(d.kind==='cartesian-rotation'){
        if(!rt.rotateTarget(d.base,d.axis,d.angle))say('目标姿态相对 home 限于 20°，请缩小转角。');
      }else{
        d.compute=()=>({F:[0,0,0],M:d.n.clone().multiplyScalar(clamp(d.angle*4,2)).toArray()});
        if(running)rt.force=d.compute;
      }
    },
  };
}
