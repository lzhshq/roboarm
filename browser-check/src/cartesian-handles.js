import * as THREE from 'three';
import {ellipsoidRadii} from './cartesian-controller.js';
export function createCartesianHandles(scene){
  const group=new THREE.Group();
  function marker(color,r){
    const m=new THREE.Mesh(new THREE.SphereGeometry(r,18,12),
      new THREE.MeshBasicMaterial({color,depthTest:false,toneMapped:false}));
    m.renderOrder=20;group.add(m);return m;
  }
  const actual=marker(0x0878e7,.014),target=marker(0xe78a1e,.010);
  const reference=new THREE.Mesh(new THREE.RingGeometry(.008,.010,32),
    new THREE.MeshBasicMaterial({color:0xd27c15,side:THREE.DoubleSide,depthTest:false,toneMapped:false}));
  const cross=new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(-.015,0,0),new THREE.Vector3(.015,0,0),
    new THREE.Vector3(0,-.015,0),new THREE.Vector3(0,.015,0),
  ]),new THREE.LineBasicMaterial({color:0x64748b,depthTest:false}));
  reference.renderOrder=22;cross.renderOrder=19;group.add(reference,cross);
  const energy=new THREE.Group(), matrix=new THREE.Matrix4();
  const sphere=new THREE.SphereGeometry(1,24,16);
  const ellipsoid=new THREE.LineSegments(new THREE.WireframeGeometry(sphere),
    new THREE.LineBasicMaterial({color:0x087e70,transparent:true,opacity:.42,depthTest:false}));
  sphere.dispose();
  ellipsoid.renderOrder=17;energy.add(ellipsoid);
  [0xbc4358,0x237b69,0x6e57ab].forEach((color,i)=>{
    const axis=new THREE.Vector3().setComponent(i,.03);
    const line=new THREE.Line(new THREE.BufferGeometry().setFromPoints([axis.clone().negate(),axis]),
      new THREE.LineBasicMaterial({color,depthTest:false}));
    line.renderOrder=18;energy.add(line);
  });
  group.add(energy);
  const line=new THREE.Line(new THREE.BufferGeometry(),new THREE.LineBasicMaterial({color:0xe78a1e,depthTest:false}));
  const points=new THREE.BufferAttribute(new Float32Array(6),3);
  line.geometry.setAttribute('position',points);
  line.frustumCulled=false;line.renderOrder=19;group.add(line);
  group.visible=false;scene.add(group);
  const pixel=(which,c,camera)=>{
    const rect=c.getBoundingClientRect(),v=(which==='target'?target:actual).position.clone().project(camera);
    return {x:rect.left+(v.x+1)*rect.width/2,y:rect.top+(1-v.y)*rect.height/2};
  };
  return {
    pixel,
    visible:v=>{group.visible=v;},
    update(rt,tool,camera){
      const direction=rt.view==='direction',admittance=rt.view==='admittance';
      actual.position.fromArray(rt.pose.p);target.position.fromArray(rt.target);
      actual.scale.setScalar(admittance ? .34 : direction ? .27 : 1);target.scale.setScalar(direction?.32:1);
      target.visible=!admittance&&(tool==='target'||actual.position.distanceTo(target.position)>(direction?.001:.008));
      reference.visible=cross.visible=admittance;
      line.visible=!admittance;
      if(admittance){
        reference.position.copy(target.position);reference.quaternion.copy(camera.quaternion);
        cross.position.fromArray(rt.anchor);cross.quaternion.copy(camera.quaternion);
      }
      points.setXYZ(0,...rt.pose.p);points.setXYZ(1,...rt.target);points.needsUpdate=true;
      energy.visible=direction&&rt.showEllipsoid;
      if(energy.visible){
        const [a,b,c,d,e,f,g,h,i]=rt.C;
        matrix.set(a,b,c,0,d,e,f,0,g,h,i,0,0,0,0,1);
        energy.quaternion.setFromRotationMatrix(matrix);
        energy.position.fromArray(rt.target);
        ellipsoid.scale.fromArray(ellipsoidRadii(rt.K));
      }
    },
    overlay:()=>({visible:group.visible&&energy.visible,center:energy.position.toArray(),
      radii:ellipsoid.scale.toArray(),rotation:energy.quaternion.toArray()}),
    begin(e,c,camera,ray,tool,projection,say,forceCap=20){
      if(e.button!==0)return null;
      const move=tool==='target',p=pixel(move?'target':'actual',c,camera);
      // The pointer hit area is larger than the drawn handle for touch input.
      if(Math.hypot(e.clientX-p.x,e.clientY-p.y)>(e.pointerType==='touch'?24:15))return null;
      const origin=(move?target:actual).position.clone(),normal=camera.getWorldDirection(new THREE.Vector3());
      const axis=projection==='plane'?null:new THREE.Vector3().setComponent(+projection,1);
      const viewAxis=axis?.clone().addScaledVector(normal,-axis.dot(normal));
      if(viewAxis&&viewAxis.lengthSq()<.04){say('方向接近视线，请旋转视角或改用数值输入。');return null;}
      const plane=new THREE.Plane().setFromNormalAndCoplanarPoint(normal,origin),hit=new THREE.Vector3();
      if(!ray.intersectPlane(plane,hit))return null;
      return {kind:move?'cartesian-target':'cartesian-force',id:e.pointerId,
        origin,plane,hit,x:e.clientX,y:e.clientY,axis,viewAxis,normal,anchor:origin.clone(),forceCap};
    },
    move(d,e,ray,rt,running){
      const a=new THREE.Vector3();
      if(!ray.intersectPlane(d.plane,a))return;
      if(!d.active&&Math.hypot(e.clientX-d.x,e.clientY-d.y)<3)return;
      d.active=true;
      const delta=a.sub(d.hit);
      if(d.axis)delta.copy(d.axis.clone().multiplyScalar(delta.dot(d.viewAxis)/d.viewAxis.lengthSq()));
      if(d.kind==='cartesian-target'){
        const anchor=new THREE.Vector3(...rt.anchor),next=d.origin.clone().add(delta);
        next.sub(anchor).clampLength(0,.05).add(anchor);
        rt.setTarget(next.toArray(),{running});
      }else{
        d.anchor.copy(d.origin).add(delta);
        d.compute=(p)=>{
          const offset=d.anchor.clone().sub(new THREE.Vector3(...p));
          if(d.axis)offset.copy(d.axis.clone().multiplyScalar(offset.dot(d.axis)));
          else offset.addScaledVector(d.normal,-offset.dot(d.normal));
          return {F:offset.multiplyScalar(150).clampLength(0,d.forceCap).toArray(),M:[0,0,0]};
        };
        if(running)rt.force=d.compute;
      }
    },
  };
}
