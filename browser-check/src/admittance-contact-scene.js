import * as THREE from 'three';
import {elasticPlane} from './admittance-contact-runtime.js';

function label(text,color){
  const canvas=document.createElement('canvas');
  canvas.width=256;canvas.height=84;
  const ctx=canvas.getContext('2d');
  ctx.fillStyle='#f8fbffff';ctx.roundRect(3,5,250,74,19);ctx.fill();
  ctx.font='600 43px system-ui';ctx.fillStyle=color;
  ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText(text,128,43);
  const texture=new THREE.CanvasTexture(canvas);
  texture.colorSpace=THREE.SRGBColorSpace;
  const sprite=new THREE.Sprite(new THREE.SpriteMaterial({map:texture,depthTest:false,depthWrite:false,transparent:true}));
  sprite.scale.set(.105,.0345,1);sprite.renderOrder=15;
  return sprite;
}

export function createContactScene(scene){
  const group=new THREE.Group();group.visible=false;scene.add(group);
  const wall=new THREE.Group();group.add(wall);
  const grid=new THREE.GridHelper(.22,8,0x6d91ab,0x9ab4ca);
  grid.rotation.z=Math.PI/2;
  grid.material.transparent=true;grid.material.opacity=.58;grid.material.depthWrite=false;
  wall.add(grid);
  const fill=new THREE.Mesh(new THREE.PlaneGeometry(.22,.22),new THREE.MeshBasicMaterial({
    color:0x93bfdb,transparent:true,opacity:.10,side:THREE.DoubleSide,depthWrite:false,
  }));
  fill.rotation.y=Math.PI/2;wall.add(fill);
  function force(sign,color,text){
    const direction=new THREE.Vector3(sign,0,0);
    const arrow=new THREE.ArrowHelper(direction,new THREE.Vector3(),.1,color,.020,.011);
    for(const part of [arrow.line,arrow.cone]){
      part.material.depthTest=false;part.material.depthWrite=false;part.renderOrder=12;
    }
    const title=label(text,color);
    group.add(arrow,title);
    return (p,value)=>{
      arrow.visible=title.visible=Math.abs(value)>1e-8;
      if(!arrow.visible)return;
      const length=.025+Math.abs(value)*.009;
      arrow.position.set(...p);arrow.setLength(length,.018,.013);
      title.position.copy(arrow.position).addScaledVector(direction,length);
      title.position.z+=.028;
    };
  }
  const push=force(1,'#176951','推力'),reaction=force(-1,'#a63e85','反力');
  return {update(rt,active){
    group.visible=active;
    if(!active)return;
    wall.visible=rt.surface;
    wall.position.set(...rt.anchor);wall.position.x+=elasticPlane.d;
    push(rt.pose.p,rt.appliedContact?.push??0);
    reaction(rt.pose.p,rt.appliedContact?.reaction??0);
  }};
}
