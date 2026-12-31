import source from './friction-config.json' with {type:'json'};
export const frictionConfig = Object.freeze({...source,
  Fc:Object.freeze([...source.Fc]), Fs:Object.freeze([...source.Fs]), B:Object.freeze([...source.B])});
export function frictionBounds(velocity, config=frictionConfig) {
  return Array.from(velocity,(v,j)=>config.Fc[j]+(config.Fs[j]-config.Fc[j])*Math.exp(-(Math.abs(v/config.vs)**config.exponent)));
}
export function updateFriction(model,velocity) {
  const values=frictionBounds(velocity);
  model.dof_frictionloss.set(values);
  return values;
}
export function checkFrictionModel(model) {
  if(model.nv!==7||Math.abs(model.opt.timestep-.001)>1e-12)throw Error('需要七轴 1 ms 模型');
  for(let j=0;j<7;j++)if(Math.abs(model.dof_damping[j]-frictionConfig.B[j])>1e-12)throw Error('黏性阻尼配置不一致');
}
