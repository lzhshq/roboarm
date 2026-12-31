export const catalog = [
 ['运动学',[['关节操控','joint-control','2 ms 位置伺服'],['正运动学'],['Jacobian 与奇异性'],['IK 对比']]],
 ['零空间',[['固定末端调肘'],['关节居中']]],
 ['动力学',[['正动力学'],['RNEA 逆动力学'],['重力补偿','gravity','1 ms · Stribeck'],['摩擦与外力']]],
 ['参数辨识',[['傅里叶激励','id-fourier','20 s 本轮采集'],['摩擦辨识','id-friction','七轴 Stribeck 扫速'],['动力学参数集辨识','id-fit','联合线性 / 两步法'],['辨识效果验证','id-validation','三轨迹留出'],['实测验证','id-measured','只读报告']]],
 ['阻抗控制',[['关节阻抗','joint-impedance','1 ms · Stribeck'],['笛卡尔阻抗','cartesian-impedance','推动末端 · 方向柔顺 · 姿态柔顺'],['接触扰动']]],
 ['导纳控制',[['外力输入','admittance','1 ms · 单轴推拉'],['虚拟质量与阻尼','admittance-compare','同力 A/B'],['接触与跟踪','admittance-contact','自由空间 / 虚拟弹性面'],['阻抗与导纳对照','admittance-controllers','固定目标 / 移动目标']]],
];
export const experiments=new Map(catalog.flatMap(([topic,items])=>items.filter(x=>x[1]).map(([name,key,condition])=>[key,{key,name,topic,condition}])));
