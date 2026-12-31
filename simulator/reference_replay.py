"""Workspace-local native reference. Friction/delay algorithm follows main's FrankaTwinBare.
No runtime dependency on the main worktree. Model and profile come from this workspace.
"""
import json
from pathlib import Path
import sys
from collections import deque
import mujoco
import numpy as np
root = Path(__file__).resolve().parents[1]
profile = json.loads((root/'browser-check/public/fr3-torque-verification.json').read_text())
model = mujoco.MjModel.from_xml_path(str(root/'browser-check/public/fr3-torque.xml'))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key('home').id)
static = np.array(profile['static_friction_nm'])
dynamic = np.array(profile['dynamic_friction_nm'])
delay = deque(np.zeros(7) for _ in range(3))
rows=[]
def dry():
    active=data.efc_type[:data.nefc] == mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF
    return np.bincount(data.efc_id[:data.nefc][active],weights=data.efc_force[:data.nefc][active],minlength=7)
for command in json.load(sys.stdin):
    delay.append(np.array(command));data.ctrl[:]=delay.popleft()
    sticking=np.ones(7,dtype=bool)
    for _ in range(8):
        model.dof_frictionloss[:]=np.where(sticking,static,dynamic)
        mujoco.mj_forward(model,data)
        release=sticking & (np.abs(dry()) >= static-1e-6)
        if not release.any():break
        sticking[release]=False
    mujoco.mj_step(model,data)
    rows.append([data.time,*command,*data.qfrc_actuator,*data.qpos,*data.qvel,*data.qacc,*dry(),*sticking.astype(int).tolist()])
json.dump(rows,sys.stdout,allow_nan=False)
