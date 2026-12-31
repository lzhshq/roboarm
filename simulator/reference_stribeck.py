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
friction=json.loads((root/'simulator/friction-config.json').read_text())
static=np.array(friction['Fs']); dynamic=np.array(friction['Fc'])
np.testing.assert_array_equal(model.dof_damping,friction['B'])
delay = deque(np.zeros(7) for _ in range(3))
rows=[]
def dry():
    active=data.efc_type[:data.nefc] == mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF
    return np.bincount(data.efc_id[:data.nefc][active],weights=data.efc_force[:data.nefc][active],minlength=7)
for command in json.load(sys.stdin):
    delay.append(np.array(command));data.ctrl[:]=delay.popleft()
    bound=dynamic+(static-dynamic)*np.exp(-np.abs(data.qvel/friction['vs'])**friction['exponent'])
    model.dof_frictionloss[:]=bound
    mujoco.mj_forward(model,data)
    mujoco.mj_step(model,data)
    rows.append([data.time,*command,*data.qfrc_actuator,*data.qpos,*data.qvel,*data.qacc,*dry(),*bound.tolist()])
json.dump(rows,sys.stdout,allow_nan=False)
