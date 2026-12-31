"""Workspace-local identification service. Accept same-origin captures and solve in memory."""
import json, sys, tempfile, threading, traceback, hashlib, uuid
from collections import OrderedDict
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

root = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(root / "experiments"))
directory = root / "research/results/fr3-blind-two-step"
template = directory / "geometry_template.xml"
# Short-lived results only. Raw browser samples are never stored on disk.
recent = OrderedDict()
size = 20000 * 35 * 8
mutex = threading.Lock()

def checked_friction(rows):
    import numpy as np
    friction = np.asarray(rows, dtype=float)
    if (friction.shape != (7,4) or not np.isfinite(friction).all() or
            np.any(friction < 0) or np.any(friction > 100) or
            np.any(friction[:,3] < .01) or np.any(friction[:,3] > 1)):
        raise ValueError("需要七个关节的完整 Stribeck 参数")
    return friction

def fit(request, raw):
    import numpy as np
    if len(raw) != size:
        raise ValueError("需要完整的 20 秒傅里叶采集记录")
    rows = np.frombuffer(raw, dtype="<f8").reshape(20000, 35)
    if not np.isfinite(rows).all() or not np.array_equal(rows[:,28:], np.abs(rows[:,7:14])>=.05):
        raise ValueError("状态无效或滑动标记不一致")
    trace = {name: rows[:,i*7:(i+1)*7].copy() for i,name in enumerate(
        ("q_rad", "dq_rad_s", "qdd_rad_s2", "motor_nm", "sliding"))}
    trace["sliding"] = trace["sliding"].astype(bool)
    if trace["sliding"].sum()<91:
        raise ValueError("有效滑动样本不足")
    fitted = solve(request, trace)
    if fitted["info"]["sample_count"] != int(trace["sliding"].sum()):
        raise ValueError("辨识器与采集端的样本计数不一致")
    key = uuid.uuid4().hex
    fitted.update(id=key, capture=hashlib.sha256(raw).hexdigest())
    recent[key] = fitted
    while len(recent)>32:
        recent.popitem(last=False)
    return fitted

def solve(request,trace):
    import numpy as np
    from fr3_blind_two_step import fit_inertias
    kind = request["kind"]
    if kind == "linear":
        from 联合线性辨识 import fit_linear
        fitted, info = fit_linear(trace, template)
        inertia, friction = fitted[:77], fitted[77:].reshape(7,2)
        rmse = info["physical_fit_training_rmse_nm"]
    elif kind == "two":
        friction = checked_friction(request["friction"])
        inertia, info = fit_inertias(trace,friction,template)
        rmse = info["training_rmse_nm"]
    else:
        raise ValueError("未知辨识路线")
    return dict(kind=kind, friction=friction.tolist(), inertia=inertia.tolist(), info=info, rmse=rmse)

def validate(request):
    """Regenerate paired runs under the same controller and initial conditions."""
    import numpy as np
    import mujoco, pinocchio as pin
    from fr3_blind_two_step import STATE_COLUMNS
    from fr3_blind_linear import (design, TRAJECTORIES, collect, load_fourier_coefficients,
        FrictionPlant, frozen_robot, export_model, sliding_friction, score_runs)
    fits = [recent.get(request[k]) for k in ("linear", "two")]
    if not all(fits):
        raise ValueError("拟合缓存已失效，请重新运行两条辨识路线")
    if [f["kind"] for f in fits] != ["linear","two"] or fits[0]["capture"]!=fits[1]["capture"]:
        raise ValueError("两条路线需要使用相同的傅里叶采集记录")
    fourier = load_fourier_coefficients()
    models = []
    with tempfile.TemporaryDirectory() as tmp:
        for f in fits:
            p=Path(tmp)/(f["kind"]+".xml")
            inertia=np.array(f["inertia"])
            friction=np.array(f["friction"])
            if f["kind"]=="linear":
                friction=np.column_stack((friction,np.zeros(7),np.ones(7)))
            export_model(p,inertia,friction,template=template)
            models.append((FrictionPlant(*friction.T[:3],transition_speed=friction[:,3],path=p),friction,inertia))
        controller=mujoco.MjModel.from_xml_path(str(Path(tmp)/"two.xml"))
        controller.dof_damping[:]=0
        controller.dof_frictionloss[:]=0
        robot=pin.buildModelFromMJCF(str(template))
        reference=frozen_robot()
        runs=[]
        scores=[]
        replay=[]
        for spec in TRAJECTORIES[1:]:
            ref, meta=collect(reference,controller,spec,fourier)
            matrices=design(robot,*(ref[k] for k in STATE_COLUMNS))
            run={k:ref[k] for k in ("sliding","dq_rad_s")}
            diagnostics=[meta]
            for f,(plant,friction,inertia) in zip(fits,models):
                name="linear" if f["kind"]=="linear" else "two_step"
                candidate, details=collect(plant,controller,spec,fourier)
                diagnostics.append(details)
                for k in ("time_s","target_rad"):
                    np.testing.assert_array_equal(ref[k],candidate[k])
                run[name+"_error_nm"]=candidate["motor_nm"]-ref["motor_nm"]
                pred=(matrices@inertia).reshape(ref["motor_nm"].shape)+sliding_friction(ref["dq_rad_s"],friction)
                run[name+"_same_state_error_nm"]=pred-ref["motor_nm"]
            if any(d[k] for d in diagnostics for k in ("contact_steps","other_constraint_steps","torque_clipped_steps")):
                raise ValueError("验证中发生接触、额外约束或限幅")
            scores.extend(score_runs(spec.name,[run],"linear"))
            runs.append(run)
            # Display only. All scores above are computed at the original resolution.
            sample=slice(None,None,10)
            replay.append(dict(name=spec.name, time=ref["time_s"][sample].tolist(),
                q=ref["q_rad"][sample].tolist(), v=ref["dq_rad_s"][sample].tolist(),
                valid=ref["sliding"][sample].tolist(), motor=ref["motor_nm"][sample].tolist(),
                errors=[run[k+"_error_nm"][sample].tolist() for k in
                    ("linear_same_state","two_step_same_state","linear","two_step")]))
        scores.extend(score_runs("held_out_pooled",runs,"linear"))
        if len(scores)!=96 or any(row["samples"]<=0 for row in scores):
            raise ValueError("留出轨迹的有效样本不完整")
        return dict(scores=scores,replay=replay)

class Handler(SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header("Cache-Control","no-store")
        super().end_headers()
    def do_GET(self):
        if self.path != "/health":
            self.send_error(404); return
        payload=json.dumps({"connected":True,"friction_version":"fr3-stribeck-v1"}).encode()
        self.send_response(200); self.send_header("Content-Type","application/json"); self.send_header("Content-Length",str(len(payload))); self.end_headers(); self.wfile.write(payload)
    def do_POST(self):
        host=self.headers.get("Host","")
        allowed = {f"{name}:{port}" for name in ("localhost", "127.0.0.1") for port in (5173,4173,self.server.server_port,*sys.argv[3:])}
        if (self.path not in ("/fit","/validate") or self.headers.get_content_type()!=("application/octet-stream" if self.path=="/fit" else "application/json")
                or host not in allowed
                or self.headers.get("Origin")!=f"http://{host}"):
            self.send_error(403)
            return
        try:
            length=int(self.headers.get("Content-Length",0))
            training=self.path=="/fit"
            if not (length==size if training else 0<length<8192):
                raise ValueError("请求长度错误，请先完成采集")
            raw=self.rfile.read(length)
            with mutex:
                if training:
                    result=fit(json.loads(self.headers["X-Fit"]),raw)
                else:
                    result=validate(json.loads(raw))
            content=json.dumps(result,allow_nan=False).encode()
            code=200
        except Exception as err:
            traceback.print_exc()
            content=json.dumps({"error":str(err)[:250]}).encode()
            code=422
        self.send_response(code)
        self.send_header("Content-Type","application/json")
        self.send_header("Content-Length",str(len(content)))
        self.end_headers()
        self.wfile.write(content)

if __name__=="__main__":
    ThreadingHTTPServer(("127.0.0.1",int(sys.argv[2])),Handler).serve_forever()
