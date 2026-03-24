import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
_current_dir = os.path.dirname(os.path.abspath(__file__))
_package_root = os.path.dirname(_current_dir)
_can_box_dir = os.path.join(_package_root, "can-box")
for _p in (_package_root, _can_box_dir):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from algorithm.planar_3r_kinematics import DEFAULT_MOTOR_LIMITS_DEG
from actuators import CanFeedbackClient, Controller, FoldingMechanismSolver


def _angle_diff_deg(a: float, b: float) -> float:
    da = math.radians(a - b)
    return abs(math.degrees(math.atan2(math.sin(da), math.cos(da))))


class App:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.config = {
            "l1_id": 5,
            "l2_id": 1,
            "l3_id": 2,
            "invert_l1": False,
            "invert_l2": False,
            "invert_l3": True,
            "l1_len_m": 0.3,
            "l2_len_m": 0.4,
            "l3_len_m": 0.1,
            "l1_min_deg": DEFAULT_MOTOR_LIMITS_DEG.l1[0],
            "l1_max_deg": DEFAULT_MOTOR_LIMITS_DEG.l1[1],
            "l2_min_deg": DEFAULT_MOTOR_LIMITS_DEG.l2[0],
            "l2_max_deg": DEFAULT_MOTOR_LIMITS_DEG.l2[1],
            "l3_min_deg": DEFAULT_MOTOR_LIMITS_DEG.l3[0],
            "l3_max_deg": DEFAULT_MOTOR_LIMITS_DEG.l3[1],
            "target_x_m": 0.2,
            "target_y_m": 0.57,
            "target_phi_deg": 0.0,
            "enable": True,
            "brake_release": True,
            "profile_acc_rpms": 1000.0,
            "ff_speed_rpm": 10.0,
            "timeout_sec": 20.0,
            "auto_read_current": True,
            "ignore_continuity": True,
            "singular_home_fallback": True,
            "manual_cur_l1_deg": 90.0,
            "manual_cur_l2_deg": 0.0,
            "manual_cur_l3_deg": 0.0,
            "bind_host": "0.0.0.0",
            "bind_port": 8765,
        }
        self.runtime = {
            "current_l1_deg": None,
            "current_l2_deg": None,
            "current_l3_deg": None,
            "solved_l1_deg": None,
            "solved_l2_deg": None,
            "solved_l3_deg": None,
            "within_limits": None,
            "last_message": "ready",
            "last_candidates": [],
            "last_can_result": "",
            "visual_theta1_deg": 90.0,
            "visual_theta2_deg": 0.0,
            "visual_theta3_deg": 0.0,
        }

    def _controller(self) -> Controller:
        return Controller(config=self.config.copy())

    def _apply_controller_result(self, result: dict) -> None:
        current_deg = result.get("current_deg")
        if current_deg is not None:
            self.runtime["current_l1_deg"] = current_deg[0]
            self.runtime["current_l2_deg"] = current_deg[1]
            self.runtime["current_l3_deg"] = current_deg[2]
        solved_deg = result.get("solved_deg")
        if solved_deg is not None:
            self.runtime["solved_l1_deg"] = solved_deg[0]
            self.runtime["solved_l2_deg"] = solved_deg[1]
            self.runtime["solved_l3_deg"] = solved_deg[2]
            self.runtime["visual_theta1_deg"] = solved_deg[0]
            self.runtime["visual_theta2_deg"] = solved_deg[1]
            self.runtime["visual_theta3_deg"] = solved_deg[2]
        self.runtime["within_limits"] = result.get("within_limits")
        self.runtime["last_candidates"] = result.get("candidates", [])
        self.runtime["last_message"] = result.get("message", "ready")

    def solve_only(self):
        with self.lock:
            solver = FoldingMechanismSolver(config=self.config.copy())
            sign_by_dev = solver.sign_map()
            l1_id = int(self.config["l1_id"])
            l2_id = int(self.config["l2_id"])
            l3_id = int(self.config["l3_id"])
            current_deg = None
            if bool(self.config["auto_read_current"]):
                tx_class = m_dev = tx = None
                try:
                    tx_class, m_dev, tx = CanFeedbackClient.open_device()
                    feedback = CanFeedbackClient(tx)
                    current_map = feedback.read_current_positions_via_sync(
                        [l1_id, l2_id, l3_id], sign_by_dev=sign_by_dev, timeout_sec=1.5
                    )
                    if l1_id in current_map and l2_id in current_map and l3_id in current_map:
                        current_deg = (current_map[l1_id], current_map[l2_id], current_map[l3_id])
                finally:
                    if tx_class and m_dev:
                        tx_class.close_can_device(m_dev)
            result = solver.solve(
                float(self.config["target_x_m"]),
                float(self.config["target_y_m"]),
                float(self.config["target_phi_deg"]),
                current_deg=current_deg,
            )
            self._apply_controller_result(result)
            return result

    def move(self):
        with self.lock:
            ctrl = self._controller()
            result = ctrl.move(
                float(self.config["target_x_m"]),
                float(self.config["target_y_m"]),
                float(self.config["target_phi_deg"]),
            )
            self._apply_controller_result(result)
            self.runtime["last_can_result"] = result.get("can_result", "")

    def snapshot(self):
        with self.lock:
            return {"config": self.config, "runtime": self.runtime}

    def snapshot_brief(self):
        with self.lock:
            c = self.config
            r = self.runtime
            return {
                "config": {
                    "l1_len_m": c["l1_len_m"],
                    "l2_len_m": c["l2_len_m"],
                    "l3_len_m": c["l3_len_m"],
                    "target_x_m": c["target_x_m"],
                    "target_y_m": c["target_y_m"],
                },
                "runtime": {
                    "last_message": r["last_message"],
                    "last_can_result": r["last_can_result"],
                    "visual_theta1_deg": r["visual_theta1_deg"],
                    "visual_theta2_deg": r["visual_theta2_deg"],
                    "visual_theta3_deg": r["visual_theta3_deg"],
                    "current_l1_deg": r["current_l1_deg"],
                    "current_l2_deg": r["current_l2_deg"],
                    "current_l3_deg": r["current_l3_deg"],
                    "solved_l1_deg": r["solved_l1_deg"],
                    "solved_l2_deg": r["solved_l2_deg"],
                    "solved_l3_deg": r["solved_l3_deg"],
                    "within_limits": r["within_limits"],
                },
            }

    def update_config(self, patch: dict):
        with self.lock:
            for k, v in patch.items():
                if k not in self.config:
                    continue
                if isinstance(self.config[k], bool):
                    self.config[k] = bool(v)
                elif isinstance(self.config[k], int):
                    self.config[k] = int(v)
                else:
                    self.config[k] = float(v)
            self.runtime["last_message"] = "配置已更新"

    def set_target(self, x: float, y: float):
        with self.lock:
            self.config["target_x_m"] = float(x)
            self.config["target_y_m"] = float(y)
            self.runtime["last_message"] = "目标已更新"


APP = App()


INDEX_HTML = """<!doctype html>
<html><head><meta charset="utf-8"/><title>三轴Web上位机</title>
<style>
body{font-family:Arial;margin:0;background:#111;color:#eee}
.wrap{display:flex;height:100vh}
.left{flex:3;padding:12px}
.right{flex:2;padding:12px;overflow:auto;background:#1a1f28}
canvas{width:100%;height:70vh;background:#161b22;border:1px solid #334}
input{width:95px;margin:2px;background:#0f1319;color:#eee;border:1px solid #445}
button{margin:2px;background:#2a5bd7;color:#fff;border:none;padding:6px 10px}
pre{white-space:pre-wrap;background:#0f1319;padding:8px;border:1px solid #334}
</style></head>
<body><div class="wrap"><div class="left">
<canvas id="cv" width="900" height="620"></canvas>
<div><button onclick="solve()">求解</button><button onclick="move()">下发运动</button><button onclick="refreshStateFull()">刷新配置</button></div>
<pre id="status"></pre>
</div><div class="right">
<h3>目标</h3>
X <input id="target_x_m"/> Y <input id="target_y_m"/> Phi <input id="target_phi_deg"/>
<button onclick="updateTarget()">更新目标</button>
<h3>电机与结构</h3>
L1ID <input id="l1_id"/> L2ID <input id="l2_id"/> L3ID <input id="l3_id"/><br/>
Inv1 <input id="invert_l1"/> Inv2 <input id="invert_l2"/> Inv3 <input id="invert_l3"/><br/>
L1 <input id="l1_len_m"/> L2 <input id="l2_len_m"/> L3 <input id="l3_len_m"/><br/>
L1Min <input id="l1_min_deg"/> L1Max <input id="l1_max_deg"/><br/>
L2Min <input id="l2_min_deg"/> L2Max <input id="l2_max_deg"/><br/>
L3Min <input id="l3_min_deg"/> L3Max <input id="l3_max_deg"/><br/>
Enable <input id="enable"/> Brake <input id="brake_release"/><br/>
Acc <input id="profile_acc_rpms"/> FF <input id="ff_speed_rpm"/><br/>
Timeout <input id="timeout_sec"/><br/>
AutoRead <input id="auto_read_current"/> IgnoreCont <input id="ignore_continuity"/> Fallback <input id="singular_home_fallback"/><br/>
CurL1 <input id="manual_cur_l1_deg"/> CurL2 <input id="manual_cur_l2_deg"/> CurL3 <input id="manual_cur_l3_deg"/><br/>
<button onclick="saveCfg()">保存配置</button>
<h3>状态</h3>
显示完整JSON <input id="show_full_json" value="false"/>
<pre id="json"></pre>
</div></div>
<script>
let state=null;
let pollTimer=null;
let polling=false;
const ids=["l1_id","l2_id","l3_id","invert_l1","invert_l2","invert_l3","l1_len_m","l2_len_m","l3_len_m","l1_min_deg","l1_max_deg","l2_min_deg","l2_max_deg","l3_min_deg","l3_max_deg","target_x_m","target_y_m","target_phi_deg","enable","brake_release","profile_acc_rpms","ff_speed_rpm","timeout_sec","auto_read_current","ignore_continuity","singular_home_fallback","manual_cur_l1_deg","manual_cur_l2_deg","manual_cur_l3_deg"];
async function api(path,method="GET",body=null){const r=await fetch(path,{method,headers:{"Content-Type":"application/json"},body:body?JSON.stringify(body):null});return await r.json();}
function draw(){
 if(!state) return;
 const cv=document.getElementById("cv"),ctx=cv.getContext("2d");
 ctx.clearRect(0,0,cv.width,cv.height);
 const ox=cv.width/2, oy=cv.height/2+140, s=380;
 const p=(x,y)=>[ox+x*s, oy-y*s];
 ctx.strokeStyle="#557";ctx.setLineDash([5,5]);ctx.beginPath();ctx.moveTo(0,oy);ctx.lineTo(cv.width,oy);ctx.moveTo(ox,0);ctx.lineTo(ox,cv.height);ctx.stroke();ctx.setLineDash([]);
 const c=state.config,r=state.runtime;
 const t1=(r.visual_theta1_deg??90)*Math.PI/180, t2=(r.visual_theta2_deg??0)*Math.PI/180, t3=(r.visual_theta3_deg??0)*Math.PI/180;
 const l1=Number(c.l1_len_m),l2=Number(c.l2_len_m),l3=Number(c.l3_len_m);
 const x1=l1*Math.cos(t1),y1=l1*Math.sin(t1),x2=x1+l2*Math.cos(t1+t2),y2=y1+l2*Math.sin(t1+t2),x3=x2+l3*Math.cos(t1+t2+t3),y3=y2+l3*Math.sin(t1+t2+t3);
 const p0=p(0,0),p1=p(x1,y1),p2=p(x2,y2),p3=p(x3,y3),pt=p(Number(c.target_x_m),Number(c.target_y_m));
 const line=(a,b,col,w)=>{ctx.strokeStyle=col;ctx.lineWidth=w;ctx.beginPath();ctx.moveTo(a[0],a[1]);ctx.lineTo(b[0],b[1]);ctx.stroke();}
 line(p0,p1,"#53b4ff",6); line(p1,p2,"#74d674",6); line(p2,p3,"#ffc05b",6);
 [p0,p1,p2,p3].forEach(q=>{ctx.fillStyle="#fff";ctx.beginPath();ctx.arc(q[0],q[1],4,0,Math.PI*2);ctx.fill();});
 ctx.fillStyle="#ff4e4e";ctx.beginPath();ctx.arc(pt[0],pt[1],5,0,Math.PI*2);ctx.fill();
}
function bindFull(){
 const c=state.config;
 ids.forEach(k=>{document.getElementById(k).value=String(c[k]);});
 document.getElementById("status").textContent=`${state.runtime.last_message||""}\n${state.runtime.last_can_result||""}`;
 const showJson=String(document.getElementById("show_full_json").value).toLowerCase()==="true";
 document.getElementById("json").textContent=showJson?JSON.stringify(state,null,2):JSON.stringify({config:state.config,runtime:state.runtime});
 draw();
}
function mergeBrief(brief){
 if(!state){state={config:{},runtime:{}};}
 state.config={...state.config,...brief.config};
 state.runtime={...state.runtime,...brief.runtime};
}
function bindBrief(){
 if(!state) return;
 document.getElementById("status").textContent=`${state.runtime.last_message||""}\n${state.runtime.last_can_result||""}`;
 const showJson=String(document.getElementById("show_full_json").value).toLowerCase()==="true";
 document.getElementById("json").textContent=showJson?JSON.stringify(state,null,2):JSON.stringify({runtime:state.runtime});
 draw();
}
async function refreshStateFull(){state=await api("/api/state");bindFull();}
async function refreshStateBrief(){const brief=await api("/api/state/brief");mergeBrief(brief);bindBrief();}
async function pollBrief(){
 if(polling) return;
 polling=true;
 try{await refreshStateBrief();}catch(e){}
 polling=false;
}
function startPolling(){
 if(pollTimer) clearInterval(pollTimer);
 pollTimer=setInterval(pollBrief,1200);
}
async function saveCfg(){
 const patch={}; ids.forEach(k=>{let v=document.getElementById(k).value; if(["true","false"].includes(v.toLowerCase())) v=(v.toLowerCase()==="true"); else if(v!==""&&!Number.isNaN(Number(v))) v=Number(v); patch[k]=v;});
 await api("/api/config","POST",patch); await refreshStateFull();
}
async function updateTarget(){
 const x=Number(document.getElementById("target_x_m").value), y=Number(document.getElementById("target_y_m").value);
 await api("/api/target","POST",{x,y}); await refreshStateBrief();
}
async function solve(){await api("/api/solve","POST",{}); await refreshStateBrief();}
async function move(){await api("/api/move","POST",{}); await refreshStateBrief();}
document.getElementById("cv").addEventListener("click", async (e)=>{const r=e.target.getBoundingClientRect();const ox=e.target.width/2, oy=e.target.height/2+140, s=380; const x=(e.offsetX-ox)/s, y=(oy-e.offsetY)/s; await api("/api/target","POST",{x,y}); await solve();});
refreshStateFull().then(startPolling);
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def _json(self, code, payload):
        raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def _html(self, html):
        raw = html.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        if self.path == "/":
            self._html(INDEX_HTML)
            return
        if self.path == "/api/state":
            self._json(200, APP.snapshot())
            return
        if self.path == "/api/state/brief":
            self._json(200, APP.snapshot_brief())
            return
        self._json(404, {"error": "not found"})

    def do_POST(self):
        length = int(self.headers.get("Content-Length", "0"))
        body = self.rfile.read(length) if length > 0 else b"{}"
        try:
            data = json.loads(body.decode("utf-8"))
        except Exception:
            data = {}
        if self.path == "/api/config":
            APP.update_config(data)
            self._json(200, {"ok": True})
            return
        if self.path == "/api/target":
            APP.set_target(float(data.get("x", 0.0)), float(data.get("y", 0.0)))
            self._json(200, {"ok": True})
            return
        if self.path == "/api/solve":
            APP.solve_only()
            self._json(200, {"ok": True})
            return
        if self.path == "/api/move":
            APP.move()
            self._json(200, {"ok": True})
            return
        self._json(404, {"error": "not found"})


def main():
    host = APP.config["bind_host"]
    port = int(APP.config["bind_port"])
    server = ThreadingHTTPServer((host, port), Handler)
    print(f"Web上位机已启动: http://{host}:{port}")
    server.serve_forever()


if __name__ == "__main__":
    main()
