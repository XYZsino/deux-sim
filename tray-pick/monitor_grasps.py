"""Show the first collection worker's actual sampled poses using the ZED2i camera."""
import argparse
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import threading
import time

import mujoco as mj
from PIL import Image

from collect_grasps import ROOT, build_sim

root = ROOT/"run/pick_fixed_wrist_seed0"
page = """<!doctype html><html lang="ko"><meta charset="utf-8"><title>DEUX 수집 현황</title>
<style>body{max-width:840px;margin:4vh auto;padding:1em;font:18px system-ui;color:#17202a;background:#f6f8fa}img{width:100%;background:#ddd;aspect-ratio:4/3}#count{font-weight:bold}</style>
<h1>DEUX 실시간 수집</h1><p id="count"></p><p id="desc">워커 연결 중</p><img id="cam" alt="워커 1의 ZED2i 정면 영상">
<script>async function tick(){try{let s=await(await fetch('/status')).json();
count.textContent='저장 완료 '+s.counts.reduce((a,b)=>a+b,0)+' / '+s.goal+(s.counts.length>1?' · 회차별 '+s.counts.join(' / '):'');
desc.textContent=s.counts.reduce((a,b)=>a+b,0)===s.goal?'수집 완료 · 마지막 수신 프레임':(Date.now()/1000-s.time>3?'마지막 수신':'실시간')+(s.stage?' · '+s.stage:'')+' · 워커 1 · 에피소드 '+s.episode+' · '+s.target+(s.row?' · '+(s.row==='back'?'뒷줄':'앞줄')+' '+(s.column==='center'?'중앙':'오른쪽'):'')+' · '+(s.hand==='left'?'왼손':'오른손')+' · 시도 '+s.attempt+(s.lateral_cm===undefined?'':' · 접근 '+(s.lateral_cm>0?'왼쪽 '+s.lateral_cm+' cm':s.lateral_cm<0?'오른쪽 '+(-s.lateral_cm)+' cm':'중앙'))+' · 프레임 '+s.frame;
if(cam.dataset.seq!=s.time){cam.src='/frame?t='+s.time;cam.dataset.seq=s.time}}catch{}setTimeout(tick,250)}tick()</script></html>"""
latest = None


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        data = latest
        if self.path == "/":
            body, kind = page.encode(), "text/html; charset=utf-8"
        elif data and self.path == "/status":
            body, kind = data[0], "application/json"
        elif data and self.path.startswith("/frame?"):
            body, kind = data[1], "image/jpeg"
        else:
            self.send_error(503 if not data else 404)
            return
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass


def main():
    global latest
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, default=root)
    parser.add_argument("--goal", type=int, default=1800)
    parser.add_argument("--port", type=int, default=8927)
    parser.add_argument("--camera", default="zed2i_left")
    parser.add_argument("--box-shift-right", type=float, default=0.)
    args = parser.parse_args()
    rounds = 3 if args.goal == 1800 and args.run == root else 1
    sim = build_sim(args.box_shift_right)
    solver = sim.pipeline.solver
    d = mj.MjData(solver.mj_model)
    state = sim.model.state()
    camera = sim._camera_for(args.camera)
    if args.camera == "packing":
        camera = camera.scaled(800, 500)
    renderer = sim.make_renderer("tiled", cameras=[camera], channels=["rgb"])
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    last = counted = 0
    counts = [0]*rounds
    try:
        while True:
            time.sleep(.12)
            if time.monotonic()-counted > 2:
                counts = [0]*rounds
                for file in (args.run/"replays").glob("*/*.npz"):
                    counts[(int(file.stem)-1)//600 if rounds == 3 else 0] += 1
                counted = time.monotonic()
                if latest:
                    status = dict(json.loads(latest[0]), counts=counts)
                    latest = json.dumps(status).encode(), latest[1]
            try:
                snapshot = json.loads((args.run/"live.json").read_text())
            except FileNotFoundError:
                continue
            if snapshot["time"] == last:
                continue
            last = snapshot["time"]
            d.qpos[:] = snapshot.pop("qpos")
            mj.mj_forward(solver.mj_model, d)
            solver._update_newton_state(sim.model, state, d, state)
            pixels = renderer.render(state)[camera.name]["rgb"][..., :3]
            from robosimstudio_real2sim_agent.stills import to_uint8
            output = io.BytesIO()
            Image.fromarray(to_uint8(pixels)).save(output, "JPEG", quality=85)
            latest = json.dumps(dict(snapshot, counts=counts, goal=args.goal)).encode(), output.getvalue()
    finally:
        server.server_close()
        renderer.close()
        sim.close()


if __name__ == "__main__":
    main()
