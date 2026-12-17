"""Read the plan journal and ROS status. Store heartbeat gaps separately in dashboard.sqlite3."""
import argparse
from collections import deque
from contextlib import closing
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import sqlite3
import subprocess
import threading
import time
from urllib.parse import parse_qs, urlsplit

ROOT = Path(__file__).resolve().parents[1]
TOPIC = "/deux_sim/behavior_status"
SUBSCRIBER = """
import rclpy, sys
from std_msgs.msg import String
rclpy.init()
node = rclpy.create_node("deux_behavior_dashboard")
node.create_subscription(String, sys.argv[1], lambda m: print(m.data, flush=True), 10)
rclpy.spin(node)
"""


class Monitor:
    def __init__(self, container, gaps):
        self.gaps = gaps
        self.container = container
        self.latest = None
        self.arrivals = deque(maxlen=600)
        self.lock = threading.Lock()

    def subscribe(self):
        previous = None
        while True:
            try:
                command = ["docker", "exec", self.container, "bash", "-c",
                           'source /ws/install/setup.bash && exec python3 -c "$1" "$2"',
                           "subscriber", SUBSCRIBER, TOPIC]
                with subprocess.Popen(command, stdout=subprocess.PIPE, text=True,
                                      stderr=subprocess.DEVNULL) as process:
                    for line in process.stdout:
                        try:
                            sample = json.loads(line)
                        except ValueError:
                            continue
                        now = time.time()
                        with self.lock:
                            self.latest = sample
                            if sample.get("episode_id"):
                                self.arrivals.append(now)
                        episode = sample.get("episode_id")
                        if episode:
                            if previous and previous[0] == episode and now - previous[1] > 2:
                                self.record_gap(episode, previous[1], now)
                            previous = (episode, now)
            except OSError:
                pass
            time.sleep(3)

    def record_gap(self, episode, start, end):
        try:
            with closing(sqlite3.connect(self.gaps)) as db, db:
                db.execute("CREATE TABLE IF NOT EXISTS gaps (episode TEXT, start REAL, end REAL)")
                db.execute("INSERT INTO gaps VALUES(?,?,?)", (episode, start, end))
        except sqlite3.Error as exc:
            print(f"Heartbeat gap storage unavailable: {exc}", flush=True)

    def intervals(self, episode):
        if not self.gaps.is_file():
            return []
        with closing(sqlite3.connect(self.gaps.as_uri() + "?mode=ro", uri=True)) as db:
            return db.execute("SELECT start,end FROM gaps WHERE episode=? ORDER BY start",
                              (episode,)).fetchall()

    def snapshot(self):
        with self.lock:
            return dict(sample=self.latest, arrivals=list(self.arrivals), now=time.time())


def read_history(path, episode="", after=0, before=None):
    if not path.is_file():
        return dict(episodes=[], events=[], plans=[])
    with closing(sqlite3.connect(path.as_uri() + "?mode=ro", uri=True, timeout=.3)) as db:
        db.execute("BEGIN")
        tables = {row[0] for row in db.execute("SELECT name FROM sqlite_master WHERE type='table'")}
        if "plans" not in tables:
            return dict(episodes=[], events=[], plans=[])
        if not episode:
            rows = db.execute("""SELECT episode, count(*), max(rowid) FROM plans
                                WHERE rowid < ? GROUP BY episode ORDER BY max(rowid) DESC LIMIT 50""",
                              (before or 2**63-1,))
            return dict(episodes=[dict(id=e, count=n, cursor=c) for e, n, c in rows])
        events = []
        if "execution_events" in tables:
            rows = db.execute("""SELECT id, plan, timestamp, event, data FROM execution_events
                                 WHERE episode=? AND id>? ORDER BY id LIMIT 1000""", (episode, after))
            events = [dict(id=i, plan=p, t=t, kind=k, **json.loads(data)) for i, p, t, k, data in rows]
        plans = []
        if not after or events:
            for request, snapshot in db.execute(
                    "SELECT request,snapshot FROM plans WHERE episode=? ORDER BY rowid", (episode,)):
                plan = json.loads(snapshot)
                steps = json.loads(request)[0]
                plan["steps"] = [json.loads(s)["skill"] if s.lstrip().startswith("{") else s for s in steps]
                plans.append(plan)
        return dict(events=events, plans=plans)


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        url = urlsplit(self.path)
        if url.path == "/":
            data = (ROOT / "docs/behavior-dashboard.html").read_bytes()
            mime = "text/html"
        elif url.path == "/behavior-states.js":
            data = (ROOT / "docs/behavior-states.js").read_bytes()
            mime = "text/javascript"
        elif url.path == "/api/live":
            data = json.dumps(self.server.monitor.snapshot()).encode()
            mime = "application/json"
        elif url.path == "/api/history":
            query = parse_qs(url.query)
            try:
                episode = query.get("episode", [""])[0]
                result = read_history(self.server.history, episode,
                                      int(query.get("after", [0])[0]), int(query.get("before", [0])[0]))
                if episode:
                    result["gaps"] = self.server.monitor.intervals(episode)
            except (sqlite3.Error, ValueError, KeyError, IndexError, OverflowError):
                self.send_error(503, "History unavailable")
                return
            data = json.dumps(result).encode()
            mime = "application/json"
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8930)
    parser.add_argument("--run-dir", type=Path, default=Path(os.getenv("DEUX_RUN_DIR", ROOT / "run")) / "behavior")
    parser.add_argument("--container", default=os.getenv("DEUX_ROS_CONTAINER", "deux-sim-ros"))
    args = parser.parse_args()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.history = args.run_dir.resolve() / "plans.sqlite3"
    server.monitor = Monitor(args.container, args.run_dir.resolve() / "dashboard.sqlite3")
    threading.Thread(target=server.monitor.subscribe, daemon=True).start()
    print(f"http://127.0.0.1:{server.server_port} · {server.history}", flush=True)
    server.serve_forever()
