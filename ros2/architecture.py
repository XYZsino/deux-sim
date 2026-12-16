"""Read-only architecture viewer. Reuse the local dashboard's live feed."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.request import urlopen

PAGE = Path(__file__).resolve().parents[1] / "docs/behavior-architecture.html"


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/":
            data, mime = PAGE.read_bytes(), "text/html"
        elif self.path == "/behavior-states.js":
            data, mime = PAGE.with_name("behavior-states.js").read_bytes(), "text/javascript"
        elif self.path == "/api/live":
            try:
                with urlopen("http://127.0.0.1:8930/api/live", timeout=1) as response:
                    data, mime = response.read(), "application/json"
            except OSError:
                self.send_error(503)
                return
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)


if __name__ == "__main__":
    ThreadingHTTPServer(("127.0.0.1", 8932), Handler).serve_forever()
