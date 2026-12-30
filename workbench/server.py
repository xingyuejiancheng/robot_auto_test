"""Loopback-only workbench. No arbitrary paths, process launches or device writes."""
from contextlib import closing
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import sqlite3
import threading
import traceback

from .core import (MAX_RECORD, PRESETS, VERSION, example, imported, label, require,
                   run_case, scenario, strict_json, suite)
from .explore import explore

WEB = Path(__file__).with_name("web")
FILES = {"/": ("index.html", "text/html"), "/style.css": ("style.css", "text/css"),
         "/app.js": ("app.js", "text/javascript")}
HISTORY = Path("results/towlab/history.sqlite3")
LIMIT = 24


def encode(data):
    return json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":"))


def report(state):
    """A standalone, passive snapshot, even when the originating server is running."""
    html, css, js = [(WEB / filename).read_text(encoding="utf-8") for filename, _ in FILES.values()]
    payload = encode(state).replace("<", r"\u003c").replace(">", r"\u003e").replace("&", r"\u0026")
    style = '<link rel="stylesheet" href="style.css">'
    script = '<script src="app.js"></script>'
    if style not in html or script not in html or "</script" in js.lower():
        raise ValueError("离线模板不完整")
    policy = ("default-src 'none'; img-src data:; style-src 'unsafe-inline'; "
              "script-src 'unsafe-inline'; base-uri 'none'; form-action 'none'")
    html = html.replace(style, f'<meta http-equiv="Content-Security-Policy" content="{policy}"><style>{css}</style>')
    return html.replace(script, f"<script>window.OFFLINE_STATE={payload};</script>\n<script>{js}</script>")


def state(runs):
    return dict(version=VERSION, presets=PRESETS, runs=runs)


class Archive:
    """Append-only history. On upgrades retain previous results for comparison."""

    def __init__(self, path=HISTORY):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute("CREATE TABLE IF NOT EXISTS history "
                       "(id TEXT PRIMARY KEY, version TEXT, body TEXT NOT NULL)")
            db.execute("CREATE TABLE IF NOT EXISTS suites (version TEXT PRIMARY KEY)")
            if not db.execute("SELECT 1 FROM suites WHERE version=?", (VERSION,)).fetchone():
                demos = suite()
                db.execute("BEGIN IMMEDIATE")
                if db.execute("INSERT OR IGNORE INTO suites VALUES (?)", (VERSION,)).rowcount:
                    self._insert(db, demos)

    @staticmethod
    def _insert(db, runs):
        db.executemany("INSERT INTO history VALUES (?,?,?)",
                       [(r["id"], r["version"], encode(r)) for r in reversed(runs)])

    def save(self, runs):
        with closing(sqlite3.connect(self.path)) as db, db:
            self._insert(db, runs)

    def recent(self):
        with closing(sqlite3.connect(self.path)) as db:
            return [json.loads(b) for b, in db.execute(
                "SELECT body FROM history ORDER BY rowid DESC LIMIT ?", (LIMIT,))]

    def get(self, key):
        with closing(sqlite3.connect(self.path)) as db:
            result = db.execute("SELECT body FROM history WHERE id=?", (key,)).fetchone()
            return json.loads(result[0]) if result else None


def campaign(body):
    seed, count = body.get("seed"), body.get("count")
    name = label(body.get("name", "扰动试验"), 80)[:45]
    cfg, expected = scenario(body.get("config")), body.get("expected")
    last = None

    def runner(item):
        nonlocal last
        last = run_case(item, expected, f"{name} · {seed}")
        return last

    summary = explore(cfg, expected, seed, count, runner)
    require(last is not None, "本批次无结果")
    runs = [last]
    if summary["first"] is not None:
        runs = [run_case(summary["first"], expected, f"{name} · {seed} 首例")]
        if summary["first"] != summary["minimized"]:
            runs.insert(0, run_case(summary["minimized"], expected, f"{name} · {seed} 简化"))
    for r in runs:
        r["exploration"] = summary
    return dict(summary, runs=runs)


class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = False

    def __init__(self, archive, port=0):
        self.archive = archive
        self.busy = threading.Lock()
        super().__init__(("127.0.0.1", port), Handler)
        self.authorities = {f"{host}:{self.server_port}" for host in ("127.0.0.1", "localhost")}
        self.url = f"http://127.0.0.1:{self.server_port}"


class Handler(BaseHTTPRequestHandler):
    server_version = "TowLab"
    timeout = 20

    def send(self, data, mime="application/json", code=200, filename=None):
        payload = (encode(data) if mime == "application/json" else data).encode()
        self.send_response(code)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; "
                         "object-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
        if filename:
            self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def allowed(self):
        host, origin = self.headers.get("Host"), self.headers.get("Origin")
        return host in self.server.authorities and origin in (None, "http://" + host)

    def do_GET(self):
        if not self.allowed():
            return self.send({"error": "仅允许本机同源访问"}, code=403)
        archive = self.server.archive
        if self.path in FILES:
            filename, mime = FILES[self.path]
            return self.send((WEB / filename).read_text(encoding="utf-8"), mime)
        if self.path == "/api/state":
            return self.send(state(archive.recent()))
        if self.path == "/api/example.json":
            return self.send(example(), filename="towlab-example.json")
        if self.path == "/report.html":
            return self.send(report(state(archive.recent())), "text/html", filename="towlab-report.html")
        match = re.fullmatch(r"/api/runs/([0-9a-f]{32})\.json", self.path)
        if match:
            record = archive.get(match[1])
            if record:
                return self.send(record, filename=f"run-{match[1]}.json")
        self.send({"error": "未找到记录或资源"}, code=404)

    def do_POST(self):
        if not self.allowed():
            return self.send({"error": "仅允许本机同源访问"}, code=403)
        if self.path not in ("/api/run", "/api/explore", "/api/import"):
            return self.send({"error": "未知操作"}, code=404)
        if self.headers.get_content_type() != "application/json" or "Transfer-Encoding" in self.headers:
            return self.send({"error": "仅支持 JSON"}, code=415)
        if not self.server.busy.acquire(False):
            return self.send({"error": "已有任务运行中，请稍后再试"}, code=409)
        try:
            length = int(self.headers.get("Content-Length", 0))
            if length <= 0 or length > (MAX_RECORD if self.path == "/api/import" else 32768):
                return self.send({"error": "请求体为空或过大"}, code=413)
            data = strict_json(self.rfile.read(length))
            require(isinstance(data, dict), "请提交 JSON 对象")
            if self.path == "/api/import":
                result = imported(data)
            elif self.path == "/api/run":
                result = run_case(data.get("config"), data.get("expected"), data.get("name", "自定义牵引"))
            else:
                result = campaign(data)
            self.server.archive.save(result["runs"] if self.path == "/api/explore" else [result])
            self.send(result)
        except (ValueError, KeyError) as exc:
            self.send({"error": str(exc)[:200]}, code=400)
        except (ConnectionError, TimeoutError):
            self.close_connection = True
        except Exception:
            traceback.print_exc()
            self.send({"error": "运行异常，请检查本机日志"}, code=500)
        finally:
            self.server.busy.release()
