"""Optional browser smoke test. Run from the project root with Python 3.10+."""
import argparse
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import threading
import webbrowser

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from workbench.server import Archive, Handler, Server, WEB


class SmokeHandler(Handler):
    def do_GET(self):
        if not self.allowed():
            return super().do_GET()
        if self.path == "/app.js":
            app = (WEB / "app.js").read_text(encoding="utf-8")
            test = (HERE / "browser_smoke.js").read_text(encoding="utf-8")
            return self.send(app + "\n;" + test, "text/javascript")
        if self.path in ("/smoke/passed", "/smoke/failed"):
            self.send({"ok": True})
            self.server.passed = self.path.endswith("/passed")
            self.server.done.set()
            return
        super().do_GET()


def main():
    parser = argparse.ArgumentParser(description="在临时数据库中检查浏览器操作")
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    with TemporaryDirectory() as folder, Server(Archive(Path(folder) / "temp.db")) as server:
        server.RequestHandlerClass = SmokeHandler
        server.done = threading.Event()
        server.passed = False
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            print(server.url, flush=True)
            if not args.no_browser:
                webbrowser.open(server.url)
            if not server.done.wait(90):
                sys.exit("Browser test timed out")
            if not server.passed:
                sys.exit("Browser test failed. See browser window.")
            print("TowLab browser smoke test passed")
        finally:
            server.shutdown()
            thread.join()


if __name__ == "__main__":
    main()
