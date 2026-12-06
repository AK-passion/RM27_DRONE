#!/usr/bin/env python3
"""只读局域网诊断服务器，不提供控制或任意文件访问接口。"""
import argparse
import json
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

parser = argparse.ArgumentParser()
parser.add_argument("--bind", default="127.0.0.1")
parser.add_argument("--port", type=int, default=8080)
parser.add_argument("--dir", default="/dev/shm/rm27_debug")
args = parser.parse_args()
root = Path(args.dir)
page = Path(__file__).with_name("index.html")


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        path = urlsplit(self.path).path
        try:
            if path == "/":
                self.reply(page.read_bytes(), "text/html; charset=utf-8")
            elif path == "/state":
                file = root / "state.json"
                data = json.loads(file.read_text())
                data["age_s"] = max(0, time.time() - file.stat().st_mtime)
                self.reply(json.dumps(data).encode(), "application/json")
            elif path == "/image":
                file = root / "preview.jpg"
                if time.time() - file.stat().st_mtime > 2:
                    self.send_error(503)
                else:
                    self.reply(file.read_bytes(), "image/jpeg")
            else:
                self.send_error(404)
        except (OSError, ValueError):
            self.send_error(503)

    def reply(self, data, kind):
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    print(f"Read-only dashboard: http://{args.bind}:{args.port}", flush=True)
    ThreadingHTTPServer((args.bind, args.port), Handler).serve_forever()
