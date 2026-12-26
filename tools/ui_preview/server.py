#!/usr/bin/env python3
"""Zero-dependency local preview server that executes the real C++ RMCS UI 0x0301 pipeline."""

from __future__ import annotations

import argparse
import http.server
import json
import os
import shutil
import subprocess
import threading
from pathlib import Path
from urllib.parse import urlparse

PREVIEW_DIR = Path(__file__).resolve().parent
ROOT_DIR = PREVIEW_DIR.parents[1]
WEB_DIR = PREVIEW_DIR / "web"
SRC_CPP = PREVIEW_DIR / "scenes/preview_main.cpp"
INCLUDE_DIR = ROOT_DIR / "rmcs_ws/src/rmcs_core/src"
BIN_PATH = Path("/tmp/rmcs_ui_preview_runner")

SCENES = [
    {"id": "deformable_infantry", "name": "DeformableInfantry"},
]


def build_runner() -> tuple[bool, str]:
    compiler = shutil.which("g++") or shutil.which("clang++")
    if compiler:
        cmd = [
            compiler, "-std=c++23", "-O2", "-Wall", "-Wextra", "-Wno-packed-bitfield-compat",
            f"-I{INCLUDE_DIR}", str(SRC_CPP), "-o", str(BIN_PATH),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True)
        return res.returncode == 0, (res.stdout + res.stderr).strip()

    docker = shutil.which("docker")
    if docker:
        cmd = [
            docker, "exec", "rmcs_devcontainer-rmcs-develop-1", "bash", "-lc",
            "g++ -std=c++23 -O2 -Wall -Wextra -Wno-packed-bitfield-compat "
            "-I/workspaces/RMCS/rmcs_ws/src/rmcs_core/src "
            "/workspaces/RMCS/tools/ui_preview/scenes/preview_main.cpp "
            "-o /tmp/rmcs_ui_preview_runner",
        ]
        res = subprocess.run(cmd, capture_output=True, text=True)
        return res.returncode == 0, (res.stdout + res.stderr).strip()

    return False, "No available g++/clang++ compiler or Docker devcontainer found."


def make_runner_cmd() -> list[str]:
    if BIN_PATH.exists() and os.access(BIN_PATH, os.X_OK):
        return [str(BIN_PATH)]
    return ["docker", "exec", "-i", "rmcs_devcontainer-rmcs-develop-1", "/tmp/rmcs_ui_preview_runner"]


class RunnerWorker:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._proc: subprocess.Popen[str] | None = None

    def ensure_started(self) -> None:
        if self._proc is None or self._proc.poll() is not None:
            self._proc = subprocess.Popen(
                make_runner_cmd(),
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                bufsize=1,
            )

    def restart(self) -> None:
        with self._lock:
            self._stop_unlocked()
            self.ensure_started()

    def _stop_unlocked(self) -> None:
        if self._proc is not None:
            try:
                if self._proc.stdin:
                    self._proc.stdin.write("QUIT\n")
                    self._proc.stdin.flush()
                self._proc.wait(timeout=2)
            except Exception:
                self._proc.kill()
            finally:
                self._proc = None

    def render(self, params: dict) -> dict:
        kv_parts = []
        for k, v in params.items():
            if isinstance(v, bool):
                kv_parts.append(f"{k}={'1' if v else '0'}")
            else:
                safe = str(v).replace(" ", "_").replace("\n", "")
                kv_parts.append(f"{k}={safe}")
        line = " ".join(kv_parts) + "\n"

        with self._lock:
            self.ensure_started()
            assert self._proc is not None and self._proc.stdin and self._proc.stdout
            self._proc.stdin.write(line)
            self._proc.stdin.flush()
            resp = self._proc.stdout.readline()
            if not resp:
                err = self._proc.stderr.read() if self._proc.stderr else ""
                self._stop_unlocked()
                raise RuntimeError(f"C++ preview runner exited unexpectedly: {err}")
            return json.loads(resp)


WORKER = RunnerWorker()


class PreviewHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(WEB_DIR), **kwargs)

    def log_message(self, format: str, *args) -> None:  # noqa: A002
        return

    def send_json(self, data: dict, status: int = 200) -> None:
        payload = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        if path == "/api/scenes":
            self.send_json({"scenes": SCENES})
            return
        super().do_GET()

    def do_POST(self) -> None:
        path = urlparse(self.path).path
        length = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(length) if length > 0 else b"{}"
        try:
            body = json.loads(raw.decode("utf-8"))
        except Exception as exc:
            self.send_json({"error": f"Invalid request JSON: {exc}"}, 400)
            return

        if path == "/api/render":
            try:
                frame = WORKER.render(body)
                self.send_json(frame)
            except Exception as exc:
                self.send_json({"error": str(exc)}, 500)
            return

        if path == "/api/rebuild":
            ok, log = build_runner()
            if ok:
                WORKER.restart()
                self.send_json({"ok": True, "log": log or "Build succeeded"})
            else:
                self.send_json({"ok": False, "error": log}, 500)
            return

        self.send_json({"error": "Unknown endpoint"}, 404)


def main() -> int:
    parser = argparse.ArgumentParser(description="RMCS C++ UI live preview server")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()

    print("Building C++ UI preview runner...")
    ok, log = build_runner()
    if not ok:
        print("Build failed:\n" + log)
        return 1
    print(f"RMCS UI preview server listening at http://{args.host}:{args.port}/")
    server = http.server.ThreadingHTTPServer((args.host, args.port), PreviewHandler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down RMCS UI preview server.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
