#!/usr/bin/env python3
"""Zero-dependency local preview server that auto-discovers, compiles, and runs real RMCS UI .cpp files."""

from __future__ import annotations

import argparse
import http.server
import json
import os
import re
import shutil
import subprocess
import threading
from pathlib import Path
from urllib.parse import urlparse

PREVIEW_DIR = Path(__file__).resolve().parent
ROOT_DIR = PREVIEW_DIR.parents[1]
WEB_DIR = PREVIEW_DIR / "web"
SHIMS_DIR = PREVIEW_DIR / "shims"
HOST_CPP = PREVIEW_DIR / "host/component_host.cpp"

UI_APP_DIR = ROOT_DIR / "rmcs_ws/src/rmcs_core/src/referee/app/ui"
CORE_SRC_DIR = ROOT_DIR / "rmcs_ws/src/rmcs_core/src"
MSGS_INC_DIR = ROOT_DIR / "rmcs_ws/src/rmcs_msgs/include"
DESC_INC_DIR = ROOT_DIR / "rmcs_ws/src/rmcs_description/include"
FAST_TF_INC_DIR = ROOT_DIR / "rmcs_ws/src/fast_tf/include"
WHEEL_LEG_DIR = CORE_SRC_DIR / "controller/chassis/wheel_leg"

CACHE_DIR = Path("/tmp/rmcs_ui_preview_cache")
EXPORT_RE = re.compile(r"PLUGINLIB_EXPORT_CLASS\s*\(\s*([^,\s]+)\s*,")


def discover_ui_files() -> list[dict[str, str]]:
    """Scan rmcs_core/src/referee/app/ui/*.cpp dynamically without manual registration."""
    items: list[dict[str, str]] = []
    if not UI_APP_DIR.exists():
        return items
    for cpp in sorted(UI_APP_DIR.glob("*.cpp")):
        text = cpp.read_text(encoding="utf-8", errors="ignore")
        match = EXPORT_RE.search(text)
        if not match:
            continue
        full_cls = match.group(1)
        short_cls = full_cls.split("::")[-1]
        items.append({
            "id": cpp.name,
            "name": f"{cpp.name} ({short_cls})",
            "class_name": full_cls,
        })
    return items


def resolve_ui_cpp(filename: str) -> Path:
    clean = Path(filename).name
    if clean != filename or not clean.endswith(".cpp"):
        raise ValueError(f"Invalid UI source filename: {filename}")
    target = UI_APP_DIR / clean
    if not target.is_file():
        raise FileNotFoundError(f"UI source file not found: {clean}")
    return target


def latest_dependency_mtime(cpp_path: Path) -> float:
    mtimes = [cpp_path.stat().st_mtime, HOST_CPP.stat().st_mtime]
    for folder in (UI_APP_DIR / "kit", UI_APP_DIR / "widget", UI_APP_DIR / "shape", SHIMS_DIR):
        if folder.exists():
            for h in folder.rglob("*.hpp"):
                mtimes.append(h.stat().st_mtime)
    return max(mtimes)


def build_component_runner(cpp_path: Path, force: bool = False) -> tuple[bool, Path, str]:
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    bin_path = CACHE_DIR / f"runner_{cpp_path.stem}"
    src_mtime = latest_dependency_mtime(cpp_path)

    if not force and bin_path.exists() and bin_path.stat().st_mtime >= src_mtime:
        return True, bin_path, "Using cached binary"

    src_text = cpp_path.read_text(encoding="utf-8", errors="ignore")
    extra_cpps: list[Path] = []
    if "wheel_leg_posture.hpp" in src_text or "support_observer.hpp" in src_text:
        extra_cpps.extend([
            WHEEL_LEG_DIR / "support_observer.cpp",
            WHEEL_LEG_DIR / "recovery.cpp",
        ])

    compiler = shutil.which("g++") or shutil.which("clang++")
    if not compiler:
        return False, bin_path, "No g++/clang++ compiler found on host."

    cmd = [
        compiler,
        "-std=c++23",
        "-O1",
        "-Wall",
        "-Wextra",
        "-Wno-packed-bitfield-compat",
        "-Wno-unused-parameter",
        f"-I{SHIMS_DIR}",
        f"-I{CORE_SRC_DIR}",
        f"-I{MSGS_INC_DIR}",
        f"-I{DESC_INC_DIR}",
        f"-I{FAST_TF_INC_DIR}",
        "-I/usr/include/eigen3",
        str(HOST_CPP),
        str(cpp_path),
        *(str(p) for p in extra_cpps),
        "-o",
        str(bin_path),
    ]
    if Path("/usr/lib/libfmt.so").exists() or Path("/usr/lib/x86_64-linux-gnu/libfmt.so").exists():
        cmd.append("-lfmt")
    else:
        cmd.insert(3, "-DFMT_HEADER_ONLY")
    print(f"Building UI preview runner for {cpp_path.name}...", flush=True)
    res = subprocess.run(cmd, capture_output=True, text=True)
    log = (res.stdout + res.stderr).strip()
    if res.returncode != 0:
        print(f"Build failed for {cpp_path.name}:\n{log}", flush=True)
        return False, bin_path, log
    print(f"Built {cpp_path.name} -> {bin_path}", flush=True)
    return True, bin_path, log or "Build succeeded"


class RunnerManager:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._active_file: str | None = None
        self._proc: subprocess.Popen[str] | None = None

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
                self._active_file = None

    def _ensure_loaded_unlocked(self, filename: str, force_rebuild: bool = False) -> str:
        cpp_path = resolve_ui_cpp(filename)
        if not force_rebuild and self._active_file == cpp_path.name and self._proc and self._proc.poll() is None:
            return "Ready"

        self._stop_unlocked()
        ok, bin_path, log = build_component_runner(cpp_path, force=force_rebuild)
        if not ok:
            raise RuntimeError(f"Compile failed for {cpp_path.name}:\n{log}")

        self._proc = subprocess.Popen(
            [str(bin_path)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        self._active_file = cpp_path.name
        return log

    def rebuild(self, filename: str) -> str:
        with self._lock:
            return self._ensure_loaded_unlocked(filename, force_rebuild=True)

    def render(self, filename: str, params: dict) -> dict:
        kv_parts = []
        for k, v in params.items():
            if k == "scene":
                continue
            if isinstance(v, bool):
                kv_parts.append(f"{k}={'1' if v else '0'}")
            else:
                safe = str(v).replace(" ", "_").replace("\n", "")
                kv_parts.append(f"{k}={safe}")
        line = " ".join(kv_parts) + "\n"

        with self._lock:
            self._ensure_loaded_unlocked(filename, force_rebuild=False)
            assert self._proc is not None and self._proc.stdin and self._proc.stdout
            self._proc.stdin.write(line)
            self._proc.stdin.flush()
            resp = self._proc.stdout.readline()
            if not resp:
                err = self._proc.stderr.read() if self._proc.stderr else ""
                self._stop_unlocked()
                raise RuntimeError(f"Preview runner exited unexpectedly: {err}")
            return json.loads(resp)


MANAGER = RunnerManager()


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
            self.send_json({"scenes": discover_ui_files()})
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
            scene = body.get("scene")
            if not scene:
                files = discover_ui_files()
                if not files:
                    self.send_json({"error": "No UI .cpp files found"}, 404)
                    return
                scene = files[0]["id"]
            try:
                frame = MANAGER.render(str(scene), body)
                self.send_json(frame)
            except Exception as exc:
                self.send_json({"error": str(exc)}, 500)
            return

        if path == "/api/rebuild":
            scene = body.get("scene")
            if not scene:
                self.send_json({"error": "Missing scene filename"}, 400)
                return
            try:
                log = MANAGER.rebuild(str(scene))
                self.send_json({"ok": True, "log": log})
            except Exception as exc:
                self.send_json({"ok": False, "error": str(exc)}, 500)
            return

        self.send_json({"error": "Unknown endpoint"}, 404)


def main() -> int:
    parser = argparse.ArgumentParser(description="RMCS C++ UI live preview server")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()

    files = discover_ui_files()
    print(f"Discovered {len(files)} UI component(s) in {UI_APP_DIR}: {[f['id'] for f in files]}")
    print(f"RMCS UI preview server listening at http://{args.host}:{args.port}/")
    server = http.server.ThreadingHTTPServer((args.host, args.port), PreviewHandler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down RMCS UI preview server.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
