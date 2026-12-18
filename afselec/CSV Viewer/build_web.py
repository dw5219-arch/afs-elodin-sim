"""
Build the web viewer into web/dist: the page (web/), the shared Python core (afs_core/) and the
firmware column layouts (firmware_headers.json, read from ../Code/MainSoftware/Main/src).

    py build_web.py            build web/dist
    py build_web.py --serve    build, then serve it on http://localhost:8000
    py build_web.py --watch    build, then rebuild whenever afs_core/, web/ or the firmware changes
                               (VS Code: the "Go Live" button serves web/dist and reloads on rebuild)

GitHub Actions runs the same script on every push to master and publishes web/dist to GitHub Pages,
so the website always runs the Python you last committed.
"""
from __future__ import annotations

import argparse
import functools
import http.server
import json
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(HERE, "web")
DIST = os.path.join(WEB, "dist")
sys.path.insert(0, HERE)


def version():
    try:
        sha = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=HERE, capture_output=True, text=True,
                             timeout=10).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        sha = ""
    return (sha or "local") + time.strftime(" · built %Y-%m-%d %H:%M")


def build(quiet=False):
    """Assemble the site in a temporary folder, then copy it over web/dist (changed files only, stale
    files removed), so a server watching web/dist never sees it half-built or missing."""
    from afs_core import tables

    out = DIST + ".tmp"
    if os.path.isdir(out):
        shutil.rmtree(out)
    os.makedirs(out)
    for name in os.listdir(WEB):
        src = os.path.join(WEB, name)
        if name in ("dist", "dist.tmp", "__pycache__"):
            continue
        dst = os.path.join(out, name)
        (shutil.copytree if os.path.isdir(src) else shutil.copy2)(src, dst)
    _assemble(out, tables, quiet)
    _sync(out, DIST)
    shutil.rmtree(out)


def _sync(src, dst):
    os.makedirs(dst, exist_ok=True)
    keep = set(os.listdir(src))
    for name in os.listdir(dst):
        if name not in keep:
            p = os.path.join(dst, name)
            shutil.rmtree(p) if os.path.isdir(p) else os.remove(p)
    for name in keep:
        s, d = os.path.join(src, name), os.path.join(dst, name)
        if os.path.isdir(s):
            if os.path.isfile(d):
                os.remove(d)
            _sync(s, d)
        else:
            with open(s, "rb") as fh:
                new = fh.read()
            try:
                with open(d, "rb") as fh:
                    if fh.read() == new:
                        continue
            except OSError:
                pass
            with open(d, "wb") as fh:
                fh.write(new)


def _assemble(DIST, tables, quiet):
    py = os.path.join(DIST, "py")
    os.makedirs(os.path.join(py, "afs_core"))
    files = []
    for name in sorted(os.listdir(os.path.join(HERE, "afs_core"))):
        if name.endswith(".py"):
            shutil.copy2(os.path.join(HERE, "afs_core", name), os.path.join(py, "afs_core", name))
            files.append(f"afs_core/{name}")
    shutil.move(os.path.join(DIST, "webapi.py"), os.path.join(py, "webapi.py"))
    files.append("webapi.py")

    fw = tables.firmware_headers()
    if fw["nav"] or fw["sensor"]:
        with open(os.path.join(py, "afs_core", "firmware_headers.json"), "w", encoding="utf-8") as fh:
            json.dump({"nav": fw["nav"], "sensor": fw["sensor"], "source": "firmware source"}, fh, indent=1)
        files.append("afs_core/firmware_headers.json")
    with open(os.path.join(py, "manifest.json"), "w", encoding="utf-8") as fh:
        json.dump({"files": files, "version": version()}, fh, indent=1)
    open(os.path.join(DIST, ".nojekyll"), "w").close()
    if not quiet:
        print(f"built web/dist ({len(files)} python files; firmware columns: "
              f"{'yes' if fw['nav'] or fw['sensor'] else 'built-in copy'})")


def _snapshot():
    """Modification times of everything the site is built from."""
    roots = [os.path.join(HERE, "afs_core"), WEB, os.path.normpath(os.path.join(HERE, "..", "Code", "MainSoftware",
                                                                                "Main", "src"))]
    out = {}
    for root in roots:
        for d, dirs, files in os.walk(root):
            dirs[:] = [x for x in dirs if x not in ("dist", "dist.tmp", "__pycache__")]
            for f in files:
                p = os.path.join(d, f)
                try:
                    out[p] = os.path.getmtime(p)
                except OSError:
                    pass
    return out


def watch():
    print("watching afs_core/, web/ and the firmware source; Ctrl+C to stop")
    last = _snapshot()
    while True:
        time.sleep(1.0)
        now = _snapshot()
        if now != last:
            last = now
            time.sleep(0.3)   # let editors finish writing
            try:
                build(quiet=True)
                print(time.strftime("%H:%M:%S"), "rebuilt web/dist")
            except Exception as exc:  # keep watching after a bad save
                print(time.strftime("%H:%M:%S"), "build failed:", exc)


class _Handler(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_message(self, *args):
        pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--serve", action="store_true", help="serve web/dist after building")
    ap.add_argument("--watch", action="store_true", help="rebuild web/dist whenever a source file changes")
    ap.add_argument("--port", type=int, default=8000)
    args = ap.parse_args()
    build()
    if args.watch and not args.serve:
        try:
            watch()
        except KeyboardInterrupt:
            pass
    if args.serve:
        handler = functools.partial(_Handler, directory=DIST)
        with http.server.ThreadingHTTPServer(("127.0.0.1", args.port), handler) as srv:
            print(f"serving http://localhost:{args.port}  (Ctrl+C to stop)")
            try:
                srv.serve_forever()
            except KeyboardInterrupt:
                pass


if __name__ == "__main__":
    main()
