# -*- coding: utf-8 -*-
"""Loopback-only offline editor / ROS console. Only the explicit start action moves."""
import argparse, datetime, io, json, os, re, signal, subprocess, sys, threading, time, zipfile, secrets, hmac
from http.cookies import SimpleCookie
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
from pathlib import Path
from urllib.parse import urlsplit, parse_qs
from plan import ROOT, normalize, compile_route


class App:
    def __init__(self, robot=False):
        self.lock = threading.RLock()
        self.robot = robot
        self.proc = None
        self.log = None
        self.task = None
        self.telemetry = {}
        self.last_error = ""
        self.bridge = None
        self.access_pin = None
        self.session_token = secrets.token_urlsafe(32)
        self.login_attempts = {}
        path = ROOT / "config/plan.json"
        self.config = normalize(
            json.loads(
                (
                    path if path.exists() else ROOT / "config/default_plan.json"
                ).read_text(encoding="utf-8")
            )
        )
        (ROOT / "web_tasks").mkdir(exist_ok=True)
        (ROOT / "data").mkdir(exist_ok=True)
        if robot:
            # Existing tested ROS adapter supplies checks and controlled release of cmd_vel.
            from robot_bridge import Bridge

            self.bridge = Bridge(self)

    def active(self):
        return self.proc is not None and self.proc.poll() is None

    def save(self, data):
        with self.lock:
            if self.active():
                raise ValueError("任务执行中不能改设置")
            clean = normalize(data)
            backup = (
                ROOT
                / "web_tasks"
                / (
                    "plan_before_"
                    + datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                    + ".json"
                )
            )
            backup.write_text(
                json.dumps(self.config, ensure_ascii=False, indent=2), encoding="utf-8"
            )
            temp = ROOT / "config/plan.tmp"
            temp.write_text(
                json.dumps(clean, ensure_ascii=False, indent=2), encoding="utf-8"
            )
            os.replace(str(temp), str(ROOT / "config/plan.json"))
            self.config = clean

    def preview(self, count=None):
        return compile_route(self.config, count)

    def start(self, count, confirmed):
        with self.lock:
            if not self.robot:
                raise ValueError("当前为离线编辑模式，不能启动车辆")
            if self.active():
                raise ValueError("任务已经在执行")
            if confirmed is not True:
                raise ValueError("请勾选现场启动确认")
            compiled = self.preview(count)
            self.bridge.check()
            stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            task = ROOT / "web_tasks" / ("task_" + stamp)
            task.mkdir()
            snapshot = task / "route.json"
            snapshot.write_text(
                json.dumps(compiled, ensure_ascii=False, indent=2), encoding="utf-8"
            )
            stop = ROOT / "STOP_REQUEST"
            if stop.exists():
                stop.unlink()
            self.telemetry = {}
            self.last_error = ""
            self.task = task
            self.log = (task / "runner.log").open("wb")
            try:
                self.proc = subprocess.Popen(
                    [
                        sys.executable,
                        "-u",
                        str(ROOT / "run_final.py"),
                        "--route-json",
                        str(snapshot),
                        "--full",
                        "--start",
                    ],
                    cwd=str(ROOT),
                    stdin=subprocess.PIPE,
                    stdout=self.log,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
                self.proc.stdin.write(b"START\n")
                self.proc.stdin.close()
            except BaseException:
                self.log.close()
                raise
            # No browser heartbeat required: autonomous task is owned by the robot.
            return {"task": task.name, "count": count}

    def stop(self):
        with self.lock:
            if not self.robot:
                return
            (ROOT / "STOP_REQUEST").write_text("manual stop", encoding="utf-8")
            proc = self.proc
            if proc and proc.poll() is None:
                proc.send_signal(signal.SIGINT)

    def runs(self):
        out = []
        for folder in sorted((ROOT / "data").glob("course_*"), reverse=True):
            result = folder / "result.json"
            if result.exists():
                try:
                    out.append(
                        {
                            "name": folder.name,
                            "result": json.loads(result.read_text(encoding="utf-8")),
                        }
                    )
                except (ValueError, OSError):
                    pass
        return out[:40]

    def state(self):
        with self.lock:
            log = ""
            if self.task:
                try:
                    with (self.task / "runner.log").open("rb") as f:
                        f.seek(0, 2)
                        f.seek(max(0, f.tell() - 10000))
                        log = f.read().decode("utf-8", errors="replace")
                except OSError:
                    pass
            return {
                "mode": "robot" if self.robot else "offline",
                "active": self.active(),
                "config": self.config,
                "telemetry": self.telemetry,
                "telemetry_age_s": (
                    time.monotonic() - self.bridge.pose_time
                    if self.bridge and self.bridge.pose_time
                    else None
                ),
                "sensors": self.bridge.sensor_summary() if self.bridge else {},
                "log": log,
                "exit_code": self.proc.poll() if self.proc else None,
                "runs": self.runs(),
            }


class Server(ThreadingMixIn, HTTPServer):
    daemon_threads = True


def handler_for(app):
    class Handler(BaseHTTPRequestHandler):
        def authenticated(self):
            if not app.access_pin:
                return True
            try:
                c = SimpleCookie(self.headers.get("Cookie", ""))
                token = c["final_session"].value if "final_session" in c else ""
                return hmac.compare_digest(token, app.session_token)
            except Exception:
                return False

        def login_page(self):
            return self.send(
                200,
                b'<!doctype html><meta name="viewport" content="width=device-width,initial-scale=1"><title>LIMO login</title><body style="font:20px sans-serif;padding:30px"><h2>LIMO control</h2><form method="POST" action="/login"><label>Access PIN</label><p><input name="pin" type="password" inputmode="numeric" autocomplete="off" required style="font-size:24px;width:200px"></p><button style="font-size:20px">Login</button></form></body>',
                "text/html; charset=utf-8",
            )

        def log_message(self, *unused):
            pass

        def send(self, status, data, mime="application/json; charset=utf-8"):
            body = (
                data
                if isinstance(data, bytes)
                else json.dumps(data, ensure_ascii=False, allow_nan=False).encode(
                    "utf-8"
                )
            )
            self.send_response(status)
            self.send_header("Content-Type", mime)
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            try:
                if not self.authenticated():
                    if urlsplit(self.path).path.startswith("/api/"):
                        return self.send(401, {"error": "请先输入访问口令登录"})
                    return self.login_page()
                p = urlsplit(self.path)
                if p.path == "/":
                    return self.send(
                        200,
                        (ROOT / "index.html").read_bytes(),
                        "text/html; charset=utf-8",
                    )
                if p.path == "/app.js":
                    return self.send(
                        200,
                        (ROOT / "app.js").read_bytes(),
                        "application/javascript; charset=utf-8",
                    )
                if p.path == "/map.svg":
                    return self.send(
                        200, (ROOT / "map.svg").read_bytes(), "image/svg+xml"
                    )
                if p.path == "/api/status":
                    return self.send(200, app.state())
                if p.path == "/api/export":
                    return self.send(200, app.config)
                if p.path == "/api/download":
                    name = parse_qs(p.query).get("run", [""])[0]
                    if not re.fullmatch(r"course_\d{8}_\d{6}", name):
                        raise ValueError("记录名无效")
                    folder = ROOT / "data" / name
                    if not (folder / "result.json").is_file():
                        raise ValueError("记录不存在或尚未结束")
                    buf = io.BytesIO()
                    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
                        for f in folder.iterdir():
                            if f.is_file():
                                z.write(str(f), name + "/" + f.name)
                    return self.send(200, buf.getvalue(), "application/zip")
                self.send(404, {"error": "not found"})
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as e:
                self.send(400, {"error": str(e)})

        def do_POST(self):
            if self.path == "/login" and app.access_pin:
                origin = self.headers.get("Origin")
                if origin and urlsplit(origin).netloc != self.headers.get("Host"):
                    return self.send(403, {"error": "origin rejected"})
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    if not 0 < length < 200:
                        raise ValueError("invalid request")
                    attempts = app.login_attempts.setdefault(self.client_address[0], [])
                    now = time.monotonic()
                    attempts[:] = [t for t in attempts if now - t < 60]
                    if len(attempts) >= 10:
                        return self.send(429, {"error": "请一分钟后重试"})
                    pin = parse_qs(self.rfile.read(length).decode()).get("pin", [""])[0]
                    if not hmac.compare_digest(pin, app.access_pin):
                        attempts.append(now)
                        return self.send(403, {"error": "口令错误"})
                    self.send_response(303)
                    self.send_header("Location", "/")
                    self.send_header(
                        "Set-Cookie",
                        "final_session="
                        + app.session_token
                        + "; HttpOnly; SameSite=Strict; Path=/",
                    )
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                except Exception:
                    return self.send(400, {"error": "invalid login"})
            if not self.authenticated():
                return self.send(401, {"error": "请先登录"})
            if self.headers.get("X-Final-Control") != "1":
                return self.send(403, {"error": "请求被拒绝"})
            origin = self.headers.get("Origin")
            if origin and urlsplit(origin).netloc != self.headers.get("Host"):
                return self.send(403, {"error": "不同来源的控制请求被拒绝"})
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 50000:
                    raise ValueError("请求大小无效")
                body = json.loads(self.rfile.read(length).decode("utf-8"))
                if self.path == "/api/save":
                    app.save(body)
                    return self.send(200, {"saved": True})
                if self.path == "/api/preview":
                    return self.send(200, app.preview(body.get("count")))
                if self.path == "/api/check":
                    if not app.robot:
                        raise ValueError("离线模式，无车载传感器")
                    with app.lock:
                        if app.active():
                            raise ValueError("正在运行，不能重复检查或关闭发布者")
                        app.bridge.check()
                    return self.send(200, {"checked": True})
                if self.path == "/api/start":
                    return self.send(
                        200, app.start(body.get("count"), body.get("confirmed"))
                    )
                if self.path == "/api/stop":
                    app.stop()
                    return self.send(200, {"stop_requested": True})
                self.send(404, {"error": "not found"})
            except Exception as e:
                self.send(400, {"error": str(e)})

    return Handler


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", action="store_true")
    parser.add_argument("--lan", action="store_true")
    parser.add_argument("--port", type=int, default=8781)
    args = parser.parse_args()
    server = Server(
        ("0.0.0.0" if args.lan else "127.0.0.1", args.port), BaseHTTPRequestHandler
    )
    try:
        app = App(args.robot)
    except BaseException:
        server.server_close()
        raise
    if args.lan:
        pin_path = ROOT / "config/web_access_pin.txt"
        if not pin_path.exists():
            pin_path.write_text(str(secrets.randbelow(900000) + 100000))
            os.chmod(str(pin_path), 0o600)
        app.access_pin = pin_path.read_text().strip()
        if not app.access_pin:
            raise ValueError("Empty PIN")
    server.RequestHandlerClass = handler_for(app)
    if args.robot:

        def watch_ros():
            import rospy

            while not rospy.is_shutdown():
                time.sleep(1)
            server.shutdown()

        threading.Thread(target=watch_ros, daemon=True).start()
    print(
        "Final-course console http://127.0.0.1:%d — %s; opening the page does not move the robot."
        % (args.port, "ROBOT" if args.robot else "OFFLINE"),
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        app.stop()
        server.server_close()


if __name__ == "__main__":
    main()
