#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
实验七：电脑上位机（串口 <-> HTTP 网关）
=====================================================================
职责：
  1. 独占打开 USART1 的 USB 串口桥，后台线程持续读取并按 LF 组包；
  2. 解析 HELLO / ENV / ERR / ACK / TIME 文本消息；
  3. 缓存"最新有效样本 + 电脑收到它的时间"，历史最多 180 条，重启清空；
  4. 提供 HTTP 服务（默认监听 0.0.0.0:8765）：
       GET  /            手机页面
       GET  /api/data    缓存与状态快照（网页每秒轮询）
       POST /api/sync    安排校时任务，立即返回 202（只表示排队）
  5. 校时事务：先用 7 个 0xFF 探测并恢复接收边界，再发真正的 7 字节
     电脑本地日期时间，只采用实际日期包的 TIME 确认；总时限 3 秒。

依赖：pip install pyserial
启动：py server.py --list
      py server.py --port COM4 --http 8765
手机：http://<电脑局域网IP>:8765/
说明：--demo 为软件模拟模式，仅用于无实板时验证网页与网络，
      返回的 JSON 中 simulated=true，不能用于实板验收。
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from collections import deque
from datetime import datetime, timedelta
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover - 仅在演示模式允许缺失
    serial = None
    list_ports = None

BASE_DIR = Path(__file__).resolve().parent
STATIC_DIR = BASE_DIR / "static"
HISTORY_MAX = 180
STALE_SECONDS = 7.0
SYNC_TIMEOUT = 3.0
ECHO_RX = False          # --echo：把设备发来的每一条原始文本行打印到终端
WEEKDAY_MON1 = ["Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday"]


# ---------------------------------------------------------------------------
# 共享状态：由串口线程写入，由 HTTP 线程读取
# ---------------------------------------------------------------------------
class State:
    def __init__(self, port: str, baud: int, simulated: bool = False):
        self.lock = threading.RLock()
        self.port = port
        self.baud = baud
        self.simulated = simulated

        self.connected = False
        self.sensor_status = "unknown"   # unknown / ok / error
        self.last_msg = ""

        self.temp = None
        self.humi = None
        self.seq = None
        self.recv_time = None            # datetime of last VALID sample
        self.last_error_time = None
        self.history = deque(maxlen=HISTORY_MAX)

        # 校时事务状态
        self.sync_state = "idle"         # idle / queued / running / success / failed
        self.sync_message = ""
        self.sync_confirmed_at = None

        # 串口线程 -> 校时线程的事件队列（ACK / TIME 行）
        self.events = deque()
        self.event_cv = threading.Condition(self.lock)

        # 串口句柄由 serial_reader 打开并发布，校时线程复用它写入。
        # 绝不能在校时线程里再次打开同一个 COM 口：Windows 下串口是独占
        # 资源，第二次 open 必然 PermissionError，表现为"校时永远失败"。
        self.ser = None
        self.ser_lock = threading.Lock()

    def clear_events(self):
        with self.event_cv:
            self.events.clear()

    def reset_on_reboot(self):
        """收到 HELLO：开发板复位，清除旧的校时成功提示。"""
        with self.lock:
            self.sync_state = "idle"
            self.sync_message = ""
            self.sync_confirmed_at = None

    def push_event(self, kind: str, value, line: str):
        with self.event_cv:
            self.events.append((kind, value, line, time.monotonic()))
            self.event_cv.notify_all()

    def pop_event(self, timeout: float):
        """等待一条事件，返回 (kind, value, line)。超时返回 None。"""
        deadline = time.monotonic() + timeout
        with self.event_cv:
            while True:
                if self.events:
                    kind, value, line, _ = self.events.popleft()
                    return kind, value, line
                remain = deadline - time.monotonic()
                if remain <= 0:
                    return None
                self.event_cv.wait(remain)

    def snapshot(self) -> dict:
        with self.lock:
            now = datetime.now()
            age = None
            if self.recv_time is not None:
                age = max(0.0, (now - self.recv_time).total_seconds())
            stale = bool(age is None or age > STALE_SECONDS)

            hist = []
            for item in self.history:
                hist.append({
                    "t": item["t"].strftime("%H:%M:%S"),
                    "temp": item["temp"],
                    "humi": item["humi"],
                })

            return {
                "ok": True,
                "server_time": now.strftime("%Y-%m-%d %H:%M:%S"),
                "simulated": self.simulated,
                "connected": self.connected,
                "stale": stale,
                "age_seconds": round(age, 1) if age is not None else None,
                "sensor_status": self.sensor_status,
                "temp": self.temp,
                "humi": self.humi,
                "seq": self.seq,
                "recv_time": self.recv_time.strftime("%H:%M:%S") if self.recv_time else None,
                "history": hist,
                "history_count": len(hist),
                "serial": {"port": self.port, "baud": self.baud},
                "sync": {
                    "state": self.sync_state,
                    "message": self.sync_message,
                    "confirmed_at": self.sync_confirmed_at,
                },
                "last_msg": self.last_msg,
            }


# ---------------------------------------------------------------------------
# 串口读取线程
# ---------------------------------------------------------------------------
def parse_line(state: State, line: str):
    """解析一条 LF 结束的消息；所有字段都做合法性检查。"""
    line = line.strip("\r")
    if not line:
        return
    parts = line.split(",")
    kind = parts[0]
    now = datetime.now()

    with state.lock:
        state.last_msg = line

    if kind == "HELLO":
        state.reset_on_reboot()
        return

    if kind == "ENV":
        # ENV,<seq>,<temp>,<humi>,OK
        if len(parts) != 5 or parts[4] != "OK":
            return
        try:
            seq = int(parts[1])
            temp = float(parts[2])
            humi = float(parts[3])
        except ValueError:
            return
        if not (math.isfinite(temp) and math.isfinite(humi)):
            return
        if not (-40.0 <= temp <= 125.0 and 0.0 <= humi <= 100.0):
            return
        with state.lock:
            state.temp = temp
            state.humi = humi
            state.seq = seq
            state.recv_time = now
            state.sensor_status = "ok"
            state.history.append({"t": now, "temp": temp, "humi": humi})
        return

    if kind == "ERR":
        # ERR,DHT11,<status> —— 保留上次有效读数与时间，只标记错误
        with state.lock:
            state.sensor_status = "error"
            state.last_error_time = now
        return

    if kind == "ACK":
        # ACK,<count> —— 文本行，不能按旧版单字节读取
        if len(parts) == 2:
            state.push_event("ACK", parts[1], line)
        return

    if kind == "TIME":
        # TIME,OK / TIME,INVALID
        result = parts[1] if len(parts) == 2 else "INVALID"
        state.push_event("TIME", result, line)
        return


def serial_reader(state: State, stop_evt: threading.Event):
    """持续读串口；断线后定期重连同一端口（端口名变化需重启服务并指定新端口）。"""
    if serial is None:
        return

    while not stop_evt.is_set():
        try:
            with serial.Serial(state.port, state.baud, timeout=0.2) as ser:
                with state.lock:
                    state.connected = True
                    state.ser = ser
                buffer = bytearray()
                while not stop_evt.is_set():
                    try:
                        chunk = ser.read(256)
                    except serial.SerialException:
                        break
                    if not chunk:
                        continue
                    buffer.extend(chunk)
                    while b"\n" in buffer:
                        raw, _, buffer = buffer.partition(b"\n")
                        try:
                            line = raw.decode("ascii", errors="ignore")
                        except Exception:
                            continue
                        if ECHO_RX:
                            print(f"[rx] {line}", flush=True)
                        try:
                            parse_line(state, line)
                        except Exception as exc:
                            print(f"[warn] parse failed: {line!r} ({exc})", flush=True)
        except (serial.SerialException, OSError) as exc:
            with state.lock:
                state.connected = False
                state.ser = None
                state.sensor_status = "unknown"
            print(f"[serial] {state.port} unavailable: {exc}; retry in 1s", flush=True)
            stop_evt.wait(1.0)
        else:
            with state.lock:
                state.ser = None

    with state.lock:
        state.connected = False
        state.ser = None


def demo_reader(state: State, stop_evt: threading.Event):
    """软件模拟：明确标记为 simulated=true，仅用于网页/网络联调，不能实板验收。"""
    with state.lock:
        state.connected = True
        state.simulated = True
    seq = 0
    while not stop_evt.is_set():
        stop_evt.wait(2.0)
        if stop_evt.is_set():
            break
        # 可复现的正弦变化，不是随机数据
        t = time.monotonic()
        temp = round(22.0 + 2.0 * math.sin(t / 30.0), 1)
        humi = round(55.0 + 6.0 * math.sin(t / 45.0 + 1.0), 1)
        seq += 1
        now = datetime.now()
        with state.lock:
            state.temp = temp
            state.humi = humi
            state.seq = seq
            state.recv_time = now
            state.sensor_status = "ok"
            state.history.append({"t": now, "temp": temp, "humi": humi})
    with state.lock:
        state.connected = False


# ---------------------------------------------------------------------------
# 校时事务：0xFF 探测 -> 恢复边界 -> 真正日期 -> 只认实际包的 TIME
# ---------------------------------------------------------------------------
def ack_index_at_time(state: State, deadline: float):
    """
    等待本阶段第一个 TIME 事件，返回其出现前的 ACK 条数 N（1..7），
    以及 TIME 结果。超时返回 (None, None)。
    """
    acks = 0
    while time.monotonic() < deadline:
        ev = state.pop_event(max(0.0, deadline - time.monotonic()))
        if ev is None:
            break
        kind, value, _ = ev
        if kind == "ACK":
            acks += 1
        elif kind == "TIME":
            return acks, value
    return None, None


def perform_sync(state: State, deadline: float):
    """在串口独占的校时线程中执行；返回 (成功?, 说明)。"""
    if serial is None:
        return False, "未安装 pyserial，无法访问串口"

    # 复用 serial_reader 已经打开的句柄，不再第二次 open 同一个 COM 口。
    with state.lock:
        ser = state.ser
        connected = state.connected
    if ser is None or not connected:
        return False, "串口未连接，无法校时"

    def send(data: bytes) -> bool:
        try:
            with state.ser_lock:
                ser.write(data)
            return True
        except Exception as exc:          # 拔出 USB 等
            print(f"[sync] write failed: {exc}", flush=True)
            return False

    # 丢掉校时之前残留的 ACK/TIME 事件，避免污染本次计数
    state.clear_events()

    try:
        # 阶段 1：7 个 0xFF 探测。0xFF 在每个字段都非法，必然 TIME,INVALID，
        # 不会写入一个"混合日期"。
        probe_time = time.monotonic()
        if not send(b"\xff" * 7):
            return False, "串口写入失败（设备可能已拔出）"
        n, result = ack_index_at_time(state, min(deadline, probe_time + 1.0))
        if n is None:
            return False, "探测阶段未收到 TIME 响应"
        if result != "INVALID":
            return False, f"探测阶段预期 INVALID，实际 {result}"

        # 阶段 2：补发 N % 7 个 0xFF 清空下一包边界。
        # 探测用掉 7 字节，设备残留 7-N 字节；再补 N 字节刚好凑满一整包。
        pad = n % 7
        if pad:
            if not send(b"\xff" * pad):
                return False, "串口写入失败（设备可能已拔出）"
            ack_index_at_time(state, min(deadline, time.monotonic() + 0.5))
            # 补齐阶段的 INVALID 属于正常步骤，不作为校时失败。

        # 阶段 3：重新读取电脑当前本地时间，发送真正的 7 字节日期包。
        now = datetime.now()
        week = now.isoweekday()          # 1=Monday .. 7=Sunday
        payload = bytes([
            now.year % 100, now.month, now.day, week,
            now.hour, now.minute, now.second,
        ])
        if not send(payload):
            return False, "串口写入失败（设备可能已拔出）"

        # 只采用实际日期包的确认：数满 7 条 ACK 后的第一条 TIME。
        acks = 0
        while time.monotonic() < deadline:
            ev = state.pop_event(max(0.0, deadline - time.monotonic()))
            if ev is None:
                break
            kind, value, _ = ev
            if kind == "ACK":
                acks += 1
            elif kind == "TIME":
                if acks < 7:
                    # 这是补齐阶段的迟到的 INVALID，不是本次实际包的确认
                    continue
                if value == "OK":
                    return True, now.strftime("%Y-%m-%d %H:%M:%S")
                return False, "开发板拒绝了该日期包（TIME,INVALID）"
        return False, "等待实际日期包确认超时（HTTP 202 不代表校时成功）"
    except Exception as exc:
        return False, f"校时过程中出错：{exc}"


def sync_worker(state: State, stop_evt: threading.Event):
    """单线程处理排队的校时任务，避免多个请求争用串口。"""
    while not stop_evt.is_set():
        with state.lock:
            if state.sync_state != "queued":
                state.event_cv.wait_for(lambda: state.sync_state == "queued" or stop_evt.is_set(), 0.2)
                continue
            state.sync_state = "running"
            state.sync_message = "正在探测并恢复接收边界…"

        deadline = time.monotonic() + SYNC_TIMEOUT
        ok, message = perform_sync(state, deadline)

        with state.lock:
            state.sync_state = "success" if ok else "failed"
            state.sync_message = message
            state.sync_confirmed_at = datetime.now().strftime("%Y-%m-%d %H:%M:%S") if ok else None
        stop_evt.wait(0.2)


# ---------------------------------------------------------------------------
# HTTP 服务
# ---------------------------------------------------------------------------
def make_handler(state: State):
    class Handler(BaseHTTPRequestHandler):
        server_version = "Lab7SerialWeb/1.0"

        def log_message(self, fmt, *args):
            print("[http] " + (fmt % args), flush=True)

        def _send(self, code, body: bytes, content_type: str, extra=None):
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            if extra:
                for k, v in extra.items():
                    self.send_header(k, v)
            self.end_headers()
            if self.command != "HEAD":
                self.wfile.write(body)

        def _json(self, obj, code=200):
            body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self._send(code, body, "application/json; charset=utf-8")

        def do_GET(self):
            path = urlparse(self.path).path
            if path == "/api/data":
                self._json(state.snapshot())
                return
            if path in ("/", "/index.html"):
                f = STATIC_DIR / "index.html"
                if f.exists():
                    self._send(200, f.read_bytes(), "text/html; charset=utf-8")
                else:
                    self._send(500, b"missing static/index.html", "text/plain; charset=utf-8")
                return
            if path.startswith("/static/"):
                name = path[len("/static/"):]
                if "/" in name or "\\" in name:
                    self._send(403, b"forbidden", "text/plain")
                    return
                f = STATIC_DIR / name
                if f.exists():
                    ext = f.suffix.lower()
                    ct = {".css": "text/css; charset=utf-8",
                          ".js": "application/javascript; charset=utf-8",
                          ".png": "image/png", ".svg": "image/svg+xml"}.get(ext, "application/octet-stream")
                    self._send(200, f.read_bytes(), ct)
                else:
                    self._send(404, b"not found", "text/plain")
                return
            self._send(404, b"not found", "text/plain; charset=utf-8")

        def do_POST(self):
            path = urlparse(self.path).path
            if path == "/api/sync":
                with state.lock:
                    if state.simulated:
                        self._json({"ok": True, "queued": False,
                                    "message": "模拟模式不执行真实校时，不能用于实板验收"}, 202)
                        return
                    if state.sync_state in ("queued", "running"):
                        self._json({"ok": True, "queued": False,
                                    "message": "已有校时事务进行中"}, 202)
                        return
                    if not state.connected:
                        self._json({"ok": False, "queued": False,
                                    "message": "串口未连接，校时任务未排队"}, 503)
                        return
                    state.sync_state = "queued"
                    state.sync_message = "校时任务已排队"
                # 202 只表示已排队，不代表校时成功
                self._json({"ok": True, "queued": True,
                            "message": "校时任务已排队，请查看确认结果"}, 202)
                return
            self._send(404, b"not found", "text/plain; charset=utf-8")

    return Handler


# ---------------------------------------------------------------------------
# 入口
# ---------------------------------------------------------------------------
def list_ports_cmd():
    if list_ports is None:
        print("pyserial 未安装，请先运行： py -m pip install -r requirements.txt")
        return
    print("可用串口：")
    ports = list(list_ports.comports())
    if not ports:
        print("  （未发现串口，请插入数据 USB 线并安装 CH340/USB 串口桥驱动）")
    for p in ports:
        print(f"  {p.device}  {p.description}  [{p.vid:04X}:{p.pid:04X}]")


def main():
    ap = argparse.ArgumentParser(description="实验七 串口到网页上位机")
    ap.add_argument("--list", action="store_true", help="列出可用串口后退出")
    ap.add_argument("--port", default="COM4", help="串口名，例如 COM4；默认 COM4")
    ap.add_argument("--baud", type=int, default=115200, help="波特率，默认 115200")
    ap.add_argument("--http", type=int, default=8765, help="HTTP 端口，默认 8765")
    ap.add_argument("--host", default="0.0.0.0", help="监听地址，默认 0.0.0.0（所有 IPv4 接口）")
    ap.add_argument("--demo", action="store_true", help="软件模拟模式（模拟数据，不能用于实板验收）")
    ap.add_argument("--echo", action="store_true", help="打印设备发来的每条原始文本行，用于排查上报内容")
    args = ap.parse_args()

    global ECHO_RX
    ECHO_RX = bool(args.echo)

    if args.list:
        list_ports_cmd()
        return

    if serial is None and not args.demo:
        print("错误：缺少 pyserial。请先运行： py -m pip install -r requirements.txt", file=sys.stderr)
        sys.exit(2)

    state = State(args.port, args.baud, simulated=args.demo)
    stop_evt = threading.Event()

    if args.demo:
        threading.Thread(target=demo_reader, args=(state, stop_evt), daemon=True).start()
        print("[demo] 软件模拟模式：JSON 中 simulated=true，数据不是硬件测量，不能用于实板验收。")
    else:
        threading.Thread(target=serial_reader, args=(state, stop_evt), daemon=True).start()
    threading.Thread(target=sync_worker, args=(state, stop_evt), daemon=True).start()

    server = ThreadingHTTPServer((args.host, args.http), make_handler(state))
    print(f"HTTP 服务已启动：http://127.0.0.1:{args.http}/")
    print(f"串口：{args.port} @ {args.baud}   手机请访问 http://<电脑局域网IP>:{args.http}/")
    print("按 Ctrl+C 停止服务。")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n正在停止…")
    finally:
        stop_evt.set()
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    main()
