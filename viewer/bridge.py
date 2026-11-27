#!/usr/bin/env python3
"""Sits on the rover's UART wire and shows it in a browser.

    esp32sim UART0 (--uart-tcp ESP)  <->  bridge  <->  the Orin (sbc-emu --rover-uart ORIN), optional
                                            |
                                            +-> http://HTTP/ : the 3D view (SSE /events, POST /cmd)

Bytes pass through unchanged both ways. The bridge reads the ESP32's {"T":1001,...} feedback and
integrates the firmware's own odometry (odl/odr, cm) into a pose: differential drive over the
firmware's track width. The page can send JSON commands too, as a second host would.
Standard library only.
"""
import argparse, json, math, os, queue, socket, threading, time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

TRACK_M = 0.172   # ugv_config.h, UGV Rover: the firmware's own odometry geometry

class Rover:
    def __init__(self):
        self.lock = threading.Lock()
        self.esp = None
        self.orin = None
        self.orin_q = None
        self.clients = []
        self.x = self.y = self.th = 0.0
        self.last_od = None
        self.last_cmd = {"src": "-", "line": ""}

    def publish(self, msg):
        data = json.dumps(msg)
        with self.lock:
            for q in list(self.clients):
                try: q.put_nowait(data)
                except queue.Full: pass

    def send_esp(self, line, src):
        with self.lock:
            esp = self.esp
        if esp is None: return False
        try: esp.sendall(line)
        except OSError: return False
        self.last_cmd = {"src": src, "line": line.decode(errors="replace").strip()[:120]}
        return True

    def feedback(self, fb):
        try: odl, odr = float(fb["odl"]) / 100.0, float(fb["odr"]) / 100.0
        except (KeyError, TypeError, ValueError): return
        if self.last_od is not None:
            dl, dr = odl - self.last_od[0], odr - self.last_od[1]
            if abs(dl) < 1.0 and abs(dr) < 1.0:   # a counter reset is not a 1 m jump
                d, dth = (dl + dr) / 2, (dr - dl) / TRACK_M
                self.x += d * math.cos(self.th + dth / 2)
                self.y += d * math.sin(self.th + dth / 2)
                self.th += dth
        self.last_od = (odl, odr)
        self.publish({"t": time.time(), "x": self.x, "y": self.y, "th": self.th, "odl": odl, "odr": odr,
                      "fb": fb, "cmd": self.last_cmd, "orin": self.orin is not None})

def esp_loop(r, host, port):
    while True:
        try:
            s = socket.create_connection((host, port))
        except OSError:
            time.sleep(0.5); continue
        print(f"[bridge] ESP32 UART0 at {host}:{port}", flush=True)
        with r.lock: r.esp = s
        buf = b""
        while True:
            try: data = s.recv(4096)
            except OSError: data = b""
            if not data: break
            with r.lock: oq = r.orin_q
            if oq is not None:
                try: oq.put_nowait(data)          # a host that stops reading loses bytes, as on a wire
                except queue.Full: pass
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode(errors="replace").strip()
                if text.startswith("{"):
                    try: msg = json.loads(text)
                    except ValueError: msg = None
                    if isinstance(msg, dict) and msg.get("T") == 1001: r.feedback(msg); continue
                if text: r.publish({"log": text[:200]})
            if len(buf) > 65536: buf = b""
        with r.lock: r.esp = None
        print("[bridge] ESP32 link closed; reconnecting", flush=True)
        time.sleep(0.5)

def orin_loop(r, host, port):
    srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port)); srv.listen(1)
    print(f"[bridge] waiting for the Orin on {host}:{port}", flush=True)
    while True:
        c, _ = srv.accept()
        print("[bridge] Orin connected", flush=True)
        q = queue.Queue(maxsize=64)
        def writer():
            while True:
                data = q.get()
                if data is None: return
                try: c.sendall(data)
                except OSError: return
        threading.Thread(target=writer, daemon=True).start()
        with r.lock: r.orin, r.orin_q = c, q
        while True:
            try: data = c.recv(4096)
            except OSError: data = b""
            if not data: break
            r.send_esp(data, "orin")
        with r.lock: r.orin, r.orin_q = None, None
        try: q.put_nowait(None)
        except queue.Full: pass
        c.close()
        print("[bridge] Orin disconnected", flush=True)

def make_handler(r, root):
    class H(SimpleHTTPRequestHandler):
        def __init__(self, *a, **k): super().__init__(*a, directory=root, **k)
        def log_message(self, *a): pass
        def end_headers(self):
            self.send_header("Cache-Control", "no-store"); super().end_headers()
        def do_GET(self):
            if self.path != "/events": return super().do_GET()
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream"); self.end_headers()
            q = queue.Queue(maxsize=256)
            with r.lock: r.clients.append(q)
            try:
                while True:
                    try: data = q.get(timeout=5)
                    except queue.Empty: data = None
                    self.wfile.write(b": ping\n\n" if data is None else f"data: {data}\n\n".encode())
                    self.wfile.flush()
            except OSError: pass
            finally:
                with r.lock: r.clients.remove(q)
        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            if self.path == "/reset" :
                r.x = r.y = r.th = 0.0; self.send_response(204); self.end_headers(); return
            if self.path != "/cmd" or not 0 < n <= 512: self.send_error(400); return
            try: msg = json.loads(self.rfile.read(n))
            except ValueError: self.send_error(400); return
            if not isinstance(msg, dict) or "T" not in msg: self.send_error(400); return
            ok = r.send_esp((json.dumps(msg, separators=(",", ":")) + "\n").encode(), "page")
            self.send_response(204 if ok else 503); self.end_headers()
    return H

def hostport(s):
    h, p = s.rsplit(":", 1); return h, int(p)

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--esp", default="127.0.0.1:5501", help="esp32sim --uart-tcp address")
    ap.add_argument("--orin", default="127.0.0.1:5500", help="where the Orin's --rover-uart connects")
    ap.add_argument("--http", default="127.0.0.1:8000")
    a = ap.parse_args()
    r = Rover()
    threading.Thread(target=esp_loop, args=(r, *hostport(a.esp)), daemon=True).start()
    threading.Thread(target=orin_loop, args=(r, *hostport(a.orin)), daemon=True).start()
    h, p = hostport(a.http)
    srv = ThreadingHTTPServer((h, p), make_handler(r, os.path.dirname(os.path.abspath(__file__))))
    srv.daemon_threads = True
    print(f"[bridge] open http://{h}:{p}/", flush=True)
    srv.serve_forever()

if __name__ == "__main__":
    main()
