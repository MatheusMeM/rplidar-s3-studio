"""Bridge RPLIDAR S3 -> WebSocket + API de controle.

Modo normal (via launcher LIDAR_Studio.vbs ou `pythonw bridge.py`): sobe os
servidores e espera a GUI (viz/) escolher a fonte. Nada de argumentos.

Atalhos de CLI (dev/QA): --sim, --port COMx, --replay arq.jsonl auto-iniciam
uma fonte no boot; --list-ports lista e sai.

Servidores: http://localhost:8000 (viz/ + /api/*) e ws://localhost:8765 (dados).
"""
from __future__ import annotations

import argparse
import asyncio
import functools
import http.server
import json
import os
import signal
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import serial
import serial.tools.list_ports
from websockets.asyncio.server import serve

import protocol as p
from scans import RevolutionAssembler
from sim import SimSource

BASE = Path(__file__).resolve().parent
VIZ_DIR = BASE.parent / "viz"
CAP_DIR = BASE.parent / "capturas"
CONFIG_PATH = BASE / "config.json"
GUARD = BASE / "lidar_guard.pyw"
DEFAULT_CONFIG = {"autoshutdown": {"enabled": True, "seconds": 120}}


def load_config() -> dict:
    try:
        return json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return dict(DEFAULT_CONFIG)


def save_config(cfg: dict) -> None:
    CONFIG_PATH.write_text(json.dumps(cfg, indent=2), encoding="utf-8")


# ------------------------------------------------------------------ serial

class LidarError(RuntimeError):
    pass


class LidarSerial:
    """Handshake e aquisição síncrona (roda em thread própria).

    Ao abrir a porta, spawna lidar_guard.pyw: se este processo morrer de
    qualquer jeito, o guard para o motor. close() mata o guard e para o
    motor no caminho limpo."""

    def __init__(self, port: str, baud: int = 1_000_000) -> None:
        self.port = port
        self.ser = serial.Serial(port, baud, timeout=1.0)
        self._guard = None
        try:
            pyw = Path(sys.executable).with_name("pythonw.exe")
            exe = str(pyw) if pyw.exists() else sys.executable
            self._guard = subprocess.Popen([exe, str(GUARD), port,
                                            str(os.getpid())])
        except Exception as e:  # guard é best-effort; não bloquear aquisição
            print(f"[guard] não iniciou: {e}")

    def close(self) -> None:
        try:
            self.stop_scan()
            self.set_rpm(0)  # failsafe: garante motor parado
        except Exception:
            pass
        finally:
            try:
                self.ser.close()
            finally:
                if self._guard:
                    self._guard.terminate()  # saída limpa: guard não dispara

    # -- primitivas ---------------------------------------------------

    def _cmd(self, raw: bytes) -> None:
        self.ser.write(raw)
        self.ser.flush()

    def _read_exact(self, n: int, timeout_s: float = 2.0) -> bytes:
        deadline = time.monotonic() + timeout_s
        buf = b""
        while len(buf) < n and time.monotonic() < deadline:
            buf += self.ser.read(n - len(buf))
        if len(buf) < n:
            raise LidarError(f"timeout lendo {n} bytes (recebi {len(buf)})")
        return buf

    def _read_descriptor(self) -> p.Descriptor:
        d = p.parse_descriptor(self._read_exact(7))
        if d is None:
            raise LidarError("response descriptor inválido")
        return d

    def _query(self, req: bytes) -> tuple[p.Descriptor, bytes]:
        self.ser.reset_input_buffer()
        self._cmd(req)
        d = self._read_descriptor()
        payload = self._read_exact(d.length) if d.length else b""
        return d, payload

    # -- comandos ------------------------------------------------------

    def stop_scan(self) -> None:
        self._cmd(p.build_request(p.CMD_STOP))
        time.sleep(0.05)
        self.ser.reset_input_buffer()

    def get_info(self) -> p.DeviceInfo:
        _, raw = self._query(p.build_request(p.CMD_GET_INFO))
        return p.parse_device_info(raw)

    def get_health(self) -> p.Health:
        _, raw = self._query(p.build_request(p.CMD_GET_HEALTH))
        return p.parse_health(raw)

    def get_conf(self, conf_type: int, payload: bytes = b"") -> bytes:
        _, raw = self._query(p.build_get_lidar_conf(conf_type, payload))
        if len(raw) < 4 or struct.unpack("<I", raw[:4])[0] != conf_type:
            raise LidarError(f"resposta GET_LIDAR_CONF inesperada: {raw.hex()}")
        return raw[4:]

    def set_rpm(self, rpm: int) -> None:
        self._cmd(p.build_motor_speed(rpm))
        time.sleep(0.05)

    def enumerate_modes(self) -> dict:
        count = struct.unpack("<H", self.get_conf(p.CONF_SCAN_MODE_COUNT))[0]
        typical = struct.unpack("<H",
                                self.get_conf(p.CONF_SCAN_MODE_TYPICAL))[0]
        modes = []
        for mid in range(count):
            arg = struct.pack("<H", mid)
            name = self.get_conf(p.CONF_SCAN_MODE_NAME,
                                 arg).split(b"\0")[0].decode("ascii",
                                                             "replace")
            us_q8 = struct.unpack("<I",
                                  self.get_conf(
                                      p.CONF_SCAN_MODE_US_PER_SAMPLE, arg))[0]
            dist_q8 = struct.unpack("<I",
                                    self.get_conf(
                                        p.CONF_SCAN_MODE_MAX_DISTANCE,
                                        arg))[0]
            ans = self.get_conf(p.CONF_SCAN_MODE_ANS_TYPE, arg)[0]
            modes.append({"id": mid, "name": name,
                          "us_per_sample": us_q8 / 256.0,
                          "sps": 1_000_000 / (us_q8 / 256.0) if us_q8 else 0,
                          "max_dist_m": dist_q8 / 256.0,
                          "ans_type": ans})
        return {"count": count, "typical": typical, "modes": modes}


def handshake(lid: LidarSerial, status: dict) -> dict:
    lid.stop_scan()
    info = lid.get_info()
    health = lid.get_health()
    status["device"] = {"model": info.model_raw, "major": info.model_major,
                        "fw": info.firmware, "hw": info.hardware,
                        "serial": info.serial, "health": health.status}
    print(f"[lidar] model=0x{info.model_raw:02X} (S3 se major 8) fw={info.firmware}"
          f" health={health.status}")
    if health.status == 2:
        raise LidarError("sensor em Protection Stop — religue o app")
    conf = lid.enumerate_modes()
    status["modes"] = conf["modes"]
    status["typical"] = conf["typical"]
    for m in conf["modes"]:
        star = " *" if m["id"] == conf["typical"] else ""
        print(f"  #{m['id']} {m['name']:<14} {m['sps']:>8.0f} sps  "
              f"max {m['max_dist_m']:.0f} m  ans=0x{m['ans_type']:02X}{star}")
    return conf


def serial_reader(lid, scan_mode, rpm, emit, running, status):
    conf = handshake(lid, status)
    if rpm:
        lid.set_rpm(rpm)
    wanted = conf["typical"] if scan_mode is None else scan_mode
    m = next(x for x in conf["modes"] if x["id"] == wanted)
    asm = RevolutionAssembler()
    lid.ser.reset_input_buffer()
    if m["ans_type"] == p.ANS_LEGACY:
        lid._cmd(p.build_request(p.CMD_SCAN))
        lid._read_descriptor()
        _legacy_loop(lid, asm, emit, running)
    else:
        lid._cmd(p.build_express_scan(m["id"]))
        d = lid._read_descriptor()
        if d.data_type == p.ANS_ULTRA_DENSE:
            dec = p.UltraDenseDecoder(m["us_per_sample"])
        elif d.data_type == p.ANS_DENSE:
            dec = p.DenseDecoder()
        else:
            raise LidarError(f"ans_type 0x{d.data_type:02X} sem decoder")
        _capsule_loop(lid, d.length, dec, asm, emit, running)


def _legacy_loop(lid, asm, emit, running):
    buf = b""
    while running.is_set():
        buf += lid.ser.read(4096)
        while len(buf) >= 5:
            node = p.parse_legacy_node(buf[:5])
            if node is None:
                buf = buf[1:]
                continue
            buf = buf[5:]
            rev = asm.add(node, time.time() * 1000.0)
            if rev:
                emit(rev.to_dict())


def _capsule_loop(lid, size, dec, asm, emit, running):
    buf = b""
    while running.is_set():
        buf += lid.ser.read(4096)
        while len(buf) >= size:
            if not p.validate_capsule(buf[:size]):
                pos = 1
                while pos < len(buf) - 1 and not (
                        (buf[pos] >> 4) == 0xA and (buf[pos + 1] >> 4) == 0x5):
                    pos += 1
                buf = buf[pos:]
                continue
            nodes = dec.feed(buf[:size])
            buf = buf[size:]
            now = time.time() * 1000.0
            for node in nodes:
                rev = asm.add(node, now)
                if rev:
                    emit(rev.to_dict())


# --------------------------------------------------------------- broadcaster

class Broadcaster:
    def __init__(self) -> None:
        self.clients: set = set()
        self.count = 0
        self.rec = None
        self.rec_path = None
        self.rec_count = 0
        self.loop = None

    def set_record(self, path: str | None) -> None:
        if self.rec:
            self.rec.close()
            self.rec = None
            self.rec_path = None
        if path:
            CAP_DIR.mkdir(exist_ok=True)
            self.rec = open(path, "a", encoding="utf-8")
            self.rec_path = path
            self.rec_count = 0

    def emit(self, rev: dict) -> None:
        self.count += 1
        msg = json.dumps(rev, separators=(",", ":"))
        if self.rec:
            self.rec.write(msg + "\n")
            self.rec_count += 1
        for ws in list(self.clients):
            try:
                self.loop.create_task(ws.send(msg))
            except RuntimeError:
                pass

    async def handler(self, ws) -> None:
        self.clients.add(ws)
        try:
            async for _ in ws:
                pass
        finally:
            self.clients.discard(ws)


# ---------------------------------------------------------------- controller

class Controller:
    """Fonte de dados comutável em runtime, dirigida pela API."""

    def __init__(self, loop, bc) -> None:
        self.loop = loop
        self.bc = bc
        self.task = None
        self.running = threading.Event()
        self.lid = None
        self.status = {"source": None, "error": None}

    def snapshot(self) -> dict:
        return {**self.status, "clients": len(self.bc.clients),
                "revs": self.bc.count,
                "recording": self.bc.rec_path is not None,
                "rec_path": (Path(self.bc.rec_path).name
                             if self.bc.rec_path else None),
                "rec_count": self.bc.rec_count}

    async def stop(self) -> None:
        if self.task:
            self.running.clear()
            self.task.cancel()
            try:
                await self.task
            except asyncio.CancelledError:
                pass
            self.task = None
        self.status = {"source": None, "error": None}

    async def start(self, spec: dict) -> None:
        await self.stop()
        self.running.set()
        self.status = {"source": spec, "error": None}
        kind = spec.get("kind")
        if kind == "serial":
            self.task = self.loop.create_task(self._serial(spec))
        elif kind == "sim":
            self.task = self.loop.create_task(self._sim())
        elif kind == "replay":
            self.task = self.loop.create_task(self._replay(spec))
        else:
            self.status["error"] = f"fonte desconhecida: {kind}"

    async def _serial(self, spec) -> None:
        def emit_ts(rev):
            self.loop.call_soon_threadsafe(self.bc.emit, rev)
        try:
            self.lid = LidarSerial(spec["port"])
        except serial.SerialException as e:
            self.status["error"] = str(e)
            return
        th = threading.Thread(
            target=self._serial_thread,
            args=(spec, emit_ts), daemon=True)
        th.start()
        try:
            while th.is_alive():
                await asyncio.sleep(0.3)
        finally:
            self.running.clear()
            lid, self.lid = self.lid, None
            if lid:
                lid.close()

    def _serial_thread(self, spec, emit_ts) -> None:
        try:
            serial_reader(self.lid, spec.get("scan_mode"), spec.get("rpm"),
                          emit_ts, self.running, self.status)
        except Exception as e:
            self.status["error"] = str(e)
            print(f"[serial] {e}")

    async def _sim(self) -> None:
        src = SimSource(rate_hz=10.0)
        try:
            while True:
                self.bc.emit(src.revolution())
                await asyncio.sleep(0.1)
        except asyncio.CancelledError:
            raise

    async def _replay(self, spec) -> None:
        revs = [json.loads(l) for l in
                Path(spec["path"]).read_text(encoding="utf-8").splitlines()
                if l.strip()]
        speed = spec.get("speed", 1.0)
        loop_ = spec.get("loop", True)
        while True:
            for i, rev in enumerate(revs):
                self.bc.emit(rev)
                if i + 1 < len(revs):
                    dt = max(0.0, revs[i + 1]["t"] - rev["t"]) / 1000.0
                    await asyncio.sleep(min(dt / speed, 2.0))
            if not loop_:
                self.status["source"] = None
                return
            await asyncio.sleep(0.3)


# --------------------------------------------------------------------- API

def _ports() -> list[dict]:
    out = []
    for c in serial.tools.list_ports.comports():
        out.append({"device": c.device, "desc": c.description,
                    "cp210x": "CP210" in (c.description or "")})
    return out


def _recordings() -> list[str]:
    if not CAP_DIR.exists():
        return []
    return sorted(f.name for f in CAP_DIR.glob("*.jsonl"))


def make_handler(ctl, shutdown_evt):
    loop = ctl.loop

    def run(coro):
        return asyncio.run_coroutine_threadsafe(coro, loop).result(10)

    class H(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *a, **k):
            super().__init__(*a, directory=str(VIZ_DIR), **k)

        def log_message(self, *a):
            pass

        def _json(self, obj, code=200):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _body(self) -> dict:
            n = int(self.headers.get("Content-Length", 0))
            return json.loads(self.rfile.read(n) or b"{}")

        def do_GET(self):
            r = self.path.split("?")[0]
            if r == "/api/status":
                return self._json(ctl.snapshot())
            if r == "/api/ports":
                return self._json(_ports())
            if r == "/api/recordings":
                return self._json(_recordings())
            if r == "/api/config":
                return self._json(load_config())
            return super().do_GET()

        def do_POST(self):
            r = self.path.split("?")[0]
            try:
                if r == "/api/start":
                    spec = self._body()
                    if spec.get("kind") == "replay":
                        spec["path"] = str(CAP_DIR / spec["name"])
                    run(ctl.start(spec))
                    return self._json(ctl.snapshot())
                if r == "/api/stop":
                    run(ctl.stop())
                    return self._json(ctl.snapshot())
                if r == "/api/record":
                    on = self._body().get("on")
                    if on:
                        mode = ""
                        src = ctl.status.get("source") or {}
                        if src.get("kind") == "serial":
                            mode = f"_m{src.get('scan_mode', 'x')}"
                        name = time.strftime("%Y-%m-%d_%H%M") + mode + ".jsonl"
                        self.server_set_record(str(CAP_DIR / name))
                    else:
                        self.server_set_record(None)
                    return self._json(ctl.snapshot())
                if r == "/api/config":
                    save_config(self._body())
                    return self._json(load_config())
                if r == "/api/quit":
                    self._json({"ok": True})
                    loop.call_soon_threadsafe(shutdown_evt.set)
                    return
            except Exception as e:
                return self._json({"error": str(e)}, 500)
            self._json({"error": "rota desconhecida"}, 404)

        def server_set_record(self, path):
            loop.call_soon_threadsafe(ctl.bc.set_record, path)

    return H


# --------------------------------------------------------------------- main

async def autoshutdown_watch(ctl, shutdown_evt):
    """Se config ligada e sem clientes por N s, para tudo e encerra."""
    empty_since = None
    while not shutdown_evt.is_set():
        await asyncio.sleep(3)
        cfg = load_config().get("autoshutdown", {})
        if not cfg.get("enabled"):
            empty_since = None
            continue
        if ctl.bc.clients:
            empty_since = None
        else:
            empty_since = empty_since or time.monotonic()
            if time.monotonic() - empty_since >= cfg.get("seconds", 120):
                print("[bridge] auto-shutdown (sem clientes)")
                shutdown_evt.set()


async def amain(args) -> None:
    loop = asyncio.get_running_loop()
    bc = Broadcaster()
    bc.loop = loop
    ctl = Controller(loop, bc)
    shutdown_evt = asyncio.Event()

    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, shutdown_evt.set)
        except NotImplementedError:
            signal.signal(sig, lambda *a: shutdown_evt.set())

    handler = make_handler(ctl, shutdown_evt)
    httpd = http.server.ThreadingHTTPServer(("localhost", args.http_port),
                                            handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    print(f"[http] http://localhost:{args.http_port}/  (config em /config.html)")

    async with serve(bc.handler, "localhost", args.ws_port):
        print(f"[ws] ws://localhost:{args.ws_port}")
        if args.sim:
            await ctl.start({"kind": "sim"})
        elif args.replay:
            await ctl.start({"kind": "replay", "path": args.replay,
                             "loop": args.loop, "speed": args.speed})
        elif args.port:
            await ctl.start({"kind": "serial", "port": args.port,
                             "scan_mode": args.scan_mode, "rpm": args.rpm})
        loop.create_task(autoshutdown_watch(ctl, shutdown_evt))
        await shutdown_evt.wait()
        await ctl.stop()  # para scan + motor
    httpd.shutdown()
    print("[bridge] encerrado")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--replay")
    ap.add_argument("--list-ports", action="store_true")
    ap.add_argument("--scan-mode", type=int)
    ap.add_argument("--rpm", type=int)
    ap.add_argument("--loop", action="store_true", default=True)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--ws-port", type=int, default=8765)
    ap.add_argument("--http-port", type=int, default=8000)
    args = ap.parse_args()

    if args.list_ports:
        for c in _ports():
            print(f"{c['device']:<6} {c['desc']}"
                  f"{'  [CP210x]' if c['cp210x'] else ''}")
        return

    try:
        asyncio.run(amain(args))
    except KeyboardInterrupt:
        print("\n[bridge] encerrado")


if __name__ == "__main__":
    main()
