"""Live tuning server for the haptic knob.

browser --WebSocket /ws-- this server --UDP-- knob (knob_wifi.ino)

Run:  uv run uvicorn server:app --host 0.0.0.0
      KNOB_HOST=<ip> uv run uvicorn server:app --host 0.0.0.0   (if knob.local does not resolve)
"""

import asyncio
import json
import os
import socket
import time
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

HERE = Path(__file__).parent
PARAMS_FILE = Path(os.environ.get("PARAMS_FILE", HERE / "params.json"))
PRESETS_FILE = HERE / "presets.json"

KNOB_HOST = os.environ.get("KNOB_HOST", "knob.local")
KNOB_PORT = 4210  # knob listens here
LISTEN_PORT = 4211  # knob replies here

# key, default, min, max, step, unit, hint, modes it matters in
# (0 detents, 1 spring, 2 free, 3 flywheel). Ranges match FIELDS in knob_wifi.ino.
SPEC = [
    ("n", 8, 2, 64, 1, "/turn", "clicks per turn", [0, 3]),
    ("k", 7.5, 0, 30, 0.1, "V/rad", "stiffness: how hard each click pulls back", [0, 1, 3]),
    ("d", 0.015, 0, 0.2, 0.001, "V/(rad/s)", "damping: resists speed, kills wobble", [0, 1, 2, 3]),
    ("snap", 0.55, 0.5, 0.95, 0.01, "step", "how far past halfway before it jumps to the next click", [0, 3]),
    ("dead", 0.01745, 0, 0.2, 0.001, "rad", "deadband: slack around each center with no pull", [0, 1, 3]),
    ("shape", 0, 0, 2, 1, "", "0 linear, 1 sine (rounded), 2 notch (sharp then flat)", [0, 3]),
    ("lo", 1, -999, 999, 1, "click", "first click inside the end stops", [0, 3]),
    ("hi", 0, -999, 999, 1, "click", "last click inside the end stops", [0, 3]),
    ("kwall", 20, 0, 60, 0.5, "V/rad", "wall stiffness past the end stops", [0, 3]),
    ("assist", 0.01, 0, 0.1, 0.001, "V/(rad/s)", "flywheel: push along with the spin (too much and it spins on its own: STOP)", [3]),
    ("fric", 0.15, 0, 1.4, 0.01, "V", "flywheel: steady drag so it coasts to a stop", [3]),
    ("vstart", 6, 0.5, 50, 0.5, "rad/s", "flywheel engages above this speed", [3]),
    ("vmax", 1.4, 0, 1.4, 0.01, "V", "output cap", [0, 1, 2, 3]),
    ("tf", 0.02, 0.001, 0.2, 0.001, "s", "velocity filter: higher = smoother but laggier", [0, 1, 2, 3]),
]
INTEGER_KEYS = {"mode", "n", "shape", "lo", "hi"}
DEFAULTS = {"mode": 0} | {key: default for key, default, *_ in SPEC}
LIMITS = {"mode": (0, 3)} | {key: (lo, hi) for key, _, lo, hi, *_ in SPEC}


def clamp_params(raw: dict) -> dict:
    """Same clamping as the firmware, so the echo matches what we sent."""
    params = dict(DEFAULTS)
    for key, value in raw.items():
        if key not in LIMITS:
            continue
        try:
            value = float(value)
        except (TypeError, ValueError):
            continue
        if value != value:  # NaN
            continue
        lo, hi = LIMITS[key]
        value = min(max(value, lo), hi)
        params[key] = round(value) if key in INTEGER_KEYS else value
    return params


def load_json(path: Path, fallback):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return fallback


def format_params(params: dict) -> str:
    return "P " + " ".join(f"{key}={params[key]:g}" for key in DEFAULTS)


class Hub:
    def __init__(self):
        self.params = clamp_params(load_json(PARAMS_FILE, {}))
        self.presets = {name: clamp_params(p) for name, p in load_json(PRESETS_FILE, {}).items()}
        self.sockets: set[WebSocket] = set()
        self.transport: asyncio.DatagramTransport | None = None
        self.knob_addr: tuple[str, int] | None = None  # where we send
        self.knob_seen: str | None = None  # where replies come from
        self.last_seen = 0.0
        self.packets = 0
        self.pps = 0

    # knob side

    def send_knob(self, line: str):
        if self.transport and self.knob_addr:
            self.transport.sendto(line.encode(), self.knob_addr)

    def on_datagram(self, data: bytes, addr):
        line = data.decode(errors="replace").strip()
        if not line:
            return
        self.packets += 1
        self.last_seen = time.monotonic()
        if self.knob_seen != addr[0]:
            self.knob_seen = addr[0]
            self.knob_addr = (addr[0], KNOB_PORT)  # trust the source over DNS
        self.broadcast({"type": "line", "line": line})

    async def resolve_loop(self):
        loop = asyncio.get_running_loop()
        while True:
            if time.monotonic() - self.last_seen > 3:
                try:
                    infos = await loop.getaddrinfo(KNOB_HOST, KNOB_PORT, family=socket.AF_INET, type=socket.SOCK_DGRAM)
                    self.knob_addr = infos[0][4][:2]
                except OSError:
                    pass
            await asyncio.sleep(5)

    async def tick_loop(self):
        """Resend the full param set every second, report status."""
        while True:
            self.send_knob(format_params(self.params))
            self.pps, self.packets = self.packets, 0
            self.broadcast(self.status())
            await asyncio.sleep(1)

    def status(self) -> dict:
        alive = time.monotonic() - self.last_seen < 2
        return {
            "type": "status",
            "host": KNOB_HOST,
            "sending_to": self.knob_addr[0] if self.knob_addr else None,
            "knob": self.knob_seen if alive else None,
            "pps": self.pps,
        }

    # browser side

    def state(self) -> dict:
        return {
            "type": "state",
            "params": self.params,
            "presets": self.presets,
            "spec": [dict(zip(("key", "default", "min", "max", "step", "unit", "hint", "modes"), s)) for s in SPEC],
        }

    def broadcast(self, message: dict):
        text = json.dumps(message)
        for ws in list(self.sockets):
            asyncio.create_task(self._send(ws, text))

    async def _send(self, ws: WebSocket, text: str):
        try:
            await ws.send_text(text)
        except Exception:
            self.sockets.discard(ws)

    def set_params(self, params: dict):
        self.params = clamp_params(self.params | params)
        PARAMS_FILE.write_text(json.dumps(self.params, indent=2) + "\n")
        self.send_knob(format_params(self.params))
        self.broadcast(self.state())

    def handle(self, msg: dict):
        kind = msg.get("type")
        if kind == "params":
            self.set_params(msg.get("params", {}))
        elif kind == "preset" and msg.get("name") in self.presets:
            self.set_params(self.presets[msg["name"]])
        elif kind == "stop":
            for _ in range(3):  # UDP can drop; X is idempotent
                self.send_knob("X")
        elif kind == "enable":
            self.send_knob("E")


hub = Hub()


class KnobProtocol(asyncio.DatagramProtocol):
    def datagram_received(self, data, addr):
        hub.on_datagram(data, addr)


@asynccontextmanager
async def lifespan(app: FastAPI):
    loop = asyncio.get_running_loop()
    hub.transport, _ = await loop.create_datagram_endpoint(KnobProtocol, local_addr=("0.0.0.0", LISTEN_PORT))
    tasks = [asyncio.create_task(hub.resolve_loop()), asyncio.create_task(hub.tick_loop())]
    print(f"Talking to {KNOB_HOST}:{KNOB_PORT}, listening on UDP {LISTEN_PORT}")
    yield
    for task in tasks:
        task.cancel()
    hub.transport.close()


app = FastAPI(lifespan=lifespan)
app.mount("/static", StaticFiles(directory=HERE / "static"), name="static")


@app.get("/")
async def index():
    return FileResponse(HERE / "static" / "index.html")


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    hub.sockets.add(ws)
    await ws.send_text(json.dumps(hub.state()))
    await ws.send_text(json.dumps(hub.status()))
    try:
        while True:
            try:
                msg = json.loads(await ws.receive_text())
            except ValueError:
                continue
            hub.handle(msg)
    except WebSocketDisconnect:
        pass
    finally:
        hub.sockets.discard(ws)
