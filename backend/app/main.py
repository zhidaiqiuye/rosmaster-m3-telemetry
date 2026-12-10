"""小车数据后端：UDP 接收小车数据，通过 WebSocket 推送给前端。"""
import asyncio
import json
import logging
import os
import time
from collections import deque

from fastapi import FastAPI, WebSocket, WebSocketDisconnect

UDP_PORT = int(os.getenv("UDP_PORT", "9000"))
TRAIL_LEN = int(os.getenv("TRAIL_LEN", "3000"))      # 保存的轨迹点数
PUSH_HZ = float(os.getenv("PUSH_HZ", "20"))          # 推送给浏览器的最大频率
OFFLINE_SEC = 2.0                                    # 超过该时间没收到数据判定离线

log = logging.getLogger("car-backend")
logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

app = FastAPI(title="ROSMASTER-M3 Telemetry")


class State:
    def __init__(self):
        self.latest = None
        self.last_rx = 0.0
        self.sender = None
        self.rx_count = 0
        self.trail = deque(maxlen=TRAIL_LEN)
        self.clients: set[WebSocket] = set()
        self.version = 0


state = State()


class UdpReceiver(asyncio.DatagramProtocol):
    def datagram_received(self, data, addr):
        try:
            pkt = json.loads(data.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return
        if not isinstance(pkt, dict) or pkt.get("type") != "car_state":
            return
        now = time.time()
        pkt["rx_time"] = now
        state.latest = pkt
        state.last_rx = now
        state.sender = addr[0]
        state.rx_count += 1
        state.version += 1
        pose = pkt.get("pose")
        if isinstance(pose, dict) and "x" in pose and "y" in pose:
            last = state.trail[-1] if state.trail else None
            # 位置变化 >1cm 才记录轨迹点，避免静止时堆积
            if last is None or abs(last[0] - pose["x"]) + abs(last[1] - pose["y"]) > 0.01:
                state.trail.append((round(pose["x"], 4), round(pose["y"], 4)))


def status():
    online = state.latest is not None and time.time() - state.last_rx < OFFLINE_SEC
    return {"online": online, "sender": state.sender, "rx_count": state.rx_count,
            "last_rx": state.last_rx}


async def broadcaster():
    sent_version = -1
    last_status = 0.0
    while True:
        await asyncio.sleep(1.0 / PUSH_HZ)
        now = time.time()
        msg = None
        if state.version != sent_version and state.latest is not None:
            sent_version = state.version
            msg = {"kind": "state", "data": state.latest, "status": status()}
        elif now - last_status > 1.0:
            msg = {"kind": "status", "status": status()}
        if msg is None or not state.clients:
            continue
        last_status = now
        text = json.dumps(msg)
        dead = []
        for ws in list(state.clients):
            try:
                await ws.send_text(text)
            except Exception:
                dead.append(ws)
        for ws in dead:
            state.clients.discard(ws)


@app.on_event("startup")
async def startup():
    loop = asyncio.get_running_loop()
    await loop.create_datagram_endpoint(UdpReceiver, local_addr=("0.0.0.0", UDP_PORT))
    asyncio.create_task(broadcaster())
    log.info("UDP listening on 0.0.0.0:%d", UDP_PORT)


@app.get("/api/health")
def health():
    return {"ok": True, **status()}


@app.get("/api/state")
def get_state():
    return {"data": state.latest, "status": status()}


@app.get("/api/trail")
def get_trail():
    return {"points": list(state.trail)}


@app.post("/api/trail/clear")
def clear_trail():
    state.trail.clear()
    return {"ok": True}


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    state.clients.add(ws)
    await ws.send_text(json.dumps({"kind": "trail", "points": list(state.trail), "status": status()}))
    try:
        while True:
            await ws.receive_text()   # 仅用于检测断开
    except WebSocketDisconnect:
        pass
    finally:
        state.clients.discard(ws)
