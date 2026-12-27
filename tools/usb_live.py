# /// script
# requires-python = ">=3.10"
# dependencies = ["aiohttp>=3.12,<4", "pyserial==3.5"]
# ///
"""Read-only USB bridge with local temporary storage for complete CSV downloads."""
import argparse
import asyncio
import contextlib
import re
import time
from pathlib import Path

import serial
from aiohttp import web
from serial.tools import list_ports
from capture_csv import Capture, HEADER, ROW, csv_rows

VIEWER = Path(__file__).resolve().parents[1] / "viewer"
MAGIC = b"S27!"


class Decoder:
    """Keep incomplete packets across reads and resynchronise after boot text or byte loss."""

    def __init__(self):
        self.buf = bytearray()
        self.errors = 0
        self.stop = None

    def diagnostic(self, text):
        if b"[stop] SD closed." in text:
            self.stop = "計測停止・SD 保存完了"
        elif b"[stop] SD close error" in text:
            self.stop = "計測停止・SD 保存エラー"
        elif b"[stop] no active SD log" in text:
            self.stop = "計測停止・SD 記録なし"

    def feed(self, data):
        buf = self.buf
        buf.extend(data)
        while True:
            pos = buf.find(MAGIC)
            if pos < 0:
                self.diagnostic(buf)
                del buf[:-64]
                return
            self.diagnostic(buf[:pos])
            del buf[:pos]
            if len(buf) < 12:
                return
            size = 12 + 40 * buf[5]
            if buf[4] < 4 and 1 <= buf[5] <= 30:
                if len(buf) < size:
                    return
                a = b = 0
                for x in buf[4:10] + b"\0\0" + buf[12:size]:
                    a += x
                    b += a
                if buf[10] == a % 255 and buf[11] == b % 255:
                    self.stop = None
                    yield bytes(buf[:size])
                    del buf[:size]
                    continue
            self.errors += 1
            del buf[0]


def find_port():
    ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) == (0x303A, 0x1001)]
    return ports[0] if len(ports) == 1 else None


class Bridge:
    def __init__(self, port):
        self.port = port
        self.clients = {}
        self.captures = {}
        self.state = "USB を確認中"

    def publish(self, data, received=None):
        if isinstance(data, str):
            self.state = data
        elif received is None:
            received = time.time_ns() // 1000
        for queue, capture in self.clients.items():
            # Record before applying the drop policy to a slow browser's display queue.
            if isinstance(data, bytes) and not capture.failed:
                capture.append(data, received)
                if capture.failed:
                    if queue.full():
                        queue.get_nowait()
                    queue.put_nowait("capture-error")
            if queue.full():
                queue.get_nowait()
            queue.put_nowait(data)

    async def download(self, request):
        capture = self.captures.get(request.match_info["key"])
        if not capture or not capture.size:
            raise web.HTTPNotFound(text="保存できるUSBデータがない。")
        if capture.failed:
            raise web.HTTPInsufficientStorage(text="一時保存に失敗したため、全件を出力できない。")
        # Snapshot the byte boundary before the first await. USB collection continues.
        end = capture.size
        capture.file.flush()
        stamp = time.strftime("%Y%m%d-%H%M%S")
        name = ("MOCK-" if capture.mock else "") + f"USB-{stamp}-all.csv"
        response = web.StreamResponse(headers={
            "Content-Type": "text/csv; charset=utf-8",
            "Content-Disposition": f'attachment; filename="{name}"',
            "Cache-Control": "no-store",
        })
        await response.prepare(request)
        await response.write(HEADER.encode("utf-8-sig"))
        step = 512 * ROW.size
        for pos in range(0, end, step):
            block = capture.read(pos, min(pos + step, end))
            await response.write(await asyncio.to_thread(csv_rows, block))
        await response.write_eof()
        return response

    async def receive(self, device):
        decoder = Decoder()
        loop = asyncio.get_running_loop()
        last = loop.time()
        self.publish("USB 接続済み・データ待ち")
        while self.clients:
            chunk = await asyncio.to_thread(device.read, 4096)
            received = time.time_ns() // 1000
            errors = decoder.errors
            for frame in decoder.feed(chunk):
                self.publish(frame, received)
                last = loop.time()
            if decoder.errors != errors:
                self.publish("USB データ破損・再同期中")
            if decoder.stop and decoder.stop != self.state:
                self.publish(decoder.stop)
            elif not decoder.stop and loop.time() - last > 1:
                self.publish("受信停止・usb-live 版と接続を確認")
                last = loop.time()

    async def run(self):
        while True:
            if not self.clients:
                await asyncio.sleep(0.1)
                continue
            try:
                port = self.port or await asyncio.to_thread(find_port)
                if port:
                    device = serial.Serial(baudrate=115200, timeout=0.01)
                    device.port = port
                    device.rts = False
                    device.dtr = True
                    with device:
                        await self.receive(device)
                else:
                    self.publish("USB 待機中・ESP32-C3 を1台接続")
            except OSError:
                self.publish("USB 未接続またはポート使用中")
            await asyncio.sleep(0.6)

    async def lifetime(self, app):
        task = asyncio.create_task(self.run())
        try:
            yield
        finally:
            task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await task
            for capture in self.captures.values():
                capture.close()

    async def websocket(self, request):
        if request.headers.get("Origin") != f"http://{request.host}":
            raise web.HTTPForbidden()
        key = request.query.get("session", "")
        if not re.fullmatch(r"[a-f0-9-]{36}", key):
            raise web.HTTPBadRequest()
        ws = web.WebSocketResponse(heartbeat=10, compress=False, max_msg_size=64)
        await ws.prepare(request)
        queue = asyncio.Queue(maxsize=32)
        if key not in self.captures:
            self.captures[key] = Capture()
        self.clients[queue] = self.captures[key]

        async def send():
            try:
                await ws.send_str(self.state)
                while True:
                    data = await queue.get()
                    if isinstance(data, str):
                        await ws.send_str(data)
                    else:
                        await ws.send_bytes(data)
            except (ConnectionError, asyncio.TimeoutError):
                await ws.close()

        task = asyncio.create_task(send())
        try:
            async for _ in ws:
                await ws.close(code=1003, message=b"read only")
        finally:
            del self.clients[queue]
            task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await task
        return ws


def make_app(bridge, port):
    @web.middleware
    async def local_only(request, handler):
        if request.host not in (f"localhost:{port}", f"127.0.0.1:{port}"):
            raise web.HTTPForbidden()
        return await handler(request)

    async def asset(request):
        name = request.path[1:] or "index.html"
        return web.FileResponse(VIEWER / name, headers={"Cache-Control": "no-store"})

    app = web.Application(middlewares=[local_only])
    app.cleanup_ctx.append(bridge.lifetime)
    for name in (
        "", "index.html", "style.css", "app.js", "log.js", "live.js", "klee.woff2", "OFL.txt",
        "model.js", "floor.js", "coach.js", "qr.js", "sweep.js", "records.js", "river.js", "video.js", "waves.js", "three.js", "three-license.txt",
    ):
        app.router.add_get("/" + name, asset)
    app.router.add_get("/usb", bridge.websocket)
    app.router.add_get("/capture/{key}.csv", bridge.download)
    return app


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", help="Serial device, e.g. COM5 (default auto-detect)")
    parser.add_argument("--http-port", type=int, default=8768)
    args = parser.parse_args()
    print(f"http://127.0.0.1:{args.http_port}/#live", flush=True)
    web.run_app(make_app(Bridge(args.port), args.http_port), host="127.0.0.1",
                port=args.http_port, access_log=None)
