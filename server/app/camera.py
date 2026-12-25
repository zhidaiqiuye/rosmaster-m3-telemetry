import asyncio
import logging
import time

import httpx

CRLF = bytes((13, 10))
CONTENT_TYPE = 'multipart/x-mixed-replace; boundary=frame'


async def frames(chunks):
    # Companion server sends fixed headers. HTTP chunks can split anywhere.
    buf = bytearray()
    size = None
    prefix = CRLF.join([b'--frame', b'Content-Type: image/jpeg', b'Content-Length: '])
    async for chunk in chunks:
        buf.extend(chunk)
        while True:
            if size is None:
                end = buf.find(CRLF * 2)
                if end < 0 and len(buf) <= 2048:
                    break
                if not 0 < end <= 2048 or not buf.startswith(prefix):
                    raise ValueError('Invalid MJPEG header')
                size = int(buf[len(prefix):end])
                if not 4 <= size <= 4_000_000:
                    raise ValueError('Invalid JPEG length')
                del buf[:end + 4]
            if len(buf) < size + 2:
                break
            if buf[:2] != bytes((255, 216)) or buf[size-2:size+2] != bytes((255, 217)) + CRLF:
                raise ValueError('Invalid JPEG framing')
            yield bytes(buf[:size])
            del buf[:size + 2]
            size = None
    raise EOFError('Camera disconnected')


class CameraFeed:
    def __init__(self, url, store):
        self.url = url
        self.changed = asyncio.Event()
        self.store = store
        self.task = None
        self.frame = None
        self.viewers = {}

    def requested(self):
        now = time.monotonic()
        self.viewers = {k: t for k, t in self.viewers.items() if t > now}
        return bool(self.viewers)

    async def toggle(self, enabled, viewer):
        if enabled:
            self.viewers[viewer] = time.monotonic() + 10
            if not self.task or self.task.done():
                self.task = asyncio.create_task(self.run())
        else:
            self.viewers.pop(viewer, None)
            if not self.requested():
                await self.stop()

    def clear(self):
        self.notify()
        self.frame = None
        self.store.camera.update(src=None, receivedAt=None, fps=0, format="")
        self.store._camera_stamps.clear()
        self.store.version += 1

    async def stop(self):
        self.viewers.clear()
        task, self.task = self.task, None
        self.clear()
        if task:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)

    def notify(self):
        self.changed.set()
        self.changed = asyncio.Event()

    async def stream(self):
        while self.frame is not None:
            event = self.changed
            jpg = self.frame
            yield CRLF.join([b'--frame', b'Content-Type: image/jpeg',
                             b'Content-Length: %d' % len(jpg), b'', jpg, b''])
            await event.wait()

    async def run(self):
        async with httpx.AsyncClient(timeout=4, trust_env=False) as client:
            while self.requested():
                try:
                    async with client.stream('GET', self.url) as response:
                        response.raise_for_status()
                        if response.headers.get('content-type') != CONTENT_TYPE:
                            raise ValueError('Expected Jetson MJPEG service')
                        incoming = frames(response.aiter_raw())
                        while self.requested():
                            self.frame = await asyncio.wait_for(incoming.__anext__(), 4)
                            self.store.update_camera(topic_name='/stream.mjpg')
                            self.notify()
                except (httpx.HTTPError, ValueError, EOFError, asyncio.TimeoutError) as exc:
                    logging.getLogger(__name__).warning('MJPEG retry: %.180s', exc)
                    self.clear()
                    self.store.set_topic_availability('camera', False, error='MJPEG 8081 断流，正在重试')
                    await asyncio.sleep(2)
        self.clear()
