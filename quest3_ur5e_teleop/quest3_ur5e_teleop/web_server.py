"""Small same-origin HTTP(S) and WebSocket server based on aiohttp."""

from __future__ import annotations

import asyncio
import json
from pathlib import Path
import ssl
import threading
from typing import Any, Callable, Dict, Optional
from urllib.parse import urlparse
import uuid

from aiohttp import ClientSession, WSMsgType, web


PacketCallback = Callable[[str, Any], Dict[str, Any]]
DisconnectCallback = Callable[[str], None]


class WebServer:
    """Serve static WebXR assets and JSON WebSockets on one origin."""

    def __init__(
        self,
        host: str,
        port: int,
        web_root: Path,
        packet_callback: PacketCallback,
        disconnect_callback: DisconnectCallback,
        recorder: Optional[Any] = None,
        certfile: str = "",
        keyfile: str = "",
    ) -> None:
        """Store server configuration and application callbacks."""
        self.host = host
        self.port = port
        self.web_root = web_root
        self.packet_callback = packet_callback
        self.disconnect_callback = disconnect_callback
        self.recorder = recorder
        self.certfile = certfile
        self.keyfile = keyfile
        self._thread: Optional[threading.Thread] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._runner: Optional[web.AppRunner] = None
        self.started = threading.Event()
        self.start_error: Optional[BaseException] = None

    @property
    def secure(self) -> bool:
        """Return whether TLS certificate and key paths are configured."""
        return bool(self.certfile and self.keyfile)

    def start(self) -> None:
        """Start the asyncio web server in a background thread."""
        self._thread = threading.Thread(
            target=self._thread_main, name="quest3-web-server", daemon=True
        )
        self._thread.start()
        self.started.wait(timeout=5.0)
        if self.start_error is not None:
            raise RuntimeError(
                "failed to start web server"
            ) from self.start_error
        if not self.started.is_set():
            raise RuntimeError("web server startup timed out")

    def stop(self) -> None:
        """Shut down the web application and background thread cleanly."""
        if self._loop is None:
            return
        future = asyncio.run_coroutine_threadsafe(self._shutdown(), self._loop)
        try:
            future.result(timeout=3.0)
        except Exception:
            pass
        self._loop.call_soon_threadsafe(self._loop.stop)
        if self._thread is not None:
            self._thread.join(timeout=3.0)

    def _thread_main(self) -> None:
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._startup())
        except BaseException as error:
            self.start_error = error
            self.started.set()
            return
        self.started.set()
        self._loop.run_forever()
        self._loop.close()

    async def _startup(self) -> None:
        app = web.Application(client_max_size=16 * 1024)
        app.router.add_get("/", self._index)
        app.router.add_get("/app.js", self._asset)
        app.router.add_get("/style.css", self._asset)
        app.router.add_get("/health", self._health)
        app.router.add_get("/camera.jpg", self._camera_jpeg)
        app.router.add_get("/api/lerobot/status", self._lerobot_status)
        app.router.add_post("/api/lerobot/{action}", self._lerobot_action)
        app.router.add_post("/api/ready", self._ready_action)
        app.router.add_get("/ws", self._websocket)
        self._runner = web.AppRunner(app, access_log=None)
        await self._runner.setup()

        context = None
        if self.secure:
            context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            context.load_cert_chain(self.certfile, self.keyfile)
        site = web.TCPSite(
            self._runner, self.host, self.port, ssl_context=context
        )
        await site.start()

    async def _shutdown(self) -> None:
        if self._runner is not None:
            await self._runner.cleanup()

    async def _index(self, _request: web.Request) -> web.FileResponse:
        return web.FileResponse(self.web_root / "index.html")

    async def _asset(self, request: web.Request) -> web.FileResponse:
        return web.FileResponse(self.web_root / request.path.lstrip("/"))

    async def _health(self, _request: web.Request) -> web.Response:
        return web.json_response(
            {
                "ok": True,
                "service": "quest3_ur5e_teleop",
                "secure": self.secure,
                "lerobot": self.recorder is not None,
            }
        )

    async def _camera_jpeg(self, _request: web.Request) -> web.Response:
        if self.recorder is None:
            return web.Response(status=404, text="camera recorder disabled")
        frame = self.recorder.camera.latest_jpeg()
        if frame is None:
            return web.Response(status=503, text="camera frame unavailable")
        return web.Response(
            body=frame,
            content_type="image/jpeg",
            headers={"Cache-Control": "no-store, max-age=0"},
        )

    async def _lerobot_status(self, _request: web.Request) -> web.Response:
        if self.recorder is None:
            return web.json_response(
                {"ok": False, "error": "lerobot recorder disabled"}, status=404
            )
        return web.json_response({"ok": True, **self.recorder.status()})

    async def _lerobot_action(self, request: web.Request) -> web.Response:
        if self.recorder is None:
            return web.json_response(
                {"ok": False, "error": "lerobot recorder disabled"}, status=404
            )
        action = request.match_info["action"]
        try:
            payload = await request.json()
            if not isinstance(payload, dict):
                payload = {}
        except Exception:
            payload = {}
        handlers = {
            "create": self.recorder.create_dataset,
            "load": self.recorder.load_dataset,
            "start": self.recorder.start_recording,
            "save": lambda _payload: self.recorder.save_episode(),
            "stop": lambda _payload: self.recorder.stop_recording(),
            "discard": lambda _payload: self.recorder.discard_episode(),
            "export": lambda _payload: self.recorder.export_dataset(),
            "mark": lambda data: self.recorder.mark_episode(
                str(data.get("outcome", ""))
            ),
        }
        handler = handlers.get(action)
        if handler is None:
            return web.json_response(
                {"ok": False, "error": f"unknown action: {action}"}, status=404
            )
        try:
            return web.json_response({"ok": True, **handler(payload)})
        except Exception as error:
            return web.json_response(
                {"ok": False, "error": str(error), **self.recorder.status()},
                status=500,
            )

    async def _ready_action(self, request: web.Request) -> web.Response:
        try:
            payload = await request.json()
            if not isinstance(payload, dict):
                payload = {}
        except Exception:
            payload = {}
        url = str(payload.get("url") or "").strip()
        if not url:
            return web.json_response(
                {"ok": False, "error": "ready action url is empty"}, status=400
            )
        parsed = urlparse(url)
        if parsed.scheme not in ("http", "https"):
            return web.json_response(
                {"ok": False, "error": "ready url must be http or https"},
                status=400,
            )
        try:
            async with ClientSession() as session:
                async with session.post(url, timeout=5.0) as response:
                    text = await response.text()
                    return web.json_response(
                        {
                            "ok": 200 <= response.status < 300,
                            "status": response.status,
                            "url": url,
                            "body": text[:500],
                        },
                        status=200 if 200 <= response.status < 300 else 502,
                    )
        except Exception as error:
            return web.json_response(
                {"ok": False, "error": str(error), "url": url}, status=502
            )

    async def _websocket(self, request: web.Request) -> web.WebSocketResponse:
        socket = web.WebSocketResponse(
            heartbeat=10.0, receive_timeout=30.0, max_msg_size=16 * 1024
        )
        await socket.prepare(request)
        client_id = uuid.uuid4().hex
        await socket.send_json(
            {
                "type": "hello",
                "version": 2,
                "client_id": client_id,
                "secure": request.secure,
            }
        )
        try:
            async for message in socket:
                if message.type == WSMsgType.TEXT:
                    try:
                        packet = json.loads(message.data)
                        response = self.packet_callback(client_id, packet)
                    except json.JSONDecodeError:
                        response = {
                            "type": "error",
                            "code": "invalid_json",
                            "message": "message is not valid JSON",
                        }
                    except Exception as error:
                        response = {
                            "type": "error",
                            "code": "server_error",
                            "message": str(error),
                        }
                    if response:
                        await socket.send_json(response)
                elif message.type == WSMsgType.ERROR:
                    break
        finally:
            self.disconnect_callback(client_id)
        return socket
