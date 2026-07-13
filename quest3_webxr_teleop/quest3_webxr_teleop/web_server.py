"""Small same-origin HTTP(S) and WebSocket server based on aiohttp."""

from __future__ import annotations

import asyncio
import json
from pathlib import Path
import ssl
import threading
from typing import Any, Callable, Dict, Optional
import uuid

from aiohttp import WSMsgType, web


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
        certfile: str = "",
        keyfile: str = "",
    ) -> None:
        """Store server configuration and application callbacks."""
        self.host = host
        self.port = port
        self.web_root = web_root
        self.packet_callback = packet_callback
        self.disconnect_callback = disconnect_callback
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
                "service": "quest3_webxr_teleop",
                "secure": self.secure,
            }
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
