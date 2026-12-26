"""Build and open the local Motor Lab application."""

import asyncio
import webbrowser
from pathlib import Path
from shutil import which
from socket import socket
from subprocess import run

import uvicorn

from .api import create_app


class BrowserServer(uvicorn.Server):
    async def startup(self, sockets: list[socket] | None = None) -> None:
        await super().startup(sockets=sockets)
        if self.started:
            port = self.servers[0].sockets[0].getsockname()[1]
            url = f"http://127.0.0.1:{port}/"
            if not await asyncio.to_thread(webbrowser.open_new_tab, url):
                print(f"Open Motor Lab at {url}")


def _build_frontend() -> None:
    npm = which("npm")
    if npm is None:
        raise ValueError("npm is required to build the Motor Lab frontend.")
    if not Path("node_modules").is_dir() and run([npm, "ci"]).returncode:
        raise ValueError("npm ci could not install the frontend dependencies.")
    if run([npm, "run", "build"]).returncode:
        raise ValueError("The Motor Lab frontend build failed.")


def main() -> None:
    _build_frontend()
    BrowserServer(
        uvicorn.Config(
            create_app(Path("outputs"), Path("dist").resolve()),
            host="127.0.0.1",
            port=8000,
        )
    ).run()


if __name__ == "__main__":
    main()
