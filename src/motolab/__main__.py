"""Build and open the local MotoLab application."""

import asyncio
import webbrowser
from pathlib import Path
from shutil import which
from subprocess import run

import uvicorn

from .api import create_app


class BrowserServer(uvicorn.Server):
    async def startup(self, sockets=None):
        await super().startup(sockets=sockets)
        if self.started:
            port = self.servers[0].sockets[0].getsockname()[1]
            url = f"http://127.0.0.1:{port}/"
            if not await asyncio.to_thread(webbrowser.open_new_tab, url):
                print(f"Open MotoLab at {url}")


def build_frontend():
    npm = which("npm")
    if npm is None:
        raise ValueError("npm is required to build the MotoLab frontend.")
    if not Path("node_modules").is_dir() and run([npm, "ci"]).returncode:
        raise ValueError("npm ci could not install the frontend dependencies.")
    if run([npm, "run", "build"]).returncode:
        raise ValueError("The MotoLab frontend build failed.")


def main():
    build_frontend()
    BrowserServer(
        uvicorn.Config(
            create_app(Path("outputs"), Path("dist").resolve()),
            host="127.0.0.1",
            port=8000,
        )
    ).run()


if __name__ == "__main__":
    main()
