"""Launch entry point for Drone GyroCheck AI on http://localhost:8501."""

from __future__ import annotations

import uvicorn

from gyrocheck.server import app

__all__ = ["app"]


if __name__ == "__main__":
    uvicorn.run(
        "gyrocheck.server:app",
        host="127.0.0.1",
        port=8501,
        reload=False,
        log_level="info",
    )
