import os
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Optional

from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel

from bag_recorder import BagRecorder, RecorderError, SharedMemoryUnavailable


recorder = BagRecorder(Path(os.environ.get("BAG_DIR", "/workspace/bags")))


@asynccontextmanager
async def lifespan(app: FastAPI):
    yield
    recorder.stop()


app = FastAPI(title="rosbag api", lifespan=lifespan)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=False,
    allow_methods=["*"],
    allow_headers=["*"],
)


class HealthResponse(BaseModel):
    ok: bool = True


class BagStatus(BaseModel):
    recording: bool
    status: str
    file: Optional[str] = None
    error: Optional[str] = None
    action: Optional[str] = None


@app.get("/healthz", response_model=HealthResponse)
def healthz() -> HealthResponse:
    return HealthResponse()


@app.get("/bag/status", response_model=BagStatus)
def bag_status() -> BagStatus:
    return BagStatus(**recorder.status())


@app.post("/bag/start", response_model=BagStatus)
def bag_start() -> BagStatus:
    try:
        return BagStatus(**recorder.start())
    except SharedMemoryUnavailable as exc:
        raise HTTPException(status_code=503, detail=str(exc)) from exc
    except RecorderError as exc:
        raise HTTPException(status_code=500, detail=str(exc)) from exc


@app.post("/bag/stop", response_model=BagStatus)
def bag_stop() -> BagStatus:
    result = recorder.stop()
    if result["error"]:
        raise HTTPException(status_code=500, detail=result["error"])
    return BagStatus(**result)
