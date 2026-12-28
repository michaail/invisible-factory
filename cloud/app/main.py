"""FastAPI + SQLite digital-twin telemetry ingestion & outbound CommandFrame API (`INF-07`).

Ingests binary `pan_tilt.v1.TelemetryFrame` Protobuf messages and accepts operator
`pan_tilt.v1.CommandFrame` commands over HTTP (JSON or Protobuf) and WebSocket,
persisting records via SQLAlchemy (SQLite in local/CI, Postgres/TimescaleDB-ready).
"""

from __future__ import annotations

import os
import time
from collections.abc import Generator
from typing import Any

from fastapi import Depends, FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from pydantic import BaseModel, Field
from sqlalchemy import Boolean, Float, Integer, String, create_engine, desc
from sqlalchemy.orm import DeclarativeBase, Mapped, Session, mapped_column, sessionmaker

from cloud.generated import telemetry_pb2

_PB: Any = telemetry_pb2


class Base(DeclarativeBase):
    pass


class TelemetryRecord(Base):
    __tablename__ = "telemetry_frames"

    id: Mapped[int] = mapped_column(Integer, primary_key=True, autoincrement=True)
    timestamp_us: Mapped[int] = mapped_column(Integer, index=True)
    sequence_id: Mapped[int] = mapped_column(Integer, index=True)
    mode: Mapped[str] = mapped_column(String(40))
    pan_position_deg: Mapped[float] = mapped_column(Float)
    pan_torque_nm: Mapped[float] = mapped_column(Float)
    tilt_position_deg: Mapped[float] = mapped_column(Float)
    tilt_torque_nm: Mapped[float] = mapped_column(Float)
    bus_voltage_v: Mapped[float] = mapped_column(Float)
    bus_current_a: Mapped[float] = mapped_column(Float)
    pcb_temp_c: Mapped[float] = mapped_column(Float)
    active_fault: Mapped[str] = mapped_column(String(48))
    safety_enabled: Mapped[bool] = mapped_column(Boolean)


class CommandRecord(Base):
    __tablename__ = "command_frames"

    id: Mapped[int] = mapped_column(Integer, primary_key=True, autoincrement=True)
    timestamp_us: Mapped[int] = mapped_column(Integer, index=True)
    sequence_id: Mapped[int] = mapped_column(Integer, index=True)
    mode: Mapped[str] = mapped_column(String(40))
    pan_target: Mapped[float] = mapped_column(Float)
    tilt_target: Mapped[float] = mapped_column(Float)
    max_torque_limit_nm: Mapped[float] = mapped_column(Float)
    clear_latched_faults: Mapped[bool] = mapped_column(Boolean)
    heartbeat_ack: Mapped[bool] = mapped_column(Boolean)


class CommandPayload(BaseModel):
    mode: str = Field(default="CONTROL_MODE_POSITION_DEG")
    pan_target: float = Field(ge=-165.0, le=165.0)
    tilt_target: float = Field(ge=-40.0, le=85.0)
    max_torque_limit_nm: float = Field(default=1.04, gt=0.0, le=1.53)
    clear_latched_faults: bool = False
    heartbeat_ack: bool = True


def create_twin_app(database_url: str | None = None) -> FastAPI:
    db_url = database_url or os.environ.get("FACTORY_CLOUD_DB_URL", "sqlite:///./cloud_twin.db")
    connect_args = {"check_same_thread": False} if db_url.startswith("sqlite") else {}
    engine = create_engine(db_url, connect_args=connect_args)
    Base.metadata.create_all(bind=engine)
    session_local = sessionmaker(bind=engine, autocommit=False, autoflush=False)

    app = FastAPI(title="Physical Factory Digital Twin", version="0.2.0")
    cmd_seq = {"n": 0}

    def get_db() -> Generator[Session, None, None]:
        db = session_local()
        try:
            yield db
        finally:
            db.close()

    def _persist_telemetry(payload: bytes, db: Session) -> TelemetryRecord:
        frame = _PB.TelemetryFrame()
        try:
            frame.ParseFromString(payload)
        except Exception as exc:  # noqa: BLE001
            raise HTTPException(status_code=400, detail=f"Invalid Protobuf payload: {exc}") from exc

        record = TelemetryRecord(
            timestamp_us=int(frame.timestamp_us),
            sequence_id=int(frame.sequence_id),
            mode=_PB.ControlMode.Name(frame.mode),
            pan_position_deg=float(frame.pan.position_deg),
            pan_torque_nm=float(frame.pan.torque_nm),
            tilt_position_deg=float(frame.tilt.position_deg),
            tilt_torque_nm=float(frame.tilt.torque_nm),
            bus_voltage_v=float(frame.bus_voltage_v),
            bus_current_a=float(frame.bus_current_a),
            pcb_temp_c=float(frame.pcb_temp_c),
            active_fault=_PB.FaultCode.Name(frame.active_fault),
            safety_enabled=bool(frame.safety_enabled),
        )
        db.add(record)
        db.commit()
        db.refresh(record)
        return record

    def _persist_command(cmd: Any, db: Session) -> CommandRecord:
        rec = CommandRecord(
            timestamp_us=int(cmd.timestamp_us),
            sequence_id=int(cmd.sequence_id),
            mode=_PB.ControlMode.Name(cmd.mode),
            pan_target=float(cmd.pan_target),
            tilt_target=float(cmd.tilt_target),
            max_torque_limit_nm=float(cmd.max_torque_limit_nm),
            clear_latched_faults=bool(cmd.clear_latched_faults),
            heartbeat_ack=bool(cmd.heartbeat_ack),
        )
        db.add(rec)
        db.commit()
        db.refresh(rec)
        return rec

    @app.get("/health")
    def health() -> dict[str, str]:
        return {"status": "ok", "product_id": "pan_tilt_v01", "version": "0.2.0"}

    @app.post("/api/v1/telemetry/protobuf")
    async def ingest_protobuf(
        request: Request,
        db: Session = Depends(get_db),  # noqa: B008
    ) -> dict[str, Any]:
        payload = await request.body()
        record = _persist_telemetry(payload, db)
        return {
            "id": record.id,
            "sequence_id": record.sequence_id,
            "active_fault": record.active_fault,
            "safety_enabled": record.safety_enabled,
        }

    @app.get("/api/v1/telemetry/latest")
    def latest_telemetry(db: Session = Depends(get_db)) -> dict[str, Any]:  # noqa: B008
        rec = db.query(TelemetryRecord).order_by(desc(TelemetryRecord.id)).first()
        if rec is None:
            raise HTTPException(status_code=404, detail="No telemetry ingested yet")
        return {
            "sequence_id": rec.sequence_id,
            "mode": rec.mode,
            "pan_position_deg": rec.pan_position_deg,
            "tilt_position_deg": rec.tilt_position_deg,
            "bus_voltage_v": rec.bus_voltage_v,
            "active_fault": rec.active_fault,
            "safety_enabled": rec.safety_enabled,
        }

    @app.post("/api/v1/command")
    def send_command_json(
        body: CommandPayload,
        db: Session = Depends(get_db),  # noqa: B008
    ) -> dict[str, Any]:
        try:
            mode_val = _PB.ControlMode.Value(body.mode)
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=f"Unknown mode: {body.mode}") from exc
        cmd_seq["n"] += 1
        cmd = _PB.CommandFrame(
            timestamp_us=int(time.time() * 1e6),
            sequence_id=cmd_seq["n"],
            mode=mode_val,
            pan_target=body.pan_target,
            tilt_target=body.tilt_target,
            max_torque_limit_nm=body.max_torque_limit_nm,
            clear_latched_faults=body.clear_latched_faults,
            heartbeat_ack=body.heartbeat_ack,
        )
        rec = _persist_command(cmd, db)
        return {
            "id": rec.id,
            "sequence_id": rec.sequence_id,
            "mode": rec.mode,
            "pan_target": rec.pan_target,
            "tilt_target": rec.tilt_target,
            "protobuf_bytes_len": len(cmd.SerializeToString()),
        }

    @app.post("/api/v1/command/protobuf")
    async def send_command_protobuf(
        request: Request,
        db: Session = Depends(get_db),  # noqa: B008
    ) -> dict[str, Any]:
        payload = await request.body()
        cmd = _PB.CommandFrame()
        try:
            cmd.ParseFromString(payload)
        except Exception as exc:  # noqa: BLE001
            raise HTTPException(status_code=400, detail=f"Invalid CommandFrame: {exc}") from exc
        rec = _persist_command(cmd, db)
        return {
            "id": rec.id,
            "sequence_id": rec.sequence_id,
            "mode": rec.mode,
            "pan_target": rec.pan_target,
            "tilt_target": rec.tilt_target,
        }

    @app.get("/api/v1/command/latest")
    def latest_command(db: Session = Depends(get_db)) -> dict[str, Any]:  # noqa: B008
        rec = db.query(CommandRecord).order_by(desc(CommandRecord.id)).first()
        if rec is None:
            raise HTTPException(status_code=404, detail="No commands sent yet")
        return {
            "sequence_id": rec.sequence_id,
            "mode": rec.mode,
            "pan_target": rec.pan_target,
            "tilt_target": rec.tilt_target,
            "max_torque_limit_nm": rec.max_torque_limit_nm,
            "clear_latched_faults": rec.clear_latched_faults,
            "heartbeat_ack": rec.heartbeat_ack,
        }

    @app.websocket("/ws/telemetry")
    async def ws_telemetry(websocket: WebSocket) -> None:
        await websocket.accept()
        db = session_local()
        try:
            while True:
                data = await websocket.receive_bytes()
                rec = _persist_telemetry(data, db)
                await websocket.send_json(
                    {"ack_sequence_id": rec.sequence_id, "active_fault": rec.active_fault}
                )
        except WebSocketDisconnect:
            pass
        finally:
            db.close()

    @app.websocket("/ws/control")
    async def ws_control(websocket: WebSocket) -> None:
        """Bidirectional control channel: receives TelemetryFrame, returns latest CommandFrame."""
        await websocket.accept()
        db = session_local()
        try:
            while True:
                data = await websocket.receive_bytes()
                _persist_telemetry(data, db)
                latest_cmd = db.query(CommandRecord).order_by(desc(CommandRecord.id)).first()
                if latest_cmd is not None:
                    cmd_msg = _PB.CommandFrame(
                        timestamp_us=latest_cmd.timestamp_us,
                        sequence_id=latest_cmd.sequence_id,
                        mode=_PB.ControlMode.Value(latest_cmd.mode),
                        pan_target=latest_cmd.pan_target,
                        tilt_target=latest_cmd.tilt_target,
                        max_torque_limit_nm=latest_cmd.max_torque_limit_nm,
                        clear_latched_faults=latest_cmd.clear_latched_faults,
                        heartbeat_ack=latest_cmd.heartbeat_ack,
                    )
                    await websocket.send_bytes(cmd_msg.SerializeToString())
                else:
                    await websocket.send_bytes(b"")
        except WebSocketDisconnect:
            pass
        finally:
            db.close()

    return app


app = create_twin_app()
