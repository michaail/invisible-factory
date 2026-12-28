"""FastAPI + SQLite digital-twin telemetry ingestion service (`INF-07`).

Ingests binary `pan_tilt.v1.TelemetryFrame` Protobuf messages (compiled from
`spec/contracts/telemetry.proto` into `cloud/generated/telemetry_pb2.py`) over
HTTP POST and WebSocket, persisting records via SQLAlchemy (SQLite in local/CI,
Postgres/TimescaleDB-ready schema).
"""

from __future__ import annotations

import os
from collections.abc import Generator
from typing import Any

from fastapi import Depends, FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from sqlalchemy import Boolean, Float, Integer, String, create_engine, desc
from sqlalchemy.orm import DeclarativeBase, Mapped, Session, mapped_column, sessionmaker

from cloud.generated import telemetry_pb2  # type: ignore[attr-defined]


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


def create_twin_app(database_url: str | None = None) -> FastAPI:
    db_url = database_url or os.environ.get("FACTORY_CLOUD_DB_URL", "sqlite:///./cloud_twin.db")
    connect_args = {"check_same_thread": False} if db_url.startswith("sqlite") else {}
    engine = create_engine(db_url, connect_args=connect_args)
    Base.metadata.create_all(bind=engine)
    session_local = sessionmaker(bind=engine, autocommit=False, autoflush=False)

    app = FastAPI(title="Physical Factory Digital Twin", version="0.1.0")

    def get_db() -> Generator[Session, None, None]:
        db = session_local()
        try:
            yield db
        finally:
            db.close()

    def _persist_proto(payload: bytes, db: Session) -> TelemetryRecord:
        frame = telemetry_pb2.TelemetryFrame()
        try:
            frame.ParseFromString(payload)
        except Exception as exc:  # noqa: BLE001
            raise HTTPException(status_code=400, detail=f"Invalid Protobuf payload: {exc}") from exc

        record = TelemetryRecord(
            timestamp_us=int(frame.timestamp_us),
            sequence_id=int(frame.sequence_id),
            mode=telemetry_pb2.ControlMode.Name(frame.mode),
            pan_position_deg=float(frame.pan.position_deg),
            pan_torque_nm=float(frame.pan.torque_nm),
            tilt_position_deg=float(frame.tilt.position_deg),
            tilt_torque_nm=float(frame.tilt.torque_nm),
            bus_voltage_v=float(frame.bus_voltage_v),
            bus_current_a=float(frame.bus_current_a),
            pcb_temp_c=float(frame.pcb_temp_c),
            active_fault=telemetry_pb2.FaultCode.Name(frame.active_fault),
            safety_enabled=bool(frame.safety_enabled),
        )
        db.add(record)
        db.commit()
        db.refresh(record)
        return record

    @app.get("/health")
    def health() -> dict[str, str]:
        return {"status": "ok", "product_id": "pan_tilt_v01"}

    @app.post("/api/v1/telemetry/protobuf")
    async def ingest_protobuf(
        request: Request,
        db: Session = Depends(get_db),  # noqa: B008
    ) -> dict[str, Any]:
        payload = await request.body()
        record = _persist_proto(payload, db)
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

    @app.websocket("/ws/telemetry")
    async def ws_telemetry(websocket: WebSocket) -> None:
        await websocket.accept()
        db = session_local()
        try:
            while True:
                data = await websocket.receive_bytes()
                rec = _persist_proto(data, db)
                await websocket.send_json(
                    {"ack_sequence_id": rec.sequence_id, "active_fault": rec.active_fault}
                )
        except WebSocketDisconnect:
            pass
        finally:
            db.close()

    return app


app = create_twin_app()
