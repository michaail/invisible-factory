"""Generic multi-product FastAPI + SQLite digital-twin telemetry & command API (`INF-07`, `P4-R02`).

Ingests binary Protobuf `TelemetryFrame` messages and accepts operator `CommandFrame`
commands over HTTP (JSON or Protobuf) and WebSocket for any product workspace under
`products/<product_id>/`, persisting normalized channel payloads via SQLAlchemy
(SQLite in local/CI, Postgres/TimescaleDB-ready).
"""

from __future__ import annotations

import json
import os
import time
from collections.abc import Generator
from pathlib import Path
from typing import Any

from fastapi import Depends, FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from pydantic import BaseModel, ConfigDict, Field
from sqlalchemy import Boolean, Float, Integer, LargeBinary, String, Text, create_engine, desc
from sqlalchemy.orm import DeclarativeBase, Mapped, Session, mapped_column, sessionmaker

from factory.software_checks.verify import load_product_pb2
from factory.workspace import resolve_product

REPO_ROOT = Path(__file__).resolve().parent.parent.parent


class Base(DeclarativeBase):
    pass


class TelemetryRecord(Base):
    __tablename__ = "telemetry_frames"

    id: Mapped[int] = mapped_column(Integer, primary_key=True, autoincrement=True)
    product_id: Mapped[str] = mapped_column(String(64), index=True)
    timestamp_us: Mapped[int] = mapped_column(Integer, index=True)
    sequence_id: Mapped[int] = mapped_column(Integer, index=True)
    mode: Mapped[str] = mapped_column(String(48))
    channels_json: Mapped[str] = mapped_column(Text, default="{}")
    bus_voltage_v: Mapped[float] = mapped_column(Float)
    bus_current_a: Mapped[float] = mapped_column(Float)
    pcb_temp_c: Mapped[float] = mapped_column(Float)
    active_fault: Mapped[str] = mapped_column(String(48))
    safety_enabled: Mapped[bool] = mapped_column(Boolean)
    raw_protobuf: Mapped[bytes] = mapped_column(LargeBinary, default=b"")


class CommandRecord(Base):
    __tablename__ = "command_frames"

    id: Mapped[int] = mapped_column(Integer, primary_key=True, autoincrement=True)
    product_id: Mapped[str] = mapped_column(String(64), index=True)
    timestamp_us: Mapped[int] = mapped_column(Integer, index=True)
    sequence_id: Mapped[int] = mapped_column(Integer, index=True)
    mode: Mapped[str] = mapped_column(String(48))
    targets_json: Mapped[str] = mapped_column(Text, default="{}")
    max_effort_limit: Mapped[float] = mapped_column(Float, default=0.0)
    clear_latched_faults: Mapped[bool] = mapped_column(Boolean)
    heartbeat_ack: Mapped[bool] = mapped_column(Boolean)
    raw_protobuf: Mapped[bytes] = mapped_column(LargeBinary, default=b"")


class CommandPayload(BaseModel):
    """Flexible multi-product command payload supporting `targets` dict or legacy named fields."""

    model_config = ConfigDict(extra="allow")

    mode: str = Field(default="CONTROL_MODE_DISABLED")
    targets: dict[str, float] = Field(default_factory=dict)
    max_effort_limit: float | None = None
    clear_latched_faults: bool = False
    heartbeat_ack: bool = True


def _extract_proto_channels(frame: Any) -> dict[str, dict[str, float | int]]:
    """Extract all nested channel/axis submessages dynamically from any TelemetryFrame."""
    channels: dict[str, dict[str, float | int]] = {}
    for field_desc, value in frame.ListFields():
        if field_desc.type == field_desc.TYPE_MESSAGE:
            sub: dict[str, float | int] = {}
            for sub_desc, sub_val in value.ListFields():
                sub[sub_desc.name] = (
                    int(sub_val) if isinstance(sub_val, int) else round(float(sub_val), 6)
                )
            channels[field_desc.name] = sub
    return channels


def _extract_command_targets(cmd: Any) -> tuple[dict[str, float], float]:
    """Extract target float fields and effort limit dynamically from any CommandFrame."""
    targets: dict[str, float] = {}
    effort_limit = 0.0
    for field_desc in cmd.DESCRIPTOR.fields:
        if field_desc.type != field_desc.TYPE_FLOAT:
            continue
        val = float(getattr(cmd, field_desc.name))
        if "limit" in field_desc.name:
            effort_limit = val
        elif field_desc.number in (4, 5) or "target" in field_desc.name:
            targets[field_desc.name] = val
    return targets, effort_limit


def _resolve_pb_and_product(product_root: Path | None) -> tuple[str, Any]:
    if product_root is not None:
        return product_root.name, load_product_pb2(product_root)
    ctx = resolve_product(REPO_ROOT, product_id=None)
    return ctx.product_id, load_product_pb2(ctx.product_root)


def create_twin_app(
    database_url: str | None = None,
    product_root: Path | None = None,
) -> FastAPI:
    """Create a FastAPI digital-twin service bound to any product's compiled Protobuf schema."""
    product_id, pb = _resolve_pb_and_product(product_root)

    db_url = database_url or os.environ.get("FACTORY_CLOUD_DB_URL", "sqlite:///./cloud_twin.db")
    connect_args = {"check_same_thread": False} if db_url.startswith("sqlite") else {}
    engine = create_engine(db_url, connect_args=connect_args)
    Base.metadata.create_all(bind=engine)
    session_local = sessionmaker(bind=engine, autocommit=False, autoflush=False)

    app = FastAPI(title=f"Physical Factory Digital Twin ({product_id})", version="0.4.0")
    cmd_seq = {"n": 0}

    def get_db() -> Generator[Session, None, None]:
        db = session_local()
        try:
            yield db
        finally:
            db.close()

    def _persist_telemetry(payload: bytes, db: Session) -> TelemetryRecord:
        frame = pb.TelemetryFrame()
        try:
            frame.ParseFromString(payload)
        except Exception as exc:  # noqa: BLE001
            raise HTTPException(status_code=400, detail=f"Invalid Protobuf payload: {exc}") from exc

        channels = _extract_proto_channels(frame)
        mode_name = (
            pb.ControlMode.Name(frame.mode)
            if hasattr(pb, "ControlMode")
            else str(int(frame.mode))
        )
        fault_name = (
            pb.FaultCode.Name(frame.active_fault)
            if hasattr(pb, "FaultCode")
            else str(int(frame.active_fault))
        )
        record = TelemetryRecord(
            product_id=product_id,
            timestamp_us=int(frame.timestamp_us),
            sequence_id=int(frame.sequence_id),
            mode=mode_name,
            channels_json=json.dumps(channels, sort_keys=True),
            bus_voltage_v=float(frame.bus_voltage_v),
            bus_current_a=float(frame.bus_current_a),
            pcb_temp_c=float(frame.pcb_temp_c),
            active_fault=fault_name,
            safety_enabled=bool(frame.safety_enabled),
            raw_protobuf=payload,
        )
        db.add(record)
        db.commit()
        db.refresh(record)
        return record

    def _persist_command(cmd: Any, db: Session) -> CommandRecord:
        targets, effort_limit = _extract_command_targets(cmd)
        mode_name = (
            pb.ControlMode.Name(cmd.mode) if hasattr(pb, "ControlMode") else str(int(cmd.mode))
        )
        rec = CommandRecord(
            product_id=product_id,
            timestamp_us=int(cmd.timestamp_us),
            sequence_id=int(cmd.sequence_id),
            mode=mode_name,
            targets_json=json.dumps(targets, sort_keys=True),
            max_effort_limit=effort_limit,
            clear_latched_faults=bool(cmd.clear_latched_faults),
            heartbeat_ack=bool(cmd.heartbeat_ack),
            raw_protobuf=cmd.SerializeToString(),
        )
        db.add(rec)
        db.commit()
        db.refresh(rec)
        return rec

    @app.get("/health")
    def health() -> dict[str, str]:
        return {"status": "ok", "product_id": product_id, "version": "0.4.0"}

    @app.post("/api/v1/telemetry/protobuf")
    async def ingest_protobuf(
        request: Request,
        db: Session = Depends(get_db),  # noqa: B008
    ) -> dict[str, Any]:
        payload = await request.body()
        record = _persist_telemetry(payload, db)
        return {
            "id": record.id,
            "product_id": record.product_id,
            "sequence_id": record.sequence_id,
            "active_fault": record.active_fault,
            "safety_enabled": record.safety_enabled,
        }

    @app.get("/api/v1/telemetry/latest")
    def latest_telemetry(db: Session = Depends(get_db)) -> dict[str, Any]:  # noqa: B008
        rec = db.query(TelemetryRecord).order_by(desc(TelemetryRecord.id)).first()
        if rec is None:
            raise HTTPException(status_code=404, detail="No telemetry ingested yet")
        channels: dict[str, Any] = json.loads(rec.channels_json)
        resp: dict[str, Any] = {
            "product_id": rec.product_id,
            "sequence_id": rec.sequence_id,
            "mode": rec.mode,
            "channels": channels,
            "bus_voltage_v": rec.bus_voltage_v,
            "bus_current_a": rec.bus_current_a,
            "pcb_temp_c": rec.pcb_temp_c,
            "active_fault": rec.active_fault,
            "safety_enabled": rec.safety_enabled,
        }
        return resp

    @app.post("/api/v1/command")
    def send_command_json(
        body: CommandPayload,
        db: Session = Depends(get_db),  # noqa: B008
    ) -> dict[str, Any]:
        try:
            mode_val = pb.ControlMode.Value(body.mode)
        except ValueError as exc:
            raise HTTPException(status_code=422, detail=f"Unknown mode: {body.mode}") from exc

        cmd_seq["n"] += 1
        cmd_kwargs: dict[str, Any] = {
            "timestamp_us": int(time.time() * 1e6),
            "sequence_id": cmd_seq["n"],
            "mode": mode_val,
            "clear_latched_faults": body.clear_latched_faults,
            "heartbeat_ack": body.heartbeat_ack,
        }
        # Populate CommandFrame fields dynamically from `targets` and any extra JSON keys
        extra_vals = dict(body.model_extra or {})
        merged_inputs: dict[str, Any] = {**body.targets, **extra_vals}
        cmd_fields = {f.name: f for f in pb.CommandFrame.DESCRIPTOR.fields}
        for fname, fdesc in cmd_fields.items():
            if fname in cmd_kwargs:
                continue
            if fname in merged_inputs:
                cmd_kwargs[fname] = float(merged_inputs[fname])
            elif "limit" in fname and body.max_effort_limit is not None:
                cmd_kwargs[fname] = float(body.max_effort_limit)
            elif fdesc.type == fdesc.TYPE_FLOAT and body.targets:
                # Match short joint names (e.g. `cart` -> `cart_target_mm`)
                for tkey, tval in body.targets.items():
                    if fname.startswith(f"{tkey}_"):
                        cmd_kwargs[fname] = float(tval)
                        break

        cmd = pb.CommandFrame(**cmd_kwargs)
        rec = _persist_command(cmd, db)
        targets_map: dict[str, float] = json.loads(rec.targets_json)
        out: dict[str, Any] = {
            "id": rec.id,
            "product_id": rec.product_id,
            "sequence_id": rec.sequence_id,
            "mode": rec.mode,
            "targets": targets_map,
            "max_effort_limit": rec.max_effort_limit,
            "protobuf_bytes_len": len(rec.raw_protobuf),
        }
        out.update(targets_map)
        return out

    @app.post("/api/v1/command/protobuf")
    async def send_command_protobuf(
        request: Request,
        db: Session = Depends(get_db),  # noqa: B008
    ) -> dict[str, Any]:
        payload = await request.body()
        cmd = pb.CommandFrame()
        try:
            cmd.ParseFromString(payload)
        except Exception as exc:  # noqa: BLE001
            raise HTTPException(status_code=400, detail=f"Invalid CommandFrame: {exc}") from exc
        rec = _persist_command(cmd, db)
        targets_map: dict[str, float] = json.loads(rec.targets_json)
        return {
            "id": rec.id,
            "product_id": rec.product_id,
            "sequence_id": rec.sequence_id,
            "mode": rec.mode,
            "targets": targets_map,
            **targets_map,
        }

    @app.get("/api/v1/command/latest")
    def latest_command(db: Session = Depends(get_db)) -> dict[str, Any]:  # noqa: B008
        rec = db.query(CommandRecord).order_by(desc(CommandRecord.id)).first()
        if rec is None:
            raise HTTPException(status_code=404, detail="No commands sent yet")
        targets_map: dict[str, float] = json.loads(rec.targets_json)
        return {
            "product_id": rec.product_id,
            "sequence_id": rec.sequence_id,
            "mode": rec.mode,
            "targets": targets_map,
            "max_effort_limit": rec.max_effort_limit,
            "clear_latched_faults": rec.clear_latched_faults,
            "heartbeat_ack": rec.heartbeat_ack,
            **targets_map,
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
                if latest_cmd is not None and latest_cmd.raw_protobuf:
                    await websocket.send_bytes(latest_cmd.raw_protobuf)
                else:
                    await websocket.send_bytes(b"")
        except WebSocketDisconnect:
            pass
        finally:
            db.close()

    return app


app = create_twin_app()
