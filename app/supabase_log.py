"""Minimal Supabase run logger. No-ops if SUPABASE_URL is unset, so sim work never blocks on it."""
import os
from typing import Any

from dotenv import load_dotenv

load_dotenv()
_client = None


def _db():
    global _client
    if _client is None and os.getenv("SUPABASE_URL"):
        from supabase import create_client

        _client = create_client(os.environ["SUPABASE_URL"], os.environ["SUPABASE_SERVICE_ROLE_KEY"])
    return _client


def start_run(task: str, model: str | None = None, backend: str = "sim") -> str | None:
    db = _db()
    if not db:
        return None
    row = db.table("runs").insert({"task": task, "model": model, "backend": backend}).execute()
    return row.data[0]["id"]


def log_event(run_id: str | None, kind: str, payload: dict[str, Any]) -> None:
    db = _db()
    if db and run_id:
        db.table("events").insert({"run_id": run_id, "kind": kind, "payload": payload}).execute()


def finish_run(run_id: str | None, outcome: str, detail: str = "") -> None:
    db = _db()
    if db and run_id:
        db.table("runs").update({"outcome": outcome, "detail": detail}).eq("id", run_id).execute()
