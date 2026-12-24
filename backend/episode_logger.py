"""Episode bookkeeping runs on the API event loop; only sealed records go to disk."""
import json
from datetime import datetime, timezone
from pathlib import Path
from time import monotonic
from uuid import uuid4

from shared.schemas import EpisodeStart, EpisodeStop, EpisodeSummary


def timestamp():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


class EpisodeLogger:
    def __init__(self, directory: Path):
        self.directory = directory
        self.current = None

    def start(self, request: EpisodeStart | None = None) -> str:
        self.started = monotonic()
        self.current = {
            "episode_id": uuid4().hex,
            "task_name": request.task_name if request else "auto",
            "notes": request.notes if request else "",
            "automatic": request is None,
            "started_at": timestamp(),
            "steps": [],
        }
        return self.current["episode_id"]

    def begin(self, action, request, mode, before):
        if self.current is None:
            self.start()
        entry = {
            "timestamp": timestamp(), "action": action, "params": request.model_dump(),
            "control_mode": mode, "before": before.model_dump(),
        }
        # Reserve the slot on arrival, not completion (BUSY and estop may finish first).
        self.current["steps"].append(entry)
        return entry

    def seal(self, stop: EpisodeStop | None = None, *, task_success=False):
        episode = self.current
        self.current = None
        if episode is None:
            return None
        count = len(episode["steps"])
        rejected = sum(not entry["ok"] for entry in episode["steps"])
        summary = EpisodeSummary(
            episode_id=episode["episode_id"], total_steps=count, rejected=rejected,
            elapsed_ms=round((monotonic() - self.started) * 1000, 3),
            success_rate=(count - rejected) / count if count else 0,
            success=stop.success if stop else task_success,
        )
        episode.update(ended_at=timestamp(), stop_notes=stop.notes if stop else "",
                       summary=summary.model_dump())
        return episode

    def save(self, episode):
        if episode is None:
            return
        self.directory.mkdir(parents=True, exist_ok=True)
        path = self.directory / (episode["episode_id"] + ".json")
        tmp = path.with_suffix(".tmp")
        with tmp.open("w", encoding="utf-8") as file:
            json.dump(episode, file, ensure_ascii=False, allow_nan=False, indent=2)
        tmp.replace(path)
