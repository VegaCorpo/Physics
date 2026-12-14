from __future__ import annotations

import json
import math
import os
import subprocess
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path

from . import bench, build, config, milestone_build, results
from .milestone_build import Toolchain
from .paths import CONFIG_DIR, RESULTS_DIR, WORK_DIR

PLAN_PATH = CONFIG_DIR / "milestones.json"
MILESTONES_DIR = RESULTS_DIR / "milestones"
SCENE_DIR = WORK_DIR / "scenes"
LEGACY_API = "legacy"


class MilestoneError(RuntimeError):
    pass


@dataclass(frozen=True)
class Measurement:
    milestone: dict
    built: build.Build
    plan: dict


def load_plan(path: Path = PLAN_PATH) -> dict:
    return config.load_json(path)


def _build(toolchain: Toolchain, milestone: dict) -> build.Build:
    if milestone["api"] == LEGACY_API:
        return milestone_build.prepare_legacy(toolchain, milestone["ref"])
    return milestone_build.prepare_engine(toolchain, milestone["ref"])


def _bench_command(measurement: Measurement, bodies: int, output: Path) -> list[str]:
    plan = measurement.plan
    integrator = measurement.milestone.get("integrator")
    return [measurement.built.runner, "bench", "--lib", measurement.built.lib,
            "--scene", str(bench.cluster_scene(SCENE_DIR, bodies, plan["seed"])), "--dt", repr(plan["dt"]),
            "--frames", str(plan["frames"][str(bodies)]), "--warmup", str(plan["warmup"]),
            "--repeats", str(plan["repeats"]), "--out", str(output),
            *(["--integrator", integrator] if integrator else [])]


def _run_bench(measurement: Measurement, bodies: int) -> dict:
    output = WORK_DIR / measurement.built.label / f"milestone-{bodies}.json"
    completed = subprocess.run(_bench_command(measurement, bodies, output), capture_output=True, text=True, check=False)
    if completed.returncode != 0:
        raise MilestoneError(f"{measurement.built.label} with {bodies} bodies: {completed.stderr.strip()}")
    with open(output, encoding="utf-8") as handle:
        return json.load(handle)


def _summarize(bodies: int, raw: dict) -> dict:
    update = [value for repeat in raw["repeats"] for value in repeat["update_ms"]]
    non_finite = sum(repeat["non_finite"] for repeat in raw["repeats"])
    return {"bodies": bodies, "update_ms": bench.stats(update), "non_finite": non_finite}


def _measure_count(measurement: Measurement, bodies: int) -> dict:
    if bodies > measurement.milestone.get("max_bodies", math.inf):
        return {"bodies": bodies, "skipped": measurement.milestone["limit"]}
    print(f"[milestone] {measurement.built.label}: {bodies} bodies", flush=True)
    summary = _summarize(bodies, _run_bench(measurement, bodies))
    print(f"            median update {summary['update_ms']['median']:.4f} ms", flush=True)
    return summary


def _record(measurement: Measurement, measured: list[dict]) -> dict:
    built = measurement.built
    return {**measurement.milestone, "commit": built.commit, "subject": built.subject,
            "commit_date": built.commit_date, "compiler": built.compiler,
            "machine": {**results.machine_meta(), "threads": os.cpu_count()},
            "measured_at": datetime.now(UTC).isoformat(timespec="seconds"),
            "plan": measurement.plan, "results": measured}


def measure(toolchain: Toolchain, milestone: dict, plan: dict) -> Path:
    measurement = Measurement(milestone, _build(toolchain, milestone), plan)
    measured = [_measure_count(measurement, bodies) for bodies in plan["body_counts"]]
    MILESTONES_DIR.mkdir(parents=True, exist_ok=True)
    target = MILESTONES_DIR / f"{milestone['ref']}.json"
    document = json.dumps(_record(measurement, measured), indent=2, ensure_ascii=False)
    target.write_text(document + "\n", encoding="utf-8")
    return target


def load_measured(plan: dict) -> list[dict]:
    paths = [MILESTONES_DIR / f"{milestone['ref']}.json" for milestone in plan["milestones"]]
    return [config.load_json(path) for path in paths if path.exists()]
