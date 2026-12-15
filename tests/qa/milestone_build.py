from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from . import build
from .paths import TESTS_DIR, WORK_DIR, cpm_cache

LEGACY_SOURCE_DIR = TESTS_DIR / "legacy"
LEGACY_RUNNER = "physics_legacy_runner"
ENGINE_RUNNER = "physics_qa_runner"
MODULE_TARGET = "orbital_physics"
COMMON_BRANCH = "main"
BUILD_TYPE = "Release"
BOOST_LIBRARIES = "-DBOOST_INCLUDE_LIBRARIES=iterator;align"


@dataclass(frozen=True)
class Toolchain:
    repo: Path
    common_repo: Path
    jobs: int


@dataclass(frozen=True)
class CMakeJob:
    source: Path
    binary: Path
    options: list[str]


def _common_commit_before(common_repo: Path, date: str) -> str:
    return build._git(common_repo, "rev-list", "-1", f"--before={date}", COMMON_BRANCH)


def _common_worktree(common_repo: Path, commit: str) -> Path:
    target = WORK_DIR / f"common-{commit[:12]}"
    if not target.exists():
        build._git(common_repo, "worktree", "add", "--detach", str(target), commit)
    return target


def _configure_and_build(job: CMakeJob, target: str, toolchain: Toolchain) -> None:
    log = job.binary.parent / "build-legacy.log"
    build._run(["cmake", "-S", str(job.source), "-B", str(job.binary), f"-DCMAKE_BUILD_TYPE={BUILD_TYPE}",
                f"-DCPM_SOURCE_CACHE={cpm_cache(toolchain.repo)}", *job.options], log=log)
    build._run(["cmake", "--build", str(job.binary), "-j", str(toolchain.jobs), "--target", target], log=log)


@dataclass(frozen=True)
class Builds:
    module: CMakeJob
    runner: CMakeJob
    runner_target: str


def _build_both(toolchain: Toolchain, checkout: build.Checkout, builds: Builds) -> build.Build:
    _configure_and_build(builds.module, MODULE_TARGET, toolchain)
    _configure_and_build(builds.runner, builds.runner_target, toolchain)
    return build.Build(label=checkout.label, commit=checkout.commit, short=checkout.short, subject=checkout.subject,
                       commit_date=checkout.commit_date, dirty=False, build_type=BUILD_TYPE,
                       repo=str(toolchain.repo), source_dir=str(checkout.source),
                       lib=str(build._find_lib(builds.module.binary)),
                       runner=str(builds.runner.binary / builds.runner_target),
                       compiler=build._compiler_id(builds.module.binary))


def prepare_legacy(toolchain: Toolchain, ref: str) -> build.Build:
    checkout = build.checkout(toolchain.repo, ref)
    common = _common_worktree(toolchain.common_repo, _common_commit_before(toolchain.common_repo,
                                                                            checkout.commit_date))
    work = WORK_DIR / checkout.label
    print(f"[build] {checkout.label} (legacy API, Common {common.name}) {checkout.subject}", flush=True)
    module = CMakeJob(checkout.source, work / f"build-{BUILD_TYPE}", [f"-DCPM_Common_SOURCE={common}", BOOST_LIBRARIES])
    runner = CMakeJob(LEGACY_SOURCE_DIR, work / "legacy-runner", [f"-DLEGACY_COMMON_DIR={common}"])
    return _build_both(toolchain, checkout, Builds(module, runner, LEGACY_RUNNER))


def prepare_engine(toolchain: Toolchain, ref: str) -> build.Build:
    checkout = build.checkout(toolchain.repo, ref)
    work = WORK_DIR / checkout.label
    print(f"[build] {checkout.label} (engine API) {checkout.subject}", flush=True)
    module = CMakeJob(checkout.source, work / f"build-{BUILD_TYPE}", [BOOST_LIBRARIES])
    runner = CMakeJob(TESTS_DIR, work / f"runner-{BUILD_TYPE}", [f"-DPHYSICS_SOURCE_DIR={checkout.source}"])
    return _build_both(toolchain, checkout, Builds(module, runner, ENGINE_RUNNER))
