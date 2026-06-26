import argparse
import shlex
import subprocess
import sys
import time
from dataclasses import dataclass
from typing import Callable, Sequence


@dataclass(frozen=True)
class TaskStage:
    key: str
    label: str
    command: tuple[str, ...]


@dataclass(frozen=True)
class TaskChainResult:
    stage_count: int
    stages_passed: int
    failed_stage: str = ""
    failed_code: int = 0

    @property
    def ok(self) -> bool:
        return not self.failed_stage and self.stages_passed == self.stage_count

    @property
    def output_line(self) -> str:
        if self.ok:
            return f"FULL TASK CHAIN PASS stages={self.stages_passed}/{self.stage_count}"
        return (
            f"FULL TASK CHAIN FAIL stages={self.stages_passed}/{self.stage_count} "
            f"failed={self.failed_stage} code={self.failed_code}"
        )


STAGE_DEFINITIONS: tuple[tuple[str, str, tuple[str, ...]], ...] = (
    (
        "nav_entry",
        "H1-H5 patrol and entrance navigation",
        (
            "ros2",
            "run",
            "factory_bringup",
            "check_nav_entry",
            "--segment-timeout",
            "35",
            "--initial-pose-subscriber-timeout",
            "30",
            "--initial-pose-repeat",
            "60",
            "--initial-pose-settle",
            "2",
            "--localization-timeout",
            "60",
        ),
    ),
    (
        "entry_alignment",
        "terminal entrance alignment",
        ("ros2", "run", "factory_bringup", "check_entry_alignment"),
    ),
    (
        "entry_clearing",
        "physical entrance clearing",
        ("ros2", "run", "factory_bringup", "check_entry_clearing"),
    ),
    (
        "core_entry",
        "core-zone entry",
        ("ros2", "run", "factory_bringup", "check_core_entry"),
    ),
    (
        "core_scan",
        "core-zone AprilTag scan",
        (
            "ros2",
            "run",
            "factory_bringup",
            "check_core_scan",
            "--goal-tolerance",
            "0.35",
            "--segment-timeout",
            "30",
            "--goal-retry-count",
            "0",
            "--waypoint-settle",
            "1.2",
            "--skip-initial-pose",
        ),
    ),
)


def format_command(command: Sequence[str]) -> str:
    return shlex.join(command)


def _split_extra_args(stage_key: str, value: str) -> tuple[str, ...]:
    if not value.strip():
        return ()
    try:
        return tuple(shlex.split(value))
    except ValueError as exc:
        raise ValueError(f"invalid extra args for {stage_key}: {exc}") from exc


def build_task_chain(args: argparse.Namespace) -> tuple[TaskStage, ...]:
    stages: list[TaskStage] = []
    for key, label, command in STAGE_DEFINITIONS:
        if getattr(args, f"skip_{key}"):
            continue
        extra_args = _split_extra_args(key, getattr(args, f"{key}_args"))
        stages.append(TaskStage(key=key, label=label, command=command + extra_args))
    return tuple(stages)


def run_task_chain(
    stages: Sequence[TaskStage],
    *,
    continue_on_failure: bool = False,
    stage_settle: float = 1.0,
    runner: Callable[..., subprocess.CompletedProcess] = subprocess.run,
    sleeper: Callable[[float], None] = time.sleep,
) -> TaskChainResult:
    stage_count = len(stages)
    stages_passed = 0
    first_failed_stage = ""
    first_failed_code = 0

    for index, stage in enumerate(stages, start=1):
        print(
            f"[TASK_CHAIN] stage {index}/{stage_count} {stage.key}: {format_command(stage.command)}",
            flush=True,
        )
        start_time = time.monotonic()
        completed = runner(list(stage.command))
        elapsed = time.monotonic() - start_time

        if completed.returncode == 0:
            stages_passed += 1
            print(f"[TASK_CHAIN] stage {stage.key} PASS elapsed={elapsed:.1f}s", flush=True)
        else:
            print(
                f"[TASK_CHAIN] stage {stage.key} FAIL code={completed.returncode} elapsed={elapsed:.1f}s",
                flush=True,
            )
            if not first_failed_stage:
                first_failed_stage = stage.key
                first_failed_code = completed.returncode
            if not continue_on_failure:
                result = TaskChainResult(
                    stage_count=stage_count,
                    stages_passed=stages_passed,
                    failed_stage=first_failed_stage,
                    failed_code=first_failed_code,
                )
                print(result.output_line, flush=True)
                return result

        if index < stage_count and stage_settle > 0:
            sleeper(stage_settle)

    result = TaskChainResult(
        stage_count=stage_count,
        stages_passed=stages_passed,
        failed_stage=first_failed_stage,
        failed_code=first_failed_code,
    )
    print(result.output_line, flush=True)
    return result


def print_dry_run(stages: Sequence[TaskStage]) -> None:
    for index, stage in enumerate(stages, start=1):
        print(f"[TASK_CHAIN] dry-run {index}/{len(stages)} {stage.key}: {format_command(stage.command)}")
    print(f"FULL TASK CHAIN DRY-RUN stages={len(stages)}/{len(stages)}")


def make_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run the C15 subject-one local validation scripts as one ordered task chain."
    )
    parser.add_argument("--dry-run", action="store_true", help="Print the chain without executing any stage.")
    parser.add_argument(
        "--continue-on-failure",
        action="store_true",
        help="Run later stages after a failure, while still returning a failing result.",
    )
    parser.add_argument(
        "--stage-settle",
        type=float,
        default=1.0,
        help="Seconds to wait between successful stages.",
    )

    for key, _label, _command in STAGE_DEFINITIONS:
        option_key = key.replace("_", "-")
        parser.add_argument(f"--skip-{option_key}", action="store_true", help=f"Skip the {key} stage.")
        parser.add_argument(
            f"--{option_key}-args",
            default="",
            help=f"Extra arguments appended to the {key} stage, for example: '--timeout 45'.",
        )

    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = make_parser()
    args = parser.parse_args(argv)
    try:
        stages = build_task_chain(args)
    except ValueError as exc:
        parser.error(str(exc))

    if args.dry_run:
        print_dry_run(stages)
        return 0

    result = run_task_chain(
        stages,
        continue_on_failure=args.continue_on_failure,
        stage_settle=max(0.0, args.stage_settle),
    )
    return 0 if result.ok else result.failed_code or 1


if __name__ == "__main__":
    sys.exit(main())
