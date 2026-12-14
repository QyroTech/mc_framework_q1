#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Q1 Humanoid Runner - Clean Architecture Entry Point

This is the clean architecture entry point for Q1 robot control.
The framework uses a 4-layer clean architecture (entities/common/use_cases/adapters).

Usage:
    python examples/run_q1.py --configs examples/configs --sequence default
    python examples/run_q1.py --sequence mc_core_walk_run
"""

import argparse
import os

from loguru import logger


def parse_args():
    parser = argparse.ArgumentParser(description="Run Q1 action sequence (Clean Architecture).")
    parser.add_argument(
        "--configs",
        default="examples/configs",
        help="Robot config root containing scheduler/, actions/, assets/, and robot.yaml.",
    )
    parser.add_argument(
        "--sequence",
        default="default",
        help="Sequence name inside scheduler/action_sequence.yaml.",
    )
    return parser.parse_args()


def resolve_path(path):
    """Resolve relative path to absolute path based on repo root."""
    if os.path.isabs(path):
        return path
    repo_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    return os.path.abspath(os.path.join(repo_dir, path))


def check_mc_core_prerequisites(config_dir, sequence_name):
    """
    Check if mc_core_q1 C++ process is running when needed.

    This is a simplified check - the actual validation happens in the
    McCoreBridgeRunner when it tries to attach to shared memory.
    """
    import yaml

    sequence_path = os.path.join(config_dir, "scheduler", "action_sequence.yaml")
    if not os.path.exists(sequence_path):
        return True

    try:
        with open(sequence_path, "r") as f:
            sequences = yaml.safe_load(f) or {}

        if sequence_name not in sequences:
            return True

        seq_cfg = sequences[sequence_name]
        actions = [a.get("action", "") for a in seq_cfg.get("actions", [])]

        # Load action_setting to check which actions use mc_core_runner
        action_setting_path = os.path.join(config_dir, "scheduler", "action_setting.yaml")
        if not os.path.exists(action_setting_path):
            return True

        with open(action_setting_path, "r") as f:
            action_setting = yaml.safe_load(f) or {}

        mc_actions = set()
        for action_name in actions:
            tasks = action_setting.get("transition_actions", {}).get(action_name, [])
            for task in tasks:
                for runner in task.get("runners", []):
                    if runner.get("name") == "mc_core_runner":
                        mc_actions.add(action_name)

        if not mc_actions:
            return True

        # Check if C++ process is running
        logger.info(f"Sequence requires mc_core linkage: {', '.join(sorted(mc_actions))}")

        try:
            import subprocess
            result = subprocess.run(
                ["pgrep", "-f", "mc_core_q1"],
                capture_output=True, text=True, timeout=5
            )
            if result.returncode == 0 and result.stdout.strip():
                pids = result.stdout.strip().split('\n')
                # Filter out stopped (T) processes — they are not usable
                active_pids = []
                for pid in pids:
                    pid = pid.strip()
                    if not pid:
                        continue
                    state_result = subprocess.run(
                        ["ps", "-o", "state=", "-p", pid],
                        capture_output=True, text=True, timeout=5
                    )
                    state = state_result.stdout.strip()
                    if state and state.upper() != 'T':
                        active_pids.append(pid)

                if active_pids:
                    logger.info(f"C++ process 'mc_core_q1' is running (PID: {', '.join(active_pids)})")
                    return True
                else:
                    logger.warning(f"Found mc_core_q1 process(es) ({', '.join(pids)}) but all are stopped (T state)")
        except (subprocess.SubprocessError, OSError):
            pass

        logger.error("=" * 60)
        logger.error(f"C++ 进程 'mc_core_q1' 未运行！")
        logger.error("=" * 60)
        logger.error(f"本序列包含需要与 C++ mc_core_q1 联动的动作：{', '.join(sorted(mc_actions))}")
        logger.error("")
        logger.error("请先启动 mc_core_q1 进程，或使用不依赖 mc_core 的序列，例如：")
        logger.error("  python3 examples/run_q1.py --sequence default")

        return False  # Block execution

    except Exception as e:
        logger.warning(f"Failed to check mc_core prerequisites: {e}")
        return True


def main():
    args = parse_args()
    config_dir = resolve_path(args.configs)

    logger.info("=" * 60)
    logger.info("Q1 Humanoid Runner — Clean Architecture")
    logger.info(f"Config directory: {config_dir}")
    logger.info(f"Sequence: {args.sequence}")
    logger.info("=" * 60)

    # Check if mc_core is needed and block if prerequisites are not met
    if not check_mc_core_prerequisites(config_dir, args.sequence):
        return

    # Register Q1-specific runners BEFORE framework starts
    # This allows Q1 runners to override the default adapters
    from runners.registry import register_builtin_runners
    register_builtin_runners()

    # Import and run the framework
    from robot_mc_fw.main import main as framework_main
    framework_main(config_dir, sequence_name=args.sequence)


if __name__ == "__main__":
    main()
