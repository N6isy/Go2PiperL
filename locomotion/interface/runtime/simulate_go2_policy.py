#!/usr/bin/env python3
"""Run the exported Go2 policy against Unitree's official MuJoCo model."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys


PROJECT_ROOT = Path(__file__).resolve().parent
LOCAL_DEPENDENCIES = PROJECT_ROOT / ".python_deps"
if LOCAL_DEPENDENCIES.is_dir():
    sys.path.insert(0, str(LOCAL_DEPENDENCIES))

from sim2real.mujoco_runner import (  # noqa: E402
    MujocoValidationConfig,
    run_mujoco_validation,
)


def _latest_real_log() -> Path | None:
    logs = sorted((PROJECT_ROOT / "logs").glob("go2_*.csv"))
    return logs[-1] if logs else None


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="使用 Unitree 官方 Go2 MuJoCo 模型验证 45→12 策略合同与动作链。"
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="不打开 MuJoCo 窗口，尽可能快地执行并生成报告。",
    )
    parser.add_argument(
        "--pipeline",
        choices=("training", "deployment"),
        default="deployment",
        help="训练原始动作链，或当前真机部署的限幅/渐入/限速动作链。",
    )
    parser.add_argument(
        "--initial-state",
        choices=("training_reset", "official_home", "real_log"),
        default="training_reset",
        help="训练 reset、官方 home+三阶段起身，或已有实机日志初态。",
    )
    parser.add_argument(
        "--profile",
        choices=(
            "stand",
            "forward",
            "lateral",
            "yaw",
            "forward_yaw",
            "harness_script",
            "commands",
        ),
        default="commands",
        help="零速、单项命令、前进+转向，或完整方向组合。",
    )
    parser.add_argument("--duration", type=float, default=15.0, help="策略运行秒数。")
    parser.add_argument(
        "--real-log",
        type=Path,
        default=None,
        help="用于动作回放，且可作为 real_log 初态来源的实机 CSV。",
    )
    parser.add_argument(
        "--skip-log-replay",
        action="store_true",
        help="不对实机 CSV 中保存的 observation/action 做确定性回放。",
    )
    parser.add_argument(
        "--record-video",
        nargs="?",
        const="AUTO",
        default=None,
        metavar="MP4",
        help="录制 1280×720/30fps MP4；省略路径时写入 videos/。",
    )
    parser.add_argument(
        "--candidate-dir",
        type=Path,
        default=None,
        help="使用 export_policy_checkpoint.py 生成的候选目录，不改动真机默认模型。",
    )
    parser.add_argument(
        "--action-limit",
        type=float,
        default=3.8,
        help="deployment raw action 对称限幅。",
    )
    parser.add_argument(
        "--target-step-limit",
        type=float,
        default=0.75,
        help="deployment 每个 20ms 策略步允许的最大关节目标变化(rad)。",
    )
    parser.add_argument(
        "--previous-action-feedback",
        choices=("applied", "raw", "raw_after_blend"),
        default="raw_after_blend",
        help="observation 中 previous action 使用已施加目标等效值或原始 actor 输出。",
    )
    parser.add_argument(
        "--blend-before-joint-limit",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="先执行 policy 渐入，再检查关节目标边界。",
    )
    parser.add_argument(
        "--safe-calf-lower",
        type=float,
        default=-2.45,
        help="小腿目标下界；不得低于 MJCF 机械下限 -2.7227rad。",
    )
    parser.add_argument(
        "--safe-calf-upper",
        type=float,
        default=-0.83776,
        help="小腿目标上界；不得超过 MJCF 机械上限 -0.83776rad。",
    )
    return parser.parse_args()


def _load_candidate(directory: Path) -> dict[str, object]:
    directory = directory.expanduser().resolve()
    manifest_path = directory / "manifest.json"
    if not manifest_path.is_file():
        raise SystemExit(f"候选目录缺少 manifest.json: {directory}")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    required = {
        "label",
        "policy_file",
        "policy_sha256",
        "weights_file",
        "weights_sha256",
    }
    missing = required.difference(manifest)
    if missing:
        raise SystemExit(f"候选 manifest 缺少字段: {sorted(missing)}")
    model_path = (directory / str(manifest["policy_file"])).resolve()
    weights_path = (directory / str(manifest["weights_file"])).resolve()
    if directory not in model_path.parents or directory not in weights_path.parents:
        raise SystemExit("候选 manifest 的模型路径越出候选目录")
    return {
        "policy_model_path": model_path,
        "policy_weights_path": weights_path,
        "policy_model_sha256": str(manifest["policy_sha256"]),
        "policy_weights_sha256": str(manifest["weights_sha256"]),
        "policy_label": str(manifest["label"]),
    }


def main() -> int:
    args = _parse_args()
    candidate = _load_candidate(args.candidate_dir) if args.candidate_dir else {}
    real_log = args.real_log.resolve() if args.real_log else _latest_real_log()
    if args.initial_state == "real_log" and real_log is None:
        raise SystemExit("initial-state=real_log 需要 --real-log，且 logs/ 中没有可用日志")
    scene = (
        PROJECT_ROOT
        / "vendor"
        / "unitree_mujoco"
        / "unitree_robots"
        / "go2"
        / "scene.xml"
    )
    if args.record_video == "AUTO":
        video_path = (
            PROJECT_ROOT
            / "videos"
            / f"go2_{args.initial_state}_{args.pipeline}_{args.profile}.mp4"
        )
    elif args.record_video is None:
        video_path = None
    else:
        video_path = Path(args.record_video).expanduser().resolve()
    config = MujocoValidationConfig(
        project_root=PROJECT_ROOT,
        scene_path=scene,
        duration_s=args.duration,
        command_profile=args.profile,
        initial_state=args.initial_state,
        action_pipeline=args.pipeline,
        real_log_path=real_log,
        headless=args.headless,
        video_path=video_path,
        action_command_limit=args.action_limit,
        max_q_step_per_policy_tick=args.target_step_limit,
        previous_action_feedback=args.previous_action_feedback,
        blend_before_joint_limit=args.blend_before_joint_limit,
        safe_calf_lower_rad=args.safe_calf_lower,
        safe_calf_upper_rad=args.safe_calf_upper,
        **candidate,
    )
    replay_path = None if args.skip_log_replay else real_log
    report = run_mujoco_validation(config, replay_log_path=replay_path)
    print(json.dumps(asdict(report), ensure_ascii=False, indent=2))
    print(f"\n结果: {report.result}")
    print(f"遥测: {report.telemetry_csv}")
    print(f"报告: {report.report_json}")
    return 0 if report.result == "PASS" else 2


if __name__ == "__main__":
    raise SystemExit(main())
