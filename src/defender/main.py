"""Composition root and CLI (contracts/cli.md). The only place that sets the config path."""

import argparse
import json
import logging
import math
import sys
from dataclasses import replace
from pathlib import Path

from defender.core.config import ConfigError, get_config, set_config_path
from defender.core.logging import configure_logging

log = logging.getLogger("defender")

EXIT_OK, EXIT_ERROR, EXIT_CONFIG = 0, 1, 2


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="defender", description="Robot-football goalkeeper")
    sub = parser.add_subparsers(dest="command", required=True)

    def with_config(name: str, help_text: str) -> argparse.ArgumentParser:
        p = sub.add_parser(name, help=help_text)
        p.add_argument("--config", type=Path, default=Path("config/defender.yaml"))
        return p

    run = with_config("run", "live node: vision in, wheel commands out")
    run.add_argument("--dry-run", action="store_true", help="decide as usual, send zeros")

    replay = with_config("replay", "offline run over a recorded bag")
    replay.add_argument("bag", type=Path)
    replay.add_argument("--out", type=Path, required=True)
    replay.add_argument("--rate", type=float, default=None)

    chassis = with_config("chassis-test", "drive one wheel pattern, then stop")
    chassis.add_argument("--pattern", required=True)
    chassis.add_argument("--pwm", type=int, default=150)
    chassis.add_argument("--duration", type=float, default=1.0)

    with_config("check-config", "validate the YAML and print derived geometry")
    return parser


def _check_config() -> int:
    from defender.services.arc import get_arc_model
    from defender.services.field_model import field_geometry

    field = field_geometry()
    arcs = get_arc_model()
    arc = arcs.initial()
    smallest = replace(arc, radius=arc.r_min)
    print(
        json.dumps(
            {
                "goal_center": [field.goal_center.x, field.goal_center.y],
                "posts": [[p.x, p.y] for p in field.posts],
                "inward": [field.inward.x, field.inward.y],
                "arc_radius": [arc.r_min, arc.r_max],
                "arc_lateral_limit": round(arc.lateral_limit, 4),
                "arc_phi_max_deg": {
                    "r_min": round(math.degrees(arcs.phi_max(smallest)), 1),
                    "r_max": round(math.degrees(arcs.phi_max(arc)), 1),
                },
                "defense_zone_depth": field.defense_zone_depth,
            },
            indent=2,
        )
    )
    return EXIT_OK


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    configure_logging("INFO")
    try:
        set_config_path(args.config)
        config = get_config()
    except ConfigError as exc:
        log.error("invalid configuration", extra={"error": str(exc)})
        return EXIT_CONFIG
    configure_logging(config.log.level)
    try:
        match args.command:
            case "check-config":
                return _check_config()
            case "run":
                from defender.handler.ros_node import run

                return run(
                    rate_hz=config.loop.rate_hz,
                    stop_repeats=config.output.stop_repeats,
                    dry_run=args.dry_run,
                    node_name=config.ros.node_name,
                    robot_pose_topic=config.ros.robot_pose_topic,
                )
            case "replay":
                from defender.handler.replay import replay

                replay(
                    bag=args.bag,
                    out=args.out,
                    rate_hz=args.rate or config.loop.rate_hz,
                    robot_pose_topic=config.ros.robot_pose_topic,
                )
                return EXIT_OK
            case "chassis-test":
                from defender.handler.chassis import run_pattern

                return run_pattern(
                    pattern=args.pattern,
                    pwm=args.pwm,
                    duration=args.duration,
                    rate_hz=config.loop.rate_hz,
                    stop_repeats=config.output.stop_repeats,
                )
    except ValueError as exc:
        log.error("bad arguments", extra={"error": str(exc)})
        return EXIT_ERROR
    except Exception:
        log.exception("defender failed")
        return EXIT_ERROR
    return EXIT_ERROR


def cli() -> None:
    sys.exit(main())
