#!/usr/bin/env python3
"""Kin2ROS CLI: generate a <robot>_description package from a YAML config."""
import argparse
import sys
from pathlib import Path

from .config_loader import load_config
from .pipeline import generate_package


def main():
    parser = argparse.ArgumentParser(
        prog="kin2ros",
        description="Generate a ROS 2 robot description package from a kinematic YAML config.",
    )
    parser.add_argument("config", help="Path to the wheel configuration YAML file")
    parser.add_argument(
        "-o", "--output", default=None,
        help="Output directory for generated packages (default: workspace src)",
    )
    parser.add_argument(
        "--validate", action="store_true",
        help="Run the static validation suite (V1-V6) on the generated package; "
             "exit with status 2 if any check fails.",
    )
    parser.add_argument(
        "--velocity-smoother", action="store_true",
        help="Insert nav2_velocity_smoother between Nav2 and the robot controller.",
    )
    args = parser.parse_args()

    config_path = Path(args.config).resolve()
    if not config_path.exists():
        print(f"Error: config file not found: {config_path}", file=sys.stderr)
        sys.exit(1)

    # Detect workspace root from the configuration location.
    workspace_src = next(
        (
            parent / "src"
            for parent in config_path.parents
            if (parent / "src" / "kin2ros_generator").is_dir()
        ),
        Path.cwd() / "src",
    )

    output_dir = Path(args.output).resolve() if args.output else workspace_src

    cfg = load_config(config_path)
    report = generate_package(cfg, str(output_dir),
                              with_velocity_smoother=args.velocity_smoother)

    print(f"\n{'='*60}")
    print(f"  Kin2ROS — Package generated successfully")
    print(f"{'='*60}")
    print(f"  Robot name:     {report.name}")
    print(f"  kappa:          {report.kappa}")
    print(f"  Controller:     {report.controller_family}")
    print(f"  Planner:        {report.planner_class}")
    print(f"  Files written:  {len(report.files_written)}")
    print(f"  Elapsed:        {report.elapsed_seconds:.3f}s")
    print(f"  Output dir:     {output_dir / f'{report.name}_description'}")
    print(f"{'='*60}\n")

    if args.validate:
        from .validate import validate_package
        pkg = str(output_dir / f"{report.name}_description")
        res = validate_package(pkg)
        for check, (ok, msg) in res["results"].items():
            print(f"  [{'PASS' if ok else 'FAIL'}] {check}: {msg}")
        print(f"  {res['passed']}/{res['total']} checks passed\n")
        if res["passed"] != res["total"]:
            sys.exit(2)


if __name__ == "__main__":
    main()