#!/usr/bin/env python3
import argparse
import json
import os
import subprocess
import sys
import tempfile


def run_command(cmd, label):
    env = os.environ.copy()
    env.setdefault("DOTNET_CLI_TELEMETRY_OPTOUT", "1")
    env.setdefault("DOTNET_NOLOGO", "1")
    home_dir = env.get("HOME", "")
    if not home_dir or not os.access(home_dir, os.W_OK):
        fallback_home = env.get("DOTNET_CLI_HOME") or "/tmp/dotnet_home"
        xdg_data = os.path.join(fallback_home, ".local", "share")
        os.makedirs(xdg_data, exist_ok=True)
        env["HOME"] = fallback_home
        env["DOTNET_CLI_HOME"] = fallback_home
        env.setdefault("XDG_DATA_HOME", xdg_data)
    result = subprocess.run(cmd, capture_output=True, text=True, env=env)
    if result.returncode != 0:
        print(f"FAIL [{label}] exit code {result.returncode}", file=sys.stderr)
        if result.stdout:
            print(result.stdout, file=sys.stderr)
        if result.stderr:
            print(result.stderr, file=sys.stderr)
        return False
    return True


def compare_summaries(cpp_data, cs_data, pos_tolerance, check_positions, tier_label):
    failures = []

    cpp_scenes = cpp_data.get("scenes", [])
    cs_scenes = cs_data.get("scenes", [])

    if len(cpp_scenes) != len(cs_scenes):
        failures.append(f"[{tier_label}] Scene count mismatch: C++={len(cpp_scenes)} vs C#={len(cs_scenes)}")
        return failures

    print(f"=== {tier_label} ===")
    print(
        f"{'Scene':<35} {'Pts':>7} {'Tri':>7} {'Walk':>7} {'Edges':>7} {'Obs':>5} {'Agts':>5} {'EdgeErr':>8} {'MaxSumDiff':>12} {'MaxSampleDiff':>14} {'Status':>8}"
    )
    print("-" * 123)

    int_fields = [
        "steps",
        "all_points_count",
        "all_triangles_count",
        "walkable_triangles_count",
        "all_edges_count",
        "obstacles_count",
        "agents_count",
        "failed_edges_constrained_tests_count",
    ]

    for cpp_s, cs_s in zip(cpp_scenes, cs_scenes):
        scene_name = cpp_s["scene"]
        scene_failures = []

        if cpp_s["scene"] != cs_s["scene"]:
            scene_failures.append(f"name {cpp_s['scene']} != {cs_s['scene']}")

        for field in int_fields:
            if cpp_s[field] != cs_s[field]:
                scene_failures.append(f"{field}: C++={cpp_s[field]} != C#={cs_s[field]}")

        edge_err = cpp_s["failed_edges_constrained_tests_count"]
        max_allowed_edge_err = 31 if scene_name == "random_rotated_obstacles" else 0
        if edge_err > max_allowed_edge_err:
            scene_failures.append(
                f"failed_edges_constrained_tests_count={edge_err} exceeds baseline {max_allowed_edge_err}"
            )
        if cs_s["failed_edges_constrained_tests_count"] > max_allowed_edge_err:
            scene_failures.append(
                f"C# failed_edges_constrained_tests_count={cs_s['failed_edges_constrained_tests_count']} exceeds baseline {max_allowed_edge_err}"
            )

        sum_diff_x = abs(cpp_s["position_sum_x"] - cs_s["position_sum_x"])
        sum_diff_y = abs(cpp_s["position_sum_y"] - cs_s["position_sum_y"])
        max_sum_diff = max(sum_diff_x, sum_diff_y)

        cpp_samples = cpp_s.get("sample_positions", [])
        cs_samples = cs_s.get("sample_positions", [])
        max_sample_diff = 0.0
        if len(cpp_samples) != len(cs_samples):
            scene_failures.append(f"sample count mismatch: {len(cpp_samples)} != {len(cs_samples)}")
        else:
            for idx, (cp, sp) in enumerate(zip(cpp_samples, cs_samples)):
                d = max(abs(cp[0] - sp[0]), abs(cp[1] - sp[1]))
                if d > max_sample_diff:
                    max_sample_diff = d
                if check_positions and d > pos_tolerance:
                    scene_failures.append(f"sample[{idx}] diff {d:.6f} > {pos_tolerance:.6f} (C++={cp}, C#={sp})")

        if check_positions:
            agent_scale_tol = pos_tolerance * max(1, cpp_s["agents_count"])
            if max_sum_diff > agent_scale_tol:
                scene_failures.append(f"position_sum diff {max_sum_diff:.6f} > {agent_scale_tol:.6f}")

        status = "OK" if len(scene_failures) == 0 else "FAIL"
        print(
            f"{scene_name:<35} {cpp_s['all_points_count']:>7} {cpp_s['all_triangles_count']:>7} "
            f"{cpp_s['walkable_triangles_count']:>7} {cpp_s['all_edges_count']:>7} {cpp_s['obstacles_count']:>5} "
            f"{cpp_s['agents_count']:>5} {edge_err:>8} {max_sum_diff:>12.6f} {max_sample_diff:>14.6f} {status:>8}"
        )

        for sf in scene_failures:
            failures.append(f"[{tier_label}][{scene_name}] {sf}")

    return failures


def run_tier(cpp_bin, cs_target, config_path, pos_tolerance, steps_override, check_positions, tier_label):
    with tempfile.TemporaryDirectory(prefix="nav_parity_") as tmp_dir:
        cpp_out = os.path.join(tmp_dir, "cpp_out")
        cs_out = os.path.join(tmp_dir, "cs_out")
        cpp_summary = os.path.join(tmp_dir, "cpp_parity.json")
        cs_summary = os.path.join(tmp_dir, "cs_parity.json")

        cpp_cmd = [
            cpp_bin,
            "--config",
            config_path,
            "--output-dir",
            cpp_out,
            "--parity-summary",
            cpp_summary,
        ]
        if cs_target.endswith(".dll"):
            cs_cmd = [
                "dotnet",
                cs_target,
                "--config",
                config_path,
                "--output-dir",
                cs_out,
                "--parity-summary",
                cs_summary,
            ]
        else:
            cs_cmd = [
                "dotnet",
                "run",
                "--project",
                cs_target,
                "-c",
                "Release",
                "--no-build",
                "--",
                "--config",
                config_path,
                "--output-dir",
                cs_out,
                "--parity-summary",
                cs_summary,
            ]

        if steps_override is not None:
            cpp_cmd.extend(["--steps", str(steps_override)])
            cs_cmd.extend(["--steps", str(steps_override)])

        print(f"Running C++ headless simulation ({tier_label})...")
        if not run_command(cpp_cmd, f"C++ {tier_label}"):
            return [f"[{tier_label}] C++ runner failed"]

        print(f"Running C# headless simulation ({tier_label})...")
        if not run_command(cs_cmd, f"C# {tier_label}"):
            return [f"[{tier_label}] C# runner failed"]

        with open(cpp_summary, "r", encoding="utf-8") as f:
            cpp_data = json.load(f)
        with open(cs_summary, "r", encoding="utf-8") as f:
            cs_data = json.load(f)

        print("")
        return compare_summaries(cpp_data, cs_data, pos_tolerance, check_positions, tier_label)


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    parser = argparse.ArgumentParser(description="Verify C++ vs C# headless navigation parity.")
    parser.add_argument(
        "--cpp-bin",
        default=os.path.join(script_dir, "build", "nav_headless_debug"),
        help="Path to C++ nav_headless or nav_headless_debug binary",
    )
    parser.add_argument(
        "--cs-project",
        required=True,
        help="Path to C# NavigationHeadless.csproj or built NavigationHeadless.dll",
    )
    parser.add_argument(
        "--config",
        default=os.path.join(script_dir, "configs", "all_scenes.json"),
        help="Path to shared simulation JSON config",
    )
    parser.add_argument(
        "--steps",
        type=int,
        default=None,
        help="Explicit simulation step override (runs single tier instead of two-tier default)",
    )
    parser.add_argument(
        "--pos-tolerance",
        type=float,
        default=5e-4,
        help="Per-coordinate position tolerance for Tier 1 floating-point comparison",
    )
    args = parser.parse_args()

    cpp_bin = os.path.abspath(args.cpp_bin)
    cs_target = os.path.abspath(args.cs_project)
    config_path = os.path.abspath(args.config)

    all_failures = []
    if args.steps is not None:
        all_failures.extend(
            run_tier(
                cpp_bin,
                cs_target,
                config_path,
                args.pos_tolerance,
                args.steps,
                True,
                f"Single-Tier (steps={args.steps})",
            )
        )
    else:
        all_failures.extend(
            run_tier(
                cpp_bin,
                cs_target,
                config_path,
                args.pos_tolerance,
                5,
                True,
                "Tier 1 (steps=5 trajectory + topology)",
            )
        )
        print("")
        all_failures.extend(
            run_tier(
                cpp_bin,
                cs_target,
                config_path,
                args.pos_tolerance,
                None,
                False,
                "Tier 2 (full steps exact topology + constrained-edge parity)",
            )
        )

    if all_failures:
        print("\nPARITY FAILURES:", file=sys.stderr)
        for failure in all_failures:
            print(" -", failure, file=sys.stderr)
        return 1

    print("\nALL SCENES PARITY CHECK PASSED!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
