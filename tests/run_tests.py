"""Run the firmware host tests from any working directory."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys

TESTS = Path(__file__).resolve().parent
ROOT = TESTS.parent
SDK_TESTS = {"test_atto640_modes", "test_tone_frame_sync", "test_mipi_panel"}


def run_test(test, sdk):
    command = [sys.executable, "-B", str(test)]
    if sdk and test.stem in SDK_TESTS:
        command.extend(["--sdk", str(sdk)])
    try:
        result = subprocess.run(command, cwd=ROOT, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, encoding="utf-8",
                                errors="replace", timeout=240)
    except subprocess.TimeoutExpired:
        return "Timed out after 240 seconds"
    if result.returncode:
        return result.stdout or f"Exit code {result.returncode}"
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--group", choices=["all", "unit", "integration"], default="all")
    parser.add_argument("--sdk", type=Path, help="Novatek SDK root for sensor and tone tests")
    parser.add_argument("--jobs", type=int, default=1, help="Parallel test processes")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs must be positive")
    sdk = args.sdk.resolve() if args.sdk else (
        ROOT / "../../../../01_original_SDK_File/ns2501_linux_sdk-atto640_parallel_pega"
    ).resolve()
    if not (sdk / "code" / "hdal").is_dir():
        parser.error("Pass the matching SDK root with --sdk")
    groups = ["unit", "integration"] if args.group == "all" else [args.group]
    tests = [test for group in groups for test in sorted((TESTS / group).glob("test_*.py"))]
    if not tests:
        parser.error("No tests found")
    failures = 0
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        results = pool.map(lambda test: run_test(test, sdk), tests)
        for test, error in zip(tests, results):
            print("FAIL" if error else "PASS", test.relative_to(ROOT), flush=True)
            if error:
                print(error, flush=True)
                failures += 1
    print(f"Passed {len(tests) - failures}/{len(tests)}")
    return int(failures != 0)


if __name__ == "__main__":
    sys.exit(main())
