#!/usr/bin/env python3
"""Run every scripts/tests/test_*.py in a subprocess and summarize.

Usage: python3 scripts/tests/run_tests.py
GUI smoke needs PyQt (offscreen); allocation tests need numpy/scipy.
"""
import os
import subprocess
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))


def main():
    test_files = sorted(
        name for name in os.listdir(TESTS_DIR)
        if name.startswith("test_") and name.endswith(".py")
    )
    results = []
    for name in test_files:
        completed = subprocess.run(
            [sys.executable, os.path.join(TESTS_DIR, name)],
            capture_output=True,
            text=True,
        )
        ok = completed.returncode == 0
        results.append((name, ok))
        print(f"\n=== {name}: {'PASS' if ok else 'FAIL'} ===")
        output = (completed.stdout + completed.stderr).strip()
        if output:
            print(output)
    failed = [name for name, ok in results if not ok]
    print("\n" + "-" * 40)
    print(f"총 {len(results)}개 파일 중 실패 {len(failed)}개" + (f": {', '.join(failed)}" if failed else " — 전부 통과"))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
