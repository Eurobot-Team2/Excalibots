#!/usr/bin/env python3

import subprocess
import sys
import time


def wait_for_service(service_name, timeout_sec=30.0, poll_interval_sec=0.25):
    deadline = time.monotonic() + timeout_sec
    last_error = f"service {service_name} is not advertised"

    while True:
        try:
            result = subprocess.run(
                ["ign", "service", "-l"],
                check=False,
                capture_output=True,
                text=True,
                timeout=5.0,
            )
        except FileNotFoundError as exc:
            print(f"Gazebo service discovery failed: {exc}", file=sys.stderr)
            return False
        except subprocess.TimeoutExpired:
            last_error = "ign service listing timed out"
        else:
            if (
                result.returncode == 0
                and service_name in result.stdout.splitlines()
            ):
                print(f"Gazebo service ready: {service_name}", flush=True)
                return True
            if result.returncode != 0:
                last_error = result.stderr.strip() or (
                    f"ign service listing exited with {result.returncode}"
                )
            else:
                last_error = f"service {service_name} is not advertised"

        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            print(
                f"Timed out waiting for Gazebo service {service_name}: {last_error}",
                file=sys.stderr,
            )
            return False
        time.sleep(min(poll_interval_sec, remaining))


def main():
    if len(sys.argv) != 2 or not sys.argv[1].strip():
        print("usage: wait_for_gazebo_service.py WORLD", file=sys.stderr)
        return 2
    service_name = f"/world/{sys.argv[1].strip()}/create"
    return 0 if wait_for_service(service_name) else 1


if __name__ == "__main__":
    raise SystemExit(main())
