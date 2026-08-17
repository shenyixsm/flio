#!/usr/bin/env python3
"""Run a child process while excluding selected logical CPUs."""

import os
import re
import sys


_CPU_TOKEN = re.compile(r"^(\d+)(?:\s*-\s*(\d+))?$")


def _parse_cpu_list(value: str) -> set[int]:
    """Parse ``2``, ``2,3`` and ``2-3`` style CPU lists."""
    cpus: set[int] = set()
    for token in re.split(r"[,\s]+", value.strip(" []()")):
        if not token:
            continue
        match = _CPU_TOKEN.fullmatch(token)
        if match is None:
            raise ValueError(f"invalid CPU selector '{token}'")
        first = int(match.group(1))
        last = int(match.group(2) or first)
        if last < first:
            raise ValueError(f"CPU range '{token}' is reversed")
        cpus.update(range(first, last + 1))
    return cpus


def main() -> int:
    command = sys.argv[1:]
    if not command:
        print("cpu_affinity_wrapper.py requires a child command", file=sys.stderr)
        return 2

    avoid_value = os.environ.get("CPU_AFFINITY_AVOID_CORES", "").strip()
    if avoid_value:
        try:
            avoid = _parse_cpu_list(avoid_value)
        except ValueError as exc:
            print(f"[cpu_affinity] {exc}", file=sys.stderr)
            return 2

        try:
            current = set(os.sched_getaffinity(0))
        except AttributeError:
            print("[cpu_affinity] sched_getaffinity is unavailable", file=sys.stderr)
            return 2

        allowed = current - avoid
        if not allowed:
            print(
                "[cpu_affinity] avoiding the selected CPUs leaves no usable CPU "
                f"(current={sorted(current)}, avoid={avoid_value!r})",
                file=sys.stderr,
            )
            return 2

        try:
            os.sched_setaffinity(0, allowed)
        except OSError as exc:
            print(f"[cpu_affinity] cannot set CPU affinity: {exc}", file=sys.stderr)
            return 2

    try:
        os.execvp(command[0], command)
    except OSError as exc:
        print(f"[cpu_affinity] cannot execute {command[0]!r}: {exc}", file=sys.stderr)
        return 127

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
