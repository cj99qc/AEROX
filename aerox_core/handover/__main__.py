"""Print the software handover evidence and fail the command on a failed case."""

import json

from .evidence import run_handover_cases


if __name__ == "__main__":
    report = run_handover_cases()
    print(json.dumps(report, indent=2, allow_nan=False))
    raise SystemExit(0 if report["all_passed"] else 1)
