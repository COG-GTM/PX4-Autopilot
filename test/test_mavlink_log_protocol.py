#!/usr/bin/env python3
"""
MAVLink log-download protocol regression test.

Checks that the log handler keeps a consistent state when a download is
interrupted by LOG_ERASE.  A LOG_REQUEST_DATA for an identifier that was
valid before the erase must not be served from the closed file, and the
vehicle has to stay responsive.

WARNING: this test sends LOG_ERASE, which deletes every log of the
connected vehicle.  Only run it against a throwaway simulator instance,
and pass --erase-logs to confirm.

Run against a software-in-the-loop (SITL) instance:
    make px4_sitl_default
    build/px4_sitl_default/bin/px4 -d
    python3 test/test_mavlink_log_protocol.py --erase-logs

Requirements:
    pip install pymavlink
"""

import argparse
import sys
import time
from typing import Any, Optional

try:
    from pymavlink import mavutil  # type: ignore[import-not-found]
except ImportError:
    print("ERROR: pymavlink not installed.  Run: pip install pymavlink")
    sys.exit(1)

PASS = "\033[32mPASS\033[0m"
FAIL = "\033[31mFAIL\033[0m"
_results: list[bool] = []


def _check(label: str, got: Any, expected: Any) -> bool:
    ok = bool(got == expected)
    _results.append(ok)
    print(f"  [{PASS if ok else FAIL}] {label}")
    if not ok:
        print(f"          got={got}, expected={expected}")
    return ok


def connect(url: str) -> Any:
    mav = mavutil.mavlink_connection(url)
    print(f"Waiting for heartbeat on {url} ...")
    mav.wait_heartbeat(timeout=15)
    print(
        f"Connected: sysid={mav.target_system}"
        f" compid={mav.target_component}\n"
    )
    return mav


def _request_list(mav: Any, timeout: float) -> Optional[Any]:
    mav.mav.log_request_list_send(
        mav.target_system, mav.target_component, 0, 0xFFFF,
    )
    return mav.recv_match(type="LOG_ENTRY", blocking=True, timeout=timeout)


def _request_data(
    mav: Any, log_id: int, count: int, timeout: float,
) -> Optional[Any]:
    mav.mav.log_request_data_send(
        mav.target_system, mav.target_component, log_id, 0, count,
    )
    return mav.recv_match(type="LOG_DATA", blocking=True, timeout=timeout)


def _alive(mav: Any, timeout: float) -> bool:
    """True if the vehicle is still sending heartbeats."""
    while mav.recv_match(blocking=False):
        pass
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if mav.recv_match(type="HEARTBEAT", blocking=True, timeout=timeout):
            return True
    return False


def run_log_tests(mav: Any, timeout: float) -> None:
    print("=== Log download tests ===")

    entry = _request_list(mav, timeout)
    if not _check(
        "vehicle lists at least one log",
        entry is not None and entry.num_logs > 0
        and entry.get_srcSystem() == mav.target_system, True,
    ):
        return

    log_id = int(entry.id)

    if not _check(
        "LOG_REQUEST_DATA for a listed log -> LOG_DATA",
        _request_data(mav, log_id, 90, timeout) is not None, True,
    ):
        # Not the state this test is about, so leave the logs alone.
        return

    mav.mav.log_request_end_send(mav.target_system, mav.target_component)
    time.sleep(0.5)

    # Erase while the handler still holds the entry from the download above.
    mav.mav.log_erase_send(mav.target_system, mav.target_component)
    time.sleep(1.0)

    # The identifier is stale now: the listing and the file behind it are
    # gone.  Serving it would mean reading through a closed file handle.
    _check(
        "LOG_REQUEST_DATA for an erased log -> no LOG_DATA",
        _request_data(mav, log_id, 90, timeout) is None, True,
    )

    _check(
        "vehicle still responding after erase during download",
        _alive(mav, timeout), True,
    )

    # Listing again walks the now empty log directory.  PX4 sends no
    # LOG_ENTRY when there is nothing to list, so only liveness is checked.
    _request_list(mav, 1.0)
    _check(
        "vehicle still responding after listing an erased log directory",
        _alive(mav, timeout), True,
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--url", default="udpin:127.0.0.1:14550",
        help="pymavlink connection URL (default: udpin:127.0.0.1:14550)",
    )
    parser.add_argument(
        "--timeout", type=float, default=5.0,
        help="Per-message receive timeout in seconds (default: 5)",
    )
    parser.add_argument(
        "--erase-logs", action="store_true",
        help="Confirm that all logs of the connected vehicle may be erased",
    )
    args = parser.parse_args()

    if not args.erase_logs:
        print("Refusing to run: this test erases all logs. Pass --erase-logs.")
        return 2

    mav = connect(args.url)
    run_log_tests(mav, args.timeout)

    passed = sum(_results)
    total = len(_results)
    print(f"\nResult: {passed}/{total} passed")
    return 0 if total > 0 and passed == total else 1


if __name__ == "__main__":
    sys.exit(main())
