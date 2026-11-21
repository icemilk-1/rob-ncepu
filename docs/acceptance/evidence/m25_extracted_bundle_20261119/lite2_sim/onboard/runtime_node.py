"""Compatibility entry point for the single-process onboard HTTP/WS Runtime.

The Runtime, MissionLedger, and API must have one owner. Starting this legacy
module delegates to the same entry point as ``python -m lite2_sim.onboard``;
it no longer constructs a second OnboardNode or starts a second tick loop.
"""
from .__main__ import load_onboard_config, main


if __name__ == "__main__":
    main()
