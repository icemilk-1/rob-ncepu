"""Compatibility entry point for the canonical lite2_sim onboard runtime.

The production web service is ``python -m lite2_sim``. This module is retained
for older launchers and never creates a second HTTP or velocity-control path.
"""
from lite2_sim.onboard.__main__ import main

if __name__ == "__main__":
    main()
