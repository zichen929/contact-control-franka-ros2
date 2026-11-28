#!/usr/bin/env python3
"""Plot force, X/Z tracking, and the estimated surface angle from an IAC1 recording."""

from _cartesian_tracking import main


if __name__ == "__main__":
    main("/cartesian_hybrid_iac1_controller/force_tracking", __doc__)
