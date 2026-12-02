#!/usr/bin/env python3
"""Local-only numerical experiment. Does not source env.sh, use ROS, SSH or motors."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/smc_controller'))
from smc_controller.offline_comparison import main  # noqa: E402

if __name__ == '__main__':
    raise SystemExit(main())
