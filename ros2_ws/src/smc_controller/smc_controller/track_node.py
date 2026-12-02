"""smc_track: CONTROLLER-ONLY disturbance tests (no A*, no rejoin, no automatic recovery).

Same as smc_nav (same controllers, gains, feed-forward, delay/skid compensation, progress governor,
CBF safety filter, actuation watchdog, CSV columns) so results are directly comparable, but:
  * a push / pull off the path is NEVER handed to the A* planner -> only the controller brings the robot back
  * an obstacle on the path does not trigger a detour; the CBF filter / hard stop still keep the robot safe
  * a localization loss stops the run (no automatic A* return)
smc_nav itself is unchanged; this node only overrides those decisions.

CSV: ~/anish/runs/<run_name>_track_<controller>.csv
"""
import os

import rclpy
from rclpy.parameter import Parameter
from rclpy.executors import MultiThreadedExecutor

from .nav_node import NavNode

NO_REJOIN = 1.0e3   # m: deviation threshold that can never be reached -> push-rejoin disabled


class TrackOnlyNode(NavNode):
    def __init__(self):
        super().__init__()
        self.set_parameters([Parameter('plan.trigger_dev', value=NO_REJOIN)])
        self.get_logger().info('CONTROLLER-ONLY mode: A* rejoin OFF, obstacle detour OFF, auto-recovery OFF '
                               '(CBF safety + e-stop + watchdog ON)')

    def _blocked(self, s0):
        return False        # never leave the path for an obstacle; CBF / hard stop handle safety

    def pause(self, why, auto=True):
        if self.running:    # no automatic A* return in this mode: end the run cleanly instead
            self.stop(f'localization/sensor problem ({why}) - controller-only run ended')

    def start(self):
        ok, msg = super().start()
        if ok and self.csv_path.endswith(f"_nav_{self.g('controller')}.csv"):
            new = self.csv_path[:-len(f"_nav_{self.g('controller')}.csv")] + f"_track_{self.g('controller')}.csv"
            os.rename(self.csv_path, new)      # file stays open; only the name changes
            self.csv_path = new
            msg = msg.replace('_nav_', '_track_')
        return ok, msg


def main():
    rclpy.init()
    n = TrackOnlyNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(n)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        n.stop('shutdown'); n.guard.close()
        executor.shutdown(); n.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
