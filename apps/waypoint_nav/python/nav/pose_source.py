"""Where the car's position comes from. One interface, three versions.

The Cube Orange+ runs ArduPilot's EKF3 (GPS + IMU + dual-antenna UM982 yaw) and does the
sensor fusion. The Ventuno only reads the fused result. Which way to read it is NOT decided yet
(App Lab's Python runs in a container; reading ROS 2 topics from inside it is unconfirmed):

  SimPoseSource      WORKING. Simulated car (bicycle model) with optional GPS-like noise.
  MavrosPoseSource   TEMPLATE. ROS 2 / MAVROS topics (MAVROS already runs on the board).
  MavlinkPoseSource  TEMPLATE. Direct MAVLink with pymavlink over the Cube's USB port.

Both templates already have the message -> Pose conversion written and tested
(pose_from_global_position_int, pose_from_mavros); only the transport is left to fill in.
"""
import math
import random
from typing import Optional

from .config import NavConfig
from .geo import LocalFrame, ned_yaw_to_enu
from .types import Pose
from .vehicle_model import BicycleModel


class PoseSource:
    """Base class. read() returns the newest Pose, or None if nothing yet."""

    def read(self, now: float) -> Optional[Pose]:
        raise NotImplementedError

    def close(self):
        pass


# ---------------------------------------------------------------- simulation
class SimPoseSource(PoseSource):
    def __init__(self, cfg: NavConfig, x=0.0, y=0.0, yaw=0.0, pos_noise_m=0.0, yaw_noise_rad=0.0, seed=1):
        self.car = BicycleModel(cfg, x, y, yaw)
        self.pos_noise_m = pos_noise_m
        self.yaw_noise_rad = yaw_noise_rad
        self.rng = random.Random(seed)
        self.t = 0.0
        self.frozen = False          # tests: stop producing new poses (simulates a dead GPS/EKF)
        self._last = None

    def apply(self, cmd, dt):
        """Drive the simulated car with a Command for dt seconds."""
        self.car.step(cmd.steer_pct, cmd.thr_pct, dt)
        self.t += dt

    def read(self, now):
        if not self.frozen:
            n = self.pos_noise_m
            self._last = Pose(self.car.x + self.rng.gauss(0, n) if n else self.car.x,
                              self.car.y + self.rng.gauss(0, n) if n else self.car.y,
                              self.car.yaw + (self.rng.gauss(0, self.yaw_noise_rad) if self.yaw_noise_rad else 0.0),
                              self.car.speed, now, True, "sim")
        return self._last


# ---------------------------------------------------------------- conversions (tested)
def pose_from_global_position_int(lat_e7, lon_e7, vx_cms, vy_cms, hdg_cdeg, frame: LocalFrame, t,
                                  ekf_ok=True) -> Pose:
    """MAVLink GLOBAL_POSITION_INT -> Pose.
    lat/lon in degE7, vx (North) / vy (East) in cm/s, hdg in centidegrees (0..35999, 65535 = unknown).
    This message is the EKF's fused output in ArduPilot."""
    x, y = frame.to_xy(lat_e7 / 1e7, lon_e7 / 1e7)
    speed = math.hypot(vx_cms, vy_cms) / 100.0
    if hdg_cdeg == 65535:
        return Pose(x, y, 0.0, speed, t, False, "mavlink")
    yaw = ned_yaw_to_enu(math.radians(hdg_cdeg / 100.0))
    return Pose(x, y, yaw, speed, t, bool(ekf_ok), "mavlink")


def pose_from_mavros(lat_deg, lon_deg, compass_hdg_deg, vel_east, vel_north, frame: LocalFrame, t,
                     fix_ok=True) -> Pose:
    """MAVROS -> Pose.
    lat/lon from /mavros/global_position/global (sensor_msgs/NavSatFix),
    heading from /mavros/global_position/compass_hdg (std_msgs/Float64, degrees, 0 = North, CW),
    velocity from /mavros/global_position/raw/gps_vel or /mavros/local_position/velocity_local (ENU, m/s).
    With COMPASS_ENABLE=0 and EK3_SRC1_YAW=2 this heading comes from the dual-antenna GPS through the EKF."""
    x, y = frame.to_xy(lat_deg, lon_deg)
    yaw = ned_yaw_to_enu(math.radians(compass_hdg_deg))
    return Pose(x, y, yaw, math.hypot(vel_east, vel_north), t, bool(fix_ok), "mavros")


# ---------------------------------------------------------------- templates
class MavrosPoseSource(PoseSource):
    """TEMPLATE: ROS 2 / MAVROS.

    To finish:
      1. Confirm rclpy can run where this code runs (App Lab container) or run it as a ROS 2 node.
      2. Subscribe (QoS: best effort, depth 1) to:
           /mavros/global_position/global        sensor_msgs/msg/NavSatFix
           /mavros/global_position/compass_hdg   std_msgs/msg/Float64
           /mavros/local_position/velocity_local geometry_msgs/msg/TwistStamped
      3. In the callbacks store the latest values + receive time (time.monotonic()).
      4. read(): return pose_from_mavros(...) with t = time of the newest position message.
         fix_ok: NavSatFix.status.status >= 0. Better: also require EKF healthy (see MAVLink EKF_STATUS_REPORT).
    """

    def __init__(self, frame: LocalFrame):
        self.frame = frame
        raise NotImplementedError("MavrosPoseSource is a template. See the docstring.")


class MavlinkPoseSource(PoseSource):
    """TEMPLATE: direct MAVLink with pymavlink (no ROS needed in the app).

    To finish:
      1. pymavlink in python/requirements.txt (check App Lab installs it).
      2. conn = mavutil.mavlink_connection('/dev/serial/by-id/usb-CubePilot_CubeOrange+_...-if00', baud=115200)
         NOTE: only one program can own the Cube's USB port. Stop MAVROS first, or use a second Cube
         serial port (TELEM2) for this.
      3. Request GLOBAL_POSITION_INT at 20+ Hz (SR0_POSITION or MAV_CMD_SET_MESSAGE_INTERVAL)
         and EKF_STATUS_REPORT at a few Hz.
      4. read(): drain messages (blocking=False); on GLOBAL_POSITION_INT return
         pose_from_global_position_int(msg.lat, msg.lon, msg.vx, msg.vy, msg.hdg, frame, t, ekf_ok)
         where ekf_ok comes from the latest EKF_STATUS_REPORT flags (attitude + horiz pos abs OK).
    """

    def __init__(self, frame: LocalFrame, device: str = None):
        self.frame = frame
        raise NotImplementedError("MavlinkPoseSource is a template. See the docstring.")
