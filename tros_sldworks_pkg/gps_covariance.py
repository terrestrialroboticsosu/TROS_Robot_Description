"""Turn Gazebo's perfect GPS fix into one that errs like the rover's receiver.

Gazebo's NavSat sensor is set to publish the true position (gps/fix_raw).
This node adds the error and the covariance and republishes it on gps/fix.

The receiver is a u-blox ZED-F9P (multi-band, L1 + L2) with a u-blox ANN-MB-00
antenna on a ground plane, and the team runs its own RTK base station. The
`mode` parameter picks the accuracy, from the ZED-F9P datasheet (horizontal,
CEP = the radius that holds half the fixes):

  rtk         default. 0.01 m + 1 ppm of the distance to the base station when
              corrections arrive; falls back to SBAS when they stop (below)
  sbas        1.0 m CEP: SBAS corrections (WAAS) only
  standalone  1.5 m CEP: no corrections

How the error behaves
---------------------
A receiver is not wrong by a fresh random amount on each fix. Most of its
error is an offset that changes slowly, so consecutive fixes agree with each
other much better than with the truth. Each error level is the sum of:

  slow offset   orbit/clock and atmosphere residuals, wandering over minutes
  fast offset   signal reflections (multipath), changing over tens of seconds
  noise         what is left fix to fix

Each offset is a first-order Gauss-Markov process: a random walk pulled back
towards zero, so it stays near its stated size and takes about its stated
time to change. Using two bands removes most of the ionosphere error, and the
ground plane plus the second band cut reflections, which is why these are
smaller than for a single-band receiver.

RTK corrections and line of sight
---------------------------------
The base station sits at the team's C2 station: its antenna base must be
within 5 m of the C2 station and at most 3 m high (rule 2.c.iv), and for the
Autonomy Mission the C2 station is at the start area (Q&A Autonomy Q4: the
rover returns "to the start area in front of the C2 station"). So it defaults
to the world origin, which is the mission start, with a 3 m antenna. The rover
may go up to 1 km from the C2 station (Q&A Rover Q13), hence the 1 km
baseline.

Corrections come from the base station over the radio, so in rtk mode they
only arrive while the rover can see the base station over the terrain
(checked on the sim's terrain height map; worlds without it always have
them). The receiver's states, as the ZED-F9P behaves:

  fixed       corrections arriving: centimetre error
  holding     corrections lost: keeps an RTK solution that degrades
              (float_growth_m_per_s) until correction_timeout_s
  fallback    corrections older than the timeout: SBAS accuracy
  converging  corrections back: float accuracy shrinking to fixed over
              rtk_convergence_s (datasheet: under 10 s)

The covariance stamped on each fix is what the receiver claims for itself in
that state (its hAcc/vAcc), and the fix status says RTK (GBAS) or SBAS.

All figures are datasheet values or estimates, not measurements of the team's
hardware. Set them from logs of the real receiver: an hour stationary in each
mode, and a drive out of the base station's sight. Any parameter given
explicitly overrides the preset.
"""
import math
import os

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix, NavSatStatus

EARTH_RADIUS_M = 6378137.0
CEP_PER_SIGMA = 1.1774   # CEP of a 2D Gaussian with this per-axis standard deviation

# Per level: slow offset (stddev m, time s), fast offset (m, s), fix-to-fix noise (m),
# and what the receiver reports (horizontal, vertical stddev, m). Horizontal totals per
# axis (CEP): sbas 0.78 m (0.91 m), standalone 1.27 m (1.50 m). RTK's slow offset and
# reported accuracy come from the baseline: 0.01 m + 1 ppm CEP (1 km: 0.011 m CEP).
LEVELS = {
    'sbas': dict(slow=(0.75, 600.0), fast=(0.20, 30.0), noise=0.02, reported=(0.85, 1.5)),
    'standalone': dict(slow=(1.22, 600.0), fast=(0.35, 30.0), noise=0.03, reported=(1.3, 2.2)),
    'rtk': dict(slow=(None, 600.0), fast=(0.004, 30.0), noise=0.003, reported=(None, None)),
}


class GaussMarkov:
    """A 3-axis (east, north, up) offset that wanders with a set size and time."""

    def __init__(self, stddev, time_s, rng):
        self.stddev = np.asarray(stddev, float)
        self.time_s = time_s
        self.rng = rng
        self.value = rng.normal(0.0, 1.0, 3) * self.stddev

    def step(self, dt):
        keep = math.exp(-dt / self.time_s)
        self.value = (self.value * keep
                      + self.rng.normal(0.0, 1.0, 3) * self.stddev * math.sqrt(1.0 - keep * keep))
        return self.value


class ErrorLevel:
    """Slow offset + fast offset + noise, with what the receiver reports at this level."""

    def __init__(self, slow, slow_s, fast, fast_s, noise, reported, vertical_scale, rng):
        self.axes = np.array([1.0, 1.0, vertical_scale])
        self.slow = GaussMarkov(slow * self.axes, slow_s, rng)
        self.fast = GaussMarkov(fast * self.axes, fast_s, rng)
        self.noise = noise
        self.rng = rng
        self.reported = reported
        self.per_axis = math.sqrt(slow ** 2 + fast ** 2 + noise ** 2)

    def step(self, dt):
        return (self.slow.step(dt) + self.fast.step(dt)
                + self.rng.normal(0.0, 1.0, 3) * self.noise * self.axes)


class Terrain:
    """Line of sight over the sim terrain (models/urc_terrain)."""

    def __init__(self, height_file):
        model = os.path.dirname(height_file)
        with open(os.path.join(model, 'terrain.yaml')) as f:
            info = yaml.safe_load(f)
        self.ground = np.load(height_file)
        self.step = float(info['point_spacing_m'])
        self.mid = self.ground.shape[0] // 2
        self.lat0 = math.radians(info['origin_latitude_deg'])
        self.lon0 = math.radians(info['origin_longitude_deg'])

    def to_world(self, lat, lon):
        return (EARTH_RADIUS_M * (math.radians(lon) - self.lon0) * math.cos(self.lat0),
                EARTH_RADIUS_M * (math.radians(lat) - self.lat0))

    def height(self, x, y):
        row, col = self.mid - round(y / self.step), self.mid + round(x / self.step)
        if 0 <= row < self.ground.shape[0] and 0 <= col < self.ground.shape[1]:
            return float(self.ground[row, col])
        return None

    def visible(self, a, a_height, b, b_height, clearance):
        """True if the straight line between the antennas clears the ground by `clearance`."""
        ga, gb = self.height(*a), self.height(*b)
        if ga is None or gb is None:
            return True
        za, zb = ga + a_height, gb + b_height
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        for i in range(1, int(dist / self.step)):
            t = i * self.step / dist
            g = self.height(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            if g is not None and g + clearance > za + (zb - za) * t:
                return False
        return True


class GpsCovariance(Node):

    def __init__(self):
        super().__init__('gps_covariance')
        p = self.declare_parameter
        mode = p('mode', 'rtk').value
        if mode not in LEVELS:
            raise ValueError(f'mode must be one of {", ".join(LEVELS)}, not "{mode}"')
        main = 'sbas' if mode == 'rtk' else mode
        vertical_scale = p('vertical_scale', 1.7).value   # vertical error / horizontal
        seed = p('seed', -1).value                        # -1: different every run
        self.rng = np.random.default_rng(None if seed < 0 else seed)

        # The non-RTK level: the whole error in sbas/standalone mode, the fallback in rtk mode.
        # Metres are per horizontal axis.
        lv = LEVELS[main]
        self.base_level = ErrorLevel(
            p('slow_offset_stddev', lv['slow'][0]).value, p('slow_offset_time_s', lv['slow'][1]).value,
            p('fast_offset_stddev', lv['fast'][0]).value, p('fast_offset_time_s', lv['fast'][1]).value,
            p('noise_stddev', lv['noise']).value,
            (p('horizontal_stddev', lv['reported'][0]).value, p('vertical_stddev', lv['reported'][1]).value),
            vertical_scale, self.rng)

        self.rtk = None
        if mode == 'rtk':
            baseline = p('rtk_baseline_m', 1000.0).value     # typical rover to base distance
            cep = 0.01 + 1e-6 * baseline
            r = LEVELS['rtk']
            sigma = cep / CEP_PER_SIGMA
            slow = math.sqrt(max(sigma ** 2 - r['fast'][0] ** 2 - r['noise'] ** 2, 1e-8))
            self.rtk = ErrorLevel(slow, r['slow'][1], r['fast'][0], r['fast'][1], r['noise'],
                                  (1.5 * sigma, 2.5 * sigma), vertical_scale, self.rng)
            self.timeout = p('correction_timeout_s', 60.0).value      # ZED-F9P default
            self.convergence = p('rtk_convergence_s', 10.0).value
            self.growth = p('float_growth_m_per_s', 0.005).value
            # Base station at the C2 station: world x/y (m east/north of the world origin,
            # = the mission start) and antenna height (rule limit 3 m).
            self.base_xy = (p('base_station_x', 0.0).value, p('base_station_y', 0.0).value)
            self.base_height = p('base_station_antenna_m', 3.0).value
            self.rover_height = p('rover_antenna_m', 0.6).value
            self.clearance = p('line_of_sight_clearance_m', 0.0).value
            default_terrain = os.path.join(get_package_share_directory('tros_sldworks_pkg'),
                                           'models', 'urc_terrain', 'height_m.npy')
            terrain_file = p('terrain_file', default_terrain).value
            self.terrain = Terrain(terrain_file) if terrain_file and os.path.exists(terrain_file) else None
            self.last_correction = None     # stamp of the last fix with corrections
            self.regained = None            # stamp when corrections last came back
            self.state = None

        lvl = self.rtk or self.base_level
        text = (f'rtk: {lvl.per_axis * CEP_PER_SIGMA:.3f} m CEP with corrections, '
                f'falling back to sbas ({self.base_level.per_axis * CEP_PER_SIGMA:.2f} m CEP) '
                f'{self.timeout:.0f} s after losing them; base station at {self.base_xy}, '
                f'line of sight {"from terrain" if self.terrain else "always"}'
                if self.rtk else f'{mode}: {lvl.per_axis * CEP_PER_SIGMA:.2f} m CEP')
        self.get_logger().info(f'u-blox ZED-F9P, {text}')
        self.last_stamp = None

        self.pub = self.create_publisher(NavSatFix, 'gps/fix', 10)
        self.sub = self.create_subscription(NavSatFix, 'gps/fix_raw', self.on_fix, 10)

    def rtk_state(self, stamp, lat, lon):
        """Error weights and fix status for this fix in rtk mode."""
        have = True
        if self.terrain is not None:
            here = self.terrain.to_world(lat, lon)
            have = self.terrain.visible(self.base_xy, self.base_height, here,
                                        self.rover_height, self.clearance)
        if have:
            if self.last_correction is None or stamp - self.last_correction > self.timeout:
                self.regained = stamp          # coming back from fallback (or starting)
            self.last_correction = stamp
        age = math.inf if self.last_correction is None else stamp - self.last_correction

        sigma_b = self.base_level.per_axis
        if age > self.timeout:
            state, rtk_w, base_w = 'fallback (SBAS)', 0.0, 1.0
        elif have and stamp - self.regained < self.convergence:
            left = 1.0 - (stamp - self.regained) / self.convergence
            state, rtk_w, base_w = 'converging (RTK float)', 1.0, 0.3 * left
        elif have:
            state, rtk_w, base_w = 'fixed (RTK)', 1.0, 0.0
        else:
            state, rtk_w, base_w = 'holding (RTK, no corrections)', 1.0, min(1.0, age * self.growth / sigma_b)
        if state != self.state:
            age_text = '' if math.isinf(age) or age == 0 else f' (corrections {age:.0f} s old)'
            self.get_logger().info(f'GPS {state}{age_text}')
            self.state = state
        status = NavSatStatus.STATUS_SBAS_FIX if rtk_w == 0.0 else NavSatStatus.STATUS_GBAS_FIX
        return rtk_w, base_w, status

    def on_fix(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        dt = 0.0 if self.last_stamp is None else max(0.0, stamp - self.last_stamp)
        self.last_stamp = stamp

        base_err = self.base_level.step(dt)
        if self.rtk is None:
            err, (h_sd, v_sd) = base_err, self.base_level.reported
            status = NavSatStatus.STATUS_SBAS_FIX
        else:
            rtk_w, base_w, status = self.rtk_state(stamp, msg.latitude, msg.longitude)
            err = rtk_w * self.rtk.step(dt) + base_w * base_err
            h_sd = rtk_w * self.rtk.reported[0] + base_w * self.base_level.reported[0]
            v_sd = rtk_w * self.rtk.reported[1] + base_w * self.base_level.reported[1]

        east, north, up = err
        msg.longitude += math.degrees(
            east / (EARTH_RADIUS_M * math.cos(math.radians(msg.latitude))))
        msg.latitude += math.degrees(north / EARTH_RADIUS_M)
        msg.altitude += up
        msg.status.status = status
        msg.position_covariance = [
            h_sd ** 2, 0.0, 0.0,
            0.0, h_sd ** 2, 0.0,
            0.0, 0.0, v_sd ** 2,
        ]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GpsCovariance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
