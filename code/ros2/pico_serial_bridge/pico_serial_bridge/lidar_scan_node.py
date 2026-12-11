"""Aggregate servo-LiDAR telemetry into ROS 2 LaserScan messages.

Execution target: [PI5]

The serial bridge publishes the latest LiDAR point in
``/pico/robot_state`` using this layout:

* index 8: raw distance in the hardware-configured unit
* index 9: servo angle in degrees
* index 12: validity flag

``lidar_distance_scale`` converts one raw distance unit to metres. For example,
use ``0.01`` for centimetres, ``0.001`` for millimetres, or ``1.0`` for metres.
Servo angle 90 degrees is robot-forward. Increasing servo angle is
counter-clockwise, so the ROS scan angle is ``servo_angle - 90 degrees``.
"""

from dataclasses import dataclass
from enum import IntEnum
import math
import threading
import time
from typing import Dict, List, Optional, Set, Tuple

import rclpy
import rclpy.logging
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray


class SweepDirection(IntEnum):
    """Physical direction of the servo sweep."""

    RIGHT_TO_LEFT = 1
    LEFT_TO_RIGHT = -1


@dataclass(frozen=True)
class ScanConfiguration:
    """Validated geometry and aggregation settings."""

    frame_id: str
    servo_min_angle_deg: float
    servo_max_angle_deg: float
    forward_angle_deg: float
    requested_increment_deg: float
    distance_scale_m_per_unit: float
    range_min_m: float
    range_max_m: float
    direction_epsilon_deg: float
    reversal_threshold_deg: float
    boundary_tolerance_deg: float
    sweep_timeout_seconds: float
    minimum_samples_per_scan: int

    def __post_init__(self) -> None:
        numeric_values = {
            'servo_min_angle_deg': self.servo_min_angle_deg,
            'servo_max_angle_deg': self.servo_max_angle_deg,
            'forward_angle_deg': self.forward_angle_deg,
            'angle_increment_deg': self.requested_increment_deg,
            'lidar_distance_scale': self.distance_scale_m_per_unit,
            'range_min': self.range_min_m,
            'range_max': self.range_max_m,
            'direction_epsilon_deg': self.direction_epsilon_deg,
            'reversal_threshold_deg': self.reversal_threshold_deg,
            'boundary_tolerance_deg': self.boundary_tolerance_deg,
            'sweep_timeout': self.sweep_timeout_seconds,
        }
        for name, value in numeric_values.items():
            if not math.isfinite(value):
                raise ValueError('%s must be finite' % name)

        if not self.frame_id.strip():
            raise ValueError('frame_id must not be empty')
        if self.servo_max_angle_deg <= self.servo_min_angle_deg:
            raise ValueError(
                'servo_max_angle_deg must be greater than servo_min_angle_deg'
            )
        if not (
            self.servo_min_angle_deg
            <= self.forward_angle_deg
            <= self.servo_max_angle_deg
        ):
            raise ValueError('forward_angle_deg must be inside the servo sweep')
        if self.requested_increment_deg <= 0.0:
            raise ValueError('angle_increment_deg must be greater than zero')
        if self.distance_scale_m_per_unit <= 0.0:
            raise ValueError('lidar_distance_scale must be greater than zero')
        if self.range_min_m < 0.0:
            raise ValueError('range_min must be non-negative')
        if self.range_max_m <= self.range_min_m:
            raise ValueError('range_max must be greater than range_min')
        if self.direction_epsilon_deg <= 0.0:
            raise ValueError('direction_epsilon_deg must be greater than zero')
        if self.reversal_threshold_deg < self.direction_epsilon_deg:
            raise ValueError(
                'reversal_threshold_deg must be at least direction_epsilon_deg'
            )
        if self.boundary_tolerance_deg < 0.0:
            raise ValueError('boundary_tolerance_deg must be non-negative')
        if self.sweep_timeout_seconds <= 0.0:
            raise ValueError('sweep_timeout must be greater than zero')
        if self.minimum_samples_per_scan < 2:
            raise ValueError('minimum_samples_per_scan must be at least 2')

        if self.bin_count > 10000:
            raise ValueError('angle_increment_deg produces too many scan bins')

    @property
    def sweep_span_deg(self) -> float:
        return self.servo_max_angle_deg - self.servo_min_angle_deg

    @property
    def bin_count(self) -> int:
        intervals = max(
            1,
            int(round(self.sweep_span_deg / self.requested_increment_deg)),
        )
        return intervals + 1

    @property
    def effective_increment_deg(self) -> float:
        return self.sweep_span_deg / float(self.bin_count - 1)

    @property
    def angle_min_rad(self) -> float:
        return math.radians(
            self.servo_min_angle_deg - self.forward_angle_deg
        )

    @property
    def angle_max_rad(self) -> float:
        return math.radians(
            self.servo_max_angle_deg - self.forward_angle_deg
        )

    @property
    def angle_increment_rad(self) -> float:
        return math.radians(self.effective_increment_deg)

    def normalize_angle(self, angle_deg: float) -> Optional[float]:
        """Clamp a near-boundary angle or reject a physically invalid angle."""
        lower_limit = self.servo_min_angle_deg - self.boundary_tolerance_deg
        upper_limit = self.servo_max_angle_deg + self.boundary_tolerance_deg
        if angle_deg < lower_limit or angle_deg > upper_limit:
            return None
        return min(
            self.servo_max_angle_deg,
            max(self.servo_min_angle_deg, angle_deg),
        )

    def bin_index(self, angle_deg: float) -> int:
        raw_index = (
            angle_deg - self.servo_min_angle_deg
        ) / self.effective_increment_deg
        return min(self.bin_count - 1, max(0, int(round(raw_index))))


@dataclass(frozen=True)
class LidarSample:
    """One timestamped point extracted from Pico telemetry."""

    angle_deg: float
    distance_m: float
    is_valid: bool
    stamp_nanoseconds: int


@dataclass(frozen=True)
class CompletedSweep:
    """A canonical, angle-increasing scan ready for ROS publication."""

    ranges: Tuple[float, ...]
    start_nanoseconds: int
    end_nanoseconds: int
    direction: Optional[SweepDirection]
    observed_bin_count: int
    valid_bin_count: int
    completion_reason: str


class LidarSweepAccumulator:
    """Quantize points and split the stream at bounds or direction reversals."""

    def __init__(self, configuration: ScanConfiguration) -> None:
        self._configuration = configuration
        self._ranges: Optional[List[float]] = None
        self._observed_bins: Set[int] = set()
        self._valid_bins: Set[int] = set()
        self._start_nanoseconds = 0
        self._last_sample: Optional[LidarSample] = None
        self._direction: Optional[SweepDirection] = None
        self._direction_extreme_sample: Optional[LidarSample] = None

    @property
    def has_active_sweep(self) -> bool:
        return self._ranges is not None and self._last_sample is not None

    @property
    def last_sample_nanoseconds(self) -> Optional[int]:
        if self._last_sample is None:
            return None
        return self._last_sample.stamp_nanoseconds

    def reset(self) -> None:
        self._ranges = None
        self._observed_bins.clear()
        self._valid_bins.clear()
        self._start_nanoseconds = 0
        self._last_sample = None
        self._direction = None
        self._direction_extreme_sample = None

    def consume(self, sample: LidarSample) -> Optional[CompletedSweep]:
        """Consume one point and return a completed sweep when detected."""
        if not self.has_active_sweep:
            self._start_sweep(sample)
            return None

        previous_sample = self._last_sample
        assert previous_sample is not None

        if sample.stamp_nanoseconds < previous_sample.stamp_nanoseconds:
            # A ROS time jump invalidates scan duration and point ordering.
            self.reset()
            self._start_sweep(sample)
            return None

        delta_deg = sample.angle_deg - previous_sample.angle_deg
        observed_direction = self._direction_from_delta(delta_deg)

        if (
            self._direction is not None
            and observed_direction is not None
            and observed_direction != self._direction
        ):
            turning_sample = self._direction_extreme_sample
            if turning_sample is None:
                turning_sample = previous_sample

            reversal_excursion_deg = abs(
                sample.angle_deg - turning_sample.angle_deg
            )
            if (
                reversal_excursion_deg
                < self._configuration.reversal_threshold_deg
            ):
                # Hold possible reversal samples out of the active scan until
                # their accumulated excursion confirms physical direction change.
                self._last_sample = sample
                return None

            completed = self._complete_sweep(
                'direction_reversal',
                end_sample=turning_sample,
            )

            # The physical turning point belongs to both adjacent sweeps. Reuse
            # it so the new sweep does not lose its boundary measurement.
            self._start_sweep(turning_sample)
            self._direction = observed_direction
            self._add_sample(sample)
            self._last_sample = sample
            self._direction_extreme_sample = sample
            return completed

        if self._direction is None and observed_direction is not None:
            self._direction = observed_direction

        self._add_sample(sample)
        self._last_sample = sample
        self._update_direction_extreme(sample)

        if self._has_reached_directional_boundary(sample.angle_deg):
            completed = self._complete_sweep('physical_boundary')
            # Seed the next sweep with the endpoint. Repeated telemetry at the
            # stationary endpoint cannot trigger repeated publications because
            # the new direction remains unknown until the servo moves away.
            self._start_sweep(sample)
            return completed

        return None

    def expire(self, now_nanoseconds: int) -> Optional[CompletedSweep]:
        """Complete a stalled partial sweep, or reset after a ROS time jump."""
        if not self.has_active_sweep:
            return None

        last_nanoseconds = self.last_sample_nanoseconds
        assert last_nanoseconds is not None
        if now_nanoseconds < last_nanoseconds:
            self.reset()
            return None

        elapsed_seconds = (now_nanoseconds - last_nanoseconds) * 1.0e-9
        if elapsed_seconds < self._configuration.sweep_timeout_seconds:
            return None
        return self._complete_sweep('sample_timeout')

    def _start_sweep(self, sample: LidarSample) -> None:
        self._ranges = [math.inf] * self._configuration.bin_count
        self._observed_bins.clear()
        self._valid_bins.clear()
        self._start_nanoseconds = sample.stamp_nanoseconds
        self._last_sample = sample
        self._direction = None
        self._direction_extreme_sample = sample
        self._add_sample(sample)

    def _add_sample(self, sample: LidarSample) -> None:
        assert self._ranges is not None
        bin_index = self._configuration.bin_index(sample.angle_deg)
        self._observed_bins.add(bin_index)

        range_is_usable = (
            sample.is_valid
            and math.isfinite(sample.distance_m)
            and self._configuration.range_min_m
            <= sample.distance_m
            <= self._configuration.range_max_m
        )
        if not range_is_usable:
            return

        # Multiple samples can quantize to one bin. The nearest valid return is
        # the conservative choice for collision avoidance and mapping.
        self._ranges[bin_index] = min(
            self._ranges[bin_index],
            sample.distance_m,
        )
        self._valid_bins.add(bin_index)

    def _direction_from_delta(
        self,
        delta_deg: float,
    ) -> Optional[SweepDirection]:
        if abs(delta_deg) < self._configuration.direction_epsilon_deg:
            return None
        if delta_deg > 0.0:
            return SweepDirection.RIGHT_TO_LEFT
        return SweepDirection.LEFT_TO_RIGHT

    def _has_reached_directional_boundary(self, angle_deg: float) -> bool:
        tolerance = self._configuration.boundary_tolerance_deg
        if self._direction == SweepDirection.RIGHT_TO_LEFT:
            return angle_deg >= (
                self._configuration.servo_max_angle_deg - tolerance
            )
        if self._direction == SweepDirection.LEFT_TO_RIGHT:
            return angle_deg <= (
                self._configuration.servo_min_angle_deg + tolerance
            )
        return False

    def _update_direction_extreme(self, sample: LidarSample) -> None:
        """Track the turning point used for robust reversal confirmation."""
        extreme_sample = self._direction_extreme_sample
        if extreme_sample is None:
            self._direction_extreme_sample = sample
            return

        if (
            self._direction == SweepDirection.RIGHT_TO_LEFT
            and sample.angle_deg > extreme_sample.angle_deg
        ):
            self._direction_extreme_sample = sample
        elif (
            self._direction == SweepDirection.LEFT_TO_RIGHT
            and sample.angle_deg < extreme_sample.angle_deg
        ):
            self._direction_extreme_sample = sample

    def _complete_sweep(
        self,
        reason: str,
        end_sample: Optional[LidarSample] = None,
    ) -> Optional[CompletedSweep]:
        if not self.has_active_sweep:
            return None

        assert self._ranges is not None
        assert self._last_sample is not None
        effective_end_sample = end_sample or self._last_sample
        completed: Optional[CompletedSweep] = None
        if (
            len(self._observed_bins)
            >= self._configuration.minimum_samples_per_scan
        ):
            completed = CompletedSweep(
                ranges=tuple(self._ranges),
                start_nanoseconds=self._start_nanoseconds,
                end_nanoseconds=effective_end_sample.stamp_nanoseconds,
                direction=self._direction,
                observed_bin_count=len(self._observed_bins),
                valid_bin_count=len(self._valid_bins),
                completion_reason=reason,
            )

        self.reset()
        return completed


class LidarScanNode(Node):
    """Translate the locked Pico point stream into complete LaserScan frames."""

    DISTANCE_INDEX = 8
    ANGLE_INDEX = 9
    VALIDITY_INDEX = 12
    REQUIRED_STATE_LENGTH = VALIDITY_INDEX + 1
    WARNING_THROTTLE_SECONDS = 5.0

    def __init__(self) -> None:
        super().__init__('lidar_scan_node')

        self._declare_parameters()
        self._input_topic = str(self.get_parameter('input_topic').value)
        self._scan_topic = str(self.get_parameter('scan_topic').value)
        self._configuration = self._load_configuration()
        self._accumulator = LidarSweepAccumulator(self._configuration)
        self._accumulator_lock = threading.RLock()
        self._warning_lock = threading.Lock()
        self._last_warning_times: Dict[str, float] = {}

        input_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._scan_publisher = self.create_publisher(
            LaserScan,
            self._scan_topic,
            qos_profile_sensor_data,
        )
        self._state_subscription = self.create_subscription(
            Float32MultiArray,
            self._input_topic,
            self._state_callback,
            input_qos,
        )
        timer_period = min(
            0.25,
            max(0.05, self._configuration.sweep_timeout_seconds * 0.25),
        )
        self._timeout_timer = self.create_timer(
            timer_period,
            self._timeout_callback,
        )

        self.get_logger().info(
            'LiDAR translator started: %s -> %s, frame=%s, bins=%d, '
            'angles=[%.1f, %.1f] deg ROS, range=[%.2f, %.2f] m, '
            'distance_scale=%.6f m/unit'
            % (
                self._input_topic,
                self._scan_topic,
                self._configuration.frame_id,
                self._configuration.bin_count,
                math.degrees(self._configuration.angle_min_rad),
                math.degrees(self._configuration.angle_max_rad),
                self._configuration.range_min_m,
                self._configuration.range_max_m,
                self._configuration.distance_scale_m_per_unit,
            )
        )

    def _declare_parameters(self) -> None:
        read_only = ParameterDescriptor(
            read_only=True,
            description='Configured at node startup; restart to change.',
        )
        self.declare_parameter('input_topic', '/pico/robot_state', read_only)
        self.declare_parameter('scan_topic', '/scan', read_only)
        self.declare_parameter('frame_id', 'laser_link', read_only)
        self.declare_parameter('servo_min_angle_deg', 0.0, read_only)
        self.declare_parameter('servo_max_angle_deg', 180.0, read_only)
        self.declare_parameter('forward_angle_deg', 90.0, read_only)
        self.declare_parameter('angle_increment_deg', 1.0, read_only)
        self.declare_parameter('lidar_distance_scale', 0.01, read_only)
        self.declare_parameter('range_min', 0.02, read_only)
        self.declare_parameter('range_max', 4.0, read_only)
        self.declare_parameter('direction_epsilon_deg', 0.25, read_only)
        self.declare_parameter('reversal_threshold_deg', 1.0, read_only)
        self.declare_parameter('boundary_tolerance_deg', 2.0, read_only)
        self.declare_parameter('sweep_timeout', 1.0, read_only)
        self.declare_parameter('minimum_samples_per_scan', 3, read_only)

    def _load_configuration(self) -> ScanConfiguration:
        return ScanConfiguration(
            frame_id=str(self.get_parameter('frame_id').value),
            servo_min_angle_deg=float(
                self.get_parameter('servo_min_angle_deg').value
            ),
            servo_max_angle_deg=float(
                self.get_parameter('servo_max_angle_deg').value
            ),
            forward_angle_deg=float(
                self.get_parameter('forward_angle_deg').value
            ),
            requested_increment_deg=float(
                self.get_parameter('angle_increment_deg').value
            ),
            distance_scale_m_per_unit=float(
                self.get_parameter('lidar_distance_scale').value
            ),
            range_min_m=float(self.get_parameter('range_min').value),
            range_max_m=float(self.get_parameter('range_max').value),
            direction_epsilon_deg=float(
                self.get_parameter('direction_epsilon_deg').value
            ),
            reversal_threshold_deg=float(
                self.get_parameter('reversal_threshold_deg').value
            ),
            boundary_tolerance_deg=float(
                self.get_parameter('boundary_tolerance_deg').value
            ),
            sweep_timeout_seconds=float(
                self.get_parameter('sweep_timeout').value
            ),
            minimum_samples_per_scan=int(
                self.get_parameter('minimum_samples_per_scan').value
            ),
        )

    def _state_callback(self, message: Float32MultiArray) -> None:
        try:
            if len(message.data) < self.REQUIRED_STATE_LENGTH:
                self._warn_throttled(
                    'short_state',
                    'Ignoring Pico state: expected at least %d values, got %d'
                    % (self.REQUIRED_STATE_LENGTH, len(message.data)),
                )
                return

            distance_raw = float(message.data[self.DISTANCE_INDEX])
            raw_angle_deg = float(message.data[self.ANGLE_INDEX])
            validity_value = float(message.data[self.VALIDITY_INDEX])

            if not math.isfinite(raw_angle_deg):
                self._warn_throttled(
                    'invalid_angle',
                    'Ignoring non-finite LiDAR servo angle',
                )
                return

            angle_deg = self._configuration.normalize_angle(raw_angle_deg)
            if angle_deg is None:
                self._warn_throttled(
                    'angle_out_of_bounds',
                    'Ignoring LiDAR angle %.3f deg outside configured sweep'
                    % raw_angle_deg,
                )
                return

            distance_is_finite = math.isfinite(distance_raw)
            validity_is_finite = math.isfinite(validity_value)
            sample_is_valid = (
                distance_is_finite
                and validity_is_finite
                and validity_value >= 0.5
            )
            distance_m = (
                distance_raw * self._configuration.distance_scale_m_per_unit
                if distance_is_finite
                else math.inf
            )
            now = self.get_clock().now()
            sample = LidarSample(
                angle_deg=angle_deg,
                distance_m=distance_m,
                is_valid=sample_is_valid,
                stamp_nanoseconds=now.nanoseconds,
            )

            with self._accumulator_lock:
                completed = self._accumulator.consume(sample)
            if completed is not None:
                self._publish_sweep(completed)

        except (IndexError, TypeError, ValueError, OverflowError) as exc:
            self._warn_throttled(
                'invalid_state',
                'Rejected invalid Pico LiDAR telemetry: %s' % exc,
            )
        except Exception as exc:
            self._warn_throttled(
                'state_callback_error',
                'LiDAR aggregation failed; sample discarded: %s' % exc,
                error=True,
            )

    def _timeout_callback(self) -> None:
        try:
            now = self.get_clock().now()
            with self._accumulator_lock:
                completed = self._accumulator.expire(now.nanoseconds)
            if completed is not None:
                self._publish_sweep(completed)
        except Exception as exc:
            self._warn_throttled(
                'timeout_error',
                'LiDAR sweep timeout handling failed: %s' % exc,
                error=True,
            )

    def _publish_sweep(self, sweep: CompletedSweep) -> None:
        scan = LaserScan()
        scan.header.stamp = Time(
            nanoseconds=sweep.start_nanoseconds,
            clock_type=self.get_clock().clock_type,
        ).to_msg()
        scan.header.frame_id = self._configuration.frame_id
        scan.angle_min = self._configuration.angle_min_rad
        scan.angle_max = self._configuration.angle_max_rad
        scan.angle_increment = self._configuration.angle_increment_rad

        # Samples are sparse and arrive in both physical directions. A single
        # signed per-ray time increment cannot describe the canonical,
        # angle-increasing output array reliably, so it is deliberately unset.
        scan.time_increment = 0.0
        scan.scan_time = max(
            0.0,
            (sweep.end_nanoseconds - sweep.start_nanoseconds) * 1.0e-9,
        )
        scan.range_min = self._configuration.range_min_m
        scan.range_max = self._configuration.range_max_m
        scan.ranges = list(sweep.ranges)
        scan.intensities = []
        self._scan_publisher.publish(scan)

        direction_name = (
            sweep.direction.name if sweep.direction is not None else 'UNKNOWN'
        )
        self.get_logger().debug(
            'Published scan: direction=%s, reason=%s, observed=%d, valid=%d, '
            'scan_time=%.3f s'
            % (
                direction_name,
                sweep.completion_reason,
                sweep.observed_bin_count,
                sweep.valid_bin_count,
                scan.scan_time,
            )
        )

    def _warn_throttled(
        self,
        key: str,
        message: str,
        error: bool = False,
    ) -> None:
        now = time.monotonic()
        with self._warning_lock:
            previous = self._last_warning_times.get(key, -math.inf)
            if now - previous < self.WARNING_THROTTLE_SECONDS:
                return
            self._last_warning_times[key] = now

        if error:
            self.get_logger().error(message)
        else:
            self.get_logger().warning(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node: Optional[LidarScanNode] = None
    try:
        node = LidarScanNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        rclpy.logging.get_logger('lidar_scan_node').fatal(
            'Fatal LiDAR scan node error: %s' % exc
        )
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
