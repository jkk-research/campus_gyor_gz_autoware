#!/usr/bin/env python3
"""A car of campus_gyor_gz as the vehicle of Autoware, in place of Autoware's simple_planning_simulator.

  in   /control/command/control_cmd           autoware_control_msgs/Control
       /control/command/gear_cmd              autoware_vehicle_msgs/GearCommand
       /control/command/turn_indicators_cmd, hazard_lights_cmd
       /control/control_mode_request          service: AUTONOMOUS | MANUAL (then somebody else may use cmd_vel)
       /<vehicle>/odom, vehicle_status, vehicle_steering_tire_angle         from the simulator
  out  /<vehicle>/cmd_vel, indicators         to the simulator
       /vehicle/status/...                    velocity (of the wheels), steering, gear, control mode, turn signals,
                                              hazard lights

With the parameter localization (default) Autoware is told where the car is, and does not need any sensors:
  in   /initialpose3d                         a pose set in RViz2 ("2D Pose Estimate"): the car is put there
       /<vehicle>/gps/nova/imu/data
  out  /localization/kinematic_state, acceleration, /tf (map -> base_link), /sensing/imu/imu_data      the true values
       /api/localization/initialize           service call: tells a freshly started Autoware where the car is

The car follows the acceleration of control_cmd, as Autoware's own simulator does: its controller closes the
loop with the speed. The speed of the car in Gazebo does not depend on the slope of the road, so the controller must
not make up for it either: its parameters max_pitch_rad and min_pitch_rad are set to 0 (it takes the slope from the
heights of the lanelets, and where these fall more than the ground the car would not set off). The wheels turn as late
as the controller expects it: parameter steering_delay [s], together with the 0.2 s of the simulator as much as
input_delay + vehicle_model_steer_tau in its mpc.param.yaml.
"""
import math
import subprocess
from collections import deque

import rclpy
from autoware_adapi_v1_msgs.msg import LocalizationInitializationState
from autoware_adapi_v1_msgs.srv import InitializeLocalization
from autoware_control_msgs.msg import Control
from autoware_vehicle_msgs.msg import (ControlModeReport, GearCommand, GearReport, HazardLightsCommand, HazardLightsReport,
                                       SteeringReport, TurnIndicatorsCommand, TurnIndicatorsReport, VelocityReport)
from autoware_vehicle_msgs.srv import ControlModeCommand
from geometry_msgs.msg import (AccelWithCovarianceStamped, PoseWithCovarianceStamped, TransformStamped, Twist,
                               TwistStamped)
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64, String
from tf2_msgs.msg import TFMessage

# name of the Gazebo model, wheelbase [m], height of the simulator's base_link (hub of the rear wheels) above the road [m]
CARS = {'lexus3': ('lexus', 2.789, 0.386), 'nissan9': ('leaf', 2.7, 0.300)}
SILENT, BRAKE = 1.0, 3.0      # after so many seconds without control_cmd the car brakes with so many [m/s2]
AHEAD = 1.0                   # [m/s], the wished speed runs ahead of the true one by this much at most (blocked car)
CREEP = 1e-4                  # [m/s], stands for zero in cmd_vel: the car stands, but its front wheels still turn
STILL, JUMP = 2e-3, 30.0      # [m/s], less is taken for standstill, more for a car that was put somewhere else
CONTROLLER = '/control/trajectory_follower/controller_node_exe'


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def direction(gear):
    """1: the gear drives forward, -1: backward, 0: not at all."""
    if gear in (GearCommand.REVERSE, GearCommand.REVERSE_2):
        return -1
    return int(GearCommand.DRIVE <= gear <= GearCommand.DRIVE_18 or gear in (GearCommand.LOW, GearCommand.LOW_2))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class AutowareVehicle(Node):
    def __init__(self):
        super().__init__('autoware_vehicle')
        self.car = self.declare_parameter('vehicle', 'lexus3').value
        self.model, self.wheelbase, hub = CARS[self.car]
        # Autoware's base_link lies on the road, that of the group's nissan_vehicle at the hub
        self.lift = self.declare_parameter('base_link_height', 0.0).value - hub
        self.world = self.declare_parameter('world', 'campus_gyor').value
        self.delay = self.declare_parameter('steering_delay', 0.27).value
        self.localization = self.declare_parameter('localization', True).value
        # x,y,z,yaw on the road where the car is put first; empty: it stays where it is
        self.start, self.putting, self.put_at = self.declare_parameter('start', '').value, None, -math.inf

        self.mode, self.gear = ControlModeReport.AUTONOMOUS, GearCommand.PARK
        self.turn, self.hazard = TurnIndicatorsCommand.DISABLE, HazardLightsCommand.DISABLE
        self.control, self.heard, self.speed = None, 0.0, 0.0       # last control_cmd, its time, speed asked of the car
        self.angles, self.angle = deque(), 0.0                      # wheel angles on their way, the one that is due
        self.time, self.stamp, self.count, self.pose, self.true_speed = None, None, 0, None, 0.0
        self.localized, self.told = None, -math.inf
        self.flat, self.flatten = None, self.create_client(SetParameters, f'{CONTROLLER}/set_parameters')

        def out(kind, topic, depth=1):
            return self.create_publisher(kind, topic, depth)
        self.cmd_vel, self.indicators = out(Twist, f'/{self.car}/cmd_vel'), out(String, f'/{self.car}/indicators')
        self.velocity = out(VelocityReport, '/vehicle/status/velocity_status')
        self.steering = out(SteeringReport, '/vehicle/status/steering_status')
        self.gear_report = out(GearReport, '/vehicle/status/gear_status')
        self.mode_report = out(ControlModeReport, '/vehicle/status/control_mode')
        self.turn_report = out(TurnIndicatorsReport, '/vehicle/status/turn_indicators_status')
        self.hazard_report = out(HazardLightsReport, '/vehicle/status/hazard_lights_status')

        def into(kind, topic, callback, qos=1):
            self.create_subscription(kind, topic, callback, qos)
        into(Control, '/control/command/control_cmd', self.on_control)
        into(GearCommand, '/control/command/gear_cmd', lambda m: setattr(self, 'gear', m.command))
        into(TurnIndicatorsCommand, '/control/command/turn_indicators_cmd',
             lambda m: setattr(self, 'turn', m.command or TurnIndicatorsCommand.DISABLE))
        into(HazardLightsCommand, '/control/command/hazard_lights_cmd',
             lambda m: setattr(self, 'hazard', m.command or HazardLightsCommand.DISABLE))
        into(Odometry, f'/{self.car}/odom', self.on_odom, qos_profile_sensor_data)
        into(TwistStamped, f'/{self.car}/vehicle_status', self.on_wheels, qos_profile_sensor_data)
        into(Float64, f'/{self.car}/vehicle_steering_tire_angle', self.on_steering, qos_profile_sensor_data)
        self.create_service(ControlModeCommand, '/control/control_mode_request', self.on_mode)
        if self.localization:
            self.kinematics = out(Odometry, '/localization/kinematic_state')
            self.acceleration = out(AccelWithCovarianceStamped, '/localization/acceleration')
            self.imu, self.tf = out(Imu, '/sensing/imu/imu_data'), out(TFMessage, '/tf', 100)
            into(PoseWithCovarianceStamped, '/initialpose3d', self.on_initial_pose)
            into(Imu, f'/{self.car}/gps/nova/imu/data', self.on_imu, qos_profile_sensor_data)
            kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            into(LocalizationInitializationState, '/api/localization/initialization_state',
                 lambda m: setattr(self, 'localized', m.state), kept)
            self.initialize = self.create_client(InitializeLocalization, '/api/localization/initialize')

    # ------------------------------------------------------------ commands
    def on_control(self, msg):
        if math.isfinite(msg.longitudinal.acceleration) and math.isfinite(msg.lateral.steering_tire_angle):
            self.control, self.heard = msg, self.time or 0.0
            self.angles.append((self.heard + self.delay, msg.lateral.steering_tire_angle))

    def on_mode(self, request, response):
        response.success = request.mode in (ControlModeCommand.Request.AUTONOMOUS, ControlModeCommand.Request.MANUAL)
        if response.success and request.mode != self.mode:
            self.mode = request.mode
            if self.mode == ControlModeReport.MANUAL:
                self.cmd_vel.publish(Twist())             # brakes, unless somebody else drives on
            self.get_logger().info('driven by Autoware' if self.mode == ControlModeReport.AUTONOMOUS else 'free for others')
        return response

    def drive(self, t, dt):
        """cmd_vel from control_cmd."""
        if self.control is None or self.mode != ControlModeReport.AUTONOMOUS:
            self.speed = self.true_speed
            self.angles.clear()
            return
        while self.angles and self.angles[0][0] <= t:
            self.angle = self.angles.popleft()[1]
        way = direction(self.gear)
        if way and t - self.heard < SILENT:
            speed, true = way * self.speed, way * self.true_speed
            speed += self.control.longitudinal.acceleration * dt
            self.speed = way * max(0.0, true - AHEAD, min(true + AHEAD, speed))
        else:
            self.speed = math.copysign(max(0.0, abs(self.speed) - BRAKE * dt), self.speed)
        out = Twist()
        out.linear.x = self.speed if abs(self.speed) > CREEP else CREEP * (way or 1)
        out.angular.z = out.linear.x * math.tan(self.angle) / self.wheelbase
        self.cmd_vel.publish(out)

    def on_initial_pose(self, msg):
        p, yaw = msg.pose.pose.position, yaw_of(msg.pose.pose.orientation)
        if self.pose is not None and (math.hypot(p.x - self.pose.position.x, p.y - self.pose.position.y) > 0.5
                                      or abs(math.remainder(yaw - yaw_of(self.pose.orientation), 2 * math.pi)) > 0.1):
            self.put(p.x, p.y, p.z, yaw)                  # otherwise it is there already: the pose from tell_pose()

    def put(self, x, y, z, yaw):
        self.speed, self.put_at = 0.0, self.time
        self.get_logger().info(f'putting the car to x {x:.1f}, y {y:.1f}, yaw {yaw:.2f}')
        self.putting = subprocess.Popen(
            ['ign', 'service', '-s', f'/world/{self.world}/set_pose', '--timeout', '3000',
             '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean', '--req',
             f'name: "{self.model}", position {{x: {x}, y: {y}, z: {z - self.lift + 0.3}}}, '
             f'orientation {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}'], stdout=subprocess.PIPE, text=True)

    # ---------------------------------------------------------- true state
    def on_odom(self, msg):
        t, v = seconds(msg.header.stamp), msg.twist.twist.linear.x
        dt = t - self.time if self.time is not None else 0.0
        if dt < 0:                                        # the simulation was reset
            self.heard, self.told, self.put_at = 0.0, -math.inf, -math.inf
            self.angles.clear()
        moving = STILL < abs(v) < JUMP
        self.time, self.stamp, self.true_speed = t, msg.header.stamp, v if moving else 0.0
        if 0.0 < dt < 0.5:
            self.drive(t, dt)
        self.count += 1
        if self.count % 5 == 0:                           # 10 Hz is enough for these
            self.report(msg.header.stamp)
            if self.start:
                self.put(*map(float, self.start.split(',')))
                self.start = ''
        if self.localization:
            self.localize(t, msg, moving)

    def localize(self, t, msg, moving):
        """What the localization of Autoware would find out, from the true pose."""
        q = msg.pose.pose.orientation
        out = Odometry(header=msg.header, child_frame_id='base_link')
        out.header.frame_id, out.pose.pose = 'map', msg.pose.pose
        p = out.pose.pose.position                        # moved along the vertical axis of the car
        p.x += self.lift * 2 * (q.x * q.z + q.w * q.y)
        p.y += self.lift * 2 * (q.y * q.z - q.w * q.x)
        p.z += self.lift * (1 - 2 * (q.x ** 2 + q.y ** 2))
        out.pose.covariance[0] = out.pose.covariance[7] = out.pose.covariance[14] = 1e-4
        out.pose.covariance[21] = out.pose.covariance[28] = out.pose.covariance[35] = 1e-6
        out.twist.twist.linear.x = self.true_speed
        out.twist.twist.angular.z = msg.twist.twist.angular.z if moving else 0.0
        self.pose = out.pose.pose
        self.kinematics.publish(out)

        tf = TransformStamped(header=out.header, child_frame_id='base_link')
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = p.x, p.y, p.z
        tf.transform.rotation = q
        self.tf.publish(TFMessage(transforms=[tf]))
        if self.count % 5 == 0:
            self.tell_pose(t, out)

    def report(self, stamp):
        if self.putting and self.putting.poll() is not None:
            if 'true' not in self.putting.stdout.read():
                self.get_logger().error('Gazebo did not move the car (ign service set_pose)')
            self.putting = None
        if self.flat is None and self.flatten.service_is_ready():
            self.flat = self.flatten.call_async(SetParameters.Request(parameters=[
                Parameter(name, value=0.0).to_parameter_msg() for name in ('max_pitch_rad', 'min_pitch_rad')]))
            self.flat.add_done_callback(self.on_flat)
        self.gear_report.publish(GearReport(stamp=stamp, report=self.gear))
        self.mode_report.publish(ControlModeReport(stamp=stamp, mode=self.mode))
        self.turn_report.publish(TurnIndicatorsReport(stamp=stamp, report=self.turn))
        self.hazard_report.publish(HazardLightsReport(stamp=stamp, report=self.hazard))
        if self.control is not None and self.mode == ControlModeReport.AUTONOMOUS:
            sides = {TurnIndicatorsCommand.ENABLE_LEFT: 'left', TurnIndicatorsCommand.ENABLE_RIGHT: 'right'}
            self.indicators.publish(String(data='hazard' if self.hazard == HazardLightsCommand.ENABLE
                                           else sides.get(self.turn, 'off')))

    def on_flat(self, future):
        if not all(result.successful for result in future.result().results):
            self.get_logger().warning(f'{CONTROLLER} keeps making up for slopes: the car may not set off on some')

    def tell_pose(self, t, odom):
        if (self.localized == LocalizationInitializationState.UNINITIALIZED and t - self.told > 2.0
                and not self.putting and t - self.put_at > 1.5 and self.initialize.service_is_ready()):
            self.told = t
            pose = PoseWithCovarianceStamped(header=odom.header, pose=odom.pose)
            self.initialize.call_async(InitializeLocalization.Request(pose=[pose]))

    def on_wheels(self, msg):
        v = msg.twist.linear.x
        report = VelocityReport(longitudinal_velocity=v if abs(v) > STILL else 0.0, heading_rate=msg.twist.angular.z)
        report.header.stamp, report.header.frame_id = msg.header.stamp, 'base_link'
        self.velocity.publish(report)

    def on_steering(self, msg):
        if self.stamp is not None:                        # the angle has no time stamp of its own
            self.steering.publish(SteeringReport(stamp=self.stamp, steering_tire_angle=msg.data))

    def on_imu(self, msg):
        msg.header.frame_id = 'base_link'
        self.imu.publish(msg)
        out = AccelWithCovarianceStamped(header=msg.header)
        out.accel.accel.linear = msg.linear_acceleration
        self.acceleration.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(AutowareVehicle())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():           # publishing while the launch shuts down is no error
            raise


if __name__ == '__main__':
    main()
