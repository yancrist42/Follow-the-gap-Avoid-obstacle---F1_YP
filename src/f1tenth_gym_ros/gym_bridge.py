# MIT License

# Copyright (c) 2020 Hongrui Zheng

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import Twist
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Transform
from ackermann_msgs.msg import AckermannDriveStamped
from tf2_ros import TransformBroadcaster

import gym
import numpy as np
from transforms3d import euler


class GymBridge(Node):
    def __init__(self):
        super().__init__('gym_bridge')

        self.declare_parameter('ego_namespace')
        self.declare_parameter('ego_odom_topic')
        self.declare_parameter('ego_opp_odom_topic')
        self.declare_parameter('ego_scan_topic')
        self.declare_parameter('ego_drive_topic')
        self.declare_parameter('opp_namespace')
        self.declare_parameter('opp_odom_topic')
        self.declare_parameter('opp_ego_odom_topic')
        self.declare_parameter('opp_scan_topic')
        self.declare_parameter('opp_drive_topic')
        self.declare_parameter('scan_distance_to_base_link')
        self.declare_parameter('scan_fov')
        self.declare_parameter('scan_beams')
        self.declare_parameter('map_path')
        self.declare_parameter('map_img_ext')
        self.declare_parameter('num_agent')
        self.declare_parameter('sx')
        self.declare_parameter('sy')
        self.declare_parameter('stheta')
        self.declare_parameter('sx1')
        self.declare_parameter('sy1')
        self.declare_parameter('stheta1')
        self.declare_parameter('kb_teleop')

        # Parámetros para el 3.er y 4.º vehículo (con valores por defecto seguros)
        self.declare_parameter('opp2_namespace', 'opp2_racecar')
        self.declare_parameter('opp2_scan_topic', '/opp2_scan')
        self.declare_parameter('opp2_odom_topic', 'odom')
        self.declare_parameter('opp2_drive_topic', '/opp2_drive')
        self.declare_parameter('sx2', -3.0)
        self.declare_parameter('sy2', -2.0)
        self.declare_parameter('stheta2', 0.0)

        self.declare_parameter('opp3_namespace', 'opp3_racecar')
        self.declare_parameter('opp3_scan_topic', '/opp3_scan')
        self.declare_parameter('opp3_odom_topic', 'odom')
        self.declare_parameter('opp3_drive_topic', '/opp3_drive')
        self.declare_parameter('sx3', -6.0)
        self.declare_parameter('sy3', -4.0)
        self.declare_parameter('stheta3', 0.0)

        # Validar num_agents (1, 2 o 4)
        num_agents = self.get_parameter('num_agent').value
        if type(num_agents) != int:
            raise ValueError('num_agents should be an int.')
        if num_agents not in (1, 2, 4):
            raise ValueError('num_agents should be 1, 2, or 4.')

        self.num_agents = num_agents
        self.has_opp = num_agents >= 2
        self.has_extra_opps = num_agents == 4

        # Backend del entorno F1Tenth
        self.env = gym.make(
            'f110_gym:f110-v0',
            map=self.get_parameter('map_path').value,
            map_ext=self.get_parameter('map_img_ext').value,
            num_agents=num_agents,
            lidar_dist=self.get_parameter('scan_distance_to_base_link').value
        )

        # Estado de EGO (índice 0)
        sx = float(self.get_parameter('sx').value)
        sy = float(self.get_parameter('sy').value)
        stheta = float(self.get_parameter('stheta').value)
        self.ego_pose = [sx, sy, stheta]
        self.ego_speed = [0.0, 0.0, 0.0]
        self.ego_requested_speed = 0.0
        self.ego_steer = 0.0
        self.ego_drive_published = False

        ego_scan_topic = self.get_parameter('ego_scan_topic').value
        ego_drive_topic = self.get_parameter('ego_drive_topic').value
        scan_fov = float(self.get_parameter('scan_fov').value)
        scan_beams = int(self.get_parameter('scan_beams').value)
        self.angle_min = -scan_fov / 2.0
        self.angle_max = scan_fov / 2.0
        self.angle_inc = scan_fov / scan_beams
        self.ego_namespace = self.get_parameter('ego_namespace').value
        ego_odom_topic = self.ego_namespace + '/' + self.get_parameter('ego_odom_topic').value
        self.scan_distance_to_base_link = float(self.get_parameter('scan_distance_to_base_link').value)

        # Inicializar poses y resetear entorno según número de agentes
        initial_poses = [[sx, sy, stheta]]

        if self.has_opp:
            self.opp_namespace = self.get_parameter('opp_namespace').value
            sx1 = float(self.get_parameter('sx1').value)
            sy1 = float(self.get_parameter('sy1').value)
            stheta1 = float(self.get_parameter('stheta1').value)
            self.opp_pose = [sx1, sy1, stheta1]
            self.opp_speed = [0.0, 0.0, 0.0]
            self.opp_requested_speed = 0.0
            self.opp_steer = 0.0
            self.opp_drive_published = False
            initial_poses.append([sx1, sy1, stheta1])

            opp_scan_topic = self.get_parameter('opp_scan_topic').value
            opp_odom_topic = self.opp_namespace + '/' + self.get_parameter('opp_odom_topic').value
            opp_drive_topic = self.get_parameter('opp_drive_topic').value
            ego_opp_odom_topic = self.ego_namespace + '/' + self.get_parameter('ego_opp_odom_topic').value
            opp_ego_odom_topic = self.opp_namespace + '/' + self.get_parameter('opp_ego_odom_topic').value

        if self.has_extra_opps:
            self.opp2_namespace = self.get_parameter('opp2_namespace').value
            sx2 = float(self.get_parameter('sx2').value)
            sy2 = float(self.get_parameter('sy2').value)
            stheta2 = float(self.get_parameter('stheta2').value)
            self.opp2_pose = [sx2, sy2, stheta2]
            self.opp2_speed = [0.0, 0.0, 0.0]
            self.opp2_requested_speed = 0.0
            self.opp2_steer = 0.0
            self.opp2_drive_published = False

            self.opp3_namespace = self.get_parameter('opp3_namespace').value
            sx3 = float(self.get_parameter('sx3').value)
            sy3 = float(self.get_parameter('sy3').value)
            stheta3 = float(self.get_parameter('stheta3').value)
            self.opp3_pose = [sx3, sy3, stheta3]
            self.opp3_speed = [0.0, 0.0, 0.0]
            self.opp3_requested_speed = 0.0
            self.opp3_steer = 0.0
            self.opp3_drive_published = False

            initial_poses.append([sx2, sy2, stheta2])
            initial_poses.append([sx3, sy3, stheta3])

            opp2_scan_topic = self.get_parameter('opp2_scan_topic').value
            opp2_odom_topic = self.opp2_namespace + '/' + self.get_parameter('opp2_odom_topic').value
            opp2_drive_topic = self.get_parameter('opp2_drive_topic').value

            opp3_scan_topic = self.get_parameter('opp3_scan_topic').value
            opp3_odom_topic = self.opp3_namespace + '/' + self.get_parameter('opp3_odom_topic').value
            opp3_drive_topic = self.get_parameter('opp3_drive_topic').value

        self.obs, _, self.done, _ = self.env.reset(np.array(initial_poses, dtype=float))
        self.ego_scan = list(self.obs['scans'][0])
        if self.has_opp:
            self.opp_scan = list(self.obs['scans'][1])
        if self.has_extra_opps:
            self.opp2_scan = list(self.obs['scans'][2])
            self.opp3_scan = list(self.obs['scans'][3])

        # Timers de simulación y publicación
        self.drive_timer = self.create_timer(0.01, self.drive_timer_callback)
        self.timer = self.create_timer(0.004, self.timer_callback)

        # Transform broadcaster
        self.br = TransformBroadcaster(self)

        # Publicadores EGO
        self.ego_scan_pub = self.create_publisher(LaserScan, ego_scan_topic, 10)
        self.ego_odom_pub = self.create_publisher(Odometry, ego_odom_topic, 10)

        # Publicadores OPP1
        if self.has_opp:
            self.opp_scan_pub = self.create_publisher(LaserScan, opp_scan_topic, 10)
            self.ego_opp_odom_pub = self.create_publisher(Odometry, ego_opp_odom_topic, 10)
            self.opp_odom_pub = self.create_publisher(Odometry, opp_odom_topic, 10)
            self.opp_ego_odom_pub = self.create_publisher(Odometry, opp_ego_odom_topic, 10)

        # Publicadores OPP2 y OPP3
        if self.has_extra_opps:
            self.opp2_scan_pub = self.create_publisher(LaserScan, opp2_scan_topic, 10)
            self.opp2_odom_pub = self.create_publisher(Odometry, opp2_odom_topic, 10)

            self.opp3_scan_pub = self.create_publisher(LaserScan, opp3_scan_topic, 10)
            self.opp3_odom_pub = self.create_publisher(Odometry, opp3_odom_topic, 10)

        # Suscriptores EGO
        self.ego_drive_sub = self.create_subscription(
            AckermannDriveStamped,
            ego_drive_topic,
            self.drive_callback,
            10)
        self.ego_reset_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.ego_reset_callback,
            10)

        # Suscriptores OPP1
        if self.has_opp:
            self.opp_drive_sub = self.create_subscription(
                AckermannDriveStamped,
                opp_drive_topic,
                self.opp_drive_callback,
                10)
            self.opp_reset_sub = self.create_subscription(
                PoseStamped,
                '/goal_pose',
                self.opp_reset_callback,
                10)

        # Suscriptores OPP2 y OPP3
        if self.has_extra_opps:
            self.opp2_drive_sub = self.create_subscription(
                AckermannDriveStamped,
                opp2_drive_topic,
                self.opp2_drive_callback,
                10)
            self.opp3_drive_sub = self.create_subscription(
                AckermannDriveStamped,
                opp3_drive_topic,
                self.opp3_drive_callback,
                10)

        if self.get_parameter('kb_teleop').value:
            self.teleop_sub = self.create_subscription(
                Twist,
                '/cmd_vel',
                self.teleop_callback,
                10)

    def drive_callback(self, drive_msg):
        self.ego_requested_speed = float(drive_msg.drive.speed)
        self.ego_steer = float(drive_msg.drive.steering_angle)
        self.ego_drive_published = True

    def opp_drive_callback(self, drive_msg):
        self.opp_requested_speed = float(drive_msg.drive.speed)
        self.opp_steer = float(drive_msg.drive.steering_angle)
        self.opp_drive_published = True

    def opp2_drive_callback(self, drive_msg):
        self.opp2_requested_speed = float(drive_msg.drive.speed)
        self.opp2_steer = float(drive_msg.drive.steering_angle)
        self.opp2_drive_published = True

    def opp3_drive_callback(self, drive_msg):
        self.opp3_requested_speed = float(drive_msg.drive.speed)
        self.opp3_steer = float(drive_msg.drive.steering_angle)
        self.opp3_drive_published = True

    def ego_reset_callback(self, pose_msg):
        rx = pose_msg.pose.pose.position.x
        ry = pose_msg.pose.pose.position.y
        rqx = pose_msg.pose.pose.orientation.x
        rqy = pose_msg.pose.pose.orientation.y
        rqz = pose_msg.pose.pose.orientation.z
        rqw = pose_msg.pose.pose.orientation.w
        _, _, rtheta = euler.quat2euler([rqw, rqx, rqy, rqz], axes='sxyz')

        poses = [[rx, ry, rtheta]]
        if self.has_opp:
            poses.append([self.obs['poses_x'][1], self.obs['poses_y'][1], self.obs['poses_theta'][1]])
        if self.has_extra_opps:
            poses.append([self.obs['poses_x'][2], self.obs['poses_y'][2], self.obs['poses_theta'][2]])
            poses.append([self.obs['poses_x'][3], self.obs['poses_y'][3], self.obs['poses_theta'][3]])

        self.obs, _, self.done, _ = self.env.reset(np.array(poses, dtype=float))
        self._update_sim_state()

    def opp_reset_callback(self, pose_msg):
        if self.has_opp:
            rx = pose_msg.pose.position.x
            ry = pose_msg.pose.position.y
            rqx = pose_msg.pose.orientation.x
            rqy = pose_msg.pose.orientation.y
            rqz = pose_msg.pose.orientation.z
            rqw = pose_msg.pose.orientation.w
            _, _, rtheta = euler.quat2euler([rqw, rqx, rqy, rqz], axes='sxyz')

            poses = [list(self.ego_pose), [rx, ry, rtheta]]
            if self.has_extra_opps:
                poses.append([self.obs['poses_x'][2], self.obs['poses_y'][2], self.obs['poses_theta'][2]])
                poses.append([self.obs['poses_x'][3], self.obs['poses_y'][3], self.obs['poses_theta'][3]])

            self.obs, _, self.done, _ = self.env.reset(np.array(poses, dtype=float))
            self._update_sim_state()

    def teleop_callback(self, twist_msg):
        if not self.ego_drive_published:
            self.ego_drive_published = True

        self.ego_requested_speed = float(twist_msg.linear.x)

        if twist_msg.angular.z > 0.0:
            self.ego_steer = 0.3
        elif twist_msg.angular.z < 0.0:
            self.ego_steer = -0.3
        else:
            self.ego_steer = 0.0

    def drive_timer_callback(self):
        if self.num_agents == 1 and self.ego_drive_published:
            actions = np.array([[self.ego_steer, self.ego_requested_speed]], dtype=float)
            self.obs, _, self.done, _ = self.env.step(actions)
        elif self.num_agents == 2 and self.ego_drive_published and self.opp_drive_published:
            actions = np.array([
                [self.ego_steer, self.ego_requested_speed],
                [self.opp_steer, self.opp_requested_speed],
            ], dtype=float)
            self.obs, _, self.done, _ = self.env.step(actions)
        elif (
            self.num_agents == 4
            and self.ego_drive_published
            and self.opp_drive_published
            and self.opp2_drive_published
            and self.opp3_drive_published
        ):
            actions = np.array([
                [self.ego_steer, self.ego_requested_speed],
                [self.opp_steer, self.opp_requested_speed],
                [self.opp2_steer, self.opp2_requested_speed],
                [self.opp3_steer, self.opp3_requested_speed],
            ], dtype=float)
            self.obs, _, self.done, _ = self.env.step(actions)

        self._update_sim_state()

    def timer_callback(self):
        ts = self.get_clock().now().to_msg()

        # Publicar scans
        scan = LaserScan()
        scan.header.stamp = ts
        scan.header.frame_id = self.ego_namespace + '/laser'
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_inc
        scan.range_min = 0.0
        scan.range_max = 30.0
        scan.ranges = self.ego_scan
        self.ego_scan_pub.publish(scan)

        if self.has_opp:
            opp_scan = LaserScan()
            opp_scan.header.stamp = ts
            opp_scan.header.frame_id = self.opp_namespace + '/laser'
            opp_scan.angle_min = self.angle_min
            opp_scan.angle_max = self.angle_max
            opp_scan.angle_increment = self.angle_inc
            opp_scan.range_min = 0.0
            opp_scan.range_max = 30.0
            opp_scan.ranges = self.opp_scan
            self.opp_scan_pub.publish(opp_scan)

        if self.has_extra_opps:
            opp2_scan = LaserScan()
            opp2_scan.header.stamp = ts
            opp2_scan.header.frame_id = self.opp2_namespace + '/laser'
            opp2_scan.angle_min = self.angle_min
            opp2_scan.angle_max = self.angle_max
            opp2_scan.angle_increment = self.angle_inc
            opp2_scan.range_min = 0.0
            opp2_scan.range_max = 30.0
            opp2_scan.ranges = self.opp2_scan
            self.opp2_scan_pub.publish(opp2_scan)

            opp3_scan = LaserScan()
            opp3_scan.header.stamp = ts
            opp3_scan.header.frame_id = self.opp3_namespace + '/laser'
            opp3_scan.angle_min = self.angle_min
            opp3_scan.angle_max = self.angle_max
            opp3_scan.angle_increment = self.angle_inc
            opp3_scan.range_min = 0.0
            opp3_scan.range_max = 30.0
            opp3_scan.ranges = self.opp3_scan
            self.opp3_scan_pub.publish(opp3_scan)

        # Publicar odometría y transformadas
        self._publish_odom(ts)
        self._publish_transforms(ts)
        self._publish_laser_transforms(ts)
        self._publish_wheel_transforms(ts)

    def _update_sim_state(self):
        self.ego_scan = list(self.obs['scans'][0])
        self.ego_pose[0] = float(self.obs['poses_x'][0])
        self.ego_pose[1] = float(self.obs['poses_y'][0])
        self.ego_pose[2] = float(self.obs['poses_theta'][0])
        self.ego_speed[0] = float(self.obs['linear_vels_x'][0])
        self.ego_speed[1] = float(self.obs['linear_vels_y'][0])
        self.ego_speed[2] = float(self.obs['ang_vels_z'][0])

        if self.has_opp:
            self.opp_scan = list(self.obs['scans'][1])
            self.opp_pose[0] = float(self.obs['poses_x'][1])
            self.opp_pose[1] = float(self.obs['poses_y'][1])
            self.opp_pose[2] = float(self.obs['poses_theta'][1])
            self.opp_speed[0] = float(self.obs['linear_vels_x'][1])
            self.opp_speed[1] = float(self.obs['linear_vels_y'][1])
            self.opp_speed[2] = float(self.obs['ang_vels_z'][1])

        if self.has_extra_opps:
            self.opp2_scan = list(self.obs['scans'][2])
            self.opp2_pose[0] = float(self.obs['poses_x'][2])
            self.opp2_pose[1] = float(self.obs['poses_y'][2])
            self.opp2_pose[2] = float(self.obs['poses_theta'][2])
            self.opp2_speed[0] = float(self.obs['linear_vels_x'][2])
            self.opp2_speed[1] = float(self.obs['linear_vels_y'][2])
            self.opp2_speed[2] = float(self.obs['ang_vels_z'][2])

            self.opp3_scan = list(self.obs['scans'][3])
            self.opp3_pose[0] = float(self.obs['poses_x'][3])
            self.opp3_pose[1] = float(self.obs['poses_y'][3])
            self.opp3_pose[2] = float(self.obs['poses_theta'][3])
            self.opp3_speed[0] = float(self.obs['linear_vels_x'][3])
            self.opp3_speed[1] = float(self.obs['linear_vels_y'][3])
            self.opp3_speed[2] = float(self.obs['ang_vels_z'][3])

    def _make_odom_msg(self, ts, frame_id, child_frame_id, pose, speed):
        odom = Odometry()
        odom.header.stamp = ts
        odom.header.frame_id = frame_id
        odom.child_frame_id = child_frame_id
        odom.pose.pose.position.x = pose[0]
        odom.pose.pose.position.y = pose[1]
        quat = euler.euler2quat(0.0, 0.0, pose[2], axes='sxyz')
        odom.pose.pose.orientation.x = quat[1]
        odom.pose.pose.orientation.y = quat[2]
        odom.pose.pose.orientation.z = quat[3]
        odom.pose.pose.orientation.w = quat[0]
        odom.twist.twist.linear.x = speed[0]
        odom.twist.twist.linear.y = speed[1]
        odom.twist.twist.angular.z = speed[2]
        return odom

    def _publish_odom(self, ts):
        ego_odom = self._make_odom_msg(
            ts, 'map', self.ego_namespace + '/base_link', self.ego_pose, self.ego_speed)
        self.ego_odom_pub.publish(ego_odom)

        if self.has_opp:
            opp_odom = self._make_odom_msg(
                ts, 'map', self.opp_namespace + '/base_link', self.opp_pose, self.opp_speed)
            self.opp_odom_pub.publish(opp_odom)
            self.opp_ego_odom_pub.publish(ego_odom)
            self.ego_opp_odom_pub.publish(opp_odom)

        if self.has_extra_opps:
            opp2_odom = self._make_odom_msg(
                ts, 'map', self.opp2_namespace + '/base_link', self.opp2_pose, self.opp2_speed)
            self.opp2_odom_pub.publish(opp2_odom)

            opp3_odom = self._make_odom_msg(
                ts, 'map', self.opp3_namespace + '/base_link', self.opp3_pose, self.opp3_speed)
            self.opp3_odom_pub.publish(opp3_odom)

    def _send_base_transform(self, ts, namespace, pose):
        t = Transform()
        t.translation.x = pose[0]
        t.translation.y = pose[1]
        t.translation.z = 0.0
        quat = euler.euler2quat(0.0, 0.0, pose[2], axes='sxyz')
        t.rotation.x = quat[1]
        t.rotation.y = quat[2]
        t.rotation.z = quat[3]
        t.rotation.w = quat[0]

        transform_stamped = TransformStamped()
        transform_stamped.transform = t
        transform_stamped.header.stamp = ts
        transform_stamped.header.frame_id = 'map'
        transform_stamped.child_frame_id = namespace + '/base_link'
        self.br.sendTransform(transform_stamped)

    def _publish_transforms(self, ts):
        self._send_base_transform(ts, self.ego_namespace, self.ego_pose)

        if self.has_opp:
            self._send_base_transform(ts, self.opp_namespace, self.opp_pose)

        if self.has_extra_opps:
            self._send_base_transform(ts, self.opp2_namespace, self.opp2_pose)
            self._send_base_transform(ts, self.opp3_namespace, self.opp3_pose)

    def _send_wheel_transforms(self, ts, namespace, steer):
        wheel_ts = TransformStamped()
        wheel_quat = euler.euler2quat(0.0, 0.0, steer, axes='sxyz')
        wheel_ts.transform.rotation.x = wheel_quat[1]
        wheel_ts.transform.rotation.y = wheel_quat[2]
        wheel_ts.transform.rotation.z = wheel_quat[3]
        wheel_ts.transform.rotation.w = wheel_quat[0]
        wheel_ts.header.stamp = ts

        wheel_ts.header.frame_id = namespace + '/front_left_hinge'
        wheel_ts.child_frame_id = namespace + '/front_left_wheel'
        self.br.sendTransform(wheel_ts)

        wheel_ts.header.frame_id = namespace + '/front_right_hinge'
        wheel_ts.child_frame_id = namespace + '/front_right_wheel'
        self.br.sendTransform(wheel_ts)

    def _publish_wheel_transforms(self, ts):
        self._send_wheel_transforms(ts, self.ego_namespace, self.ego_steer)

        if self.has_opp:
            self._send_wheel_transforms(ts, self.opp_namespace, self.opp_steer)

        if self.has_extra_opps:
            self._send_wheel_transforms(ts, self.opp2_namespace, self.opp2_steer)
            self._send_wheel_transforms(ts, self.opp3_namespace, self.opp3_steer)

    def _send_laser_transform(self, ts, namespace):
        scan_ts = TransformStamped()
        scan_ts.transform.translation.x = self.scan_distance_to_base_link
        scan_ts.transform.rotation.w = 1.0
        scan_ts.header.stamp = ts
        scan_ts.header.frame_id = namespace + '/base_link'
        scan_ts.child_frame_id = namespace + '/laser'
        self.br.sendTransform(scan_ts)

    def _publish_laser_transforms(self, ts):
        self._send_laser_transform(ts, self.ego_namespace)

        if self.has_opp:
            self._send_laser_transform(ts, self.opp_namespace)

        if self.has_extra_opps:
            self._send_laser_transform(ts, self.opp2_namespace)
            self._send_laser_transform(ts, self.opp3_namespace)


def main(args=None):
    rclpy.init(args=args)
    gym_bridge = GymBridge()
    rclpy.spin(gym_bridge)


if __name__ == '__main__':
    main()
