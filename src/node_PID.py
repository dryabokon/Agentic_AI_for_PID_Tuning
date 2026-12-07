import sys
import os
import pandas as pd
import datetime
import requests
import json
import numpy
import time
import math


import rclpy
from mavros_msgs.msg import PositionTarget
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Quaternion, TwistStamped, Point, Vector3,Pose
from std_msgs.msg import Header, Float32MultiArray,String
sys.path.append('../tools')
# ----------------------------------------------------------------------------------------------------------------------
import utils_PID_01_interpolation
import tools_heartbeat
from configs import config_air as mission_config
# ----------------------------------------------------------------------------------------------------------------------
os.environ["RCUTILS_CONSOLE_OUTPUT_FORMAT"] = "[{severity}] {message}"
# ----------------------------------------------------------------------------------------------------------------------
class CommandNode(Node):
    def __init__(self,config,folder_out,PID,USE_PX4,USE_GPS):
        super().__init__('node_PID')
        self.folder_out = folder_out
        self.USE_PX4 = USE_PX4
        self.config = config
        self.dct_state = None

        self.PID = PID
        self.HB = tools_heartbeat.tools_HB()
        self.last_time_flask_callback = time.time()
        self.last_time_control_callback = time.time()

        self.flask_connection = 'http://127.0.0.1:5000'

        qos_profile = QoSProfile(depth=10)
        qos_profile.reliability = ReliabilityPolicy.BEST_EFFORT

        self.publisher_position    = self.create_publisher(PoseStamped   , '/mavros/setpoint_position/local', 10)
        self.publisher_velocity    = self.create_publisher(TwistStamped  , '/mavros/setpoint_velocity/cmd_vel', 10)
        self.publisher_target      = self.create_publisher(PositionTarget, '/mavros/setpoint_raw/local', 10)

        self.publisher_mission_pos = self.create_publisher(PoseStamped   , '/mavros/my_mission_local', 10)
        self.publisher_mission     = self.create_publisher(String        , '/mavros/my_mission_state', 10)


        self.subscription_flask_command = self.create_subscription(Float32MultiArray, 'drone_command',self.callback_flask, qos_profile)

        self.USE_GPS = USE_GPS

        if USE_GPS:
            self.subscription_position = self.create_subscription(PoseStamped, '/mavros/local_position/pose',self.callback_position_fact, qos_profile)
            self.subscription_velocity = self.create_subscription(TwistStamped,'/mavros/local_position/velocity_local',self.callback_velocity_fact, qos_profile)
        else:
            self.subscription_position = self.create_subscription(PoseStamped, '/mavros/local_position/my_pose',self.callback_position_fact, qos_profile)
            self.subscription_velocity = self.create_subscription(TwistStamped,'/mavros/local_position/my_velocity_local',self.callback_velocity_fact, qos_profile)

        self.dct_command_id = {'set_position': 1, 'set_velocity': 2, 'set_orbit_0': 3, 'set_orbit_8': 4,'set_empty_queue': 5, 'set_config': 6, 'set_velocity_by_optical_error': 7}

        self.pose_fact = None
        self.velocity_fact_linear = None
        self.velocity_fact_angular = None

        self.velocity_plan_tws = None

        self.acc_max_xy = 1.2
        self.acc_max_z = 0.8
        self.jerk_max_xy = 4.0
        self.jerk_max_z = 2.5


        self.acc_cmd = numpy.zeros(3)

        self.ramp_alpha = 0.97
        self.velocity_ramped = numpy.array([0.0, 0.0, 0.0])
        self.queue_positions = []

        self.mission_name = None
        self.orbit_velocity = None
        self.orbit_period = None

        self.df_log = None
        self.frame_id = 0
        self.current_lap_id = 0

        self.cnt_idle = 0
        self.timer_freq = 20.0
        self.timer        = self.create_timer(1 / self.timer_freq, self.timer_callback)
        self.timer_lap_id = self.create_timer(2.0, self.callback_sync_lap_id)
        self.get_logger().info('name : %s'%self.PID.name)
        self.get_logger().info('v_max : %.1f m/s'%self.PID.meters_per_sec_max)
        self.get_logger().info('v_rpm_max : %.1f' % 0)
        self.get_logger().info('tol  : %.1f m'%self.PID.tol_reach_dist_meters)
        self.remove_log()
        self.logging_successful = False

        return

    # ----------------------------------------------------------------------------------------------------------------------
    def callback_flask(self, msg):

        if time.time() - self.last_time_flask_callback > 0.25:
            self.last_time_flask_callback = time.time()
            self.dct_state = self.get_state()

        if self.dct_state is None:
            return

        if self.USE_PX4:
            if self.dct_state['mode'] != 'OFFBOARD':
                self.set_mode("OFFBOARD")
        else:
            if self.USE_GPS:
                if self.dct_state['mode']!= 'GUIDED':self.set_mode("GUIDED")
            else:
                if self.dct_state['mode'] != 'GUIDED_NOGPS':self.set_mode("GUIDED_NOGPS")

        if   int(msg.data[0]) == int(self.dct_command_id['set_velocity']):  self.set_velocity_plan(msg.data[1:])
        elif int(msg.data[0]) == int(self.dct_command_id['set_velocity_by_optical_error']):  self.set_velocity_by_optical_error(msg.data[1:])
        elif int(msg.data[0]) == int(self.dct_command_id['set_position']):  self.push_position_plan(msg.data[1:])
        elif int(msg.data[0]) == int(self.dct_command_id['set_orbit_0']):   self.set_orbit(msg.data[1:],0)
        elif int(msg.data[0]) == int(self.dct_command_id['set_orbit_8']):   self.set_orbit(msg.data[1:],8)
        elif int(msg.data[0]) == int(self.dct_command_id['set_empty_queue']):self.queue_positions = []
        elif int(msg.data[0]) == int(self.dct_command_id['set_config']):
            self.config.v_max = float(msg.data[1])
            self.config.v_rpm_max = float(msg.data[2])
            self.PID.update_config(self.config)


        return
    # ----------------------------------------------------------------------------------------------------------------------
    def callback_position_fact(self, msg):
        temp_pose = msg.pose
        self.pose_fact  = self.construct_PoseStamped([temp_pose.position.x, temp_pose.position.y, temp_pose.position.z], [temp_pose.orientation.x, temp_pose.orientation.y, temp_pose.orientation.z, temp_pose.orientation.w])
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def callback_velocity_fact(self, msg):
        self.velocity_fact_linear = msg.twist.linear
        self.velocity_fact_angular = msg.twist.angular
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def callback_sync_lap_id(self):
        try:
            res = requests.get(f'{self.flask_connection}/lap_id', timeout=0.5)
            if res.status_code == 200:
                self.current_lap_id = res.json().get('lap_id', 0)
        except Exception:
            pass
    # ----------------------------------------------------------------------------------------------------------------------
    def set_velocity_plan(self, data):
        self.queue_positions = []
        self.mission_name = None
        self.velocity_plan_tws = self.construct_TwistStamped(data[:3], data[3:])
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def push_position_plan(self, data):
        self.queue_positions.append(self.construct_PoseStamped(data[:3],data[3:]))
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def set_orbit(self, data, mode):
        self.mission_name = mode
        self.orbit_velocity = data[0]
        self.orbit_period = data[1]
        self.orbit_time = 0
        return
# ----------------------------------------------------------------------------------------------------------------------
    def get_next_velocity_orbit_0(self):
        if self.orbit_velocity is None or self.orbit_period is None: return None
        velocity = TwistStamped()

        q = (self.pose_fact.pose.orientation.x, self.pose_fact.pose.orientation.y, self.pose_fact.pose.orientation.z, self.pose_fact.pose.orientation.w)
        yaw = self.quaternion_to_euler(q)[-1]

        velocity.twist.linear.x = self.orbit_velocity * math.cos(yaw - numpy.pi / 2)
        velocity.twist.linear.y = self.orbit_velocity * math.sin(yaw - numpy.pi / 2)
        velocity.twist.linear.z = 0.0
        velocity.twist.angular.x = 0.0
        velocity.twist.angular.y = 0.0
        velocity.twist.angular.z = 2*math.pi/self.orbit_period
        return velocity
# ----------------------------------------------------------------------------------------------------------------------
    def get_next_velocity_orbit_8(self):
        if self.orbit_velocity is None or self.orbit_period is None: return None
        velocity = TwistStamped()
        velocity.twist.linear.z = 0.0
        velocity.twist.angular.x = 0.0
        velocity.twist.angular.y = 0.0

        q = (self.pose_fact.pose.orientation.x, self.pose_fact.pose.orientation.y, self.pose_fact.pose.orientation.z,self.pose_fact.pose.orientation.w)
        yaw = self.quaternion_to_euler(q)[-1]

        self.orbit_time += 1 / self.timer_freq
        if self.orbit_time > self.orbit_period:
            self.orbit_time = 0

        if self.orbit_time <= self.orbit_period/2:
            phase = 2 * math.pi * (self.orbit_time / (self.orbit_period / 2))
            velocity.twist.linear.x = self.orbit_velocity * math.cos(phase + yaw - numpy.pi / 2)
            velocity.twist.linear.y = self.orbit_velocity * math.sin(phase + yaw - numpy.pi / 2)
            velocity.twist.angular.z = 2 * math.pi / self.orbit_period
        else:
            phase = 2 * math.pi * ((self.orbit_time - self.orbit_period / 2) / (self.orbit_period / 2))
            velocity.twist.linear.x = self.orbit_velocity * math.cos(-phase + yaw - numpy.pi / 2)
            velocity.twist.linear.y = self.orbit_velocity * math.sin(-phase + yaw - numpy.pi / 2)
            velocity.twist.angular.z = -2 * math.pi / self.orbit_period

        return velocity
# ----------------------------------------------------------------------------------------------------------------------
    def quaternion_to_euler(self, q):
        x, y, z, w = q
        t0 = +2.0 * (w * x + y * z)
        t1 = +1.0 - 2.0 * (x * x + y * y)
        t2 = +2.0 * (w * y - z * x)
        t2 = +1.0 if t2 > +1.0 else t2
        t2 = -1.0 if t2 < -1.0 else t2
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(t3, t4)
        pitch = math.asin(t2)
        roll = math.atan2(t0, t1)
        return [roll, pitch, yaw]
# ---------------------------------------------------------------------------------------------------------------------
    def euler_to_quaternion(self, roll, pitch,yaw):
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        w = cy * cp * cr + sy * sp * sr
        x = cy * cp * sr - sy * sp * cr
        y = sy * cp * sr + cy * sp * cr
        z = sy * cp * cr - cy * sp * sr
        return [x, y, z, w]
# ----------------------------------------------------------------------------------------------------------------------
    def get_log_velocity_linear(self,v_plan,v_fact,yaw_inc):

        if isinstance(v_plan,TwistStamped):
            value_plan = (v_plan.twist.linear.x, v_plan.twist.linear.y, v_plan.twist.linear.z)
        elif isinstance(v_plan,numpy.ndarray):
            value_plan = v_plan
        else:
            value_plan = (0,0,0)

        if v_fact is None:
            value_fact = (0.0, 0.0, 0.0)
        else:
            value_fact = (v_fact.x, v_fact.y, v_fact.z)

        value_plan = numpy.linalg.norm(numpy.array(value_plan))
        value_fact = numpy.linalg.norm(numpy.array(value_fact))

        #res = ' V plan: %.1f | V fact: %.1f' % (value_plan,value_fact)
        res = ' V plan: %.4f | yaw inc %.4f' % (value_plan,yaw_inc)
        return res
    # ----------------------------------------------------------------------------------------------------------------------
    def get_log_velocity_angular(self,angular_plan,angular_fact):
        res = ' RpM plan: %.1f | fact: %.1f' % (angular_plan*30/numpy.pi, angular_fact*30/numpy.pi)
        #res = 'Rad/s: %.1f %.1f %.1f' % (angular_plan, angular_fact,angular_plan/(angular_fact+1e-6))
        return res
    # ----------------------------------------------------------------------------------------------------------------------
    def get_log_position(self,x):return   ' X: (%.1f, %.1f, %.1f) (%.2f, %.2f, %.2f, %.2f)' % (x.pose.position.x, x.pose.position.y, x.pose.position.z, x.pose.orientation.x, x.pose.orientation.y, x.pose.orientation.z, x.pose.orientation.w)
    def get_log_attitude(self,x):return   ' A: (%.2f, %.2f, %.2f, %.2f)' % (x.pose.orientation.x, x.pose.orientation.y,x.pose.orientation.z, x.pose.orientation.w)
    def get_log_trajectory(self,x):return ' T: (%.1f, %.1f, %.1f, %.1f)' % (x.position.x, x.position.y, x.position.z, x.yaw)
    def get_log_delta(self,xyz_fact,xyz_plan):return ' D: %.1f - (%.1f, %.1f, %.1f) - (%.1f, %.1f, %.1f) ' % (numpy.linalg.norm(xyz_fact - xyz_plan), xyz_fact[0], xyz_fact[1], xyz_fact[2], xyz_plan[0], xyz_plan[1], xyz_plan[2])
# ----------------------------------------------------------------------------------------------------------------------
    def get_mission_name_str(self):
        if self.mission_name == 0:return ' 0'
        if self.mission_name == 8:return ' 8'
        return ''
# ----------------------------------------------------------------------------------------------------------------------
    def get_yaw_facing_target_euler(self,target_xyz, current_xyz):
        dx = target_xyz[0] - current_xyz[0]
        dy = target_xyz[1] - current_xyz[1]
        return math.atan2(dy, dx)
    # ----------------------------------------------------------------------------------------------------------------------
    def construct_TwistStamped(self,vxyz,axyz):
        twist_msg = TwistStamped()
        twist_msg.twist.linear = Vector3(x=vxyz[0], y=vxyz[1], z=vxyz[2])
        twist_msg.twist.angular.x = axyz[0]
        twist_msg.twist.angular.y = axyz[1]
        twist_msg.twist.angular.z = axyz[2]
        return twist_msg
# ----------------------------------------------------------------------------------------------------------------------
    def construct_PoseStamped(self,xyz,attitude):
        pose_msg = PoseStamped()
        pose_msg.pose.position = Point(x=xyz[0], y=xyz[1], z=xyz[2])
        pose_msg.pose.orientation = Quaternion(x=attitude[0], y=attitude[1], z=attitude[2], w=attitude[3])
        return pose_msg
# ----------------------------------------------------------------------------------------------------------------------
    def construct_PositionTarget(self, vxyz, yaw):
        target = PositionTarget()
        target.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        target.type_mask = (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ | PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ)

        target.velocity.x = vxyz[0]
        target.velocity.y = vxyz[1]
        target.velocity.z = vxyz[2]
        target.yaw = yaw

        return target
    # ----------------------------------------------------------------------------------------------------------------------
    def set_mode(self, mode):return requests.post(f'{self.flask_connection}/set_mode', json={"mode": mode})
    def get_state(self):return json.loads(requests.get(f'{self.flask_connection}/get_mavros_state').text.strip())
# ----------------------------------------------------------------------------------------------------------------------
    def construct_log(self,vxyz_plan,vxyz_plan_ramped,acc_cmd):
        if self.pose_fact is None:
            return

        xyz_fact = numpy.array((self.pose_fact.pose.position.x, self.pose_fact.pose.position.y, self.pose_fact.pose.position.z))
        qdr_fact = numpy.array((self.pose_fact.pose.orientation.x, self.pose_fact.pose.orientation.y,self.pose_fact.pose.orientation.z, self.pose_fact.pose.orientation.w))

        roll, pitch, yaw = self.quaternion_to_euler(qdr_fact)
        df_log_1 = pd.DataFrame({'frame_id':self.frame_id,'time': [time.time()],'x': [xyz_fact[0]],'y': [xyz_fact[1]],'z': [xyz_fact[2]],'yaw': [yaw],'pitch': [pitch],'roll': [roll]})
        df_log_1['time'] = df_log_1['time'].apply(lambda x: (datetime.datetime.fromtimestamp(x).strftime('%H:%M:%S.%f'))[:-4])
        df_log_1[['yaw','pitch','roll']]*=(180/numpy.pi)
        df_log_1['rel_alt'] = df_log_1['z']

        if self.velocity_fact_linear is None:
            df_log_2 = pd.DataFrame({'vx_fact': [0],'vy_fact': [0],'vz_fact': [0],'vyaw_fact': [0],'vpitch_fact': [0],'vroll_fact': [0],'vx_plan':[0],'vy_plan':[0],'vz_plan':[0],'vx_plan_ramped':[0],'vy_plan_ramped':[0],'vz_plan_ramped':[0]})
        else:
            df_log_2 = pd.DataFrame({'vx_fact': [self.velocity_fact_linear.x],'vy_fact': [self.velocity_fact_linear.y],'vz_fact': [self.velocity_fact_linear.z],
                                     'vyaw_fact': [self.velocity_fact_angular.x], 'vpitch_fact': [self.velocity_fact_angular.y], 'vroll_fact': [self.velocity_fact_angular.z],
                                     'vx_plan': [vxyz_plan[0]], 'vy_plan': [vxyz_plan[1]],'vz_plan': [vxyz_plan[2]],
                                     'vx_plan_ramped': [vxyz_plan_ramped[0]], 'vy_plan_ramped': [vxyz_plan_ramped[1]], 'vz_plan_ramped': [vxyz_plan_ramped[2]]})

        df_log_3 = pd.DataFrame({'acc_cmd_x': [acc_cmd[0]],'acc_cmd_y': [acc_cmd[1]],'acc_cmd_z': [acc_cmd[2]]})
        df_log_4 = pd.DataFrame({'acc_max_xy': [self.acc_max_xy],'acc_max_z': [self.acc_max_z],'jerk_max_xy': [self.jerk_max_xy],'jerk_max_z': [self.jerk_max_z]})


        if len(self.queue_positions)>0:
            xyz_plan = numpy.array((self.queue_positions[0].pose.position.x, self.queue_positions[0].pose.position.y, self.queue_positions[0].pose.position.z))
            qdr_plan = numpy.array((self.queue_positions[0].pose.orientation.x, self.queue_positions[0].pose.orientation.y,self.queue_positions[0].pose.orientation.z, self.queue_positions[0].pose.orientation.w))
        else:
            xyz_plan = numpy.array((0.0,0.0,0.0))
            qdr_plan = numpy.array((0,0,0,1.0))

        roll, pitch, yaw = self.quaternion_to_euler(qdr_plan)
        df_log_5 = pd.DataFrame({'x_trg': [xyz_plan[0]],'y_trg': [xyz_plan[1]],'z_trg': [xyz_plan[2]],'yaw_trg': [yaw],'pitch_trg': [pitch],'roll_trg': [roll]})
        df_log_5[['yaw_trg', 'pitch_trg', 'roll_trg']] *= (180 / numpy.pi)

        self.df_log = pd.concat([df_log_1,df_log_2,df_log_3,df_log_4,df_log_5],axis=1)
        self.df_log['lap_id'] = self.current_lap_id
        self.frame_id += 1
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def save_log(self):
        self.logging_successful = False
        if not os.path.isdir(self.folder_out):
            self.logging_successful = False
            return

        if self.df_log is None:
            return

        if os.path.isfile(self.folder_out + './df_PID_int.csv'):
            mode, header = 'a', False
        else:
            mode, header = 'w', True

        self.df_log.to_csv(self.folder_out + './df_PID_int.csv', mode=mode, header=header, index=False,float_format='%.2f')
        self.logging_successful = True
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def save_log2(self):
        self.logging_successful = False
        if not os.path.isdir(self.folder_out):
            print(self.folder_out,'not found')
            self.folder_out = self.folder_out[:-4]
            print('folder_out changed to', self.folder_out)

        if self.df_log is None:
            return

        if os.path.isfile(self.folder_out + './df_PID_int.csv'):
            mode, header = 'a', False
        else:
            mode, header = 'w', True

        self.df_log.to_csv(self.folder_out + './df_PID_int.csv', mode=mode, header=header, index=False,float_format='%.2f')
        self.logging_successful = True
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def remove_log(self):
        if os.path.isfile(self.folder_out + './df_PID_int.csv'):
            os.remove(self.folder_out + './df_PID_int.csv')
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def evaluate_velocity_plan(self):

        if self.pose_fact is None:
            self.get_logger().info('%03.2f | ' % self.HB.get_delta_time() + 'pose_fact empty!')
            return (0.0, 0.0, 0.0), 0.0, 'pose_fact empty!'

        if len(self.queue_positions) > 0:
            xyz_fact = numpy.array((self.pose_fact.pose.position.x, self.pose_fact.pose.position.y, self.pose_fact.pose.position.z))
            qdr_fact = numpy.array((self.pose_fact.pose.orientation.x, self.pose_fact.pose.orientation.y,self.pose_fact.pose.orientation.z, self.pose_fact.pose.orientation.w))
            xyz_plan = numpy.array((self.queue_positions[0].pose.position.x, self.queue_positions[0].pose.position.y,self.queue_positions[0].pose.position.z))
            qdr_plan = numpy.array((self.queue_positions[0].pose.orientation.x, self.queue_positions[0].pose.orientation.y,self.queue_positions[0].pose.orientation.z, self.queue_positions[0].pose.orientation.w))
            queue_positions_xyz = numpy.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in self.queue_positions])
            vxyz_plan, axyz_plan = self.PID.process_queue(xyz_fact, xyz_plan, qdr_fact, qdr_plan, self.queue_positions,queue_positions_xyz)
            yaw_plan = self.quaternion_to_euler(qdr_plan)[-1]
            msg_log = self.PID.message_log
        else:
            qdr_fact = numpy.array((self.pose_fact.pose.orientation.x, self.pose_fact.pose.orientation.y,self.pose_fact.pose.orientation.z, self.pose_fact.pose.orientation.w))
            yaw_fact = self.quaternion_to_euler(qdr_fact)[2]

            if self.velocity_plan_tws is None:
                vxyz_plan = numpy.array([0.0,0.0,0.0])
                yaw_inc = 0
            else:
                vxyz_plan = numpy.array([self.velocity_plan_tws.twist.linear.x, self.velocity_plan_tws.twist.linear.y, self.velocity_plan_tws.twist.linear.z])
                yaw_inc = 15 * self.velocity_plan_tws.twist.angular.z / self.timer_freq #!!!

            yaw_plan = yaw_fact + yaw_inc
            msg_log = self.get_log_velocity_linear(self.velocity_plan_tws, self.velocity_fact_linear,yaw_inc)

        return vxyz_plan, yaw_plan, msg_log
    # ----------------------------------------------------------------------------------------------------------------------
    def ramp_velocity_v01(self, vxyz_plan):
        self.velocity_ramped = self.ramp_alpha * self.velocity_ramped + (1 - self.ramp_alpha) * numpy.array(vxyz_plan)
        return self.velocity_ramped
    # ----------------------------------------------------------------------------------------------------------------------
    def ramp_velocity_v02(self, vxyz_plan):
        dt = 1.0 / float(self.timer_freq)

        amax = numpy.array([self.acc_max_xy, self.acc_max_xy, self.acc_max_z], dtype=float)
        a_des = (numpy.array(vxyz_plan) - self.velocity_ramped) / max(1e-6, dt)
        a_des = numpy.clip(a_des, -amax, +amax)

        jmax = numpy.array([self.jerk_max_xy, self.jerk_max_xy, self.jerk_max_z], dtype=float)
        da = a_des - self.acc_cmd
        da = numpy.clip(da, -jmax * dt, +jmax * dt)
        self.acc_cmd = self.acc_cmd + da

        self.velocity_ramped = self.velocity_ramped + self.acc_cmd * dt
        return self.velocity_ramped
    # ----------------------------------------------------------------------------------------------------------------------
    def timer_callback(self):
        msg_log = ''

        if self.mission_name == 0:self.velocity_plan_tws = self.get_next_velocity_orbit_0()
        if self.mission_name == 8:self.velocity_plan_tws = self.get_next_velocity_orbit_8()

        dct_mission_state = {'mission_name': self.mission_name, 'queue_positions': len(self.queue_positions),'USE_PX4': self.USE_PX4}
        self.publisher_mission.publish(String(data=json.dumps(dct_mission_state)))
        self.publisher_mission_pos.publish(self.queue_positions[0] if len(self.queue_positions) > 0 else self.construct_PoseStamped([0.0,0.0,0.0],[0.0,0.0,0.0,1.0]))

        vxyz_plan, vxyz_plan_ramped = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        if len(self.queue_positions) > 0:
            vxyz_plan, yaw_plan, msg_log = self.evaluate_velocity_plan()
            self.cnt_idle = 0
            self.publisher_target.publish(self.construct_PositionTarget(vxyz_plan, yaw_plan))
        elif self.velocity_plan_tws is not None:
            vxyz_plan, yaw_plan, msg_log = self.evaluate_velocity_plan()
            vxyz_plan_ramped = self.ramp_velocity_v02(vxyz_plan)
            if numpy.linalg.norm(vxyz_plan_ramped) > 1e-4 or abs(self.velocity_plan_tws.twist.angular.z)>1e-4:
                self.cnt_idle = 0
                self.publisher_target.publish(self.construct_PositionTarget(vxyz_plan_ramped, yaw_plan))
            else:
                msg_log = ''
                self.cnt_idle += 1
        else:
            self.cnt_idle += 1

        if self.cnt_idle>0 and self.cnt_idle % int(self.timer_freq) == 0 and self.pose_fact is not None:
            qdr_fact = numpy.array((self.pose_fact.pose.orientation.x, self.pose_fact.pose.orientation.y,self.pose_fact.pose.orientation.z, self.pose_fact.pose.orientation.w))
            self.publisher_target.publish(self.construct_PositionTarget((0.0,0.0,0.0), self.quaternion_to_euler(qdr_fact)[2]))
            msg_log = '+'

        if len(msg_log)>0:
            self.get_logger().info('%03.2f | '%self.HB.get_delta_time() + msg_log)
        self.construct_log(vxyz_plan, vxyz_plan_ramped, self.acc_cmd)
        self.save_log()

        return
# ----------------------------------------------------------------------------------------------------------------------
def main():
    config = mission_config.cnfg_experiment()
    rclpy.init()

    PID = utils_PID_01_interpolation.PID_Controller(config)
    command_node = CommandNode(config,folder_out=config.folder_out,PID=PID,USE_PX4=True,USE_GPS=True)
    try:
        rclpy.spin(command_node)
    except KeyboardInterrupt:
        pass
    finally:
        command_node.destroy_node()
        rclpy.shutdown()

# ----------------------------------------------------------------------------------------------------------------------
if __name__ == '__main__':
    print('┌────────────────┐')
    print('│   ROS2 Node    │')
    print('└────────────────┘')
    main()