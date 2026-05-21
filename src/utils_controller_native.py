import os
import pandas as pd
import datetime
import time
import numpy
from scipy.spatial.transform import Rotation
import threading
UE_ver = '4'
# ---------------------------------------------------------------------------------------------------------------------
import tools_heartbeat
# ---------------------------------------------------------------------------------------------------------------------
class Controller_Native():
    def __init__(self,PID,Grabber_airsim,folder_out,do_save_log=True):
        self.name = 'Native'
        self.do_save_log = do_save_log

        self.Grabber_airsim = Grabber_airsim
        self.HB = tools_heartbeat.tools_HB()
        self.PID = PID

        self.command_velocity_linear = numpy.array((0.0, 0.0, 0.0))
        self.command_velocity_ypr    = numpy.array((0.0, 0.0, 0.0))

        self.velocity_linear = numpy.array((0.0, 0.0, 0.0))
        self.velocity_ypr    = numpy.array((0.0, 0.0, 0.0))     #rpm

        self.velocity_linear_smoothed = numpy.array([0.0, 0.0, 0.0])
        self.velocity_ypr_smoothed    = numpy.array([0.0, 0.0, 0.0])

        self.position = numpy.array((0.0, 0.0, 0.0))
        self.orientation_q = numpy.array((0.0, 0.0, 0.0,1.0))
        #self.orientation_q = numpy.array((0.0, 0.0, 0.7071068, 0.7071068))

        self.stop_event = threading.Event()
        self.takeoff_started = False
        self.takeoff_Z_start = None
        self.land_started = False

        self.queue_positions = []
        self.dct_is_virtual = {}

        self.folder_out = folder_out
        self.frame_id = 0
        self.current_lap_id = 0
        self.df_log = pd.DataFrame([])
        self.start_thread_callback()

        return
   # ---------------------------------------------------------------------------------------------------------------------
    def health_check(self):
        return 'Native controller'
    # ---------------------------------------------------------------------------------------------------------------------
    def save_log(self):
        filename = 'df_trajectory.csv'
        if self.folder_out is None:
            return

        if os.path.isfile(self.folder_out + filename):
            mode,header = 'a',False
        else:
            mode,header = 'w',True

        self.df_log.to_csv(self.folder_out + filename, mode=mode, header=header, index=False,float_format='%.2f')

        return
# ---------------------------------------------------------------------------------------------------------------------
    def arm(self):
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def takeoff(self):
        self.takeoff_started = True
        self.takeoff_Z_start = self.position[2]
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def takeoff_complete(self):
        self.takeoff_started = False
        self.set_velocity((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def land(self):
        self.land_started = True
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def construct_log(self):

        position_px4, orientation_q_px4 = self.convert_to_PX4(self.position, self.orientation_q)
        roll, pitch, yaw = self.to_euler(orientation_q_px4)

        df_log_1 = pd.DataFrame({'frame_id':self.frame_id,'time': [time.time()],'x': [position_px4[0]],'y': [position_px4[1]],'z': [position_px4[2]],'yaw': [yaw],'pitch': [pitch],'roll': [roll]})
        df_log_1['time'] = df_log_1['time'].apply(lambda x: (datetime.datetime.fromtimestamp(x).strftime('%H:%M:%S.%f'))[:-4])
        df_log_1[['yaw','pitch','roll']]*=(180/numpy.pi)
        df_log_1['rel_alt'] = position_px4[2]


        df_log_2 = pd.DataFrame({'vx_trg': [self.velocity_linear[0]],'vy_trg': [self.velocity_linear[1]],'vz_trg': [self.velocity_linear[2]],'vyaw': [self.velocity_ypr[0]],'vpitch': [self.velocity_ypr[1]],'vroll': [self.velocity_ypr[2]]})
        df_log_2['velocity'] = numpy.linalg.norm(self.velocity_linear)

        if len(self.queue_positions) > 0:
            p, o = self.queue_positions[0]
            if self.dct_is_virtual.get('%f_%f_%f'%(p[0],p[1],p[2]),False):
                p = (0.0, 0.0, 0.0)
                roll, pitch, yaw = 0.0, 0.0, 0.0
            else:
                p, o = self.convert_to_PX4(p,o)
                roll, pitch, yaw = self.to_euler(o)
        else:
            p = (0.0, 0.0, 0.0)
            roll, pitch, yaw = 0.0, 0.0, 0.0

        df_log_5 = pd.DataFrame({'x_trg': [p[0]],'y_trg': [p[1]],'z_trg': [p[2]],'yaw_trg': [yaw],'pitch_trg': [pitch],'roll_trg': [roll]})
        df_log_5[['yaw_trg', 'pitch_trg', 'roll_trg']] *= (180 / numpy.pi)

        self.df_log = pd.concat([df_log_1,df_log_2,df_log_5],axis=1)
        self.df_log['lap_id'] = self.current_lap_id

        return
# ---------------------------------------------------------------------------------------------------------------------
    def get_mission_state(self):
        dct_mission_state = {'mission_name': '', 'queue_positions': len(self.queue_positions)}
        return dct_mission_state
# ---------------------------------------------------------------------------------------------------------------------
    def set_frame_id(self,frame_id):
        self.frame_id = frame_id
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def set_lap_id(self, lap_id):
        self.current_lap_id = lap_id
    # ---------------------------------------------------------------------------------------------------------------------
    def _normalize(self,v, eps=1e-9):
        n = numpy.linalg.norm(v)
        return v / n if n > eps else v
    # ---------------------------------------------------------------------------------------------------------------------
    def pose_from_ETU(self,eye, target, up_hint,local_forward=(0.0, 0.0, 1.0),local_up=(0.0, 1.0, 0.0),order='wxyz'):
        eye = numpy.asarray(eye, dtype=numpy.float32)
        target = numpy.asarray(target, dtype=numpy.float32)
        up_hint = numpy.asarray(up_hint, dtype=numpy.float32)

        # 1) Build world camera frame from ETU
        fwd_world = self._normalize(target - eye)
        # make sure up is not collinear with forward
        up_world0 = up_hint
        if numpy.linalg.norm(numpy.cross(fwd_world, up_world0)) < 1e-6:
            # fallback if degenerate; pick a safe up
            up_world0 = numpy.array([0.0, 1.0, 0.0], dtype=numpy.float32)
            if numpy.linalg.norm(numpy.cross(fwd_world, up_world0)) < 1e-6:
                up_world0 = numpy.array([1.0, 0.0, 0.0], dtype=numpy.float32)

        right_world = self._normalize(numpy.cross(fwd_world, up_world0))
        up_world = self._normalize(numpy.cross(right_world, fwd_world))

        # 2) Build local camera basis (default: right=+X, up=+Y, forward=+Z)
        local_forward = numpy.asarray(local_forward, dtype=numpy.float32)
        local_up = numpy.asarray(local_up, dtype=numpy.float32)
        local_right = numpy.cross(local_forward, local_up)  # assumes RH frame
        local_forward = self._normalize(local_forward)
        local_up = self._normalize(local_up)
        local_right = self._normalize(local_right)

        # 3) We want R such that: R @ local_right = right_world, etc.
        #    Let L = [l_right l_up l_fwd], W = [w_right w_up w_fwd], both 3x3 with basis as columns.
        #    Then R = W * L^{-1}. Since L is orthonormal, L^{-1} = L^T.
        L = numpy.stack([local_right, local_up, local_forward], axis=1)  # 3x3
        W = numpy.stack([right_world, up_world, fwd_world], axis=1)  # 3x3
        R_world_from_local = W @ L.T

        # 4) Convert rotation matrix to quaternion (SciPy returns xyzw)
        q_out = Rotation.from_matrix(R_world_from_local).as_quat().astype(numpy.float32)

        position_xyz = eye.astype(numpy.float32)
        return position_xyz, q_out
    # ---------------------------------------------------------------------------------------------------------------------
    def ETU_from_pose(self,eye, orientation_q,local_forward=(0.0, 0.0, 1.0), local_up=(0.0, 1.0, 0.0)):
        R3 = self.to_euler_as_mat(orientation_q)
        fwd_world = R3 @ numpy.asarray(local_forward, dtype=numpy.float32)
        up_world = R3 @ numpy.asarray(local_up, dtype=numpy.float32)
        target = eye + fwd_world / max(1e-9, numpy.linalg.norm(fwd_world))
        up_world = up_world / max(1e-9, numpy.linalg.norm(up_world))
        return eye, target.astype(numpy.float32), up_world.astype(numpy.float32)
    # ---------------------------------------------------------------------------------------------------------------------
    def from_euler(self, roll, pitch, yaw):return Rotation.from_euler('xyz', [roll, pitch, yaw]).as_quat()
    def to_euler(self, q):return Rotation.from_quat(q).as_euler('xyz')
    def to_euler_as_mat(self, q):return Rotation.from_quat(q).as_matrix()
    def quaternion_multiply(self,q1, q2):
        x1, y1, z1, w1 = q1
        x2, y2, z2, w2 = q2
        return numpy.array([w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2])
    # ---------------------------------------------------------------------------------------------------------------------
    def set_velocity(self, velocity_linear, velocity_rpy_rad_per_sec):
        self.command_velocity_linear = numpy.array((velocity_linear[1], velocity_linear[0], -velocity_linear[2]))
        self.command_velocity_ypr = numpy.array((velocity_rpy_rad_per_sec[2], velocity_rpy_rad_per_sec[1], -velocity_rpy_rad_per_sec[0]))
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def get_position(self):
        return self.convert_to_PX4(self.position, self.orientation_q)
    # ---------------------------------------------------------------------------------------------------------------------
    def set_position(self, position, orientation_q,is_takeoff_land=False):
        position, orientation_q = self.convert_from_PX4(position, orientation_q)

        if is_takeoff_land:
            self.dct_is_virtual['%f_%f_%f'%(position[0],position[1],position[2])] = True

        self.queue_positions.append((position, orientation_q))
        return
# ---------------------------------------------------------------------------------------------------------------------
    def set_empty_queue(self):
        self.queue_positions = []
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def convert_to_PX4(self, position, orientation_q):
        position_px4 = numpy.array((position[1], position[0], -position[2]))
        orientation_q_px4 = orientation_q
        return position_px4, orientation_q_px4
    # ---------------------------------------------------------------------------------------------------------------------
    def convert_from_PX4(self, position_px4, orientation_q_px4):
        position = numpy.array((position_px4[1], position_px4[0], -position_px4[2]))
        return  position, orientation_q_px4
    # ---------------------------------------------------------------------------------------------------------------------
    def get_velocity(self):
        return self.velocity_linear, self.velocity_ypr
    # ---------------------------------------------------------------------------------------------------------------------
    def set_mode(self,mode):
        return
# ---------------------------------------------------------------------------------------------------------------------
    def get_mavros_state(self):
        dct_state = {'mode': 'AUTO.TAKEOFF','armed':True,'connected':True,'system_status':4}
        #ready = dct_state['armed'] and dct_state['connected'] and dct_state['system_status'] == 4 and dct_pos[0][2] > 0.5
        return dct_state
# ---------------------------------------------------------------------------------------------------------------------
    def set_orbit_0(self,velocity,period):return
    def set_orbit_8(self,velocity,period):return
    # ---------------------------------------------------------------------------------------------------------------------
    def stabilize_roll_pitch0(self,fps):
        orientation_roll_pitch_yaw = self.to_euler(self.orientation_q)
        orientation_roll_pitch_yaw[0] = (orientation_roll_pitch_yaw[0] + numpy.pi) % (2 * numpy.pi) - numpy.pi
        orientation_roll_pitch_yaw[1] = (orientation_roll_pitch_yaw[1] + numpy.pi) % (2 * numpy.pi) - numpy.pi
        orientation_roll_pitch_yaw[2] = (orientation_roll_pitch_yaw[2] + numpy.pi) % (2 * numpy.pi) - numpy.pi


        for idx in [0,1]:
            sign = 1 if orientation_roll_pitch_yaw[idx] > 0 else -1
            old_value = orientation_roll_pitch_yaw[idx]
            new_value = old_value - sign * 0.10 / fps

            if new_value * old_value <= 0:
                new_value = 0
            orientation_roll_pitch_yaw[idx] = new_value

        self.orientation_q = self.from_euler(orientation_roll_pitch_yaw[0], orientation_roll_pitch_yaw[1], orientation_roll_pitch_yaw[2])
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def stabilize_roll_pitch(self, fps):

        self.pitch_per_velocity = 0.05
        self.roll_per_velocity = 0.05
        orientation_roll_pitch_yaw = self.to_euler(self.orientation_q)
        orientation_roll_pitch_yaw[0] = (orientation_roll_pitch_yaw[0] + numpy.pi) % (2 * numpy.pi) - numpy.pi
        orientation_roll_pitch_yaw[1] = (orientation_roll_pitch_yaw[1] + numpy.pi) % (2 * numpy.pi) - numpy.pi
        orientation_roll_pitch_yaw[2] = (orientation_roll_pitch_yaw[2] + numpy.pi) % (2 * numpy.pi) - numpy.pi

        yaw = numpy.pi/2 - orientation_roll_pitch_yaw[2]
        v_forward = self.velocity_linear[0] * numpy.cos(yaw) + self.velocity_linear[1] * numpy.sin(yaw)
        v_side    = self.velocity_linear[1] * numpy.cos(yaw) - self.velocity_linear[0] * numpy.sin(yaw)

        target_pitch = numpy.clip(-self.pitch_per_velocity * v_forward, -0.3, 0.3)
        target_roll  = numpy.clip( self.roll_per_velocity  * v_side   , -0.3, 0.3)

        for idx in [0, 1]:
            if idx == 0:
                target = target_roll
            else:
                target = target_pitch

            current = orientation_roll_pitch_yaw[idx]
            error = target - current


            max_rate = 0.15 / fps  # radians per frame
            if abs(error) < max_rate:
                orientation_roll_pitch_yaw[idx] = target
            else:
                sign = 1 if error > 0 else -1
                orientation_roll_pitch_yaw[idx] = current + sign * max_rate

        self.orientation_q = self.from_euler(orientation_roll_pitch_yaw[0], orientation_roll_pitch_yaw[1],orientation_roll_pitch_yaw[2])
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def hack_flip(self):
        angular_error = self.to_euler(self.orientation_q) - self.to_euler(self.queue_positions[0][1])
        #print('%.0f %.0f %.0f'%(angular_error[0]*180/numpy.pi,angular_error[1]*180/numpy.pi,angular_error[2]*180/numpy.pi))

        if (abs(abs(angular_error[0]*180/numpy.pi)-180)<1) and (abs(abs(angular_error[2]*180/numpy.pi)-180)<1):
            self.orientation_q = self.queue_positions[0][1]
            return True

        return False
    # ---------------------------------------------------------------------------------------------------------------------
    def teleport(self,position,orientation_q):
        self.position,self.orientation_q = self.convert_from_PX4(position, orientation_q)
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def timer_callback(self,fps=20):

        if self.takeoff_started:
            if abs(self.position[2] - self.takeoff_Z_start) < 5.0:
                self.position += numpy.array((0.0, 0.0, -1.0)) / fps
            return

        if self.land_started:
            if self.position[2]<-0.5:
                self.position += numpy.array((0.0, 0.0, 0.75)) / fps
            return

        if len(self.queue_positions)> 0:
            self.hack_flip()
            velocity_linear,velocity_rpy = self.PID.process_queue(self.position, self.queue_positions[0][0], self.orientation_q, self.queue_positions[0][1], self.queue_positions, [numpy.array(p[0]) for p in self.queue_positions])
            if len(self.queue_positions) == 0:
                velocity_linear *= 0.0
                velocity_rpy *= 0.0
            self.velocity_linear,self.velocity_ypr = velocity_linear,velocity_rpy[[2, 1, 0]]
        else:
            self.velocity_linear,self.velocity_ypr = self.command_velocity_linear,self.command_velocity_ypr

        self.position += self.velocity_linear / fps
        self.orientation_q = self.from_euler(*(self.to_euler(self.orientation_q) + self.velocity_ypr[[2, 1, 0]]/fps))

        self.stabilize_roll_pitch(fps)
        if self.do_save_log:
            self.construct_log()
            self.save_log()

        return
    # ---------------------------------------------------------------------------------------------------------------------
    def stop(self):
        self.stop_event.set()
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def start_thread_callback(self):
        def native_controller_callback():
            while not self.stop_event.is_set():
                self.HB.do_heartbeat()
                self.timer_callback(self.HB.get_fps())
                time.sleep(0.01)
            return

        threading.Thread(target=native_controller_callback).start()
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def update_config(self,config):
        self.PID.update_config(config)
        return
    # ---------------------------------------------------------------------------------------------------------------------
