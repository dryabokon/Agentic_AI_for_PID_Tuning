import math
import numpy
import time
# ----------------------------------------------------------------------------------------------------------------------
class PID_Controller():
    def __init__(self,config):

        self.name = 'PID_interpolation'
        self.update_config(config)

        self.message_log = ''
        self.prev_time = None

        self.kp = 1.0
        self.ki = 0.0
        self.kd = 0.0

        self.prev_error = {'x': 0.0, 'y': 0.0, 'z': 0.0}
        self.integral   = {'x': 0.0, 'y': 0.0, 'z': 0.0}

        return
    # ---------------------------------------------------------------------------------------------------------------------
    def rpm_to_rad_per_sec(self,value):
        return value
    # ---------------------------------------------------------------------------------------------------------------------
    def update_config(self,config):
        self.config = config
        self.tol_reach_dist_meters = self.config.tol_reach_dist_meters
        self.distance_meters_min = self.tol_reach_dist_meters * 2
        self.distance_meters_max = self.distance_meters_min * 3

        self.meters_per_sec_max = self.config.v_max
        self.meters_per_sec_min = self.meters_per_sec_max/3.0
        self.acceleration_meters_per_sec = self.meters_per_sec_min/10.0

        self.tol_reach_dist_ang = 5 * numpy.pi / 180
        self.distance_ang_min = self.tol_reach_dist_ang * 1
        self.distance_ang_max = self.distance_ang_min * 3
        self.rpm_max = self.config.v_rpm_max
        self.rpm_min = self.rpm_max/3.0

        self.rad_per_sec_max = self.rpm_max *2*numpy.pi / 60
        self.rad_per_sec_min = self.rpm_min *2*numpy.pi / 60

        return
    # ---------------------------------------------------------------------------------------------------------------------
    def quaternion_to_euler(self, q):
        x, y, z, w = q
        t0 = +2.0 * (w * x + y * z)
        t1 = +1.0 - 2.0 * (x * x + y * y)
        t2 = +2.0 * (w * y - z * x)
        t2 = +1.0 if t2 > +1.0 else t2
        t2 = -1.0 if t2 < -1.0 else t2
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        yaw_z = math.atan2(t3, t4)
        pitch_y = math.asin(t2)
        roll_x = math.atan2(t0, t1)
        return numpy.array([roll_x, pitch_y, yaw_z])
# ----------------------------------------------------------------------------------------------------------------------
    def get_str_queue(self, queue):
        if len(queue) < 20:symb,n = '.',len(queue)
        else:symb,n = '*',len(queue) // 20
        res = ' ' + ''.join([symb] * n)
        return res
# ----------------------------------------------------------------------------------------------------------------------
    def get_log(self, xyz_fact, xyz_plan, qdr_fact,qdr_plan,vxyz_plan):
        angular_error = (self.quaternion_to_euler(qdr_plan) - self.quaternion_to_euler(qdr_fact))
        angular_error = (angular_error + numpy.pi) % (2 * numpy.pi) - numpy.pi
        angular_error_deg = int(angular_error[2]*180 / numpy.pi)

        return 'D:%.1f V:%.1f dA:%02d' % (numpy.linalg.norm(xyz_fact - xyz_plan),numpy.linalg.norm(vxyz_plan),angular_error_deg)
# ----------------------------------------------------------------------------------------------------------------------
    def compute_scale_factor_meters_per_sec(self, distance_to_target):
        scale_factor = self.meters_per_sec_min + (numpy.linalg.norm(distance_to_target) - self.distance_meters_min) / ((self.distance_meters_max - self.distance_meters_min) * (self.meters_per_sec_max - self.meters_per_sec_min)+1e-4)
        scale_factor = numpy.clip(scale_factor, self.meters_per_sec_min, self.meters_per_sec_max)
        return scale_factor
# ----------------------------------------------------------------------------------------------------------------------
    def compute_scale_factor_rad_per_sec(self, distance_angular):
        scale_factor = self.rad_per_sec_min + numpy.linalg.norm(distance_angular) / (self.distance_ang_max - self.distance_ang_min) * (self.rad_per_sec_max - self.rad_per_sec_min)
        scale_factor = numpy.clip(scale_factor, self.rad_per_sec_min, self.rad_per_sec_max)
        return scale_factor
# ----------------------------------------------------------------------------------------------------------------------
    def compute_linear_velocity_PID(self, pose_fact_xyz, pose_target_xyz):

        distance_to_target = numpy.array([pose_target_xyz[0] - pose_fact_xyz[0], pose_target_xyz[1] - pose_fact_xyz[1],pose_target_xyz[2] - pose_fact_xyz[2]])
        v = distance_to_target

        if self.ki>0 and self.kd>0:
            current_time = time.time()
            if self.prev_time is None:
                self.prev_time = current_time
            dt = current_time - self.prev_time
            self.integral['x'] += distance_to_target[0] * dt
            self.integral['y'] += distance_to_target[1] * dt
            self.integral['z'] += distance_to_target[2] * dt
            derivative = (distance_to_target - numpy.array([self.prev_error['x'],self.prev_error['y'],self.prev_error['z']])) / dt
            i_term = numpy.array([self.integral['x'], self.integral['y'], self.integral['z']])
            self.prev_error = {'x': distance_to_target[0], 'y': distance_to_target[1], 'z': distance_to_target[2]}
            self.prev_time = current_time
            v = self.kp * distance_to_target + self.ki * i_term + self.kd * derivative

        vxyz_plan = self.compute_scale_factor_meters_per_sec(v) * v/(numpy.linalg.norm(v) + 1e-4)

        return vxyz_plan
# ----------------------------------------------------------------------------------------------------------------------
    def compute_angular_velocity_PID(self, qdr_fact, qdr_target):
        angular_error = (self.quaternion_to_euler(qdr_target)-self.quaternion_to_euler(qdr_fact))
        angular_error = (angular_error + numpy.pi) % (2 * numpy.pi) - numpy.pi
        axyz_plan = self.compute_scale_factor_rad_per_sec(angular_error) * angular_error / (numpy.linalg.norm(angular_error) + 1e-4)
        return axyz_plan
# ----------------------------------------------------------------------------------------------------------------------
    def process_queue(self, xyz_fact, xyz_plan,qdr_fact,qdr_plan,queue_positions,queue_positions_xyz):
        if len(queue_positions) == 0: return ''
        delta_dist_meters = numpy.linalg.norm(xyz_fact - xyz_plan)
        delta_dist_ang    = abs(self.quaternion_to_euler(qdr_fact)[2] - self.quaternion_to_euler(qdr_plan)[2])

        #if (delta_dist_meters < self.tol_reach_dist_meters) and (delta_dist_ang < self.tol_reach_dist_ang):
        if (delta_dist_meters < self.tol_reach_dist_meters):
            queue_positions.pop(0)

        vxyz_plan = self.compute_linear_velocity_PID(xyz_fact, xyz_plan)
        axyz_plan = self.compute_angular_velocity_PID(qdr_fact, qdr_plan)

        self.message_log = self.get_log(xyz_fact, xyz_plan, qdr_fact, qdr_plan, vxyz_plan) + self.get_str_queue(queue_positions)

        return vxyz_plan,axyz_plan
    # ----------------------------------------------------------------------------------------------------------------------
    def autotune(self):
        return
    # ----------------------------------------------------------------------------------------------------------------------