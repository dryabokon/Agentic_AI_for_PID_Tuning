import numpy
import time
from scipy.spatial.transform import Rotation
#----------------------------------------------------------------------------------------------------------------------
class MissionPlanner:
    def __init__(self,Controller,config):
        self.H = None
        self.W = None
        self.mode = None
        self.config = config
        self.Controller = Controller
        self.define_modes()


        self.mission_time_start = None
        self.mission_max_duration = None
        self.mission_min_duration = None
        self.mission_target_static = None
        self.mission_target_reached = False
        self.tol_dist = config.tol_hit_dist_meters

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def from_euler(self, roll, pitch, yaw):return Rotation.from_euler('xyz', [roll, pitch, yaw]).as_quat()
    def to_euler(self, q):return Rotation.from_quat(q).as_euler('xyz')
    # ----------------------------------------------------------------------------------------------------------------------
    def define_modes(self):
        self.mode_land_target_ground = 'land_target_ground'
        self.mode_follow_target_ground = 'follow_target_ground'
        self.mode_approach_target_ground = 'approach_target_ground'
        self.mode_approach_target_air = 'approach_target_air'
        self.mode_follow_target_air = 'follow_target_air'
        self.mode_hang_at_position = 'hang_at_position'
        self.mode_rotate_at_position = 'mode_rotate_at_position'
        self.mode_preparty = 'preparty'
        self.mode_party = 'party'
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def activate(self,mode,mission_min_duration=None,mission_max_duration=None,mission_target_static=None):
        self.mode = mode
        self.mission_time_start = time.time()
        self.mission_target_reached = False
        self.mission_min_duration = mission_min_duration
        self.mission_max_duration = mission_max_duration
        self.mission_target_static = mission_target_static
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def deactivate(self):
        self.mode = None
        self.mission_target_reached = False
        self.mission_time_start = None
        self.mission_max_duration = None
        self.mission_min_duration = None
        self.mission_target_static = None
        return
        # ----------------------------------------------------------------------------------------------------------------------
    def evaluate_orientation(self, xyz_fact, xyz_target):
        yaw = numpy.arctan2(xyz_target[1] - xyz_fact[1], xyz_target[0] - xyz_fact[0])
        q = self.from_euler(0, 0, yaw)
        return q

    # ----------------------------------------------------------------------------------------------------------------------
    def get_loss_yaw(self,orientation,orientation_target):
        loss_yaw = self.to_euler(orientation)[2] - self.to_euler(orientation_target)[2]
        loss_yaw = (loss_yaw + numpy.pi) % (2 * numpy.pi) - numpy.pi
        return loss_yaw
# ----------------------------------------------------------------------------------------------------------------------
    def logic_same_yaw(self,position,position_target,orientation_target):
        self.Controller.set_empty_queue()
        self.Controller.set_position(position, orientation_target)
        self.mission_3d_pos = position_target.reshape((1, 3))
        self.mission_3d_pos[:, 2] = position[2]
        self.mission_3d_yaw = [self.to_euler(orientation_target)[2]]
        return
# ----------------------------------------------------------------------------------------------------------------------
    def logic_hang_elevated(self,position,position_target,orientation_target,expected_elevation,expected_distance):

        direction = position - position_target
        direction[2] = 0
        position_target_elevated = position_target + expected_distance * (direction / numpy.linalg.norm(direction))
        position_target_elevated[2] = expected_elevation

        self.mission_3d_pos = position_target_elevated.reshape((1, 3))
        self.mission_3d_yaw = [self.to_euler(orientation_target)[2]]

        if numpy.linalg.norm(position - position_target_elevated) >= self.tol_dist:
            self.Controller.set_empty_queue()
            self.Controller.set_position(position_target_elevated, orientation_target)

        return
# ----------------------------------------------------------------------------------------------------------------------
    def logic_approach_target(self,position,position_target,orientation_target):

        self.Controller.set_empty_queue()
        self.Controller.set_position(position_target, orientation_target)
        self.mission_3d_pos = position_target.reshape((1, 3))
        self.mission_3d_yaw = [self.to_euler(orientation_target)[2]]
        return
# ----------------------------------------------------------------------------------------------------------------------
    def mission_follow_target_ground(self, position_target):
        if position_target is None: return

        position, orientation = self.Controller.get_position()
        orientation_target = self.evaluate_orientation(position, position_target)
        loss_yaw = self.get_loss_yaw(orientation,orientation_target)

        if abs(loss_yaw) > 3 * numpy.pi / 180:
            self.logic_same_yaw(position,position_target,orientation_target)
        else:
            self.logic_hang_elevated(position, position_target, orientation_target, self.config.elevation_above_target, self.config.distance_xy_target)

        return
# ----------------------------------------------------------------------------------------------------------------------
    def mission_approach_target_ground(self, position_target):

        self.position_target_fixed = None

        position, orientation = self.Controller.get_position()
        orientation_target = self.evaluate_orientation(position, position_target)
        loss_yaw = self.get_loss_yaw(orientation, orientation_target)
        direction = numpy.array((position[0], position[1], 0)) - numpy.array((position_target[0], position_target[1], 0))

        if numpy.linalg.norm(position[:2] - position_target[:2]) > self.config.distance_xy_target:
            position_target_elevated = position_target + self.config.distance_xy_target * (direction / numpy.linalg.norm(direction))
            position_target_elevated[2] = self.config.elevation_above_target
        else:
            position_target_elevated = position_target

        if abs(loss_yaw) > 10 * numpy.pi / 180:
            self.logic_same_yaw(position, position_target, orientation_target)
        elif (numpy.linalg.norm(position - position_target_elevated) >= self.tol_dist):
            self.logic_approach_target(position, position_target_elevated, orientation_target)
        else:
            self.mission_target_reached = True

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def mission_follow_target_air(self,position_target):

        position, orientation = self.Controller.get_position()
        orientation_target = self.evaluate_orientation(position, position_target)
        loss_yaw = self.get_loss_yaw(orientation, orientation_target)

        if abs(loss_yaw) > 10 * numpy.pi / 180:
            self.logic_same_yaw(position, position_target, orientation_target)
        elif abs(numpy.linalg.norm(position - position_target) - self.config.distance_xy_target) > self.tol_dist:
            self.logic_hang_elevated(position, position_target, orientation_target, position[2], self.config.distance_xy_target)
        else:
            self.mission_target_reached = True

        return
# ----------------------------------------------------------------------------------------------------------------------
    def mission_hang_at_position(self,position_target):
        if position_target is None: return
        position,orientation = self.Controller.get_position()
        orientation_target = self.evaluate_orientation(position, position_target)
        self.Controller.set_empty_queue()
        self.Controller.set_position(position_target, orientation_target)
        self.mission_3d_pos = position_target.reshape((1, 3))
        self.mission_3d_yaw = [self.to_euler(orientation_target)[2]]

        self.mission_target_reached = (numpy.linalg.norm(position - position_target) <= self.tol_dist)
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def mission_rotate_at_position(self,position_target=None):

        velocity_linear = numpy.array([0, 0, 0])
        self.Controller.set_velocity(velocity_linear, numpy.array([0, 0, self.config.v_rpm_max*2*numpy.pi/60]))

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def is_complete(self):

        current_elapsed_time = time.time() - self.mission_time_start
        min_duration_met = (self.mission_min_duration is None or current_elapsed_time >= self.mission_min_duration)
        max_duration_exceeded = (self.mission_max_duration is not None and current_elapsed_time >= self.mission_max_duration)
        return max_duration_exceeded or (self.mission_target_reached and min_duration_met)
    # ----------------------------------------------------------------------------------------------------------------------
    def callback_mission(self,target_3d=None):

        if self.is_complete():
            self.mode = None
            return

        if self.mission_target_reached:
            return

        target_3d = self.mission_target_static.copy() if self.mission_target_static is not None else target_3d

        if   self.mode is None: return
        elif self.mode == self.mode_follow_target_ground  :self.mission_follow_target_ground(target_3d)
        elif self.mode == self.mode_follow_target_air     :self.mission_follow_target_air(target_3d)
        elif self.mode == self.mode_approach_target_ground:self.mission_approach_target_ground(target_3d)
        elif self.mode == self.mode_hang_at_position      :self.mission_hang_at_position(target_3d)
        elif self.mode == self.mode_rotate_at_position    :self.mission_rotate_at_position(target_3d)

        return
# ----------------------------------------------------------------------------------------------------------------------