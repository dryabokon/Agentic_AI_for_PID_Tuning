import math
import numpy
from scipy.spatial.transform import Rotation
#----------------------------------------------------------------------------------------------------------------------
class PathPlanner:
    def __init__(self,Controller,config):
        self.H = None
        self.W = None
        self.config = config

        self.Controller = Controller
        self.mission_3d_pos = []
        self.mission_3d_pos_gps = []
        self.mission_3d_yaw = []
        self.position_target_fixed = None
        self.dist_prev = numpy.inf

        self.tol_dist = config.tol_hit_dist_meters
        self.tol_party = 5.0

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def update_config(self,config):
        self.config = config
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def clear_mission(self):
        self.mission_3d_pos = []
        self.mission_3d_pos_gps = []
        self.mission_3d_yaw = []
        self.position_target_fixed = None
        return
# ----------------------------------------------------------------------------------------------------------------------
    def stop(self):
        self.clear_mission()
        self.mode = None
        return
# ----------------------------------------------------------------------------------------------------------------------
    def from_euler(self, roll, pitch, yaw):return Rotation.from_euler('xyz', [roll, pitch, yaw]).as_quat()
    def to_euler(self, q):return Rotation.from_quat(q).as_euler('xyz')
    def to_euler_as_mat(self, q):return Rotation.from_quat(q).as_matrix()
    def rotate_vector(self,v, q):
        x, y, z, w = q
        q_vec = numpy.array([x, y, z])
        uv = numpy.cross(q_vec, v)
        uuv = numpy.cross(q_vec, uv)
        return v + 2.0 * (w * uv + uuv)
# ----------------------------------------------------------------------------------------------------------------------
    def quaternion_multiply(self,q1, q2):
        x1, y1, z1, w1 = q1
        x2, y2, z2, w2 = q2
        return numpy.array([w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2])
    # ---------------------------------------------------------------------------------------------------------------------
    def line_plane_intersection(self,planeNormal, planePoint, rayDirection, rayPoint, epsilon=1e-6):
        ndotu = numpy.array(planeNormal[:3]).dot(numpy.array(rayDirection[:3]))
        if numpy.isnan(ndotu) or abs(ndotu) < epsilon:
            return None

        w = numpy.array(rayPoint[:3]) - numpy.array(planePoint[:3])
        si = -numpy.array(planeNormal[:3]).dot(w) / ndotu
        Psi = w + si * numpy.array(rayDirection[:3]) + numpy.array(planePoint[:3])
        return Psi
# ----------------------------------------------------------------------------------------------------------------------
    def evaluate_orientation(self, xyz_fact, xyz_target):
        yaw = numpy.arctan2(xyz_target[1] - xyz_fact[1], xyz_target[0] - xyz_fact[0])
        q = self.from_euler(0, 0, yaw)
        return q

    # ---------------------------------------------------------------------------------------------------------------------
    def get_figure_circle0(self, x0, y0, z0, radius, num_points, is_centred=False, clockwise=True,rotate_deg=0.0, z_variance=0.0):
        xyz_center = numpy.array((x0, y0, z0))
        phi = numpy.pi if clockwise else 0
        positions = numpy.array([(x0 + radius * numpy.cos(i * 2 * numpy.pi / num_points + phi),
                                  y0 + radius * numpy.sin(i * 2 * numpy.pi / num_points + phi),
                                  z0 + z_variance) for i in range(num_points)])

        if not clockwise:
            positions = positions[::-1]

        if rotate_deg != 0.0:
            positions = numpy.array([([x0 + (pos[0] - x0) * numpy.cos(numpy.deg2rad(rotate_deg)) - (pos[1] - y0) * numpy.sin(numpy.deg2rad(rotate_deg)), y0 + (pos[0] - x0) * numpy.sin(numpy.deg2rad(rotate_deg)) + (pos[1] - y0) * numpy.cos(numpy.deg2rad(rotate_deg)), pos[2]]) for pos in positions])

        orientations = numpy.array([self.evaluate_orientation(position, xyz_center) for position in positions])

        if not is_centred:
            delta = numpy.array((x0, y0, z0)) - positions[0]
            positions+=delta

        positions = numpy.concatenate((positions, positions[0].reshape(1, 3)), axis=0)
        orientations = numpy.concatenate((orientations, orientations[1].reshape(1, 4)), axis=0)

        return positions,orientations
    # ---------------------------------------------------------------------------------------------------------------------
    def get_figure_circle(self, x0, y0, z0, radius, num_points,is_centred=False, clockwise=True,rotate_deg=0.0, z_variance=0.0):

        center = numpy.array([x0, y0, z0], dtype=numpy.float32)
        start_angle = numpy.deg2rad(rotate_deg)
        step = -2.0 * numpy.pi / num_points if clockwise else 2.0 * numpy.pi / num_points
        angles = start_angle + step * numpy.arange(num_points, dtype=numpy.float32)

        c = numpy.cos(angles)
        s = numpy.sin(angles)

        xs = x0 + radius * c
        ys = y0 + radius * s

        zs = z0 + z_variance * s
        positions = numpy.column_stack((xs, ys, zs)).astype(numpy.float32)

        if not is_centred:
            delta = center - positions[0]
            positions = positions + delta
            center_shifted = center + delta
        else:
            center_shifted = center

        orientations = numpy.array([self.evaluate_orientation(p, center_shifted) for p in positions],dtype=numpy.float32)
        positions = numpy.vstack((positions, positions[0]))
        orientations = numpy.vstack((orientations, orientations[0]))
        return positions, orientations
    # ---------------------------------------------------------------------------------------------------------------------
    def evaluate_target_position_air(self, rect, position, orientation,L=1.0):
        x1, y1, x2, y2 = rect
        fov_x = self.config.fov_deg
        fov_y = fov_x * self.H / self.W
        yaw   = (-0.5 * fov_x + fov_x * 0.5 * (x1 + x2) / self.W) * numpy.pi / 180
        pitch = (-0.5 * fov_y + fov_y * 0.5 * (y1 + y2) / self.H) * numpy.pi / 180

        distance = (L * self.W) / (2 * abs(x2 - x1) * math.tan(numpy.deg2rad(fov_x) / 2))
        direction_local = numpy.array([+numpy.cos(-yaw), -numpy.sin(-yaw), -numpy.sin(pitch)])
        #direction_local = numpy.array([+numpy.cos(-yaw+numpy.pi), -numpy.sin(-yaw+numpy.pi), -numpy.sin(pitch)])


        direction_global = distance * self.to_euler_as_mat(orientation) @ direction_local
        return numpy.array([position + direction_global])
    # ---------------------------------------------------------------------------------------------------------------------
    def set_mission_back_forth(self,R=10,dynamic_orientation=True,n_repeat=0):
        position, orientation = self.Controller.get_position()
        roll, pitch, yaw = self.to_euler(orientation)
        target = numpy.array((position[0] + numpy.cos(yaw), position[1] + numpy.sin(yaw), position[2]))
        direction = (target - position) / numpy.linalg.norm(target - position)


        if dynamic_orientation:
            positions_figure = numpy.array([position,position+R*direction,position+R*direction,position,position])
            orientations_figure = [orientation,orientation,self.from_euler(roll, pitch, yaw+numpy.pi),self.from_euler(roll, pitch, yaw+numpy.pi),orientation]
        else:
            positions_figure = numpy.array([position,position+R*direction,position])
            orientations_figure = [orientation,orientation,orientation]

        self.mission_3d_pos = positions_figure.reshape(-1, 3)
        self.mission_3d_pos_gps = self.mission_3d_pos - position + self.Controller.get_position()[0]
        self.mission_3d_yaw = [self.to_euler(o)[2] for o in orientations_figure]
        for n in range(max(1,n_repeat)):
            for p, o in zip(positions_figure, orientations_figure):
                self.Controller.set_position(p, o)

        n_queue = positions_figure.shape[0]*max(1,n_repeat)
        return n_queue
# ---------------------------------------------------------------------------------------------------------------------
    def set_mission_up_down(self, R=10,n_repeat=0):
        position, orientation = self.Controller.get_position()

        roll, pitch, yaw = self.to_euler(orientation)
        target = numpy.array((position[0] + numpy.cos(yaw), position[1] + numpy.sin(yaw), position[2]))
        up = -numpy.array((math.cos(yaw) * math.cos(pitch + math.pi / 2),math.sin(yaw) * math.cos(pitch + math.pi / 2), -math.sin(pitch + math.pi / 2)))

        positions_figure = numpy.array([position, position + R * up, position])
        orientations_figure = [orientation, orientation, orientation]


        self.mission_3d_pos = positions_figure.reshape(-1, 3)
        self.mission_3d_pos_gps = self.mission_3d_pos - position+ self.Controller.get_position()[0]
        self.mission_3d_yaw = [self.to_euler(o)[2] for o in orientations_figure]
        for n in range(max(1, n_repeat)):
            for p, o in zip(positions_figure, orientations_figure):
                self.Controller.set_position(p, o)

        n_queue = positions_figure.shape[0] * max(1, n_repeat)
        return n_queue
# ---------------------------------------------------------------------------------------------------------------------
    def set_mission_triangle(self, R=3, dynamic_orientation=True, n_laps=0):
        position, orientation = self.Controller.get_position()
        positions_circle, orientations_circle = self.get_figure_circle(position[0], position[1], position[2], R, 3, is_centred=False)

        yaw = self.to_euler(orientation)[2]
        positions_figure = numpy.array([position + numpy.array([(p - position)[0]*numpy.cos(yaw) - (p - position)[1]*numpy.sin(yaw), (p - position)[0]*numpy.sin(yaw) + (p - position)[1]*numpy.cos(yaw), (p - position)[2]]) for p in positions_circle])

        p0 = positions_figure[0]
        p1 = positions_figure[1]
        p2 = positions_figure[2]

        o01 = self.evaluate_orientation(p0, p1)
        o12 = self.evaluate_orientation(p1, p2)
        o20 = self.evaluate_orientation(p2, p0)

        if dynamic_orientation:
            positions_figure    = numpy.array([p0         ,p0 ,p1 ,p1 , p2, p2, p0 ,p0])
            orientations_figure = numpy.array([orientation,o01,o01,o12, o12,o20,o20,orientation])
        else:
            positions_figure    = numpy.array([p0         ,p1 ,p2, p0])
            orientations_figure = numpy.array([orientation,orientation,orientation,orientation])

        self.mission_3d_pos = numpy.array(positions_figure).reshape(-1, 3)
        self.mission_3d_pos_gps = self.mission_3d_pos - position + self.Controller.get_position()[0]
        self.mission_3d_yaw = [self.to_euler(o)[2] for o in orientations_figure]

        for n in range(max(1, n_laps)):
            for p, o in zip(positions_figure, orientations_figure):
                self.Controller.set_position(p, o)
        n_queue = positions_figure.shape[0] * max(1, n_laps)
        return n_queue
# ---------------------------------------------------------------------------------------------------------------------
    def set_mission_circle(self,position,orientation,R=10, N = 8,dynamic_orientation=True,z_variance=0.0,infinite_loop=False,n_repeat=0,orientation_bias_deg=90,Z=None):

        positions_circle, orientations_circle = self.get_figure_circle(position[0], position[1], (position[2] if Z is None else Z), R, N, is_centred=False, clockwise=True, z_variance=z_variance)
        orientations_circle = self.construct_orientation(position, orientation, positions_circle, dynamic_orientation,orientation_bias_deg)



        self.mission_3d_pos = positions_circle.reshape((-1, 3))
        self.mission_3d_pos_gps = self.mission_3d_pos - position + self.Controller.get_position()[0]
        self.mission_3d_yaw = [self.to_euler(o)[2] for o in orientations_circle]

        for n in range(max(1, n_repeat)):
            for p,o in zip(positions_circle,orientations_circle):
                self.Controller.set_position(p, o)

        n_queue = positions_circle.shape[0] * max(1, n_repeat)

        return n_queue
# ----------------------------------------------------------------------------------------------------------------------
    def set_mission_eight(self,R=10,N = 8,dynamic_orientation=True,z_variance=0.0,n_repeat=0,orientation_bias_deg=90,Z=None,rotate_deg=0.0):
        position, orientation = self.Controller.get_position()
        # positions_circle1, orientations_figure1 = self.get_figure_circle(position[0], position[1], (position[2] if Z is None else Z), R, N, is_centred=False, clockwise=True, z_variance=z_variance,)
        # positions_circle2, orientations_figure2 = self.get_figure_circle(position[0], position[1], (position[2] if Z is None else Z), R, N, is_centred=False, clockwise=False, z_variance=z_variance,rotate_deg=180)

        positions_circle1, orientations_figure1 = self.get_figure_circle(position[0], position[1], (position[2] if Z is None else Z), R, N, is_centred=False, clockwise=False, z_variance=z_variance,rotate_deg=rotate_deg+0)
        positions_circle2, orientations_figure2 = self.get_figure_circle(position[0], position[1], (position[2] if Z is None else Z), R, N, is_centred=False, clockwise=True , z_variance=z_variance,rotate_deg=rotate_deg+180)


        orientations_figure1 = self.construct_orientation(position, orientation, positions_circle1, dynamic_orientation,orientation_bias_deg)
        orientations_figure2 = self.construct_orientation(position, orientation, positions_circle2, dynamic_orientation,orientation_bias_deg)

        self.mission_3d_pos     = numpy.concatenate((positions_circle1.reshape(-1, 3), positions_circle2.reshape(-1, 3)), axis=0)
        self.mission_3d_pos_gps = self.mission_3d_pos - position + self.Controller.get_position()[0]
        self.mission_3d_yaw = ([self.to_euler(o if dynamic_orientation else orientation)[2] for o in orientations_figure1] +
                               [self.to_euler(o if dynamic_orientation else orientation)[2] for o in orientations_figure2])


        for n in range(max(1, n_repeat)):
            for p,o in zip(positions_circle1,orientations_figure1):
                self.Controller.set_position(p, o if dynamic_orientation else orientation)

            for p,o in zip(positions_circle2[1:],orientations_figure2[1:]):
                self.Controller.set_position(p, o if dynamic_orientation else orientation)

        n_queue = (positions_circle1.shape[0]+positions_circle2.shape[0]) * max(1, n_repeat)

        return n_queue
# ----------------------------------------------------------------------------------------------------------------------
    def set_mission_clover(self,R=10,N = 8,dynamic_orientation=True,z_variance=0.0,n_repeat=0,orientation_bias_deg=90,Z=None,rotate_deg=0):
        position, orientation = self.Controller.get_position()

        positions_circle1, orientations_figure1 = self.get_figure_circle(position[0], position[1], (position[2] if Z is None else Z), R, N, is_centred=False, clockwise=False, z_variance=z_variance, rotate_deg=rotate_deg+0.0)
        positions_circle2, orientations_figure2 = self.get_figure_circle(position[0], position[1], (position[2] if Z is None else Z), R, N, is_centred=False, clockwise=True,  z_variance=z_variance, rotate_deg=rotate_deg+180.0)
        positions_circle3, orientations_figure3 = self.get_figure_circle(position[0], position[1], (position[2] if Z is None else Z), R, N, is_centred=False, clockwise=False, z_variance=z_variance, rotate_deg=rotate_deg+270.0)
        positions_circle4, orientations_figure4 = self.get_figure_circle(position[0], position[1], (position[2] if Z is None else Z), R, N, is_centred=False, clockwise=True,  z_variance=z_variance, rotate_deg=rotate_deg+90.0)

        orientations_figure1 = self.construct_orientation(position, orientation, positions_circle1, dynamic_orientation,orientation_bias_deg)
        orientations_figure2 = self.construct_orientation(position, orientation, positions_circle2, dynamic_orientation,orientation_bias_deg)
        orientations_figure3 = self.construct_orientation(position, orientation, positions_circle3, dynamic_orientation,orientation_bias_deg)
        orientations_figure4 = self.construct_orientation(position, orientation, positions_circle4, dynamic_orientation,orientation_bias_deg)

        self.mission_3d_pos = numpy.concatenate((positions_circle1.reshape(-1, 3),positions_circle2.reshape(-1, 3),positions_circle3.reshape(-1, 3),positions_circle4.reshape(-1, 3)),axis=0)
        self.mission_3d_pos_gps = self.mission_3d_pos - position + self.Controller.get_position()[0]
        self.mission_3d_yaw = (
                    [self.to_euler(o if dynamic_orientation else orientation)[2] for o in orientations_figure1] +
                    [self.to_euler(o if dynamic_orientation else orientation)[2] for o in orientations_figure2] +
                    [self.to_euler(o if dynamic_orientation else orientation)[2] for o in orientations_figure3] +
                    [self.to_euler(o if dynamic_orientation else orientation)[2] for o in orientations_figure4])

        for n in range(max(1, n_repeat)):
            for p,o in zip(positions_circle1    ,orientations_figure1    ):self.Controller.set_position(p,o if dynamic_orientation else orientation)
            for p,o in zip(positions_circle2[1:],orientations_figure2[1:]):self.Controller.set_position(p,o if dynamic_orientation else orientation)
            for p,o in zip(positions_circle3[1:],orientations_figure3[1:]):self.Controller.set_position(p,o if dynamic_orientation else orientation)
            for p,o in zip(positions_circle4[1:],orientations_figure4[1:]):self.Controller.set_position(p,o if dynamic_orientation else orientation)

        n_queue = (positions_circle1.shape[0]+positions_circle2.shape[0] + positions_circle3.shape[0]+positions_circle4.shape[0]) * max(1, n_repeat)

        return n_queue
    # ----------------------------------------------------------------------------------------------------------------------
    def set_mission_Immelman(self,dist = 20,N = 10):
        position, orientation = self.Controller.get_position()
        roll, pitch, yaw = self.to_euler(orientation)
        target = numpy.array((position[0] + numpy.cos(yaw),position[1] + numpy.sin(yaw),position[2]))
        direction = dist*(target - position)/N

        positions_figure = numpy.array([position + direction*n for n in range(N)])
        orientations_figure = [self.from_euler(roll+2*numpy.pi*n/(N-1), pitch, yaw) for n in range(N)]
        self.mission_3d_pos = positions_figure.reshape(-1, 3)
        self.mission_3d_pos_gps = self.mission_3d_pos - position + self.Controller.get_position()[0]
        self.mission_3d_yaw = [self.to_euler(o)[2] for o in orientations_figure]
        for p,o in zip(positions_figure, orientations_figure):
            self.Controller.set_position(p, o)
        return
# ----------------------------------------------------------------------------------------------------------------------
    def set_mission_Salto(self, R=3, N=16):

        position, orientation = self.Controller.get_position()
        roll, pitch, yaw = self.to_euler(orientation)
        target = numpy.array((position[0] + numpy.cos(yaw), position[1] + numpy.sin(yaw), position[2]))
        direction = (target - position)/numpy.linalg.norm(target - position)
        up = -numpy.array((math.cos(yaw) * math.cos(pitch + math.pi / 2), math.sin(yaw) * math.cos(pitch + math.pi / 2),-math.sin(pitch + math.pi / 2)))

        phi = numpy.pi/2
        positions_figure = numpy.array([(position + R * (-numpy.cos(phi + i*2*numpy.pi / N) * direction - numpy.sin(phi + i*2*numpy.pi/N) * up)) for i in range(N+1)])
        positions_figure += position - positions_figure[0] + R * direction
        positions_figure = numpy.concatenate((position.reshape(1, 3), positions_figure), axis=0)
        positions_figure = numpy.concatenate((positions_figure, (positions_figure[-1]+R*direction).reshape(1, 3)), axis=0)

        orientations_figure = []
        for n in range(N+1):
            p = 1e-4 + pitch - 2*numpy.pi * n / (N)
            if   -1 * numpy.pi / 2 < p                           :orientations_figure.append(self.from_euler(roll, p, yaw))
            elif -2 * numpy.pi / 2 < p and p <= -1 * numpy.pi / 2:orientations_figure.append(self.from_euler(roll+numpy.pi, -p-numpy.pi, yaw + numpy.pi))
            elif -3 * numpy.pi / 2 < p and p <= -2 * numpy.pi / 2:orientations_figure.append(self.from_euler(roll+numpy.pi, -p-numpy.pi, yaw + numpy.pi))
            elif                           p <= -3 * numpy.pi / 2:orientations_figure.append(self.from_euler(roll, p, yaw))

        orientations_figure = numpy.array(orientations_figure).reshape(-1, 4)
        orientations_figure = numpy.concatenate((orientation.reshape(1, 4), orientations_figure), axis=0)
        orientations_figure = numpy.concatenate((orientations_figure, orientation.reshape(1, 4)), axis=0)

        self.mission_3d_pos = positions_figure.reshape(-1, 3)
        self.mission_3d_pos_gps = self.mission_3d_pos - position + self.Controller.get_position()[0]
        self.mission_3d_yaw = [self.to_euler(o)[2] for o in orientations_figure]

        for p, o in zip(positions_figure, orientations_figure):
            self.Controller.set_position(p, o)
        return

    # ----------------------------------------------------------------------------------------------------------------------
    def construct_orientation(self,position,orientation,positions_figure,dynamic_orientation,orientation_bias_deg):
        if dynamic_orientation:
            orientations_figure = [self.evaluate_orientation(position, positions_figure[0])]
            for p in range(0, positions_figure.shape[0]-1):
                orientations_figure.append(self.evaluate_orientation(positions_figure[p],positions_figure[p+1]))
        else:
            orientations_figure = [orientation]*len(positions_figure)

        is_clockwise = sum((positions_figure[i + 1][0] - positions_figure[i][0]) * (positions_figure[i + 1][1] + positions_figure[i][1]) for i in range(len(positions_figure) - 1)) < 0 if len(positions_figure) > 2 else False

        if abs(orientation_bias_deg)>0:
            orientations_figure = [self.from_euler(0, 0, self.to_euler(o)[2] + numpy.deg2rad(orientation_bias_deg)*(+1 if is_clockwise else -1)) for o in orientations_figure]
        return orientations_figure
    # ----------------------------------------------------------------------------------------------------------------------
    def set_mission_custom(self,XYZ,n_laps,position_ground,orientation_ground,dynamic_orientation=True,orientation_bias_deg=90,nord_orientation=True):

        position  = self.Controller.get_position()[0]
        position[0] = position_ground[0]
        position[1] = position_ground[1]
        positions_figure = XYZ + position
        yaw = self.to_euler(orientation_ground)[2]

        if nord_orientation:
            if dynamic_orientation:
                orientations_figure = self.construct_orientation(position, orientation_ground, positions_figure,dynamic_orientation, orientation_bias_deg)
            else:
                orientations_figure = [self.from_euler(0, 0, orientation_bias_deg)]*len(positions_figure)
        else:
            positions_figure = numpy.array([((pose[0] * math.cos(yaw) + pose[1] * math.sin(yaw),-pose[0] * math.sin(yaw) + pose[1] * math.cos(yaw),pose[2])) for pose in positions_figure])
            orientations_figure = self.construct_orientation(position,orientation_ground,positions_figure,dynamic_orientation,orientation_bias_deg)


        self.mission_3d_pos = positions_figure.reshape(-1, 3)
        self.mission_3d_pos_gps = self.mission_3d_pos - position + self.Controller.get_position()[0]
        self.mission_3d_yaw = [self.to_euler(o)[2] for o in orientations_figure]
        p_prev = None
        o_prev = None
        for n in range(max(1, n_laps)):
            for p, o in zip(positions_figure, orientations_figure):
                if p_prev is not None and o_prev is not None and numpy.linalg.norm(p - p_prev) < 1e-3 and numpy.linalg.norm(o - o_prev) < 1e-3:
                    continue
                self.Controller.set_position(p, o)
                p_prev = p
                o_prev = o

        n_queue = positions_figure.shape[0] * max(1, n_laps)
        return n_queue
    # ----------------------------------------------------------------------------------------------------------------------


