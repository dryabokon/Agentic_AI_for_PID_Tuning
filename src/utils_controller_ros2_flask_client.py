import json
import numpy
import requests
import socket
from scipy.spatial.transform import Rotation
# ---------------------------------------------------------------------------------------------------------------------
class Controller_ROS2_Flask():
    def __init__(self,flask_connection,PX4_Airsim_sync):
        self.name = 'ROS2'
        self.http = requests.Session()        # one kept connection: a connection a request runs Windows out of ports in two minutes of flight
        self.PX4_Airsim_sync = PX4_Airsim_sync
        self.flask_connection = None
        if not self.check_is_available(flask_connection):
            self.is_available = False
            return

        self.is_available = True

        self.flask_connection = flask_connection
        self.mission_started = False
        self.mission_complete = False

        self.last_v_max = None
        self.last_v_rpm_max = None
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def check_is_available(self, flask_connection):

        if flask_connection is None:
            return False

        split = flask_connection.replace('http://','').replace('https://','').split(':')
        ip,port = split[0],int(split[1])
        if not port in range(1,65535):return False
        try:
            sock = socket.create_connection((ip, port), timeout=2)
            sock.close()

            try:
                res = self.http.get(f'{flask_connection}/health_check', timeout=2)
                if res.status_code != 200:
                    return False
            except Exception:
                return False

            return True
        except socket.error as e:
            return False
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def health_check(self):
        res = self.http.get(f'{self.flask_connection}/health_check')
        print(f'SITL server health_check: {self.flask_connection} ' + 'OK' if res.status_code == 200 else 'ERROR')
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def from_euler(self, roll, pitch, yaw):return Rotation.from_euler('xyz', [roll, pitch, yaw]).as_quat()
    def to_euler(self, q):return Rotation.from_quat(q).as_euler('xyz')
    def to_euler_as_mat(self, q):return Rotation.from_quat(q).as_matrix()
    # ---------------------------------------------------------------------------------------------------------------------
    def convert_from_PX4(self,position_corrected,q):
        if self.PX4_Airsim_sync:
            roll, pitch, yaw = self.to_euler(q)
            return numpy.array([position_corrected[1],position_corrected[0],position_corrected[2]]), self.from_euler(roll, -pitch, -yaw + 1*numpy.pi/2)
        else:
            roll, pitch, yaw = self.to_euler(q)
            return position_corrected, self.from_euler(roll, -pitch, yaw)
    # ---------------------------------------------------------------------------------------------------------------------
    def convert_to_PX4(self,position,q):
        if self.PX4_Airsim_sync:
            roll, pitch, yaw = self.to_euler(q)
            return numpy.array([position[1],position[0],position[2]]),self.from_euler(roll, -pitch, -yaw + 1*numpy.pi/2)
        else:
            roll, pitch, yaw = self.to_euler(q)
            return position,self.from_euler(roll, -pitch, yaw)
    # ---------------------------------------------------------------------------------------------------------------------
    def set_velocity0(self,linear_xyz, angular_xyz):return self.http.post(f'{self.flask_connection}/set_velocity',json={'linear_x': float(linear_xyz[0]), 'linear_y': float(linear_xyz[1]), 'linear_z': float(linear_xyz[2]),'angular_x': float(angular_xyz[0]), 'angular_y': float(angular_xyz[1]), 'angular_z': float(angular_xyz[2])})
    def set_velocity(self,linear_xyz, angular_xyz):
        max_retries = 3
        for i in range(max_retries):
            try:
                return self.set_velocity0(linear_xyz, angular_xyz)
            except:
                continue
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def set_velocity_by_optical_error0(self, error_fwd, error_ver, error_hor):return self.http.post(f'{self.flask_connection}/set_velocity_by_optical_error',json={'error_fwd': float(error_fwd), 'error_ver': float(error_ver), 'error_hor': float(error_hor)})
    # ---------------------------------------------------------------------------------------------------------------------
    def set_velocity_by_optical_error(self, error_fwd, error_ver, error_hor):
        max_retries = 3
        for i in range(max_retries):
            try:
                return self.set_velocity_by_optical_error0(error_fwd, error_ver, error_hor)
            except:
                continue
    # ---------------------------------------------------------------------------------------------------------------------
    def set_position(self,position, orientation):
        position_corrected, orientation_corrected = self.convert_to_PX4(position,orientation)
        return self.http.post(f'{self.flask_connection}/set_position', json={"position": [float(position_corrected[0]), float(position_corrected[1]), float(position_corrected[2])],"orientation": [float(orientation_corrected[0]), float(orientation_corrected[1]), float(orientation_corrected[2]), float(orientation_corrected[3])]})
    def set_empty_queue(self):return self.http.post(f'{self.flask_connection}/set_empty_queue')
    def set_orbit_0(self,velocity,period):return self.http.post(f'{self.flask_connection}/set_orbit_0',json={"velocity": float(velocity),"period": float(period)})
    def set_orbit_8(self,velocity,period):return self.http.post(f'{self.flask_connection}/set_orbit_8',json={"velocity": float(velocity),"period": float(period)})
    def set_config0(self,config):return self.http.post(f'{self.flask_connection}/set_config',json={"v_max": float(config.v_max),"v_rpm_max": float(config.v_rpm_max)})

    def land(self):
        if not self.flask_connection: return None
        return self.http.post(f'{self.flask_connection}/land')
    def arm(self):
        if not self.flask_connection: return None
        return self.http.post(f'{self.flask_connection}/arm')
    def takeoff(self):
        if not self.flask_connection: return None
        return self.http.post(f'{self.flask_connection}/takeoff',json={"altitude": 2.5})
    def takeoff_complete(self):return
    def upload_landing_mission(self):
        max_retries = 5
        for _ in range(max_retries):
            try:
                res = self.http.post(f'{self.flask_connection}/upload_landing_mission', timeout=6)
                if res.status_code == 200:
                    print('upload_landing_mission: ok')
                    return True
            except Exception:
                pass
        print('upload_landing_mission: failed after retries')
        return False

    def upload_circuit_mission(self, waypoints_gps, n_laps=1):
        payload = {'waypoints': [{'lat': lat, 'lon': lon, 'alt': alt} for lat, lon, alt in waypoints_gps], 'n_laps': n_laps}
        max_retries = 5
        for _ in range(max_retries):
            try:
                res = self.http.post(f'{self.flask_connection}/upload_circuit_mission', json=payload, timeout=8)
                if res.status_code == 200:
                    print(f'upload_circuit_mission: ok ({len(waypoints_gps)} wps, {n_laps} laps)')
                    return True
            except Exception:
                pass
        print('upload_circuit_mission: failed after retries')
        return False
    def get_mission_state(self):return json.loads(self.http.get(f'{self.flask_connection}/get_mission_state').text.strip())
    # ---------------------------------------------------------------------------------------------------------------------
    def get_mavros_state0(self):
        res = self.http.get(f'{self.flask_connection}/get_mavros_state')
        if res.status_code == 200:
            res = json.loads(res.text.strip())
        else:
            res = {'connected': False,'armed': False,'mode': -1,'guided': False,'system_status': -1}
        return res
    # ---------------------------------------------------------------------------------------------------------------------
    def get_mavros_state(self):
        max_retries = 3
        for i in range(max_retries):
            try:
                return self.get_mavros_state0()
            except:
                continue
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def set_lap_id(self, lap_id):
        try:
            self.http.post(f'{self.flask_connection}/set_lap_id', json={'lap_id': int(lap_id)}, timeout=1)
        except Exception:
            pass
    # ---------------------------------------------------------------------------------------------------------------------
    def set_mode(self,mode):
        if not self.flask_connection: return None
        return self.http.post(f'{self.flask_connection}/set_mode', json={"mode": mode})
    # ---------------------------------------------------------------------------------------------------------------------
    def get_position0(self):
        res = self.http.get(self.flask_connection+'/get_position')
        if res.status_code != 200:
            dct_res = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0}
        else:
            dct_res = json.loads(res.text)
        position = numpy.array((dct_res['x'], dct_res['y'], dct_res['z']))
        attitude = numpy.array((dct_res['qx'], dct_res['qy'], dct_res['qz'], dct_res['qw']))

        position, attitude = self.convert_from_PX4(position,attitude)

        return position, attitude
    # ---------------------------------------------------------------------------------------------------------------------
    def get_position(self):
        max_retries = 3
        for i in range(max_retries):
            try:
                return self.get_position0()
            except:
                continue
        return None,None
    # ---------------------------------------------------------------------------------------------------------------------
    def get_velocity0(self):
        res = self.http.get(self.flask_connection + '/get_velocity')
        if res.status_code != 200:
            dct_res = {'linear_x': 0.0, 'linear_y': 0.0, 'linear_z': 0.0, 'angular_x': 0.0, 'angular_y': 0.0, 'angular_z': 0.0}
        else:
            dct_res = json.loads(res.text)
        velocity_linear = numpy.array((dct_res['linear_x'], dct_res['linear_y'], dct_res['linear_z']))
        velocity_angular = numpy.array((dct_res['angular_x'], dct_res['angular_y'], dct_res['angular_z']))
        return velocity_linear, velocity_angular
    # ---------------------------------------------------------------------------------------------------------------------
    def get_velocity(self):
        max_retries = 3
        for i in range(max_retries):
            try:
                return self.get_velocity0()
            except:
                continue
        return None,None

    # ---------------------------------------------------------------------------------------------------------------------
    def set_config(self,config):
        max_retries = 3
        for i in range(max_retries):
            try:
                return self.set_config0(config)
            except:
                continue
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def teleport(self,position=None,orientation_q=None):return
    # ---------------------------------------------------------------------------------------------------------------------
    def stop(self):return
    # ---------------------------------------------------------------------------------------------------------------------
    def timer_callback(self, fps=10):
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def update_config(self,config):
        if self.last_v_max == config.v_max and self.last_v_rpm_max == config.v_rpm_max:
            return
        self.set_config(config)
        self.last_v_max, self.last_v_rpm_max = config.v_max, config.v_rpm_max

        return
    # ---------------------------------------------------------------------------------------------------------------------