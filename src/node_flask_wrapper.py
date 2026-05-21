import os
import re
import json
from flask import Flask, request, jsonify
import logging
from werkzeug.serving import WSGIRequestHandler
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy
from mavros_msgs.srv import SetMode, CommandTOL, CommandBool, CommandInt, WaypointPush
from mavros_msgs.msg import State, Waypoint, HomePosition
from waitress import serve
# ----------------------------------------------------------------------------------------------------------------------
# from configs import config_air as mission_config
# IS_WING = mission_config.cnfg_experiment().is_wing
# ----------------------------------------------------------------------------------------------------------------------
_config_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'configs', 'config_air.py')
_m = re.search(r'is_wing\s*=\s*(True|False)', open(_config_path).read())
IS_WING = (_m.group(1) == 'True') if _m else False
# ----------------------------------------------------------------------------------------------------------------------
os.environ["RCUTILS_CONSOLE_OUTPUT_FORMAT"] = "[{severity}] {message}"
# ----------------------------------------------------------------------------------------------------------------------
app = Flask(__name__)


class NoTimestampHandler(WSGIRequestHandler):
    def log(self, type, message, *args):
        self.log_request_line = lambda: f'{self.client_address[0]} - - "{message % args}"'
        self.log_message = lambda format, *args: print(f'{self.client_address[0]} - - "{message % args}"')


WSGIRequestHandler.log = NoTimestampHandler.log
# ----------------------------------------------------------------------------------------------------------------------
from flask_restx import Api, Resource, fields

flask_api = Api(app, version='1.0', title='My API', description='A simple API')
# ----------------------------------------------------------------------------------------------------------------------
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)
# ----------------------------------------------------------------------------------------------------------------------
dct_command_id = {'set_position': 1, 'set_velocity': 2, 'set_orbit_0': 3, 'set_orbit_8': 4, 'set_empty_queue': 5, 'set_config': 6, 'set_velocity_by_optical_error': 7}
idct_command_id = {v: k for k, v in dct_command_id.items()}
# ----------------------------------------------------------------------------------------------------------------------
class NodeFlaskWrapper(Node):
    def __init__(self):
        super().__init__('node_flask_wrapper')
        self.get_logger().info(f'Flask wrapper started ({"wing" if IS_WING else "quad"}).')
        self.publisher_command = self.create_publisher(Float32MultiArray, 'drone_command', 10)
        self.client_set_mode    = self.create_client(SetMode,    '/mavros/set_mode')
        self.client_takeoff     = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.client_land        = self.create_client(CommandTOL, '/mavros/cmd/land')
        self.client_arm         = self.create_client(CommandBool,'/mavros/cmd/arming')
        self.client_disarm      = self.create_client(CommandBool,'/mavros/cmd/disarming')

        if IS_WING:
            self.client_command_int   = self.create_client(CommandInt,    '/mavros/cmd/command_int')
            self.client_waypoint_push = self.create_client(WaypointPush,  '/mavros/mission/push')

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.create_subscription(PoseStamped,  '/mavros/local_position/pose',            self.callback_position, qos)
        self.create_subscription(TwistStamped, '/mavros/local_position/velocity_local',  self.callback_velocity, qos)
        self.create_subscription(State,        '/mavros/state',                           self.callback_state,    qos)
        self.create_subscription(String,       '/mavros/my_mission_state',                self.callback_mission,  qos)

        if IS_WING:
            self.create_subscription(HomePosition, '/mavros/home_position/home', self.callback_home, 10)

        self.current_pose     = None
        self.current_velocity = None
        self.mavros_state     = None
        self.mission_state    = None
        self.home_position    = None
        self.current_lap_id   = 0

    # ------------------------------------------------------------------------------------------------------------------
    def callback_position(self, msg): self.current_pose     = msg.pose
    def callback_velocity(self, msg): self.current_velocity = msg.twist
    def callback_state(self,    msg): self.mavros_state     = msg
    def callback_mission(self,  msg): self.mission_state    = json.loads(msg.data)
    def callback_home(self,     msg): self.home_position    = msg

    # ------------------------------------------------------------------------------------------------------------------
    def publish_command(self, data):
        self.publisher_command.publish(Float32MultiArray(data=data))
        cmd     = idct_command_id[data[0]]
        signals = ','.join([f'{x:.2f}' if isinstance(x, float) else str(x) for x in data[1:]])
        self.get_logger().info(f'{cmd}: {signals}')

    # ------------------------------------------------------------------------------------------------------------------
    _ARDU_PLANE_MODES = {
        'MANUAL': 0, 'CIRCLE': 1, 'STABILIZE': 2, 'TRAINING': 3, 'ACRO': 4,
        'FLY_BY_WIRE_A': 5, 'FLY_BY_WIRE_B': 6, 'CRUISE': 7, 'AUTOTUNE': 8,
        'AUTO': 10, 'RTL': 11, 'LOITER': 12, 'TAKEOFF': 13, 'AVOID_ADSB': 14,
        'GUIDED': 15, 'QSTABILIZE': 18, 'QHOVER': 19, 'QLOITER': 20,
    }

    def set_mode(self, mode):
        if IS_WING and mode in self._ARDU_PLANE_MODES:
            req = CommandInt.Request()
            req.broadcast = False
            req.command = 176       # MAV_CMD_DO_SET_MODE
            req.frame   = 1
            req.param1  = 1.0       # MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            req.param2  = float(self._ARDU_PLANE_MODES[mode])
            future = self.client_command_int.call_async(req)
        else:
            req = SetMode.Request()
            req.custom_mode = mode
            future = self.client_set_mode.call_async(req)
        future.add_done_callback(lambda fut: (fut.result(), None) if True else None)
        return True

    # ------------------------------------------------------------------------------------------------------------------
    def takeoff_async(self, altitude=2.5):
        req = CommandTOL.Request()
        req.altitude = float(altitude)
        self.client_takeoff.call_async(req)
        return True

    def land_async(self):
        self.client_land.call_async(CommandTOL.Request())
        return True

    def arm(self):
        req = CommandBool.Request()
        req.value = True
        self.client_arm.call_async(req)
        return True

    def disarm_async(self):
        req = CommandBool.Request()
        req.value = False
        self.client_disarm.call_async(req)
        return True

    # ------------------------------------------------------------------------------------------------------------------
    def upload_landing_mission(self):
        """Push NAV_LAND@home so RTL_AUTOLAND=2 executes a proper flare. Wing only."""
        lat = self.home_position.geo.latitude
        lon = self.home_position.geo.longitude

        home_wp             = Waypoint()
        home_wp.frame       = Waypoint.FRAME_GLOBAL
        home_wp.command     = 16        # NAV_WAYPOINT as home marker
        home_wp.is_current  = True
        home_wp.autocontinue= True
        home_wp.x_lat       = lat
        home_wp.y_long      = lon
        home_wp.z_alt       = 0.0

        dls_wp              = Waypoint()
        dls_wp.frame        = Waypoint.FRAME_GLOBAL
        dls_wp.command      = 189       # DO_LAND_START
        dls_wp.is_current   = False
        dls_wp.autocontinue = True
        dls_wp.x_lat        = lat
        dls_wp.y_long       = lon
        dls_wp.z_alt        = 0.0

        land_wp             = Waypoint()
        land_wp.frame       = Waypoint.FRAME_GLOBAL_REL_ALT
        land_wp.command     = 21        # NAV_LAND
        land_wp.is_current  = False
        land_wp.autocontinue= True
        land_wp.param1      = 0.0
        land_wp.param2      = 0.0
        land_wp.param3      = 0.0
        land_wp.param4      = float('nan')
        land_wp.x_lat       = lat
        land_wp.y_long      = lon
        land_wp.z_alt       = 0.0

        req = WaypointPush.Request()
        req.start_index = 0
        req.waypoints   = [home_wp, dls_wp, land_wp]

        result = [False]
        event  = threading.Event()

        def cb(fut):
            try:    result[0] = fut.result().success
            except Exception as e: self.get_logger().error(f'upload_landing_mission: {e}')
            event.set()

        self.client_waypoint_push.call_async(req).add_done_callback(cb)
        event.wait(timeout=5.0)
        self.get_logger().info(f'upload_landing_mission: success={result[0]} lat={lat:.6f} lon={lon:.6f}')
        return result[0]

    # ------------------------------------------------------------------------------------------------------------------
    def upload_circuit_mission(self, waypoints_gps, n_laps=1):
        """Upload looping NAV_WAYPOINT circuit. waypoints_gps: list of (lat, lon, alt_rel_m). Wing only."""
        wps = []

        home_wp             = Waypoint()
        home_wp.frame       = Waypoint.FRAME_GLOBAL
        home_wp.command     = 16
        home_wp.is_current  = True
        home_wp.autocontinue= True
        home_wp.x_lat       = waypoints_gps[0][0]
        home_wp.y_long      = waypoints_gps[0][1]
        home_wp.z_alt       = 0.0
        wps.append(home_wp)

        for lat, lon, alt in waypoints_gps:
            wp              = Waypoint()
            wp.frame        = Waypoint.FRAME_GLOBAL_REL_ALT
            wp.command      = 16    # NAV_WAYPOINT
            wp.is_current   = False
            wp.autocontinue = True
            wp.param1       = 0.0   # hold time
            wp.param2       = 15.0  # acceptance radius (m) — wide for fixed-wing
            wp.param3       = 0.0
            wp.param4       = float('nan')
            wp.x_lat        = lat
            wp.y_long       = lon
            wp.z_alt        = float(alt)
            wps.append(wp)

        if n_laps != 1:
            jump_wp             = Waypoint()
            jump_wp.frame       = Waypoint.FRAME_MISSION
            jump_wp.command     = 177   # DO_JUMP
            jump_wp.is_current  = False
            jump_wp.autocontinue= True
            jump_wp.param1      = 1.0                               # jump to wp index 1
            jump_wp.param2      = float(max(-1, n_laps - 1))        # repeat count (-1 = infinite)
            wps.append(jump_wp)

        req             = WaypointPush.Request()
        req.start_index = 0
        req.waypoints   = wps

        result = [False]
        event  = threading.Event()

        def cb(fut):
            try:    result[0] = fut.result().success
            except Exception as e: self.get_logger().error(f'upload_circuit_mission: {e}')
            event.set()

        self.client_waypoint_push.call_async(req).add_done_callback(cb)
        event.wait(timeout=5.0)
        self.get_logger().info(f'upload_circuit_mission: success={result[0]} n_wps={len(waypoints_gps)} n_laps={n_laps}')
        return result[0]


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/get_position')
class GetPosition(Resource):
    @flask_api.doc(description="Get the position of the drone")
    def get(self):
        if command_publisher.current_pose is not None:
            p = command_publisher.current_pose
            return jsonify({'x': p.position.x, 'y': p.position.y, 'z': p.position.z,
                            'qx': p.orientation.x, 'qy': p.orientation.y, 'qz': p.orientation.z, 'qw': p.orientation.w})
        flask_api.abort(404, "No position data available from /mavros/local_position/pose")


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/get_velocity_gps')
class GetVelocityGPS(Resource):
    @flask_api.doc(description="Get the GPS velocity of the drone")
    def get(self):
        if command_publisher.current_velocity is not None:
            v = command_publisher.current_velocity
            return jsonify({'linear_x': v.linear.x, 'linear_y': v.linear.y, 'linear_z': v.linear.z,
                            'angular_x': v.angular.x, 'angular_y': v.angular.y, 'angular_z': v.angular.z})
        flask_api.abort(404, "No velocity data available")


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/get_velocity')
class GetVelocity(Resource):
    @flask_api.doc(description="Get the velocity of the drone")
    def get(self):
        if command_publisher.current_velocity is not None:
            v = command_publisher.current_velocity
            return jsonify({'linear_x': v.linear.x, 'linear_y': v.linear.y, 'linear_z': v.linear.z,
                            'angular_x': v.angular.x, 'angular_y': v.angular.y, 'angular_z': v.angular.z})
        flask_api.abort(404, "No velocity data available")


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/set_velocity')
class SetVelocity(Resource):
    @flask_api.doc(description="Set the velocity of the drone")
    @flask_api.expect(flask_api.model('SetVelocity', {
        'linear_x':  fields.Float(required=False, default=0.0),
        'linear_y':  fields.Float(required=False, default=0.0),
        'linear_z':  fields.Float(required=False, default=0.0),
        'angular_x': fields.Float(required=False, default=0.0),
        'angular_y': fields.Float(required=False, default=0.0),
        'angular_z': fields.Float(required=False, default=0.0),
    }))
    def post(self):
        c = flask_api.payload
        data = [dct_command_id['set_velocity'],
                c.get('linear_x', 0.0), c.get('linear_y', 0.0), c.get('linear_z', 0.0),
                c.get('angular_x', 0.0), c.get('angular_y', 0.0), c.get('angular_z', 0.0)]
        command_publisher.publish_command(data)
        return {'status': 'command sent', 'data': data}


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/set_velocity_by_optical_error')
class SetVelocityByOpticalError(Resource):
    @flask_api.doc(description="Set the optical error to PID")
    @flask_api.expect(flask_api.model('SetVelocityByOpticalError', {
        'error_fwd': fields.Float(required=False, default=0.0),
        'error_ver': fields.Float(required=False, default=0.0),
        'error_hor': fields.Float(required=False, default=0.0),
    }))
    def post(self):
        c = flask_api.payload
        data = [dct_command_id['set_velocity_by_optical_error'],
                c.get('error_fwd', 0.0), c.get('error_ver', 0.0), c.get('error_hor', 0.0)]
        command_publisher.publish_command(data)
        return {'status': 'command sent', 'data': data}


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/set_position')
class SetPosition(Resource):
    @flask_api.doc(description="Set the position and orientation of the drone")
    @flask_api.expect(flask_api.model('SetPosition', {
        'position':    fields.List(fields.Float, required=True, default=[0.0, 0.0, 0.0]),
        'orientation': fields.List(fields.Float, required=True, default=[0.0, 0.0, 0.0, 1.0])
    }))
    def post(self):
        c = flask_api.payload
        data = [dct_command_id['set_position']] + c.get('position', [0.0, 0.0, 0.0]) + c.get('orientation', [0.0, 0.0, 0.0, 1.0])
        command_publisher.publish_command(data)
        return {'status': 'command sent', 'data': data}


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/set_empty_queue')
class SetEmptyQueue(Resource):
    @flask_api.doc(description="Clear the drone's command queue")
    def post(self):
        data = [dct_command_id['set_empty_queue']]
        command_publisher.publish_command(data)
        return {'status': 'command sent', 'data': data}


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/set_orbit_0')
class SetOrbit0(Resource):
    @flask_api.doc(description="Set orbit mode 0")
    @flask_api.expect(flask_api.model('SetOrbit0', {'velocity': fields.Float(required=True, default=1.0), 'period': fields.Float(required=True, default=5.0)}))
    def post(self):
        c = request.json
        data = [dct_command_id['set_orbit_0'], c.get('velocity', 1.0), c.get('period', 5.0)]
        command_publisher.publish_command(data)
        return {'status': 'command sent', 'data': data}


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/set_orbit_8')
class SetOrbit8(Resource):
    @flask_api.doc(description="Set orbit mode 8")
    @flask_api.expect(flask_api.model('SetOrbit8', {'velocity': fields.Float(required=True, default=1.0), 'period': fields.Float(required=True, default=5.0)}))
    def post(self):
        c = request.json
        data = [dct_command_id['set_orbit_8'], c.get('velocity', 1.0), c.get('period', 5.0)]
        command_publisher.publish_command(data)
        return {'status': 'command sent', 'data': data}


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/set_config')
class SetConfig(Resource):
    @flask_api.doc(description="Set the config")
    def post(self):
        c = request.json
        data = [dct_command_id['set_config'],
                c.get('v_max', 1.0), c.get('v_rpm_max', 1.0),
                c.get('cycles_linear_accel', 0.0), c.get('cycles_angular_accel', 0.0)]
        command_publisher.publish_command(data)
        return {'status': 'command sent', 'data': data}


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/set_mode')
class SetModeResource(Resource):
    @flask_api.doc(description="Set the flight mode")
    @flask_api.expect(flask_api.model('SetMode', {'mode': fields.String(required=True, default='GUIDED')}))
    def post(self):
        mode = request.json.get('mode', 'GUIDED')
        if command_publisher.set_mode(mode):
            return {'status': 'mode set', 'mode': mode}
        return {'status': 'failed to set mode', 'mode': mode}, 500


# ----------------------------------------------------------------------------------------------------------------------
@app.route('/lap_id', methods=['GET'])
def get_lap_id():
    return jsonify({'lap_id': command_publisher.current_lap_id})

# ----------------------------------------------------------------------------------------------------------------------
@app.route('/set_lap_id', methods=['POST'])
def set_lap_id():
    command_publisher.current_lap_id = int(request.json.get('lap_id', 0))
    return jsonify({'status': 'ok', 'lap_id': command_publisher.current_lap_id})
# ----------------------------------------------------------------------------------------------------------------------
@app.route('/takeoff', methods=['GET', 'POST'])
def takeoff():
    content  = request.json or {}
    altitude = content.get('altitude', 10.0)
    command_publisher.takeoff_async(altitude)
    return jsonify({'status': 'takeoff initiated'})


@app.route('/land', methods=['POST'])
def land():
    command_publisher.land_async()
    return jsonify({'status': 'landing initiated'})


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/arm')
class Arm(Resource):
    @flask_api.doc(description="Arm the drone")
    def post(self):
        if command_publisher.arm():
            return {'status': 'arming initiated'}
        return {'status': 'failed to arm'}, 500


@app.route('/disarm', methods=['GET', 'POST'])
def disarm():
    command_publisher.disarm_async()
    return jsonify({'status': 'disarm initiated'})


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/get_mavros_state')
class GetMavrosState(Resource):
    @flask_api.doc(description="Get the current MAVROS state")
    def get(self):
        if command_publisher.mavros_state is not None:
            s = command_publisher.mavros_state
            return jsonify({'connected': s.connected, 'armed': s.armed, 'mode': s.mode,
                            'guided': s.guided, 'system_status': s.system_status})
        flask_api.abort(404, "State unavailable")


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/upload_landing_mission')
class UploadLandingMission(Resource):
    @flask_api.doc(description="Push NAV_LAND@home so RTL_AUTOLAND=2 executes a proper flare approach (wing only)")
    def post(self):
        if not IS_WING:
            return {'status': 'error', 'message': 'wing only'}, 400
        if command_publisher.home_position is None:
            return {'status': 'error', 'message': 'home position not available yet'}, 503
        if command_publisher.upload_landing_mission():
            return {'status': 'ok'}
        return {'status': 'error', 'message': 'WaypointPush failed'}, 500


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/upload_circuit_mission')
class UploadCircuitMission(Resource):
    @flask_api.doc(description="Upload looping NAV_WAYPOINT circuit for AUTO mode (wing only)")
    def post(self):
        if not IS_WING:
            return {'status': 'error', 'message': 'wing only'}, 400
        data = request.get_json()
        waypoints_gps = [(w['lat'], w['lon'], w['alt']) for w in data['waypoints']]
        n_laps = int(data.get('n_laps', 1))
        if command_publisher.upload_circuit_mission(waypoints_gps, n_laps=n_laps):
            return {'status': 'ok'}
        return {'status': 'error', 'message': 'WaypointPush failed'}, 500


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/get_mission_state')
class GetMissionState(Resource):
    @flask_api.doc(description="Get the current mission state")
    def get(self):
        if command_publisher.mission_state is not None:
            return jsonify(command_publisher.mission_state)
        flask_api.abort(404, "Mission state unavailable")


# ----------------------------------------------------------------------------------------------------------------------
@flask_api.route('/health_check')
class HealthCheck(Resource):
    @flask_api.doc(description="Check if the server is alive")
    def get(self):
        return {"status": "OK"}


# ----------------------------------------------------------------------------------------------------------------------
def ros2_thread():
    rclpy.init()
    global command_publisher
    command_publisher = NodeFlaskWrapper()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(command_publisher)
    try:
        executor.spin()
    finally:
        command_publisher.destroy_node()
        rclpy.shutdown()


# ----------------------------------------------------------------------------------------------------------------------
if __name__ == '__main__':
    print('┌────────────────┐')
    print(f'│  ROS2 wrapper  │  {"wing" if IS_WING else "quad"}')
    print('└────────────────┘')
    threading.Thread(target=ros2_thread).start()
    serve(app, host='0.0.0.0', port=5000)
