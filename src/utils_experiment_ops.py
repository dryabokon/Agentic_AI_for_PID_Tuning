# ----------------------------------------------------------------------------------------------------------------------
import shutil
import numpy
import pandas as pd
import time
import os
import copy
import datetime
import threading
# ----------------------------------------------------------------------------------------------------------------------
import tools_IO
import tools_heartbeat
import tools_DF
import tools_time_profiler
# ----------------------------------------------------------------------------------------------------------------------
import utils_grabber_GL
# ----------------------------------------------------------------------------------------------------------------------
import utils_PID_01_interpolation, utils_PID_05_follow
import utils_controller_ros2_flask_client, utils_controller_native
import utils_planner_path
import utils_planner_mission_3d
import utils_planner_mission_2d
import utils_UI_Flask
import utils_console, utils_console_agent
from utils_missions import MissionManager
# ----------------------------------------------------------------------------------------------------------------------
import utils_video_saver
# ----------------------------------------------------------------------------------------------------------------------
class Experimentor():
    def __init__(self, folder_runs, config, pid_params):
        self.config = config
        self.pid_params = pid_params
        self.folder_runs = folder_runs
        self.folder_output_current_experiment = None
        self.config.folder_out = self.folder_output_current_experiment

        self.position, self.orientation_q = None, None
        self.positions, self.yaws = [], []
        self.target_current = None
        self.target_prev = None
        self.targets = []
        self.ROIs = []
        self.df_det_frame_empty = pd.DataFrame({'class_ids': [], 'class_name': [], 'track_id': [], 'lifetime': [], 'x1': [], 'y1': [], 'x2': [], 'y2': [],'conf': []})
        self._df_buffer = []

        self.HB = tools_heartbeat.tools_HB()
        self.TP = tools_time_profiler.Time_Profiler(verbose=False)

        self.H, self.W = None, None

        self.stop_event_SITL_grabber = threading.Event()
        self.interrupt = False        # set by the operator console: the flight loop being flown returns
        self.console_mode = False     # True in a --mission console run: the console leads the flight, a landing does not end it

        self.prepare_output_folder()
        self.setup_experiment()
        self.n_queue = 0

        self.df_det_frame = self.df_det_frame_empty

        self.takeoff_time_start = None
        self.takeoff_Z_start = None
        self.landing_time_start = None
        self.popup_message = None
        self.popup_message_lifetime = 0
        self.should_be_closed = False

        self.do_debug_info = True
        self.do_follow_me = False
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def setup_experiment(self):

        self.config.folder_out = self.folder_output_current_experiment
        self.Grabber_SITL = self.setup_grabber_SITL()
        self.PID = None

        if str(self.config.connection_flight_controller).lower() in ('none', ''):      # --connection_flight_controller none: the native controller
            self.config.connection_flight_controller = None
        if self.config.connection_flight_controller is not None and utils_controller_ros2_flask_client.Controller_ROS2_Flask(self.config.connection_flight_controller, None).is_available:
            self.Controller = utils_controller_ros2_flask_client.Controller_ROS2_Flask(self.config.connection_flight_controller, PX4_Airsim_sync=False)
        else:
            self.Controller = utils_controller_native.Controller_Native(self.init_PID(), self.Grabber_SITL,self.folder_output_current_experiment,do_save_log=False)

        self.Grabber_SITL.controller_name = self.Controller.name
        threading.Thread(target=self.callback_update_Grabber_SITL).start()

        self.PathPlanner = utils_planner_path.PathPlanner(self.Controller, self.config)

        self.MissionPlanner3D = utils_planner_mission_3d.MissionPlanner(self.Controller,self.config)
        self.MissionPlanner2D = utils_planner_mission_2d.MissionPlanner(self.Controller,self.config,self.pid_params)

        self.UI = None

        self.UI = utils_UI_Flask.WebApp(self.config)
        self.Console = utils_console.Console(self, places_file=utils_console.PLACES)
        self.Agent = utils_console_agent.Agent(self.Console, prompt_path=utils_console_agent.PROMPT,
                                               tools=utils_console_agent.TOOLS)
        utils_console.install(self.UI.app, self.Console, self.Agent)      # its routes, before the server starts
        self.UI.console = self.Console
        threading.Thread(target=self.UI.run_web_server).start()
        print('[  UI   ] webapp:', self.UI.get_connection_string())
        print('[  UI   ] console:', self.UI.get_connection_string() + 'console')

        if self.config.do_save_video:
            self.Saver = utils_video_saver.utils_video_saver(self.folder_output_current_experiment)
        else:
            self.Saver = None

        self.MissionManager = MissionManager(parent=self)
        self.print_summary()
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def print_summary(self):
        drone_type = getattr(self.config, 'SITL_target_object_name', 'Quad').capitalize()
        perception_type = 'GT' if not getattr(self.config, 'do_detection', False) else 'YOLO'
        
        algorithm_type = 'Visual PID, following at %g m' % getattr(self.config, 'follow_distance_m', 30.0)

        df_summary = pd.DataFrame({
            'ID': [self.folder_output_current_experiment.rstrip('/').split('/')[-1]],
            'Controller': [self.Controller.name],
            'Drone': [drone_type],
            'Perception': [perception_type],
            'Algorithm': [algorithm_type]
        }).T
        print(tools_DF.prettify(df_summary, showheader=False))
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def init_PID(self):
        pid_name = getattr(self.config, 'PID_name', 'follow').lower()
        if pid_name == 'interpolation':
            PID = utils_PID_01_interpolation.PID_Controller(self.config)
        else:
            PID = utils_PID_05_follow.PID_Follow(self.config, self.pid_params)
        return PID
    # ----------------------------------------------------------------------------------------------------------------------
    def setup_grabber_SITL(self, do_rtsp=False):
        G = utils_grabber_GL.Grabber_GL(self.config, do_rtsp)
        return G
    # ----------------------------------------------------------------------------------------------------------------------
    def callback_update_Grabber_SITL(self):

        if self.Grabber_SITL.name == 'Grabber GL':
            self.start_target()

        if self.Grabber_SITL is not None:

            time.sleep(0.5)
            while not self.stop_event_SITL_grabber.is_set():
                time.sleep(0.01)
                self.position, self.orientation_q = self.Controller.get_position()
                if self.Grabber_SITL is not None and self.position is not None:
                    self.Grabber_SITL.set_pose(self.position, self.orientation_q)

                target_pos = self.Controller_Target.get_position()[0]
                if self.Grabber_SITL is not None and target_pos is not None:
                    self.Grabber_SITL.set_pose_target(target_pos)

            self.Controller_Target.stop()

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def start_target(self):
        config = copy.deepcopy(self.config)
        config.tol_reach_dist_meters = 0.25
        config.v_max = self.config.v_max_target
        self.Controller_Target = utils_controller_native.Controller_Native(utils_PID_01_interpolation.PID_Controller(config), None, None,do_save_log=False)
        self.PathPlanner_Target = utils_planner_path.PathPlanner(self.Controller_Target, self.config)
        if self.config.circuit_target is not None:
            self.reset_target()
        else:
            self.target_current = numpy.array([self.config.SITL_target_X, self.config.SITL_target_Y, self.config.SITL_target_Z])
            self.targets.append(self.target_current)
            self.PathPlanner_Target.clear_mission()

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def reset_target(self,target_xyz=None,rotate_deg=0.0):
        if self.Grabber_SITL.name != 'Grabber GL':
            return

        target_xyz = (self.config.SITL_target_X, self.config.SITL_target_Y, self.config.SITL_target_Z) if target_xyz is None else target_xyz
        self.Controller_Target.set_velocity((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))      # a velocity a hand left (steer_target)
        self.Controller_Target.teleport(target_xyz,(0, 0, 0, 1.0))
        self.Controller_Target.set_empty_queue()
        self.PathPlanner_Target.clear_mission()
        self.targets = []

        if self.config.circuit_target=='eight':
            self.PathPlanner_Target.set_mission_eight(R=150, N=32, Z=self.config.SITL_target_Z, dynamic_orientation=True,z_variance=0.5, n_repeat=10,orientation_bias_deg=0.0)
        elif self.config.circuit_target=='clover':
            self.PathPlanner_Target.set_mission_clover(R=120, N=32, Z=self.config.SITL_target_Z, dynamic_orientation=True,z_variance=0.5, n_repeat=10,orientation_bias_deg=0.0,rotate_deg=rotate_deg)
        else:
            df = pd.read_csv(self.config.patch_path(self.config.circuit_target), header=None)
            self.Controller_Target.teleport(numpy.array([self.config.SITL_target_X, self.config.SITL_target_Y, self.config.SITL_target_Z]),(0, 0, 0, 1.0))
            p, o = self.Controller_Target.get_position()
            self.PathPlanner_Target.set_mission_custom(df.values[:, :3], 10, p, o, dynamic_orientation=True,orientation_bias_deg=0, nord_orientation=True)
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def steer_target(self, velocity_xy):
        # the operator console's hand on the target (the red player): its circuit is dropped and it flies this velocity
        # (east, north, m/s) at its height until told another; reset_target puts it back on its circuit
        if self.Grabber_SITL.name != 'Grabber GL':
            return
        self.Controller_Target.set_empty_queue()
        self.PathPlanner_Target.clear_mission()
        self.Controller_Target.set_velocity((float(velocity_xy[0]), float(velocity_xy[1]), 0.0), (0.0, 0.0, 0.0))
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def update_target_speed(self, do_increase=True):
        config = self.Controller_Target.PID.config
        config.v_max = min(config.v_max + 0.5, 20.0) if do_increase else max(config.v_max - 0.5, 0.2)
        self.Controller_Target.update_config(config)
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def close_experiment(self):

        self.Controller.stop()

        if self.UI is not None:
            self.UI.stop()

        self.stop_event_SITL_grabber.set()

        if self.Saver is not None:
            self.Saver.save_captured_video()

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def prepare_output_folder(self, recover_last_experiment=False):
        if not os.path.exists(self.folder_runs):
            os.mkdir(self.folder_runs)

        if recover_last_experiment:
            self.folder_output_current_experiment = tools_IO.get_sub_folder_from_folder(self.folder_runs)[-1]
        else:
            self.folder_output_current_experiment = tools_IO.get_next_folder_out(self.folder_runs)
            os.mkdir(self.folder_output_current_experiment)

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def construct_report(self):
        print('Constructing report ...')

        df_det_frame_global = pd.concat(self._df_buffer, ignore_index=True) if self._df_buffer else pd.DataFrame([])
        df_det_frame_global.to_csv(self.folder_output_current_experiment + 'df_track2.csv', index=False,header=True, float_format='%.2f')

        with open(self.folder_output_current_experiment + 'df_config.csv', 'w') as f:
            df_config = pd.DataFrame([(k, v) for k, v in zip(*self.config.get_keys_values()) if k != 'parser'],columns=['param', 'value'])
            f.write(tools_DF.prettify(df_config))

        self.config.save_as_python_script(self.folder_output_current_experiment + 'config.py',class_name='cnfg_experiment')
        self.MissionPlanner2D.save_log()

        # Save print_summary() insights to a summary.txt file and print to console
        import utils_experiment_analysis
        import contextlib
        import io
        try:
            analyzer = utils_experiment_analysis.ExperimentAnalyzer(self.folder_runs)
            summary_io = io.StringIO()
            with contextlib.redirect_stdout(summary_io):
                analyzer.print_summary(folder=self.folder_output_current_experiment)
            summary_text = summary_io.getvalue()
            
            # Print to console
            print(summary_text)
            
            # Save to summary.txt on disk
            summary_file = os.path.join(self.folder_output_current_experiment, 'summary.txt')
            with open(summary_file, 'w') as f:
                f.write(summary_text)
            print(f"Saved experiment insights to {summary_file}")
        except Exception as e:
            print(f"Warning: Failed to save summary insights to disk: {e}")

        self.MissionPlanner2D.PID.reset()
        self.MissionPlanner2D.PID.pid_params.save_as_python_script(self.folder_output_current_experiment + 'PID_params.py',class_name='pid_params')

        if hasattr(self.config, 'circuit') and self.config.circuit is not None and os.path.isfile(self.config.circuit):
            shutil.copy(self.config.circuit, self.folder_output_current_experiment + 'circuit.csv')

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def grab_frame(self):
        image = self.Grabber_SITL.get_frame()
        if image is not None and self.config.do_detection:
            self.MissionPlanner2D.H, self.MissionPlanner2D.W = image.shape[:2]

        return image.copy() if image is not None else None
    # ----------------------------------------------------------------------------------------------------------------------
    def grab_rect(self, for_yolo=True):
        rect = self.Grabber_SITL.get_rect()
        if rect is None: return None
        left = max(0.0, min(rect[:, 0]))
        top = max(0.0, min(rect[:, 1]))
        right = min(float(self.Grabber_SITL.W), max(rect[:, 0]))
        bottom = min(float(self.Grabber_SITL.H), max(rect[:, 1]))
        if left >= right or top >= bottom:
            return None

        if self.position is not None and self.orientation_q is not None and self.target_current is not None:
            q = self.PathPlanner.evaluate_orientation(self.position,self.target_current)
            diff = self.PathPlanner.to_euler(q)[2] - self.PathPlanner.to_euler(self.orientation_q)[2]
            diff = (diff + numpy.pi) % (2 * numpy.pi) - numpy.pi
            if abs(diff) > numpy.pi/2:
                return None

        if for_yolo:
            left, top, right, bottom = left / self.Grabber_SITL.W, top / self.Grabber_SITL.H, right / self.Grabber_SITL.W, bottom / self.Grabber_SITL.H

        return left, top, right, bottom
    # ----------------------------------------------------------------------------------------------------------------------
    def process_frame_gt(self):

        rect = None

        if self.target_current is not None:
            rect = self.grab_rect(for_yolo=False)
            # q1 = self.PathPlanner.evaluate_orientation(self.position,self.target_current)
            # yaw1 = self.PathPlanner.to_euler(q1)[2]
            # yaw2 = self.PathPlanner.to_euler(self.orientation_q)[2]
            # if abs(yaw1-yaw2)>numpy.pi/2:
            #     rect = None

        if rect is None:
            return None

        x1, y1, x2, y2 = rect
        df_det_frame = pd.DataFrame({'class_name': ['target'], 'track_id': [0], 'lifetime': [1], 'class_ids': [0], 'x1': [x1], 'y1': [y1],'x2': [x2], 'y2': [y2], 'conf': [1.0]})
        df_det_frame['frame_id'] = int(self.HB.get_frame_id())
        df_det_frame['time'] = time.time()
        df_det_frame['time'] = df_det_frame['time'].apply(
            lambda x: (datetime.datetime.fromtimestamp(x).strftime('%H:%M:%S.%f'))[:-4])

        return df_det_frame
    # ----------------------------------------------------------------------------------------------------------------------
    def process_key(self, key):
        self.Console.pump()           # the operator console's commands that are done at once, every frame
        if key is None: return
        self.UI.is_config_updated = True

        if key in ['Escape', 'esc']:
            self.do_follow_me = False
            self.should_be_closed = True

        if key == 'i': self.do_debug_info = not self.do_debug_info
        if key == 'h': self.MissionManager.fly_home()
        if key == 'l': self.MissionManager.fly_land()

        yaw_rate = self.config.v_rpm_max * numpy.pi / 30
        if key == 'V': self.config.v_max = min(self.config.v_max + 0.1, 20.0); self.MissionPlanner2D.update_config(self.config)
        if key == 'v': self.config.v_max = max(self.config.v_max - 0.1, 0.2);  self.MissionPlanner2D.update_config(self.config)

        if key == 'T': self.update_target_speed(do_increase=True)
        if key == 't': self.update_target_speed(do_increase=False)
        if key == 'r': self.reset_target()
        if key == 'Clear':
            self.do_follow_me = False
            self.MissionManager.stop_all()
            self.PathPlanner.stop()
            self.MissionPlanner2D.deactivate()
            self.MissionPlanner2D.update_config(self.config)
            self.Controller.update_config(self.config)
        if key == 'b': self.config.BEV_mode = None if self.config.BEV_mode is not None else 'dynamic'
        if key == 'B': self.config.BEV_mode = 'dynamic' if self.config.BEV_mode == 'static' else 'static'
        if key == 'n': self.config.do_visual_error_log = not self.config.do_visual_error_log
        if key == 'a': self.Controller.set_velocity((0, 0, 0), (0, 0, -yaw_rate))
        if key == 'd': self.Controller.set_velocity((0, 0, 0), (0, 0, +yaw_rate))
        if key == 'w': self.config.cam_pitch_deg += 5; self.Grabber_SITL.cam_pitch_deg = self.config.cam_pitch_deg
        if key == 's': self.config.cam_pitch_deg -= 5; self.Grabber_SITL.cam_pitch_deg = self.config.cam_pitch_deg
        if key == '4': self.MissionManager.set_mission_by_name(self.MissionManager.RECT, R=self.config.height_abs_BEV / 5, n_laps=1, dynamic_orientation=True, orientation_bias_deg=0)
        if key == '8': self.MissionManager.set_mission_by_name(self.MissionManager.EIGHT, R=self.config.height_abs_BEV / 5, n_laps=1, dynamic_orientation=True, orientation_bias_deg=0)
        if key == 'm':
            self.PathPlanner.stop()
            self.MissionPlanner2D.activate(self.MissionPlanner2D.mode_rotate_at_position, mission_min_duration=45, mission_max_duration=60 * 10)
            self.do_follow_me = True
            self.do_party = False
        if key == 'M':
            self.PathPlanner.stop()
            self.MissionPlanner2D.activate(self.MissionPlanner2D.mode_rotate_at_position, mission_min_duration=45, mission_max_duration=60 * 10)
            self.do_follow_me = True
            self.do_party = True

        if key in ['PageUp', 'PageDown', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight']:
            if not self.do_follow_me:
                self.MissionPlanner2D.deactivate()
                movement = numpy.array([0.0, 0.0, 0.0])
                self.MissionPlanner2D.update_config(self.config)
                self.Controller.update_config(self.config)
                if   key == 'PageUp'    : movement = numpy.array([0.0, 0.0, +self.config.v_max])
                elif key == 'PageDown'  : movement = numpy.array([0.0, 0.0, -self.config.v_max])
                elif key == 'ArrowUp'   : movement = numpy.array([+self.config.v_max, 0.0, 0.0])
                elif key == 'ArrowDown' : movement = numpy.array([-self.config.v_max, 0.0, 0.0])
                elif key == 'ArrowLeft' : movement = numpy.array([0.0, -self.config.v_max, 0.0])
                elif key == 'ArrowRight': movement = numpy.array([0.0, +self.config.v_max, 0.0])
                position, orientation_q = self.Controller.get_position()
                orientation_q = self.Controller.from_euler(0, 0, self.Controller.to_euler(orientation_q)[2])
                movement_world = self.Controller.to_euler_as_mat(orientation_q) @ movement
                self.Controller.set_velocity(movement_world, (0.0, 0.0, 0.0))

        return

