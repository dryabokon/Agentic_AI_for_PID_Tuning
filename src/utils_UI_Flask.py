import numpy
import cv2
import sys
import time
import logging
import threading
from flask import Flask, render_template, Response, request
from werkzeug.serving import make_server
import socket
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)
#----------------------------------------------------------------------------------------------------------------------
sys.path.append('./tools')
#----------------------------------------------------------------------------------------------------------------------
import tools_draw_numpy
#----------------------------------------------------------------------------------------------------------------------
class WebApp:
    def __init__(self,config):
        self.stop_event  = threading.Event()
        self.folder_out = './output/'
        self.config = config
        self.is_config_updated = False

        self.app = Flask(__name__)
        self.app.logger.disabled = True
        self.target_fps = 10
        self.image = numpy.full((480, 640, 3), 127, dtype=numpy.uint8)
        self.setup_routes()
        self._key_lock = threading.Lock()
        self.key = None
        self.sidebar_visible = True
        self.console = None           # the operator console (utils_console.py), set by the experiment
        return
#----------------------------------------------------------------------------------------------------------------------
    def press(self, key, command=None):
        # a button of the page: in a console run it is the console's command, in a fixed run the key it always was
        if command is not None and self.console is not None and self.console.live:
            self.console.command(command, {}, 'operator')
        elif key is not None:
            with self._key_lock:
                self.key = key
        return
#----------------------------------------------------------------------------------------------------------------------
    def setup_routes(self):
        @self.app.route('/')
        def index():
            return render_template('index.html')
#----------------------------------------------------------------------------------------------------------------------
        @self.app.route('/video_feed')
        def video_feed():
            return Response(self.gen_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')
#----------------------------------------------------------------------------------------------------------------------
        @self.app.route('/button_takeoff', methods=['POST'])
        def button_takeoff():
            self.press(None, 'takeoff')       # a fixed run takes off by itself; the key t is the target's speed
            return 'Success', 200
    # ----------------------------------------------------------------------------------------------------------------------
        @self.app.route('/button_mission1', methods=['POST'])
        def button_mission1():
            self.press('m', 'follow')
            return 'Success', 200
        # ----------------------------------------------------------------------------------------------------------------------
        @self.app.route('/button_land', methods=['POST'])
        def button_land():
            self.press('l', 'land')
            return 'Success', 200
        # ----------------------------------------------------------------------------------------------------------------------
        @self.app.route('/button_stop', methods=['POST'])
        def button_stop():
            self.press('Clear', 'hold')
            return 'Success', 200
        # ----------------------------------------------------------------------------------------------------------------------
        @self.app.route('/button_home', methods=['POST'])
        def button_home():
            self.press('h', 'return_home')
            return 'Success', 200
    # ----------------------------------------------------------------------------------------------------------------------
        @self.app.route('/toggle_sidebar', methods=['POST'])
        def toggle_sidebar():
            self.sidebar_visible = not self.sidebar_visible
            return {'status': 'success', 'visible': self.sidebar_visible}
    # ----------------------------------------------------------------------------------------------------------------------
        @self.app.route('/key_press', methods=['POST'])
        def key_press():
            with self._key_lock:
                self.key = request.form.get('key')
            if self.key == 'Escape' or self.key == 'esc':
                pass

            return 'Success', 200
    # ----------------------------------------------------------------------------------------------------------------------
        @self.app.route('/slider_update_v_max',methods=['POST'])
        def slider_update_v_max():
            self.config.v_max = float(request.json.get('value'))
            self.is_config_updated = True
            return 'Success', 200
    # ----------------------------------------------------------------------------------------------------------------------
        @self.app.route('/slider_update_v_rpm_max', methods=['POST'])
        def slider_update_v_rpm_max():
            self.config.v_rpm_max = float(request.json.get('value'))
            self.is_config_updated = True
            return 'Success', 200
        # ----------------------------------------------------------------------------------------------------------------------
        @self.app.route('/update_do_detection', methods=['POST'])
        def update_do_detection():
            self.config.do_detection = (request.json.get('enabled'))
            self.is_config_updated = True
            return 'Success', 200
        # ----------------------------------------------------------------------------------------------------------------------
        @self.app.route('/get_config', methods=['GET'])
        def get_config():
            return {'v_max': self.config.v_max,'v_rpm_max':self.config.v_rpm_max,'do_detection':self.config.do_detection}
        # ----------------------------------------------------------------------------------------------------------------------
    def get_key(self):
        with self._key_lock:
            result = self.key
            self.key = None
        return result
    # ----------------------------------------------------------------------------------------------------------------------
    def get_config(self):
        return self.config
    # ----------------------------------------------------------------------------------------------------------------------
    def config_updated(self):
        return self.is_config_updated
    # ----------------------------------------------------------------------------------------------------------------------
    def clear_config_update_status(self):
        self.is_config_updated = False
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def print_debug_info(self,image, dct_status):
        font_size = 24
        clr_bg = (192, 192, 192) if image[:200, :200].mean() > 192 else (64, 64, 64)
        color_fg = (32, 32, 32) if image[:200, :200].mean() > 192 else (192, 192, 192)
        space = font_size + 2
        image = tools_draw_numpy.draw_text(image, '%.1f fps' % self.fps,(0, space * 1), color_fg=color_fg,clr_bg=clr_bg, font_size=font_size)

        for i,k in enumerate(list(dct_status.keys())):
            image = tools_draw_numpy.draw_text(image, k + ' : ' + str(dct_status[k]), (0, space * (i + 2)), color_fg=color_fg,clr_bg=clr_bg, font_size=font_size)

        return image
# ----------------------------------------------------------------------------------------------------------------------
    def gen_frames(self):

        self.fps = 0
        self.frame_id = 0
        self.start_frame, self.start_time = 0, time.time()
        while not self.stop_event.is_set():
            time.sleep(0.01)
            image = self.image if self.image is not None else tools_draw_numpy.random_noise(480, 640, (128, 128, 128))
            yield (b'--frame\r\n'b'Content-Type: image/jpeg\r\n\r\n' + cv2.imencode('.jpg', image)[1].tobytes() + b'\r\n')
    # ----------------------------------------------------------------------------------------------------------------------
    def run_web_server(self):
        self._server = make_server('0.0.0.0', int(getattr(self.config, 'ui_port', 8509)), self.app,threaded=True)
        self._server.serve_forever()
    # ----------------------------------------------------------------------------------------------------------------------
    def run_web_server_old(self):
        self.app.run(host='0.0.0.0', port=8509, debug=False)
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def get_local_ip(self):
        ip = '127.0.0.1'
        # s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # try:
        #     s.connect(("8.8.8.8", 80))
        #     ip = s.getsockname()[0]
        # finally:
        #     s.close()
        return ip
    # ----------------------------------------------------------------------------------------------------------------------
    def get_connection_string(self):
        return f'http://{self.get_local_ip()}:{int(getattr(self.config, "ui_port", 8509))}/'
    # ----------------------------------------------------------------------------------------------------------------------
    def set_image(self,image):
        self.image = image
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def stop(self):
        self.stop_event.set()  # stops gen_frames loop
        if hasattr(self, "_server"):
            self._server.shutdown()  # stops the HTTP server
# ----------------------------------------------------------------------------------------------------------------------
