import sys
import os
import os.path
import time
from scipy.spatial.transform import Rotation
import cv2
from OpenGL.GL import *
import OpenGL.GL.shaders
import glfw
import numpy
import pyrr
import platform
import threading
# ----------------------------------------------------------------------------------------------------------------------
sys.path.append('../tools')
# ----------------------------------------------------------------------------------------------------------------------
import tools_system
import tools_wavefront
import tools_draw_numpy
import tools_console_color
import tools_image
import tools_render_GL
import tools_heartbeat
import tools_time_profiler
# ----------------------------------------------------------------------------------------------------------------------
class Grabber_GL(object):

    def __init__(self, config,do_rtsp=False):
        self.name = 'Grabber GL'
        self.config = config
        self.W, self.H = self.config.SITL_W, self.config.SITL_H
        self.HB = tools_heartbeat.tools_HB()
        self.TP = tools_time_profiler.Time_Profiler(verbose=False)
        self._lock = threading.Lock()
        self.mat_view = numpy.eye(4)

        self.verbose = True
        self.init_part1()
        self.init_part2()
        self.verbose = False

        if do_rtsp:
            self.do_RTSP()

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def init_part1(self):
        glfw.init()
        glfw.window_hint(glfw.VISIBLE, False)
        glfw.window_hint(glfw.CONTEXT_VERSION_MAJOR, 3)
        glfw.window_hint(glfw.CONTEXT_VERSION_MINOR, 3)
        glfw.window_hint(glfw.OPENGL_PROFILE, glfw.OPENGL_CORE_PROFILE)

        if platform.system() == 'Linux':
            glfw.window_hint(glfw.DOUBLEBUFFER, True)

        #glfw.window_hint(glfw.VISIBLE, True)
        self.window = glfw.create_window(self.W, self.H, "GL viewer", None, None)
        glfw.make_context_current(self.window)
        rndr = glGetString(GL_RENDERER)
        rndr = rndr.decode() if rndr is not None else 'CPU'
        device_colored = ('\033[92m' + rndr + '\033[0m' if 'gpu' in rndr.lower() else '\033[33m' + rndr + '\033[0m')
        if self.verbose:
            print('[GL Rndr] device:',device_colored)

        glViewport(0, 0, self.W, self.H)
        return

    # ----------------------------------------------------------------------------------------------------------------------
    def init_part2(self):
        self.controller_name = None
        self.bg_color = numpy.array([230, 220, 210, 1]) / 255

        self.cam_fov_deg = self.config.fov_deg
        self.cam_pitch_deg = self.config.cam_pitch_deg
        self.position, self.orientation_q = numpy.array([0, 0, 0]), numpy.array([0, 0, 0, 1])

        self.n_faces = 26000*9

        self.id = numpy.full(9 * self.n_faces, -1)
        self.cnt = 0
        self.iterator = 0

        self.color_offset = 3 * 3 * self.n_faces
        self.normal_offset = self.color_offset + 3 * 3 * self.n_faces
        self.texture_offset = self.normal_offset + 3 * 3 * self.n_faces
        self.data = numpy.full(self.texture_offset + 3 * 2 * self.n_faces, 0.0, dtype='float32')
        self.batches = []
        self.texture_cache = {}

        E = numpy.array([[-1, 0, 0], [0, -1, 0], [0, 0, -1]])
        self.M_obj_BEV = self.construct_transform(E, +0, +90, 0)
        self.M_obj     = self.construct_transform(E,+0, +90, 0,translate_x=self.config.SITL_home_X,translate_y=self.config.SITL_home_Z,translate_z=self.config.SITL_home_Y)
        self.object = self.init_object(self.config.SITL_obj_filename,M_obj = self.M_obj,target_object_name=self.config.SITL_target_object_name)

        self.textured = True

        self.__init_shader()
        self.bind_VBO()

        self.reset_view()

        self.clr_red = (0, 0, 200)
        self.clr_amber = (0, 140, 255)
        self.clr_blue = (213, 213, 171)
        self.clr_brown = (226, 230, 232)
        self.target_position = None
        self.prepare_for_animation()

        self.stop_rtsp_event = threading.Event()
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def from_euler(self, roll, pitch, yaw):return Rotation.from_euler('xyz', [roll, pitch, yaw]).as_quat()
    def to_euler(self,q):return Rotation.from_quat(q).as_euler('xyz')
    def to_euler_as_mat(self,q):return Rotation.from_quat(q).as_matrix()
    def rotate_vector(self,v, q):
        x, y, z, w = q
        q_vec = numpy.array([x, y, z])
        uv = numpy.cross(q_vec, v)
        uuv = numpy.cross(q_vec, uv)
        return v + 2.0 * (w * uv + uuv)
    # ----------------------------------------------------------------------------------------------------------------------
    def quaternion_multiply(self, q1, q2):
        x1, y1, z1, w1 = q1
        x2, y2, z2, w2 = q2
        return numpy.array([w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2, w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2])
    # ----------------------------------------------------------------------------------------------------------------------
    def construct_transform(self, E, rotate_X_deg, rotate_Y_deg, rotate_Z_deg, translate_x=0, translate_y=0,translate_z=0):
        P = numpy.eye(4)
        P[:3, :3] = numpy.array(E)
        P[3, :3] = [translate_x, translate_y, translate_z]

        rx = numpy.deg2rad(rotate_X_deg)
        ry = numpy.deg2rad(rotate_Y_deg)
        rz = numpy.deg2rad(rotate_Z_deg)

        cx, sx = numpy.cos(rx), numpy.sin(rx)
        cy, sy = numpy.cos(ry), numpy.sin(ry)
        cz, sz = numpy.cos(rz), numpy.sin(rz)

        Rx = numpy.array([[1, 0, 0, 0], [0, cx, -sx, 0], [0, sx, cx, 0], [0, 0, 0, 1]], dtype=numpy.float32)
        Ry = numpy.array([[cy, 0, sy, 0], [0, 1, 0, 0], [-sy, 0, cy, 0], [0, 0, 0, 1]], dtype=numpy.float32)
        Rz = numpy.array([[cz, -sz, 0, 0], [sz, cz, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], dtype=numpy.float32)

        M = P @ Rz @ Ry @ Rx
        return M
    # ----------------------------------------------------------------------------------------------------------------------
    def init_object(self,filename_obj,M_obj = None,target_object_name=None):

        if filename_obj is None:return None

        if not os.path.isfile(filename_obj):
            if self.verbose:
                print(tools_console_color.apply_style(f'Obj file not found: {filename_obj}',tools_console_color.dct_col_fg['red']))
            return None

        time_start = time.time()
        object = self.append_object(filename_obj,M_obj = M_obj,target_object_name=target_object_name)
        if self.verbose:
            print('[GL Rndr] loader: %.1f sec'%(time.time()-time_start))
        return object
    # ----------------------------------------------------------------------------------------------------------------------
    def upload_texture(self, filename_image):

        if filename_image is None or not os.path.exists(filename_image):
            return (0, False)

        if filename_image in self.texture_cache:
            return (self.texture_cache[filename_image], True)

        img = cv2.imread(filename_image)
        img = img[::-1]
        tex = glGenTextures(1)
        glBindTexture(GL_TEXTURE_2D, tex)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR)
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR)
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1)
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, img.shape[1], img.shape[0], 0,GL_RGB, GL_UNSIGNED_BYTE, img)
        self.texture_cache[filename_image] = tex
        return (tex, True)
    # ----------------------------------------------------------------------------------------------------------------------
    def append_object(self, filename_obj, M_obj=None,target_object_name=None):

        obj = tools_wavefront.ObjLoader(filename_obj, do_autoscale=False,target_object_name=target_object_name)

        obj.scale_mesh((1, 1, 1))
        if M_obj is not None: obj.transform_mesh(M_obj)

        current_tex, current_use = None, None
        batch_first = self.iterator // 3
        for idxv, idxn, idxt in zip(obj.idx_vertex, obj.idx_normal, obj.idx_texture):
            mat_idx = obj.dct_obj_id[idxv[0]]

            tex_path = obj.filename_texture[mat_idx] if len(obj.filename_texture) > 0 else None

            tex_id, use_tex = self.upload_texture(tex_path)

            if (tex_id != current_tex) or (use_tex != current_use):
                if current_tex is not None:
                    batch_count = (self.iterator // 3) - batch_first
                    self.batches.append((batch_first, batch_count, current_tex, current_use))
                    batch_first = self.iterator // 3
                current_tex, current_use = tex_id, use_tex

            clr = numpy.array(obj.mat_color[mat_idx])[[2, 1, 0]] if (
                        obj.mat_color[mat_idx] is not None) else numpy.array([0.75, 0.75, 0.75])

            self.data[self.iterator:self.iterator + 9] = obj.coord_vert[idxv].flatten()
            self.data[self.color_offset + self.iterator:self.color_offset + self.iterator + 9] = numpy.array([clr, clr, clr]).flatten()
            self.data[self.normal_offset + self.iterator:self.normal_offset + self.iterator + 9] = obj.coord_norm[idxn].flatten()
            self.data[self.texture_offset + self.iterator * 2 // 3: self.texture_offset + self.iterator * 2 // 3 + 6] = obj.coord_texture[idxt].flatten()
            self.id[self.iterator:self.iterator + 9] = self.cnt
            self.iterator += 9


        if current_tex is not None:
            batch_count = (self.iterator // 3) - batch_first
            self.batches.append((batch_first, batch_count, current_tex, current_use))

        self.cnt += 1

        return obj
    # ----------------------------------------------------------------------------------------------------------------------
    def __init_shader(self):

        vert_shader = """#version 330 core
            layout(location = 0) in vec3 position;
            layout(location = 1) in vec3 color;
            layout(location = 2) in vec3 vertNormal;
            layout(location = 3) in vec2 inTextureCoords;

            uniform mat4 transform, view, model, projection;
            uniform mat3 normalMatrix;

            out vec3 vColor;
            out vec3 vNormalVS;
            out vec2 vUV;

            void main()
            {
                // position
                vec4 posWS  = (model * transform) * vec4(position, 1.0);
                vec4 posVS  = view * posWS;
                gl_Position = projection * posVS;

                // normal to VIEW space (using pre-computed normal matrix)
                vNormalVS   = normalize(normalMatrix * vertNormal);

                vColor = color;
                vUV    = inTextureCoords;
            }
        """;

        frag_shader = """#version 330 core
            in vec3 vColor;
            in vec3 vNormalVS;
            in vec2 vUV;

            out vec4 outColor;

            uniform sampler2D samplerTexture;
            uniform bool  uUseTexture;
            uniform vec3  uAmbientColor;
            uniform vec3  uSkyColor;
            uniform vec3  uGroundColor;
            uniform float uExposure;

            void main()
            {
                vec3 albedo = uUseTexture ? texture(samplerTexture, vUV).rgb : vColor;

                vec3 N   = normalize(vNormalVS);
                float up = clamp(N.y * 0.5 + 0.5, 0.0, 1.0);
                vec3 hemi = mix(uGroundColor, uSkyColor, up);

                vec3 color = (uAmbientColor + hemi) * albedo;
                color *= uExposure;

                outColor = vec4(color, 1.0);
            }
        """;

        try:
            vert_compiled = OpenGL.GL.shaders.compileShader(vert_shader, GL_VERTEX_SHADER)
            frag_compiled = OpenGL.GL.shaders.compileShader(frag_shader, GL_FRAGMENT_SHADER)
            self.shader = OpenGL.GL.shaders.compileProgram(vert_compiled, frag_compiled)
        except Exception as e:
            print("Shader compilation/linking failed!")
            print("Error:", str(e))
            # Try to get more detailed error info
            import sys
            import traceback
            traceback.print_exc()
            sys.exit(1)
        glUseProgram(self.shader)

        # cache uniform locations (remove duplicate lines)
        self.loc_use_tex = glGetUniformLocation(self.shader, "uUseTexture")
        self.loc_sampler = glGetUniformLocation(self.shader, "samplerTexture")
        self.loc_amb = glGetUniformLocation(self.shader, "uAmbientColor")
        self.loc_sky = glGetUniformLocation(self.shader, "uSkyColor")
        self.loc_ground = glGetUniformLocation(self.shader, "uGroundColor")
        self.loc_expo = glGetUniformLocation(self.shader, "uExposure")
        self.loc_normal_matrix = glGetUniformLocation(self.shader, "normalMatrix")

        glUniform1i(self.loc_sampler, 0)  # use texture unit 0
        glUniform3f(self.loc_amb, 0.20, 0.20, 0.20)
        glUniform3f(self.loc_sky, 0.90, 0.90, 0.90)
        glUniform3f(self.loc_ground, 0.40, 0.40, 0.40)
        glUniform1f(self.loc_expo, 1.20)
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def bind_VBO(self, wired_mode=0):

        self.vao = glGenVertexArrays(1)
        glBindVertexArray(self.vao)

        self.vbo = glGenBuffers(1)
        glBindBuffer(GL_ARRAY_BUFFER, self.vbo)

        item_size = self.data.itemsize
        glBufferData(GL_ARRAY_BUFFER, item_size * len(self.data), self.data, GL_DYNAMIC_DRAW)

        if tools_system.is_wsl():
            _opengl_lib = ctypes.CDLL('libGL.so.1')
            glVertexAttribPointer_c = _opengl_lib.glVertexAttribPointer
            glVertexAttribPointer_c.argtypes = [ctypes.c_uint, ctypes.c_int, ctypes.c_uint, ctypes.c_ubyte, ctypes.c_int,ctypes.c_void_p]
            glVertexAttribPointer_c.restype = None
            glEnableVertexAttribArray_c = _opengl_lib.glEnableVertexAttribArray
            glEnableVertexAttribArray_c.argtypes = [ctypes.c_uint]
            glEnableVertexAttribArray_c.restype = None

            glVertexAttribPointer_c(0, 3, GL_FLOAT, GL_FALSE, item_size * 3, ctypes.c_void_p(0))
            glEnableVertexAttribArray_c(0)
            glVertexAttribPointer_c(1, 3, GL_FLOAT, GL_FALSE, item_size * 3, ctypes.c_void_p(item_size * self.color_offset))
            glEnableVertexAttribArray_c(1)
            glVertexAttribPointer_c(2, 3, GL_FLOAT, GL_FALSE, item_size * 3,ctypes.c_void_p(item_size * self.normal_offset))
            glEnableVertexAttribArray_c(2)
            glVertexAttribPointer_c(3, 2, GL_FLOAT, GL_FALSE, item_size * 2,ctypes.c_void_p(item_size * self.texture_offset))
            glEnableVertexAttribArray_c(3)
        else:
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, item_size * 3, ctypes.c_void_p(0))
            glEnableVertexAttribArray(0)
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, item_size * 3, ctypes.c_void_p(item_size * self.color_offset))
            glEnableVertexAttribArray(1)
            glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, item_size * 3, ctypes.c_void_p(item_size * self.normal_offset))
            glEnableVertexAttribArray(2)
            glVertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, item_size * 2, ctypes.c_void_p(item_size * self.texture_offset))
            glEnableVertexAttribArray(3)

        glClearColor(*self.bg_color)
        glEnable(GL_DEPTH_TEST)
        glEnable(GL_BLEND)
        glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA)

        if   wired_mode == 0:glPolygonMode(GL_FRONT_AND_BACK, GL_FILL)
        elif wired_mode == 1:glPolygonMode(GL_FRONT_AND_BACK, GL_POINT)
        else                :glPolygonMode(GL_FRONT_AND_BACK, GL_LINE)
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def update_normal_matrix(self):
        # Compute the normal matrix: transpose of inverse of upper-left 3x3 of (view * model * transform)
        mv_matrix = self.mat_view @ self.mat_model @ self.mat_trns
        mv_matrix_3x3 = mv_matrix[:3, :3]
        try:
            normal_matrix = numpy.linalg.inv(mv_matrix_3x3).T
            glUniformMatrix3fv(self.loc_normal_matrix, 1, GL_FALSE, normal_matrix.astype(numpy.float32))
        except numpy.linalg.LinAlgError:
            # If matrix is singular, use identity
            glUniformMatrix3fv(self.loc_normal_matrix, 1, GL_FALSE, numpy.eye(3, dtype=numpy.float32))
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def init_mat_projection(self, a_fov_x=0.5, a_fov_y=0.5):
        near, far = 0.1, 10000.0

        self.mat_projection = numpy.zeros((4, 4), dtype=float)

        self.mat_projection[0][0] = 1 / a_fov_x
        self.mat_projection[0][1] = 0.0
        self.mat_projection[0][2] = 0.0
        self.mat_projection[0][3] = 0.0

        self.mat_projection[1][0] = 0.0
        self.mat_projection[1][1] = 1 / (a_fov_y * self.H / self.W)
        self.mat_projection[1][2] = 0.0
        self.mat_projection[1][3] = 0.0

        self.mat_projection[2][0] = 0
        self.mat_projection[2][1] = 0
        self.mat_projection[2][2] = (far + near) / (near - far)
        self.mat_projection[2][3] = -1.0

        self.mat_projection[3][0] = 0.0
        self.mat_projection[3][1] = 0.0
        self.mat_projection[3][2] = 2.0 * far * near / (near - far)
        self.mat_projection[3][3] = 0.0

        glUniformMatrix4fv(glGetUniformLocation(self.shader, "projection"), 1, GL_FALSE, self.mat_projection)

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def init_mat_model(self):
        self.mat_model = numpy.array(pyrr.Matrix44.from_scale((1,1,1)))
        glUniformMatrix4fv(glGetUniformLocation(self.shader, "model"), 1, GL_FALSE, self.mat_model)
        return

    # ----------------------------------------------------------------------------------------------------------------------
    def init_mat_transform(self):
        self.mat_trns = numpy.array(pyrr.Matrix44.from_scale((1,1,1)))
        glUniformMatrix4fv(glGetUniformLocation(self.shader, "transform"), 1, GL_FALSE, self.mat_trns)
        return

    # ----------------------------------------------------------------------------------------------------------------------
    def draw(self):
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        glActiveTexture(GL_TEXTURE0)
        glUseProgram(self.shader)

        for first, count, tex, use_tex in self.batches:
            if count <= 0:
                continue
            glUniform1i(self.loc_use_tex, 1 if use_tex else 0)
            glBindTexture(GL_TEXTURE_2D, tex if use_tex else 0)
            glDrawArrays(GL_TRIANGLES, first, count)

    # ----------------------------------------------------------------------------------------------------------------------
    def get_frame(self):
        self.HB.do_heartbeat()
        self.bind_buffers()
        self.update_mat_view()
        self.draw()
        image_buffer = glReadPixels(0, 0, self.W, self.H, OpenGL.GL.GL_RGB, OpenGL.GL.GL_UNSIGNED_BYTE)
        image = numpy.frombuffer(image_buffer, dtype=numpy.uint8).reshape(self.H, self.W, 3)
        return image
    # ----------------------------------------------------------------------------------------------------------------------
    def update_mat_view (self):

        with self._lock:
            position_UE, orientation_UE_q = self.position, self.orientation_q
            #roll, pitch, yaw = self.to_euler(self.orientation_q)
            #print('YPR: %.1f %.1f %.1f'%(yaw*180/numpy.pi,pitch*180/numpy.pi,roll*180/numpy.pi))

        B = numpy.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
        R_cw_ue = pyrr.matrix33.create_from_quaternion(orientation_UE_q)
        R_cw_gl = B @ R_cw_ue @ B.T
        p_gl = B @ position_UE
        R_wc_gl = R_cw_gl.T
        view_rm = numpy.eye(4, dtype=numpy.float32)
        view_rm[:3, :3] = R_wc_gl
        view_rm[:3, 3] = -R_wc_gl @ p_gl
        view_cm = view_rm.T
        self.mat_view = view_cm
        glUniformMatrix4fv(glGetUniformLocation(self.shader, "view"), 1, GL_FALSE, view_cm)
        self.update_normal_matrix()
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def convert_from_UE(self,position_UE, orientation_UE_q,adjust_with_camera_pitch = True):


        position_converted = numpy.array([-position_UE[0], -position_UE[1], position_UE[2]])

        if orientation_UE_q is None:
            orientation_q_converted = None
        else:
            roll, pitch, yaw = self.to_euler(orientation_UE_q)
            #print('convert_from_UE',pitch*180/numpy.pi)

            if adjust_with_camera_pitch:
                pitch += self.cam_pitch_deg * numpy.pi / 180
            orientation_UE_q = self.from_euler(roll, pitch, yaw)
            orientation_q_converted = numpy.array([orientation_UE_q[0], orientation_UE_q[1], orientation_UE_q[2], orientation_UE_q[3]])

        return position_converted,orientation_q_converted
    # ----------------------------------------------------------------------------------------------------------------------
    def set_pose(self, position_UE, orientation_UE_q):
        if self.object is None:
            return
        with self._lock:
            self.position, self.orientation_q = self.convert_from_UE(position_UE, orientation_UE_q)
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def project_on_BEV(self, X_unreal_engine, mat_new_custom):
        X = numpy.array(X_unreal_engine).reshape((-1, 3))
        X = X[:, [0, 2, 1]]
        X[:,1]=0

        X = numpy.column_stack((X, numpy.ones(X.shape[0])))
        X = X.dot(self.M_obj_BEV)[:, :3]

        points_2d = tools_render_GL.project_points_MVP_GL(X, self.W, self.H, self.mat_projection,mat_new_custom, self.mat_model, self.mat_trns)
        points_2d[:, 1] = self.H - points_2d[:, 1]

        #points_2d[:, 0] = self.W - points_2d[:, 0]
        return points_2d
    # ----------------------------------------------------------------------------------------------------------------------
    def construct_BEV_once(self):

        position_BEV, orientation_BEV_q = self.convert_from_UE((0, 0, self.config.height_abs_BEV),self.from_euler(numpy.deg2rad(0.0),numpy.deg2rad(-90.0),numpy.deg2rad(0)),adjust_with_camera_pitch=False)
        B = numpy.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])
        R_cw_ue = pyrr.matrix33.create_from_quaternion(orientation_BEV_q)
        R_cw_gl = B @ R_cw_ue @ B.T
        p_gl = B @ position_BEV
        R_wc_gl = R_cw_gl.T
        view_rm = numpy.eye(4, dtype=numpy.float32)
        view_rm[:3, :3] = R_wc_gl
        view_rm[:3, 3] = -R_wc_gl @ p_gl
        view_cm = view_rm.T
        self.mat_view_BEV = view_cm

        # Temporarily set view matrix for BEV rendering
        saved_mat_view = self.mat_view
        self.mat_view = self.mat_view_BEV
        glUniformMatrix4fv(glGetUniformLocation(self.shader, "view"), 1, GL_FALSE, self.mat_view_BEV)
        self.update_normal_matrix()

        self.draw()
        image_buffer = glReadPixels(0, 0, self.W, self.H, OpenGL.GL.GL_RGB, OpenGL.GL.GL_UNSIGNED_BYTE)
        image = numpy.frombuffer(image_buffer, dtype=numpy.uint8).reshape(self.H, self.W, 3)
        image = tools_image.desaturate(image,level=0.7)

        #image = self.draw_debug_info(image,mat_view=self.mat_view_BEV)

        # Restore original view matrix
        self.mat_view = saved_mat_view
        glUniformMatrix4fv(glGetUniformLocation(self.shader, "view"), 1, GL_FALSE, self.mat_view)
        self.update_normal_matrix()

        return image
    # ----------------------------------------------------------------------------------------------------------------------
    def reset_view(self):

        tg_half_fovx = numpy.tan(self.cam_fov_deg * numpy.pi / 360)
        self.init_mat_projection(tg_half_fovx, tg_half_fovx)
        self.init_mat_model()
        self.init_mat_transform()
        self.update_mat_view()
        # update_mat_view already calls update_normal_matrix, so no need to call it again here
        self.image_BEV = self.construct_BEV_once()
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def draw_camera_on_BEV(self,image,origin,yaw,color):
        if yaw is None:
            return image
        origin_2d = self.project_on_BEV(numpy.array(origin).reshape((-1, 3)), self.mat_view_BEV)[0]
        origin_2d_up = origin_2d + numpy.array((0,image.shape[0]//10))
        origin_2d_side1 = tools_image.rotate_point(origin_2d_up,origin_2d,180+numpy.rad2deg(yaw)+self.config.fov_deg/2)
        origin_2d_side2 = tools_image.rotate_point(origin_2d_up,origin_2d,180+numpy.rad2deg(yaw)-self.config.fov_deg/2)
        image = tools_draw_numpy.draw_line_fast(image, origin_2d[1], origin_2d[0], origin_2d_side1[1], origin_2d_side1[0], color)
        image = tools_draw_numpy.draw_line_fast(image, origin_2d[1], origin_2d[0], origin_2d_side2[1], origin_2d_side2[0], color)
        image = tools_draw_numpy.draw_line_fast(image, origin_2d_side1[1], origin_2d_side1[0], origin_2d_side2[1], origin_2d_side2[0], color)
        return image
    # ----------------------------------------------------------------------------------------------------------------------
    def draw_circles_on_BEV(self, image, origin, shift=None, color=(192, 192, 192)):

        Pos = [1,5,10,50,100,500,1000]

        origin_2d = self.project_on_BEV(numpy.array(origin).reshape((-1, 3)), self.mat_view_BEV)

        for pos in Pos:
            point_2d = self.project_on_BEV(numpy.array(origin + numpy.array((pos, 0, 0))), self.mat_view_BEV)
            radius = numpy.linalg.norm(point_2d - origin_2d[0])
            image = cv2.circle(image, (int(origin_2d[0][0]), int(origin_2d[0][1])), radius=int(radius), color=color, thickness=1)

        return image

    # ----------------------------------------------------------------------------------------------------------------------
    def draw_points_on_BEV(self, image,points_3d,shift=None,color=(0,0,0),w=4,do_lines=False):
        if points_3d is None or len(points_3d)==0:
            return image

        points_2d = self.project_on_BEV(numpy.array(points_3d).reshape((-1, 3)), self.mat_view_BEV)
        image = tools_draw_numpy.draw_points_fast(image, points_2d,color=color,w=w)

        if do_lines:
            for i in range(len(points_2d)-1):
                image = tools_draw_numpy.draw_line_fast(image, points_2d[i][1], points_2d[i][0], points_2d[i+1][1], points_2d[i+1][0], color,w=1)

        return image
    # ----------------------------------------------------------------------------------------------------------------------
    def construct_BEV2(self, points_origin_prev=[],yaw=None, mission_3d_pos=[], targets=[]):
        n_last = 200
        position = points_origin_prev[-1]
        image_BEV_current = self.draw_camera_on_BEV(self.image_BEV.copy(),position,yaw,color=self.clr_blue)
        image_BEV_current = self.draw_circles_on_BEV(image_BEV_current, origin=position)
        image_BEV_current = self.draw_points_on_BEV(image_BEV_current, mission_3d_pos,color=self.clr_red, w=3, do_lines=False)

        if len(points_origin_prev)>0:
            image_BEV_current = self.draw_points_on_BEV(image_BEV_current, points_origin_prev[-1], color=self.clr_blue, w=5)
            image_BEV_current = self.draw_points_on_BEV(image_BEV_current, points_origin_prev[-n_last:],color=self.clr_blue, w=1)

        if len(targets) > 0:
            image_BEV_current = self.draw_points_on_BEV(image_BEV_current, [t for t in targets[-n_last:] if t is not None],color=self.clr_amber, w=1)
            image_BEV_current = self.draw_points_on_BEV(image_BEV_current, targets[-1],color=self.clr_amber, w=5)

        return image_BEV_current
    # ----------------------------------------------------------------------------------------------------------------------
    def construct_BEV2_dynamic(self, points_origin_prev=[], yaw=None, mission_3d_pos=[], targets=[]):
        self.TP.tic('data prep')
        n_last = 200
        position = points_origin_prev[-1]
        mission_3d_pos = numpy.array(mission_3d_pos)-position if len(mission_3d_pos)>0 else []

        image_bg = numpy.full((self.H, self.W, 3), self.clr_brown, dtype=numpy.uint8)
        self.TP.tic('draw_camera_on_BEV')
        image_BEV_current = self.draw_camera_on_BEV(image_bg, (0.0,0.0,0.0), yaw, color=self.clr_blue)
        self.TP.tic('draw_circles_on_BEV')
        image_BEV_current = self.draw_circles_on_BEV(image_BEV_current, origin=(0.0,0.0,0.0))
        self.TP.tic('draw_points_on_BEV')
        image_BEV_current = self.draw_points_on_BEV(image_BEV_current, mission_3d_pos, color=self.clr_red, w=3,do_lines=False)

        self.TP.tic('points_origin_prev')
        if len(points_origin_prev)>0:
            points_origin_prev = numpy.array(points_origin_prev) - position
            image_BEV_current = self.draw_points_on_BEV(image_BEV_current, points_origin_prev[-1], color=self.clr_blue, w=5)
            image_BEV_current = self.draw_points_on_BEV(image_BEV_current, points_origin_prev[-n_last:],color=self.clr_blue, w=1,do_lines=True)

        self.TP.tic('targets')
        if len(targets) > 0:
            targets = numpy.array(targets) - position
            image_BEV_current = self.draw_points_on_BEV(image_BEV_current, [t for t in targets[-n_last:] if t is not None], color=self.clr_amber, w=1)
            image_BEV_current = self.draw_points_on_BEV(image_BEV_current, targets[-1], color=self.clr_amber, w=5)
        self.TP.tic('targets_xyz')

        return image_BEV_current
    # ----------------------------------------------------------------------------------------------------------------------
    def construct_Z_yaw_image(self, image, points_origin_prev, yaws_origin_prev, mission_3d_pos=[], mission_3d_yaw=[],targets = []):
        H = image.shape[0]
        n_prev = 200
        L = n_prev
        max_Z = 120
        im = numpy.full((H, L, 3), self.clr_brown, dtype=numpy.uint8)
        bar = numpy.full((H, 1, 3), 64, dtype=numpy.uint8)
        im = cv2.circle(im, (L//2, L//2), L//2, (192, 192, 192), 1)

        phi = -numpy.pi/2
        points = [(L / 2 + (L - L * d / n_prev) / 2 * numpy.sin(+yaw + phi),L / 2 + (L - L * d / n_prev) / 2 * numpy.cos(+yaw + phi)) for d, yaw in enumerate(yaws_origin_prev[-200:][::-1])]
        for p in range(len(points)-1):im = tools_draw_numpy.draw_line_fast(im, points[p][0],points[p][1],points[(p+1)][0],points[(p+1)][1],color_bgr=self.clr_blue)

        #im = tools_draw_numpy.draw_points_fast(im, [(L/2 + (L/2-2)*numpy.sin(yaw+phi),L/2 + (L/2-2)*numpy.cos(yaw+phi)) for yaw in mission_3d_yaw], color=self.clr_red, w=4)
        im = tools_draw_numpy.draw_points_fast(im, [(L-L*i/n_prev,H-4-min(max_Z, p[2])*(H-L)/max_Z) for i,p in enumerate(points_origin_prev[::-1])], color=self.clr_blue, w=1)
        im = tools_draw_numpy.draw_points_fast(im, points = [(L-4,H-min(max_Z, p[2])*(H-L)/max_Z) for p in mission_3d_pos], color=self.clr_red, w=4)
        im = tools_draw_numpy.draw_points_fast(im, [(2,H-min(max_Z, p)*(H-L)/max_Z) for p in [0,10,20,30,40]], color=(192, 192, 192), w=1)
        if len(targets)>0:
            im = tools_draw_numpy.draw_points_fast(im,[(L-4, H - min(max_Z, p) * (H - L) / max_Z) for p in [targets[-1][2]]],color=self.clr_amber, w=5)
            yaw_to_target = -numpy.arctan2(targets[-1][1] - points_origin_prev[-1][1], targets[-1][0] - points_origin_prev[-1][0]) + phi
            im = tools_draw_numpy.draw_points_fast(im, [(L / 2 + (L / 2 - 2) * numpy.sin(yaw + phi), L / 2 + (L / 2 - 2) * numpy.cos(yaw + phi)) for yaw in [yaw_to_target]], color=self.clr_amber, w=5)

        im = numpy.concatenate([image,bar,im], axis=1)
        return im
    # ----------------------------------------------------------------------------------------------------------------------
    def get_rect(self):
        if len(self.target_xyz_idx) == 0:
            return None
        X = self.data[numpy.array(self.target_xyz_idx)].reshape(-1, 3)
        points_2d = tools_render_GL.project_points_MVP_GL(X, self.W, self.H, self.mat_projection,self.mat_view,self.mat_model, self.mat_trns)
        points_2d[:, 1] = self.H - points_2d[:, 1]
        return points_2d
    # ----------------------------------------------------------------------------------------------------------------------
    def get_target_position(self):
        if self.target_position is not None:
            return self.target_position

        return self.target_position
    # ----------------------------------------------------------------------------------------------------------------------
    def bind_buffers(self):
        glBindBuffer(GL_ARRAY_BUFFER, self.vbo)
        glBufferSubData(GL_ARRAY_BUFFER, 0, self.color_offset * self.data.itemsize, self.data[:self.color_offset])
        return
    # ----------------------------------------------------------------------------------------------------------------------
    def set_pose_target(self, position):
        if len(self.target_xyz_idx)==0:return

        self.target_position = position
        coords = self.target_at_origin + numpy.array([position[1], -position[2], -position[0]])
        self.data[numpy.array(self.target_xyz_idx)] = coords.reshape(-1)

        return
    # ----------------------------------------------------------------------------------------------------------------------
    def prepare_for_animation(self):
        xyz_idx = []
        if self.object.idx_target_start is None:
            return xyz_idx

        it = 0
        for idxv in self.object.idx_vertex:
            v0, v1, v2 = int(idxv[0]), int(idxv[1]), int(idxv[2])
            is_target = (self.object.idx_target_start <= v0 < self.object.idx_target_end and self.object.idx_target_start <= v1 < self.object.idx_target_end and self.object.idx_target_start <= v2 < self.object.idx_target_end)
            if is_target:
                xyz_idx.extend([it + 0, it + 1, it + 2, it + 3, it + 4, it + 5, it + 6, it + 7, it + 8])
            it += 9

        self.target_xyz_idx = xyz_idx
        self.target_at_origin = self.data[numpy.array(self.target_xyz_idx)].reshape(-1, 3).copy()
        self.target_at_origin-=numpy.mean(self.target_at_origin, axis=0)
        self.target_position = numpy.array([0,0,0])
        self.data[numpy.array(self.target_xyz_idx)] = self.target_at_origin.reshape(-1)
        return
# ----------------------------------------------------------------------------------------------------------------------
