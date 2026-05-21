import base64
import os
import warnings
import numpy
import re
warnings.filterwarnings("ignore")
import pandas as pd
import sqlite3
# ---------------------------------------------------------------------------------------------------------------------
import tools_wavefront
# ---------------------------------------------------------------------------------------------------------------------
class topic_analyzer():
    def __init__(self,folder_out,config,filename_db=None):
        self.filename_obj = './templates/drone_part1.obj'
        self.filename_html = './templates/index3.html'
        self.config = config
        self.folder_out = folder_out
        self.filename_db = filename_db
        if filename_db is not None:
            self.set_db(filename_db)
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def sql_to_db3(self,filename_sql):
        name = filename_sql.split('/')[-1].split('.')[0]
        filename_out = self.folder_out + name + '.db'

        with open(filename_sql, "r") as dump:
            conn = sqlite3.connect(filename_out)
            cursor = conn.cursor()
            cursor.executescript(dump.read())
            conn.commit()
            conn.close()
# ---------------------------------------------------------------------------------------------------------------------
    def get_output_html_filename(self):
        return self.filename_db.split('/')[-1].split('.')[0] + '.html'
# ---------------------------------------------------------------------------------------------------------------------
    def get_output_csv_filename(self):
        return self.filename_db.split('/')[-1].split('.')[0] + '.csv'
    # ---------------------------------------------------------------------------------------------------------------------
    def set_folder_out(self,folder_out):
        self.folder_out = folder_out
        return
    # ---------------------------------------------------------------------------------------------------------------------
    def set_db(self,filename_db):
        self.filename_db = filename_db
        return
# ---------------------------------------------------------------------------------------------------------------------
    def __query(self,SQL):
        conn = sqlite3.connect(self.filename_db)
        cursor = conn.cursor()
        cursor.execute(SQL)
        rows = cursor.fetchall()
        return rows
# ---------------------------------------------------------------------------------------------------------------------
    def topic_list(self):
        rows = self.__query("SELECT DISTINCT name FROM topics;")
        df_topics = pd.DataFrame({'topic': [x[0] for x in rows]})
        return df_topics
# ---------------------------------------------------------------------------------------------------------------------
    def count_messages(self,sort_by_count=True):
        str_sort = 'message_count' if sort_by_count else 'name'
        rows = self.__query(f"""
            SELECT topics.name as name, COUNT(messages.id) AS message_count
            FROM topics
            JOIN messages ON topics.id = messages.topic_id
            GROUP BY topics.name
            ORDER BY {str_sort} DESC;
        """)
        df = pd.DataFrame(rows, columns=['name','count'])
        return df
# ---------------------------------------------------------------------------------------------------------------------
    def to_float(self,df):
        for col in df.columns:
            if df[col].dtype == 'object':
                try:
                    df[col] = df[col].astype(float)
                except:
                    pass
        return df
# ---------------------------------------------------------------------------------------------------------------------
    def topic_echo(self,topic,limit=None):
        from rosidl_runtime_py.utilities import get_message
        from rosidl_runtime_py.convert import message_to_ordereddict
        from rclpy.serialization import deserialize_message

        rows = self.__query(f"""
            SELECT messages.timestamp, messages.data
            FROM messages
            JOIN topics ON messages.topic_id = topics.id
            WHERE topics.name = '{topic}'
            ORDER BY messages.timestamp ASC 
            {f'LIMIT {limit}' if limit is not None else ''};
        """)
        df = pd.DataFrame(rows, columns=['timestamp', 'data'])
        df['timestamp'] = pd.to_datetime(df['timestamp'], unit='ns')

        try:
            message_type = self.__query(f""" SELECT type FROM topics WHERE name = '{topic}'; """)[0][0]
        except:
            print(f"Topic '{topic}' not found")
            return pd.DataFrame([])

        message_class = get_message(message_type)

        deserialized_messages = []
        for data in df['data']:
            try:
                msg = deserialize_message(data, message_class)
                message_dict = message_to_ordereddict(msg)
                deserialized_messages.append(message_dict)
            except Exception as e:
                deserialized_messages.append({"error": str(e)})

        df['message'] = deserialized_messages
        df = df.drop(columns=['data'])
        flattened_df = df.join(pd.json_normalize(df["message"])).drop(columns=["message"])
        flattened_df = self.to_float(flattened_df)



        return flattened_df
# ---------------------------------------------------------------------------------------------------------------------
    def topic_explore_structure(self, topic):
        df = self.topic_echo(topic,limit=1).T.reset_index()
        df.rename(columns={0: 'value', 'index': 'field'}, inplace=True)
        #trim df['value'] of 20 characters
        df['value'] = df['value'].astype(str).str[:80]
        return df
# ---------------------------------------------------------------------------------------------------------------------
    def topic_explore_structures(self):
        df_topics = self.count_messages()[:8]
        df_res = pd.DataFrame()

        for topic in df_topics['name']:
            df = self.topic_explore_structure(topic)
            df['topic'] = topic
            df_res = pd.concat([df_res, df], axis=0)

        df_res = df_res[['topic', 'field', 'value']]

        return df_res
# ---------------------------------------------------------------------------------------------------------------------
    def extract_from_topic(self,topic,list_of_columns,limit=None):
        flattened_df = self.topic_echo(topic,limit)
        if flattened_df.empty:
            return flattened_df
        df = flattened_df[list_of_columns]
        return df
# ---------------------------------------------------------------------------------------------------------------------
    def construct_log_local_position_pose(self):
        # df1 = self.extract_from_topic('/mavros/local_position/pose', ['timestamp','pose.position.x', 'pose.position.y', 'pose.position.z','pose.orientation.x','pose.orientation.y','pose.orientation.z','pose.orientation.w'], limit=None)
        # df1 = df1.rename(columns={'timestamp':'time','pose.position.x': 'x','pose.position.y': 'y','pose.position.z': 'z','pose.orientation.x':'qx','pose.orientation.y':'qy','pose.orientation.z':'qz','pose.orientation.w':'qw'})

        df1 = self.extract_from_topic('/mavros/global_position/local', ['timestamp','pose.pose.position.x', 'pose.pose.position.y', 'pose.pose.position.z','pose.pose.orientation.x','pose.pose.orientation.y','pose.pose.orientation.z','pose.pose.orientation.w'], limit=None)
        df1 = df1.rename(columns={'timestamp':'time','pose.pose.position.x': 'x','pose.pose.position.y': 'y','pose.pose.position.z': 'z','pose.pose.orientation.x':'qx','pose.pose.orientation.y':'qy','pose.pose.orientation.z':'qz','pose.pose.orientation.w':'qw'})

        # df1 = self.extract_from_topic('/mavros/local_position/odom', ['timestamp','pose.pose.position.x', 'pose.pose.position.y', 'pose.pose.position.z','pose.pose.orientation.x','pose.pose.orientation.y','pose.pose.orientation.z','pose.pose.orientation.w'], limit=None)
        # df1 = df1.rename(columns={'timestamp':'time','pose.pose.position.x': 'x', 'pose.pose.position.y': 'y', 'pose.pose.position.z': 'z','pose.pose.orientation.x':'qx','pose.pose.orientation.y':'qy','pose.pose.orientation.z':'qz','pose.pose.orientation.w':'qw'})

        df1['yaw']  = numpy.arctan2(2*(df1['qw']*df1['qz']+df1['qx']*df1['qy']),1-2*(df1['qy']**2+df1['qz']**2))
        df1['pitch'] = numpy.arcsin(2 * (df1['qw'] * df1['qy'] - df1['qz'] * df1['qx']))
        df1['roll'] = numpy.arctan2(2*(df1['qw']*df1['qx']+df1['qy']*df1['qz']),1-2*(df1['qx']**2+df1['qy']**2))
        df1 = df1.drop(columns=['qx','qy','qz','qw'])

        if df1['z'].mean() < 0:
            df1['z'] = -df1['z']
            df1['yaw'] = df1['yaw'] + numpy.pi

        return df1
# ---------------------------------------------------------------------------------------------------------------------
    def construct_log_df(self,config):
        df1 = self.construct_log_local_position_pose()
        df1['time'] = df1['time'].dt.floor('s')

        df2 = self.extract_from_topic('/mavros/local_position/velocity_local', ['timestamp','twist.linear.x', 'twist.linear.y', 'twist.linear.z'], limit=None)
        df2 = df2.rename(columns={'timestamp':'time','twist.linear.x': 'vx', 'twist.linear.y': 'vy', 'twist.linear.z': 'vz'})
        df2['velocity'] = (df2['vx']**2 + df2['vy']**2 + df2['vz']**2)**0.5
        df2 = df2.drop(columns=['vx', 'vy', 'vz'])
        df2['time'] = df2['time'].dt.floor('s')

        df3 = self.extract_from_topic('/mavros/global_position/rel_alt', ['timestamp','data'], limit=None)
        df3 = df3.rename(columns={'timestamp':'time','data': 'rel_alt'})
        df3['time'] = df3['time'].dt.floor('s')

        df4 = pd.DataFrame({'time': df1['time'], 'x_trg': 0.0, 'y_trg': 0.0, 'z_trg': 0.0})
        if config.topic_target is not None:
            df4 = self.extract_from_topic(config.topic_target,['timestamp', config.name_target_x, config.name_target_y, config.name_target_z], limit=None)
            df4 = df4.rename(columns={'timestamp': 'time', config.name_target_x: 'x_trg', config.name_target_y: 'y_trg', config.name_target_z: 'z_trg'})
            if 'time' in df4.columns:
                df4['time'] = df4['time'].dt.floor('s')
            if df4.shape[0] ==0:
                df4 = pd.DataFrame({'time':df1['time'], 'x_trg':0.0, 'y_trg':0.0, 'z_trg':0.0})

        df5 = pd.DataFrame({'time': df1['time'], 'vx_trg': 0.0, 'vy_trg': 0.0, 'vz_trg': 0.0})
        if config.topic_velocity is not None:
            df5 = self.extract_from_topic(config.topic_velocity, ['timestamp', config.name_velocity_x, config.name_velocity_y, config.name_velocity_z], limit=None)
            df5 = df5.rename(columns={'timestamp': 'time', config.name_velocity_x: 'vx_trg', config.name_velocity_y: 'vy_trg', config.name_velocity_z: 'vz_trg'})
            if 'time' in df5.columns:
                df5['time'] = df5['time'].dt.floor('s')
            if df5.shape[0] ==0:
                df5 = pd.DataFrame({'time':df1['time'], 'vx_trg':0.0, 'vy_trg':0.0, 'vz_trg':0.0})

        df6 = pd.DataFrame({'time': df1['time'], 'state': 'None'})
        if config.topic_state is not None:
            df6 = self.extract_from_topic(config.topic_state, ['timestamp','data'], limit=None)
            df6 = df6.rename(columns={'timestamp':'time','data': 'state'})
            if 'state' in df6.columns:
                df6['state'] = df6['state'].str.replace(r'[^a-zA-Z0-9]', '', regex=True)
            if 'time' in df6.columns:
                df6['time'] = df6['time'].dt.floor('s')
            if df6.shape[0] ==0:
                df6 = pd.DataFrame({'time':df1['time'], 'state':'None'})

        df = pd.concat([df1, df2, df3, df4, df5, df6]).sort_values(by='time').groupby('time', as_index=False).first()
        df['time'] = df['time'].dt.strftime('%H:%M:%S.%f').str[:-4]

        df = df.loc[df['x'] > -1e+10]
        df = df.loc[df['x'] < 1e+10]

        return df
# ---------------------------------------------------------------------------------------------------------------------
    def get_base64Obj(self,filename):
        with open(filename, 'rb') as f:
            base64Obj = f.read()
        base64Obj = base64.b64encode(base64Obj).decode('utf-8')
        base64Obj = '"' + base64Obj + '"'
        return base64Obj
    # ----------------------------------------------------------------------------------------------------------------------
    def find_substring_indices(self,text, substring):
        return [match.start() for match in re.finditer(re.escape(substring), text)]
    # ----------------------------------------------------------------------------------------------------------------------
    def replace_last_substring(self,text, substring, replacement):
        idx = text.rfind(substring)
        return text[:idx] + replacement + text[idx + len(substring):]
    # ----------------------------------------------------------------------------------------------------------------------
    def df_to_html0(self, df_trajectory,df_targets=None, virtual_targets=[],filename_obj=None):

        #origin = (0, 0, 0)
        origin = df_trajectory[['x', 'y', 'z']].iloc[0]

        df_trajectory['x']-=origin[0]
        df_trajectory['y']-=origin[1]
        df_trajectory['z']-=origin[2]
        df_trajectory['x_trg']-=origin[0]
        df_trajectory['y_trg']-=origin[1]
        df_trajectory['z_trg']-=origin[2]

        df_trajectory['x']+= self.config.SITL_home_X
        df_trajectory['y']+= self.config.SITL_home_Y
        df_trajectory['z']+= self.config.SITL_home_Z
        df_trajectory['x_trg']+= self.config.SITL_home_X
        df_trajectory['y_trg']+= self.config.SITL_home_Y
        df_trajectory['z_trg']+= self.config.SITL_home_Z

        df_trajectory['y']=-df_trajectory['y']
        df_trajectory['y_trg']=-df_trajectory['y_trg']

        if df_targets is not None:
            df_targets['x']-=origin[0]
            df_targets['y']-=origin[1]
            df_targets['x_trg']+= self.config.SITL_home_X
            df_targets['y_trg']+= self.config.SITL_home_Y
            df_targets['z_trg']+= self.config.SITL_home_Z
            df_targets['y_trg']=-df_targets['y_trg']

        df_trajectory['yaw'] = -df_trajectory['yaw']*numpy.pi/180.0 + numpy.pi/2.0
        df_trajectory['yaw'] =  df_trajectory['yaw'].apply(lambda x: x + 2*numpy.pi if x < -numpy.pi else x)
        df_trajectory['pitch'] = df_trajectory['pitch']*numpy.pi/180.0 #+ self.config.cam_pitch_deg*numpy.pi/180.0
        df_trajectory['roll'] = df_trajectory['roll']*numpy.pi/180.0

        df_waypoints = df_trajectory[['x_trg', 'y_trg', 'z_trg']].drop_duplicates()
        df_waypoints.fillna(0, inplace=True)
        df_waypoints = df_waypoints.loc[~(df_waypoints == 0).all(axis=1)]

        df_trajectory = df_trajectory.dropna(subset=['time'])
        df_trajectory['time'] = df_trajectory['time'].astype(str)

        df_trajectory['td'] = (df_trajectory['time'].apply(lambda x: float(x.split(':')[0]) * 3600 + float(x.split(':')[1]) * 60 + float(x.split(':')[2])) - df_trajectory['time'].apply(lambda x: float(x.split(':')[0]) * 3600 + float(x.split(':')[1]) * 60 + float(x.split(':')[2])).min()).round(3)
        df_trajectory = df_trajectory[['time', 'td', 'x', 'y', 'z', 'yaw','pitch','roll']]
        df_trajectory.fillna(0, inplace=True)
        placeholder_waypoints = '[]'
        placeholder_targets = '[]'
        placeholder_keypoints  = '[' + ','.join(df_trajectory.apply(lambda row: '"%.2f %.2f %.2f"' % (row['x']     , row['z']     , row['y']), axis=1)) + ']'

        if df_waypoints.shape[0] > 1:
            placeholder_waypoints = '[' + ','.join(df_waypoints.apply(lambda row: '"%.2f %.2f %.2f"' % (row['x_trg'], row['z_trg'], row['y_trg']), axis=1)) + ']'

        if virtual_targets is not None and len(virtual_targets)>0:
            placeholder_waypoints = '[' + ','.join('"' + '%.2f %.2f %.2f' % (-x, z, y) + '"' for x, y, z in virtual_targets) + ']'

        if df_targets is not None and df_targets.shape[0] > 1:
            placeholder_targets = '[' + ','.join(df_targets.apply(lambda row: '"%.2f %.2f %.2f"' % (row['x_trg'], row['z_trg']+0.15, row['y_trg']), axis=1)) + ']'

        placeholder_orientation_yaw = '[' + ','.join(df_trajectory['yaw'].apply(lambda yaw: '%.2f' % yaw)) + ']'
        placeholder_orientation_pitch = '[' + ','.join(df_trajectory['pitch'].apply(lambda pitch: '%.2f' % pitch)) + ']'
        placeholder_orientation_roll = '[' + ','.join(df_trajectory['roll'].apply(lambda roll: '%.2f' % roll)) + ']'
        placeholder_global_col_names = ['"%s"' % c for c in df_trajectory.columns if c not in ['time']]
        placeholder_global_col_names = '[' + ','.join(placeholder_global_col_names) + ']'
        placeholder_base64Obj = self.get_base64Obj(self.filename_obj)
        placeholder_global_numerical = '[' + ','.join(df_trajectory.apply(lambda row: '[' + ','.join('%.2f' % row[c] if df_trajectory[c].dtype == 'float64' else '%d' % row[c] if df_trajectory[c].dtype == 'int64' else "'%s'" % row[c] for c in df_trajectory.columns) + ']', axis=1)) + ']'

        with open(self.filename_html) as f:
            txt_html = f.read()

        tol_checkpoint = 0.05
        txt_html = self.replace_last_substring(txt_html, 'placeholder_base64Obj', placeholder_base64Obj)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_keypoints', placeholder_keypoints)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_waypoints', placeholder_waypoints)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_targets', placeholder_targets)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_tol_checkpoint', str(tol_checkpoint))
        txt_html = self.replace_last_substring(txt_html, 'placeholder_orientation_yaw', placeholder_orientation_yaw)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_orientation_pitch', placeholder_orientation_pitch)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_orientation_roll', placeholder_orientation_roll)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_global_col_names', placeholder_global_col_names)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_global_numerical', placeholder_global_numerical)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_cam_pitch_deg', str(self.config.cam_pitch_deg))

        if filename_obj is not None:
            folder_images = os.path.dirname(filename_obj)
            filename_mat = filename_obj.replace('.obj', '.mtl')
            placeholder_sceneObj = open(filename_obj).read()
            placeholder_sceneMat = open(filename_mat).read()

            txt_html = self.replace_last_substring(txt_html, 'placeholder_sceneObj', "`" + placeholder_sceneObj + "`")
            txt_html = self.replace_last_substring(txt_html, 'placeholder_sceneMat', "`" + placeholder_sceneMat + "`")

            Obj = tools_wavefront.ObjLoader(filename_obj)
            filenames = numpy.unique([f.split('/')[-1] for f in Obj.filename_texture if f is not None])
            items = [("\"" + filename_img + "\"" + ':'+ "\"" + f'data:image/png;base64,{self.get_base64Obj(folder_images + "/" + filename_img)[1:-1]}' + "\"") for filename_img in filenames]

            txt_html = self.replace_last_substring(txt_html, 'const dataURLs = {"green.png": placeholder_texture1, "blue.png": placeholder_texture2};',"const dataURLs = {"+(',').join(items)+"}")

        return txt_html
        # ----------------------------------------------------------------------------------------------------------------------
    def df_to_html(self, df_targets,df_PID,filename_obj=None):

        #origin = (0, 0, 0)
        if df_targets is not None:

            origin = df_targets[['x', 'y', 'z']].iloc[0]
            df_targets[['x', 'y', 'z']]             += self.config.SITL_home_X-origin[0], self.config.SITL_home_Y-origin[1], self.config.SITL_home_Z-origin[2]
            df_targets[['x_trg', 'y_trg', 'z_trg']] += self.config.SITL_home_X-origin[0], self.config.SITL_home_Y-origin[1], self.config.SITL_home_Z-origin[2]
            df_PID[['x_trg', 'y_trg', 'z_trg']]     += self.config.SITL_home_X-origin[0], self.config.SITL_home_Y-origin[1], self.config.SITL_home_Z-origin[2]

            df_targets['yaw'] = -df_targets['yaw'] * numpy.pi / 180.0 + numpy.pi / 2.0
            df_targets['yaw'] =  df_targets['yaw'].apply(lambda x: x + 2 * numpy.pi if x < -numpy.pi else x)
            df_targets['pitch'] = df_targets['pitch'] * numpy.pi / 180.0 #+ self.config.cam_pitch_deg*numpy.pi/180.0
            df_targets['roll'] = df_targets['roll'] * numpy.pi / 180.0

            df_waypoints = df_PID[['x_trg', 'y_trg', 'z_trg']].drop_duplicates()
            df_waypoints.fillna(0, inplace=True)
            df_waypoints = df_waypoints.loc[~(df_waypoints == 0).all(axis=1)]

            df_targets = df_targets.dropna(subset=['time'])
            df_targets['time'] = df_targets['time'].astype(str)

            df_targets['td'] = (df_targets['time'].apply(lambda x: float(x.split(':')[0]) * 3600 + float(x.split(':')[1]) * 60 + float(x.split(':')[2])) - df_targets['time'].apply(lambda x: float(x.split(':')[0]) * 3600 + float(x.split(':')[1]) * 60 + float(x.split(':')[2])).min()).round(3)
            df_targets = df_targets[['time', 'td', 'x', 'y', 'z', 'yaw', 'pitch', 'roll', 'x_trg', 'y_trg', 'z_trg']]
            df_targets.fillna(0, inplace=True)
            placeholder_waypoints = '[]'
            placeholder_keypoints  = '[' + ','.join(df_targets.apply(lambda row: '"%.2f %.2f %.2f"' % (row['x']     , row['z']     , row['y']), axis=1)) + ']'

            if df_waypoints.shape[0] > 1:
                placeholder_waypoints = '[' + ','.join(df_waypoints.apply(lambda row: '"%.2f %.2f %.2f"' % (row['x_trg'], row['z_trg'], row['y_trg']), axis=1)) + ']'

            placeholder_targets = '[' + ','.join(df_targets.apply(lambda row: '"%.2f %.2f %.2f"' % (row['x_trg'], row['z_trg'] + 0.15, row['y_trg']), axis=1)) + ']'

            placeholder_orientation_yaw = '[' + ','.join(df_targets['yaw'].apply(lambda yaw: '%.2f' % yaw)) + ']'
            placeholder_orientation_pitch = '[' + ','.join(df_targets['pitch'].apply(lambda pitch: '%.2f' % pitch)) + ']'
            placeholder_orientation_roll = '[' + ','.join(df_targets['roll'].apply(lambda roll: '%.2f' % roll)) + ']'

            df_targets = df_targets[['time', 'td', 'x', 'y', 'z', 'yaw']]
            placeholder_global_col_names = ['"%s"' % c for c in df_targets.columns if c not in ['time']]
            placeholder_global_col_names = '[' + ','.join(placeholder_global_col_names) + ']'
            placeholder_global_numerical = '[' + ','.join(df_targets.apply(lambda row: '[' + ','.join('%.2f' % row[c] if df_targets[c].dtype == 'float64' else '%d' % row[c] if df_targets[c].dtype == 'int64' else "'%s'" % row[c] for c in df_targets.columns) + ']', axis=1)) + ']'
        else:
            placeholder_keypoints = '[]'
            placeholder_waypoints = '[]'
            placeholder_targets = '[]'
            placeholder_orientation_yaw = '[]'
            placeholder_orientation_pitch = '[]'
            placeholder_orientation_roll = '[]'
            placeholder_global_col_names = '[]'
            placeholder_global_numerical = '[]'


        placeholder_base64Obj = self.get_base64Obj(self.filename_obj)
        with open(self.filename_html) as f:
            txt_html = f.read()

        tol_checkpoint = 0.05
        txt_html = self.replace_last_substring(txt_html, 'placeholder_base64Obj', placeholder_base64Obj)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_keypoints', placeholder_keypoints)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_waypoints', placeholder_waypoints)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_targets', placeholder_targets)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_tol_checkpoint', str(tol_checkpoint))
        txt_html = self.replace_last_substring(txt_html, 'placeholder_orientation_yaw', placeholder_orientation_yaw)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_orientation_pitch', placeholder_orientation_pitch)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_orientation_roll', placeholder_orientation_roll)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_global_col_names', placeholder_global_col_names)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_global_numerical', placeholder_global_numerical)
        txt_html = self.replace_last_substring(txt_html, 'placeholder_cam_pitch_deg', str(self.config.cam_pitch_deg))

        if filename_obj is not None:
            folder_images = os.path.dirname(filename_obj)
            filename_mat = filename_obj.replace('.obj', '.mtl')
            placeholder_sceneObj = open(filename_obj).read()
            placeholder_sceneMat = open(filename_mat).read()

            txt_html = self.replace_last_substring(txt_html, 'placeholder_sceneObj', "`" + placeholder_sceneObj + "`")
            txt_html = self.replace_last_substring(txt_html, 'placeholder_sceneMat', "`" + placeholder_sceneMat + "`")

            Obj = tools_wavefront.ObjLoader(filename_obj)
            filenames = numpy.unique([f.split('/')[-1] for f in Obj.filename_texture if f is not None])
            items = [("\"" + filename_img + "\"" + ':'+ "\"" + f'data:image/png;base64,{self.get_base64Obj(folder_images + "/" + filename_img)[1:-1]}' + "\"") for filename_img in filenames]

            txt_html = self.replace_last_substring(txt_html, 'const dataURLs = {"green.png": placeholder_texture1, "blue.png": placeholder_texture2};',"const dataURLs = {"+(',').join(items)+"}")

        return txt_html