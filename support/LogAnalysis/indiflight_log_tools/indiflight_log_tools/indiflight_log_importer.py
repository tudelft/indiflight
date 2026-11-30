# Load indiflight logs into SI units, also provide simple plotting
#
# Copyright 2024 Till Blaha (Delft University of Technology)
#
# This program is free software: you can redistribute it and/or modify it
# under the terms of the GNU General Public License as published by the Free
# Software Foundation, either version 3 of the License, or (at your option)
# any later version.
#
# This program is distributed in the hope that it will be useful, but WITHOUT
# ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
# FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
# more details.
#
# You should have received a copy of the GNU General Public License along
# with this program. If not, see <https://www.gnu.org/licenses/>.

import pandas as pd

import logging
import os
import shutil
import glob
import re
import json
import hashlib
import io
import tempfile
import threading
import time
import numpy as np
from matplotlib import pyplot as plt

import ctypes

logger = logging.getLogger(__name__)

local_rc = plt.rcParams.copy()
local_rc.update({
#    "text.usetex": True,
#    "font.family": "Helvetica",
    "font.family": "sans-serif",
    "font.size": 12,
    "axes.grid": True,
    "axes.grid.which": 'both',
    "grid.linestyle": '--',
    "grid.alpha": 0.7,
    "axes.labelsize": 12,
    "axes.titlesize": 16,
    "xtick.labelsize": 12,
    "ytick.labelsize": 12,
    "legend.loc": 'best',
    "legend.fontsize": 9,
    'figure.subplot.bottom': 0.05,
    'figure.subplot.left': 0.075,
    'figure.subplot.right': 0.95,
    'figure.subplot.top': 0.925,
    'figure.subplot.hspace': 0.2,
    'figure.subplot.wspace': 0.15,
    'figure.titlesize': 'large',
})

class IndiflightLog(object):
    UNIT_FLOAT_TO_UNSIGNED16VB = ((127 << 7) - 1)
    UNIT_FLOAT_TO_SIGNED16VB = ((127 << 6) - 1)
    RADIANS_TO_DEGREES = 57.2957796
    RADIANS_TO_DECADEGREES = 1e-1 * RADIANS_TO_DEGREES
    RADIANS_TO_DECIDEGREES = 10 * RADIANS_TO_DEGREES
    RADIANS_TO_HUNDRESOFRADIANS = 0.01
    METER_TO_MM = 1000.
    METER_TO_CM = 100.
    RAD_TO_MRAD = 1000.
    ONE_G = 9.80665
    PERCENT = 100.
    # fallback motor output range if the log has no motorOutput header
    # (Betaflight DSHOT_MIN_THROTTLE / DSHOT_MAX_THROTTLE)
    DSHOT_MIN = 48.
    DSHOT_MAX = 2047.
    TEMP_PREFIX = "indiflight-log-"
    # blackbox_decode.so since 0.3.0; older builds used the CPython suffix
    # (blackbox_decode.cpython-3XX-<platform>.so), so fall back to globbing.
    LIBRARY_SO = next(iter(
        sorted(glob.glob(os.path.join(os.path.dirname(__file__), "blackbox_decode.so")))
        + sorted(glob.glob(os.path.join(os.path.dirname(__file__), "blackbox_decode*.so")))
        + sorted(glob.glob(os.path.join(os.path.dirname(__file__), "blackbox_decode*.pyd")))
    ), None)

    _lib = None
    _libLock = threading.Lock()
    STALE_TEMP_SECONDS = 24 * 3600

    @classmethod
    def _loadLibrary(cls):
        if cls._lib is None:
            if cls.LIBRARY_SO is None:
                raise ImportError(
                    "blackbox_decode library not found next to indiflight_log_importer.py. "
                    "The package was probably installed without compiling the C decoder; "
                    "reinstall it from a wheel or with a C compiler available.")
            lib = ctypes.CDLL(cls.LIBRARY_SO)
            lib.main.argtypes = (ctypes.c_int, ctypes.POINTER(ctypes.c_char_p))
            lib.main.restype = ctypes.c_int
            cls._lib = lib
        return cls._lib

    @classmethod
    def _removeStaleTempDirs(cls):
        # Temporary folders are removed right after decoding. Leftovers from
        # killed processes are deleted once they are old enough to surely not
        # be in use anymore.
        cutoff = time.time() - cls.STALE_TEMP_SECONDS
        for path in glob.glob(os.path.join(tempfile.gettempdir(), cls.TEMP_PREFIX + "*")):
            try:
                if os.path.getmtime(path) <= cutoff:
                    shutil.rmtree(path, ignore_errors=True)
            except OSError:
                pass  # removed concurrently by another process

    @staticmethod
    def _readText(path):
        try:
            with open(path, 'r') as file:
                return file.read()
        except FileNotFoundError:
            return None

    @staticmethod
    def modeToText(bits):
        # rc_modes.h:boxId_e, but only the first 32 bits i guess, because
        # blackbox.c:1200 only memcpys 4 bytes
        def single(bit):
            match(bit):
                case 0: return "ARM"
                case 1: return "ANGLE"
                case 2: return "HORIZON"
                case 3: return "MAG"
                case 4: return "HEADFREE"
                case 5: return "PASSTHRU"
                case 6: return "FAILSAFE"
                case 7: return "GPSRESCUE"
                case 8: return "WAYPOINTS"
                case 9: return "POSCTL"
                case 10: return "CATAPULT"
                case 11: return "LEARNER"
                case 12: return "PIDCTL"
                case 13: return "NNCTL"
                case 14: return "ANTIGRAVITY"
                case 15: return "HEADADJ"
                case 16: return "CAMSTAB"
                case 17: return "BEEPERON"
                case 18: return "LEDLOW"
                case 19: return "CALIB"
                case 20: return "OSD"
                case 21: return "TELEMETRY"
                case 22: return "SERVO1"
                case 23: return "SERVO2"
                case 24: return "SERVO3"
                case 25: return "BLACKBOX"
                case 26: return "AIRMODE"
                case 27: return "3D"
                case 28: return "FPVANGLEMIX"
                case 29: return "BLACKBOXERASE"
                case 30: return "RESETHOME"
                case 31: return "CAMERA1"
                case 32: return "CAMERA2"
                case 33: return "CAMERA3"
                case 34: return "FLIPOVERAFTERCRASH"
                case 35: return "PREARM"
                case 36: return "THROWTOARM"
                case 37: return "BEEPGPSCOUNT"
                case 38: return "VTXPITMODE"
                case 39: return "PARALYZE"
                case 40: return "USER1"
                case 41: return "USER2"
                case 42: return "USER3"
                case 43: return "USER4"
                case 44: return "PIDAUDIO"
                case 45: return "ACROTRAINER"
                case 46: return "VTXCONTROLDISABLE"
                case 47: return "LAUNCHCONTROL"
                case 48: return "MSPOVERRIDE"
                case 49: return "STICKCOMMANDDISABLE"
                case 50: return "BEEPERMUTE"
                case 51: return "READY"

        try:
            return [single(bit) for bit in bits]
        except TypeError:
            return single(bits)

    def __init__(self, filename, logId=1, timeRange=None, resetTime=True):
        # check inputs
        if logId < 1 or logId > 99:
            raise ValueError(f"logId must be between 1 and 99. Was {logId}")

        self.logIdStr = str(logId).zfill(2)

        self.filename = filename

        # Decode into a private temporary folder in /tmp (named after a hash of
        # the log path, plus a random suffix) and delete it as soon as everything
        # is parsed into memory: decoded csvs are large and are never reused.
        # Several processes or threads can load logs, even the same one, at once.
        self._removeStaleTempDirs()
        tag = hashlib.sha1(f"{os.path.abspath(filename)}:{logId}".encode()).hexdigest()[:12]
        with tempfile.TemporaryDirectory(prefix=f"{self.TEMP_PREFIX}{tag}-") as tmpdir:
            # the decoder writes its output next to its input, so give it a link
            tmp_bfl = os.path.join(tmpdir, "log.bfl")
            try:
                os.symlink(os.path.abspath(filename), tmp_bfl)
            except OSError:
                shutil.copy(filename, tmp_bfl)  # filesystems without symlinks

            # convert to csv
            logger.info("Parsing logfile")
            argv = [b"blackbox_decode", b"--index", str(logId).encode(), os.fsencode(tmp_bfl)]
            argv_ctypes = (ctypes.c_char_p * len(argv))(*argv)
            lib = self._loadLibrary()
            # the decoder keeps its state in globals, so only one call at a time
            with self._libLock:
                ret = lib.main(len(argv), argv_ctypes)
            if ret != 0:
                raise RuntimeError(
                    f"blackbox_decode failed on log {logId} of {filename} (code {ret}), "
                    "see stderr for details. Corrupt log, or wrong logId?")

            # dump data rows into pandas frame. # TODO: only import until range?
            logger.info("Importing into dataframe")
            self.raw = pd.read_csv(os.path.join(tmpdir, f"log.{self.logIdStr}.csv"), skipinitialspace=True)
            self.raw.set_index('loopIteration', inplace=True)

            # header and event files are small: keep their text for outputCsv()
            self._headersText = self._readText(os.path.join(tmpdir, f"log.{self.logIdStr}.headers.csv"))
            self._eventsText = self._readText(os.path.join(tmpdir, f"log.{self.logIdStr}.event"))

        # get parameters
        try:
            par_frame = pd.read_csv(
                io.StringIO(self._headersText),
                skiprows=13,
                header=None,
                usecols=[0, 1],
                names=["parameter", "value"])

            self.parameters = par_frame.set_index("parameter")["value"].to_dict()

            # Attempt to convert each value in the dictionary to an integer if possible
            for key, value in self.parameters.items():
                try:
                    self.parameters[key] = int(value)
                except ValueError:
                    pass  # Leave the value as a string if it can't be converted
        except:
            logger.error(f"No header file for log {self.logIdStr} in {self.filename}. Likely empty or corrupt log. Continuing")
            self.parameters = {}

        # get events
        if self._eventsText is None:
            logger.error(f"No event file for log {self.logIdStr} in {self.filename}. Likely empty or corrupt log. Continuing")
        self.events = [json.loads(line) for line in (self._eventsText or "").splitlines() if line.strip()]

        self.num_learner_vars = sum([
            re.match(r'^fx_p_rls_x\[[0-9]+\]$', c) is not None 
            for c in self.raw.columns])

        # crop to time range and apply scaling
        logger.info("Apply scaling and crop to range")
        self.data = self._processData(timeRange, resetTime=resetTime)

        # parse rc box mode change events (use LogData.modeToText to decode)
        logger.info("Convert flight modes to events")
        self.flags = self._convertModeFlagsToEvents()
        logger.info("Done")

    def outputCsv(self, units: str, path=None):
        # copy csv back to folder if required
        fileStem = os.path.splitext(os.path.basename(self.filename))[0]
        outputPath = path if path is not None else os.path.dirname(self.filename)

        if not os.path.exists(outputPath):
            raise ValueError(f"CSV output path {outputPath} does not exist...")

        logger.warning(f"Outputting converted csv to {outputPath}/")

        # always write headers and events as decoded
        for ext, text in (("headers.csv", self._headersText), ("event", self._eventsText)):
            with open(os.path.join(outputPath, fileStem+f".{self.logIdStr}.{ext}"), 'w') as file:
                file.write(text or "")

        if units.lower() == "raw":
            self.raw.to_csv(
                os.path.join(outputPath, fileStem+f".{self.logIdStr}.raw.csv"),
                index=True)
        elif units.lower() == "si":
            self.data.to_csv(
                os.path.join(outputPath, fileStem+f".{self.logIdStr}.si.csv"),
                #float_format="%.8e", # output with float precision, not double. this made the file even more huge
                index=True
                )
        else:
            raise ValueError("outputCsv: units must be either 'raw' or 'si'")
        
    def outputRosbag(self):
        from sensor_msgs.msg import Imu, NavSatFix
        from geometry_msgs.msg import PoseStamped
        import rosbag2_py
        from rclpy.serialization import serialize_message
        from builtin_interfaces.msg import Time

        def to_ros_time(timestamp):
            """Helper to convert a timestamp to ROS 2 Time message"""
            sec = int(timestamp)
            nanosec = int((timestamp - sec) * 1e9)
            ros_time = Time()
            ros_time.sec = sec
            ros_time.nanosec = nanosec
            return ros_time

        # Initialize rosbag2 writer
        writer = rosbag2_py.SequentialWriter()
        writer.open(
            rosbag2_py.StorageOptions(uri="output.mcap", storage_id="mcap"),
            rosbag2_py.ConverterOptions(
                input_serialization_format="cdr", output_serialization_format="cdr"
            ),
        )

        # Create topics and their types
        writer.create_topic( rosbag2_py.TopicMetadata( name="/imu", type="sensor_msgs/Imu", serialization_format="cdr") )
        writer.create_topic( rosbag2_py.TopicMetadata( name="/pose", type="geometry_msgs/PoseStamped", serialization_format="cdr") )
        #writer.create_topic({'name': '/gps', 'type': 'sensor_msgs/NavSatFix', 'serialization_format': 'cdr'})

        # Iterate over each row in the DataFrame
        for index, row in self.data.iterrows():
            # Convert timestamp to ROS Time
            timestamp = to_ros_time(row['timeS'])

            # Populate IMU message
            imu_msg = Imu()
            imu_msg.header.stamp = timestamp
            # Example data for IMU, replace with your actual columns
            imu_msg.angular_velocity.x = row['gyroADCafterRpm[0]']
            imu_msg.angular_velocity.y = row['gyroADCafterRpm[1]']
            imu_msg.angular_velocity.z = row['gyroADCafterRpm[2]']
            writer.write('/imu', serialize_message(imu_msg), timestamp.sec * 1_000_000_000 + timestamp.nanosec)

            pose_msg = PoseStamped()
            pose_msg.header.stamp = timestamp
            pose_msg.header.frame_id = "map"
            pose_msg.pose.position.x = row['ekf_pos[0]']
            pose_msg.pose.position.y = row['ekf_pos[1]']
            pose_msg.pose.position.z = row['ekf_pos[2]']
            pose_msg.pose.orientation.w = row['ekf_quat[0]']
            pose_msg.pose.orientation.x = row['ekf_quat[1]']
            pose_msg.pose.orientation.y = row['ekf_quat[2]']
            pose_msg.pose.orientation.z = row['ekf_quat[3]']
            writer.write('/pose', serialize_message(pose_msg), timestamp.sec * 1_000_000_000 + timestamp.nanosec)

        print("Finished writing to ROS 2 bag file.")
        del writer

    def addToRerun(self, name: str, clockOffsetSeconds=0.):
        import rerun as rr

        # define elements to log
        point3 = [ # in 3D view: (column, showTraceAsWell, markerSize)
            ("ekf_pos", True, 0.005),
            ("extPos", True, 0.01),
            ("posSp", True, 0.01),
        ]
        arrow3 = [ # vectors: (direction, origin, lengthScaler)
            ("ekf_vel", "ekf_pos", 0.3),
            ("velSp", "posSp", 0.3),
        ]
        pose = [ # show a triad to indicate pose (origin, rotationQuaternion)
            ("ekf_pos", "ekf_quat"),
            ("extPos", "extQuat"),
            ("posSp", "quatSp"),
        ]
        timeseries = [ # just time series: (column, indices_or_minus_one)
            ("rcCommand", range(4)),
            ("vbatLatest", -1),
            ("amperageLatest", -1),
            ("gyroSp", range(3)),
            ("gyroADCafterRpm", range(3)),
            ("gyroADC", range(3)),
            ("alphaSp", range(3)),
            ("alpha", range(3)),
            ("spfSp", range(3)),
            ("accADCafterRpm", range(3)),
            ("accSmooth", range(3)),
            ("dv", range(6)),
            ("u", range(4)),
            ("u_state", range(4)),
            ("motor", range(4)),
            ("omega", range(4)),
            ("omegaUnfiltered", range(4)),
            ("omega_dot", range(4)),
            ("extTime", -1),
            ("posSp", range(3)),
            ("pos", range(3)),
            ("velSp", range(3)),
            ("vel", range(3)),
            ("accSp", range(3)),
            ("wind_tilt", range(2)),
            ("wind_bias", range(2)),
            ("wind_dir", -1),
            ("wind_dir_std", -1),
            ("wind_swept", range(2)),
            ("wind_state", -1),
            ("extPos", range(3)),
            ("extVel", range(3)),
            ("extQuat", range(4)),
            ("ekf_pos", range(3)),
            ("ekf_vel", range(3)),
            ("ekf_quat", range(4)),
            ("ekf_acc_b", range(3)),
            ("ekf_gyro_b", range(3)),
            ("flightModeFlags", -1),
        ]

        # prepare arrays and lambdas
        timeS = self.data["timeS"].to_numpy() + clockOffsetSeconds
        getValues = lambda s, ir: self.data[[f"{s}[{i}]" for i in ir]].to_numpy().flatten()
        getPart = lambda i: [i for _ in range(self.N)]
        getManyOf = lambda x: np.ones(self.N)*x

        # get axis system correct
        rr.log(name, rr.ViewCoordinates.FRD, static=True)

        # log positions
        for p, trace, r in point3:
            rr.send_columns(
                f"{name}/{p}",
                times=[rr.TimeSecondsColumn("time", timeS)],
                components=[ rr.Points3D.indicator(),
                             rr.components.Position3DBatch( getValues(p, range(3)) ).partition(getPart(1)),
                             rr.components.RadiusBatch( getManyOf(0.075) ) ]
                )
            if trace:
                rr.log(
                    f"{name}/{p}/trace",
                    rr.Points3D( getValues(p, range(3)), radii=r ),
                    timeless=True
                )

        # log vectors
        for vec, orig, scale in arrow3:
            rr.send_columns(
                f"{name}/{vec}",
                times=[rr.TimeSecondsColumn("time", timeS)],
                components=[ rr.Arrows3D.indicator(),
                             rr.components.Vector3DBatch( scale*getValues(vec, range(3)) ).partition(getPart(1)),
                             rr.components.Position3DBatch( getValues(orig, range(3)) ).partition(getPart(1)),
                             rr.components.RadiusBatch( getManyOf(0.025) ) ]
                )

        # log axes triads
        for p, q in pose:
            rr.send_columns(
                f"{name}/{q}",
                times=[rr.TimeSecondsColumn("time", timeS)],
                components=[ rr.Transform3D.indicator(),
                             rr.components.Translation3DBatch( getValues(p, range(3)) ).partition(getPart(1)),
                             rr.components.RotationQuatBatch( getValues(q, [1,2,3,0]) ).partition(getPart(1)), # reverse quaternin component order
                             rr.components.AxisLengthBatch( getManyOf(0.5) ) ]
            )

        # log scalar timeseries
        for s, ir in timeseries:
            if not any(c == s or c.startswith(f"{s}[") for c in self.data.columns):
                continue # not in this log (e.g. wind_* needs USE_TRAJECTORY_TRACKER)
            try:
                for i in ir:
                    rr.send_columns(
                        f"{name}/timeseries/{s}/{i}",
                        times=[rr.TimeSecondsColumn("time", timeS)],
                        components=[ rr.components.ScalarBatch( getValues(s, [i]) ) ],
                    )
            except TypeError:
                rr.send_columns(
                    f"{name}/timeseries/{s}",
                    times=[rr.TimeSecondsColumn("time", timeS)],
                    components=[ rr.components.ScalarBatch( self.data[s] ) ],
                )

        # log flight mode changes (must be last)
        for _, row in self.flags.iterrows():
            time = row["timeUs"] * 1e-6 + clockOffsetSeconds
            enable = IndiflightLog.modeToText(row["enable"])
            disable = IndiflightLog.modeToText(row["disable"])

            rr.set_time_seconds("time", time)
            rr.log(
                f"{name}/events",
                rr.TextLog(f"[IndiflightLog] FC Time {time:.3f}: Enabled flight modes {enable}, Disabled flight modes {disable}",
                           level=rr.TextLogLevel.INFO)
            )

        # log other events
        for event in self.events:
            time = event['time'] * 1e-6 + clockOffsetSeconds
            msg = event['name']

            rr.set_time_seconds("time", time)
            rr.log(
                f"{name}/events",
                rr.TextLog(f"[IndiflightLog] FC Time {time:.3f}: Received event: {msg}",
                           level=rr.TextLogLevel.WARN)
            )

    def crop(self, start, stop):
        timeS = self.data['timeS']
        boolarr = (timeS >= start) & (timeS <= stop)
        return self.data[boolarr], timeS[boolarr].to_numpy()

    def resample(self, t_sample):
        # strip duplicates
        self.data = self.data[~self.data.index.duplicated(keep='first')]

        self.data.set_index(self.data['timeUs'], inplace=True)

        # Generate the new index based on the desired interval
        new_index = np.arange(self.data.index.min(),
                              self.data.index.max() + t_sample,
                              t_sample)

        self.data = pd.concat([self.data, pd.DataFrame(index=new_index)])
        self.data = self.data.loc[~self.data.index.duplicated(keep='first')]
        self.data = self.data.sort_index().interpolate(method="index")
        self.data = self.data.loc[new_index]
        self.data = self.data.reset_index() # defragment
        self.data = self.data.drop('index', axis=1) # remove "index" column

    def _processData(self, timeRange, resetTime=True):
        t0 = self.raw['time'].iloc[0] if resetTime else 0

        # crop relevant time range out of raw, and adjust time
        if timeRange is not None:
            data = self.raw[ ( (self.raw['time'] - t0) > timeRange[0]*1e3 )
                        & ( (self.raw['time'] - t0) <= timeRange[1]*1e3) ].copy(deep=True)
        else:
            data = self.raw.copy(deep=True)

        self.N = len(data)

        # manage time in s, ms and us
        if resetTime:
            data['time'] -= self.raw['time'].iloc[0]

        data['timeUs'] = data['time'].copy(deep=True)
        timeUs = data['timeUs'].to_numpy()
        data['timeMs'] = 1e-3 * timeUs
        data['timeS'] = 1e-6 * timeUs

        # adjust column units
        if "blackbox_high_resolution" in self.parameters.keys():
            highRes = 10. if self.parameters['blackbox_high_resolution'] else 1.
        else:
            highRes = 1.

        # motor[] is motor_normalized mapped linearly onto [motorOutputLow, motorOutputHigh]
        # (core.c), and the header logs exactly these endpoints
        motorLow, motorHigh = self.DSHOT_MIN, self.DSHOT_MAX
        if "motorOutput" in self.parameters.keys():
            try:
                motorLow, motorHigh = (float(v) for v in str(self.parameters["motorOutput"]).split(","))
            except ValueError:
                pass

        # Unit conversion of every logged signal. Must mirror loadMainState()
        # in src/main/blackbox/blackbox.c (and the slow fields table). Checked
        # against indiflight and the kibangadas modular_drone_learning fork.
        # Every signal of blackboxMainFields[] / blackboxSlowFields[] is either
        # handled by a branch below (the comment of each branch lists all
        # signals it catches, also those caught only via startswith), or is
        # intentionally left raw because it has no SI meaning or is SI already:
        #
        #   time               us (timeUs/timeMs/timeS are derived above)
        #   magADC[0..2]       raw magnetometer units
        #   debug[0..3]        meaning depends on debug_mode
        #   servo[5]           tricopter tail servo, PWM us
        #   rpmOmega_f[0..7]   rad/s already (fork only)
        #   rpmControlRan[0..7] 0/1 flag (fork only)
        #   extTime            us
        #   latest_key_pressed, tt_active, nn_active: integer flags/codes
        #   GPS_numSat         count
        #   GPS_coord[0..1]    deg already: logged as 1e-7 deg, but
        #                      blackbox_decode prints it as degrees
        #   LEARNER/rls fields handled further down (partly commented out)
        #
        # GPS frames are merged into the main csv (blackbox_decode mergeGPS
        # default); before the first GPS frame their columns read 0.
        #
        # Branch order matters where prefixes overlap: 'rcCommand[3]' before
        # 'rcCommand', 'setpoint[3]' before 'setpoint', 'accSp' before 'acc',
        # 'omega_dot' before 'omega', 'd[' never matches 'debug' or 'dv'.
        for col in data.columns:
            if col == 'loopIteration':
                data[col] = data[col].astype(int)
            elif col.startswith('axis'):
                # axisP, axisI, axisD, axisF [0..2]: PID terms, mixer divides
                # by PID_MIXER_SCALING = 1000 -> [-1, 1] full mixer authority
                data[col] /= 1000.
            elif col == 'rssi':
                # 0..RSSI_MAX_VALUE (1023) -> [0, 1]
                data[col] /= 1023.
            elif col == 'GPS_altitude':
                # altCm / 10, i.e. dm -> m (blackbox_decode prints it raw)
                data[col] /= 10.
            elif col == 'GPS_speed':
                # cm/s -> m/s (blackbox_decode prints it raw, unitGPSSpeed RAW)
                data[col] /= self.METER_TO_CM
            elif col == 'GPS_ground_course':
                # logged as 0.1 deg, blackbox_decode already prints deg -> rad
                data[col] /= self.RADIANS_TO_DEGREES
            elif col == 'rcCommand[3]':
                # throttle 1000..2000 * highRes -> [0, 1]
                data[col] -= 1000. * highRes
                data[col] /= 1000. * highRes
            elif col.startswith('rcCommand'):
                # rcCommand[0..2]: -500..500 * highRes -> [-1, 1]
                data[col] /= 500. * highRes
            elif col == 'setpoint[3]':
                # mixer throttle * 1000 -> [0, 1]
                data[col] /= 1000.
            elif col.startswith('setpoint'):
                # setpoint[0..2]: PID rate setpoint deg/s * highRes -> rad/s
                data[col] /= self.RADIANS_TO_DEGREES * highRes
            elif col == 'vbatLatest':
                # 0.01 V -> V
                data[col] /= 100.
            elif col == 'amperageLatest':
                # 0.01 A -> A
                data[col] /= 100.
            elif col == 'baroAlt' or col == 'surfaceRaw':
                # baro altitude, rangefinder altitude: cm -> m
                data[col] /= self.METER_TO_CM
            elif col.startswith('gyro'):
                # gyroADC, gyroADCafterRpm, gyroSp, gyroFf (fork):
                # deg/s * highRes -> rad/s
                data[col] /= self.RADIANS_TO_DEGREES * highRes
            elif col.startswith('accSp'):
                # accSp[0..2]: cm/s^2 -> m/s^2
                data[col] /= self.METER_TO_CM
            elif col.startswith('acc'):
                # accSmooth, accADCafterRpm: raw, acc_1G = 1g -> m/s^2
                data[col] *= self.ONE_G / self.parameters['acc_1G']
            elif re.match(r'^motor\[[0-9]+\]$', col):
                # motor[0..7]: [motorOutputLow, motorOutputHigh] -> [0, 1]
                # (does not match the motor_N_rls_* learner fields)
                data[col] -= motorLow
                data[col] /= (motorHigh - motorLow)
            elif col.startswith('quat') or col.startswith('extQuat') or col.startswith('ekf_quat') or col.startswith('localQuat'):
                # quat, quatSp, quatSpPreFf (fork), ekf_quat, localQuat,
                # extQuat (legacy): * UNIT_FLOAT_TO_SIGNED16VB -> unit quaternion
                data[col] /= self.UNIT_FLOAT_TO_SIGNED16VB
            elif col.startswith('alpha'):
                # alpha, alphaSp: deg/s^2 * 0.1 -> rad/s^2
                data[col] /= self.RADIANS_TO_DECADEGREES
            elif col.startswith('spfSp'):
                # spfSp[0..2]: cm/s^2 -> m/s^2
                data[col] /= self.METER_TO_CM
            elif col.startswith('spf_corrected'):
                # spf_corrected[0..2] (learner): 100 * learnRun.fxSpf, cm/s^2 -> m/s^2
                data[col] /= self.METER_TO_CM
            elif col.startswith('dv'):
                # dv[0..5]: pseudocontrol * 10
                data[col] /= 10.
            elif col.startswith('d['):
                # d[0..7] (fork): * UNIT_FLOAT_TO_SIGNED16VB -> [-1, 1]
                data[col] /= self.UNIT_FLOAT_TO_SIGNED16VB
            elif col.startswith('u['):
                # u[0..7]: * UNIT_FLOAT_TO_SIGNED16VB -> [-1, 1]
                data[col] /= self.UNIT_FLOAT_TO_SIGNED16VB
            elif col.startswith('u_state'):
                # u_state[0..7]: * UNIT_FLOAT_TO_SIGNED16VB -> [-1, 1]
                data[col] /= self.UNIT_FLOAT_TO_SIGNED16VB
            elif col.startswith('rpmCmd_f'):
                # rpmCmd_f[0..7] (fork): * UNIT_FLOAT_TO_SIGNED16VB -> [-1, 1]
                data[col] /= self.UNIT_FLOAT_TO_SIGNED16VB
            elif col.startswith('omega_dot'):
                # omega_dot[0..7]: rad/s^2 * 0.01 -> rad/s^2
                data[col] *= 100
            elif col.startswith('omega'):
                # omega, omegaUnfiltered, omegaSp (fork): rad/s already
                data[col] /= 1.
            elif col.startswith('servo_feedback'):
                # servo_feedback[0..3]: centidegrees -> rad
                data[col] /= 100 * self.RADIANS_TO_DEGREES
            elif col in ('pitot_pressureZero', 'pitot_pressure'):
                # 0.01 Pa -> Pa
                data[col] /= 100.
            elif col == 'pitot_temperature':
                # 0.01 K -> K
                data[col] /= 100.
            elif col == 'pitot_airSpeed':
                # cm/s -> m/s
                data[col] /= self.METER_TO_CM
            elif col.startswith('pos') or col.startswith('extPos') or col.startswith('ekf_pos') or col.startswith('localPos'):
                # pos, posSp, ekf_pos, localPos, extPos (legacy): mm -> m
                data[col] /= self.METER_TO_MM
            elif col.startswith('vel') or col.startswith('extVel') or col.startswith('ekf_vel') or col.startswith('localVel'):
                # vel, velSp, ekf_vel, localVel, extVel (legacy): cm/s -> m/s
                data[col] /= self.METER_TO_CM
            elif col.startswith('extAtt') or col.startswith('ekf_att'):
                # extAtt, ekf_att: legacy, no longer in blackbox.c (/1000)
                data[col] /= 1000.
            elif col.startswith('wind_tilt') or col.startswith('wind_bias'):
                # wind_tilt[0..1] (NED), wind_bias[0..1] (heading frame fwd,
                # right): horizontal thrust axis component * 1e4 -> [-1, 1]
                data[col] /= 10000.
            elif col == 'wind_dir' or col == 'wind_dir_std':
                # 0.1 deg -> rad. wind_dir: direction the wind comes FROM
                data[col] /= 10. * self.RADIANS_TO_DEGREES
            elif col.startswith('wind_swept'):
                # wind_swept[0..1] (positive / negative spin): deg -> rad
                data[col] /= self.RADIANS_TO_DEGREES
            elif col == 'wind_state':
                # bits: 1 sampling, 2 positive-spin fit valid,
                # 4 negative-spin fit valid (both: spin offset cancelled)
                data[col] = data[col].astype(int)
            elif col == 'fc_phase':
                # bit field, blackbox.c:blackboxFcPhase(): bits 0-2 throwState+1,
                # 3-5 learningQueryState+1, 6-8 catapultState+1, 9 armed,
                # 10 POSITION_MODE, 11 WAYPOINT_MODE, 12 LEARNER_MODE, 13 idle hold
                data[col] = data[col].astype(int)
            elif col == 'ext_model_id' or col == 'ext_model_status':
                # model uplink ack (flight/ext_model.c): fit id, extModelStatus_e
                # (2 valid, 3 applied, >= 16 rejected)
                data[col] = data[col].astype(int)
            elif col.startswith('ekf_acc_b'):
                # ekf_acc_b[0..2]: mm/s^2 -> m/s^2
                data[col] /= 1000.
            elif col.startswith('ekf_gyro_b'):
                # ekf_gyro_b[0..2]: mdeg/s -> rad/s
                data[col] /= self.RADIANS_TO_DEGREES * 1000.
            # elif (match := re.match(r'^motor_[0-9]+_rls_x\[([0-9]+)\]$', col)):
            #     bbscaler = 1000.
            #     yscaler = 0.001
            #     if match.group(1) in ['0', '1', '2']:
            #         # a, b, and w0
            #         ascaler = 1.
            #     elif match.group(1) in ['3']:
            #         # time constant
            #         ascaler = 0.0001
            #     else:
            #         raise NotImplementedError(f"Regressor {match.group(1)} not expected")

            #     data[col] /= bbscaler * yscaler / ascaler
            # elif (match := re.match(r'^fx_([xyzpqr])_rls_x\[([0-9]+)\]$', col)):
            #     bbscaler = 1000.
            #     if match.group(1) in ['x', 'y', 'z']:
            #         # forces. All 4 regressors have scale 1e-5. Output has scaler 10.
            #         yscaler = 10.
            #         ascaler = 1e-5
            #     elif match.group(1) in ['p', 'q', 'r']:
            #         # rotations. First 4 regressors have scale 1e-5. Last 4 scale 1e-3 Output has scaler 1.
            #         yscaler = 1.
            #         num_vars = 8 if self.num_learner_vars > 8 else 4
            #         w2vars = [str(i) for i in range(num_vars)]
            #         wdotvars = [str(i) for i in range(num_vars, num_vars*2)]
            #         if match.group(2) in w2vars:
            #             ascaler = 1e-5
            #         elif match.group(2) in wdotvars:
            #             ascaler = 1e-3
            #         else:
            #             raise NotImplementedError(f"Regressor {match.group(2)} not expected")
            #     else:
            #         raise NotImplementedError(f"Output {match.group(1)} not expected")

            #     data[col] /= bbscaler * yscaler / ascaler
            # elif (match := re.match(r'^imu_rls_x\[([0-9]+)\]$', col)):
            #     if match.group(1) not in ['0', '1', '2']:
            #         raise NotImplementedError(f"Output {match.group(1)} not expected")
            #         # forces. All 4 regressors have scale 1e-5. Output has scaler 10.
            #     bbscaler = 1000.
            #     yscaler = 1.
            #     ascaler = 1e-2
            #     data[col] /= bbscaler * yscaler / ascaler
            elif col.startswith("learner_gains") or col.startswith("learnerGains"):
                # learner_gains[i]: gain * 10 (learnerGains: older logs)
                data[col] /= 10.
            elif (col.startswith("hoverAttitude")):
                data[col] /= self.UNIT_FLOAT_TO_SIGNED16VB
            elif (match := re.match(r'^.*_lambda$', col)):
                data[col] /= self.UNIT_FLOAT_TO_UNSIGNED16VB
            elif (match := re.match(r'^.*_e_var$', col)):
                data[col] /= 0.001 * ((1 << 16) - 1)
            elif (col == "flightModeFlags") or (col == "stateFlags")\
                    or (col == "failsafePhase") or (col == "rxSignalReceived")\
                    or (col == "rxFlightChannelsValid") or (col == "rxFlightChannelValid"):
                # all of blackboxSlowFields[] (rxFlightChannelValid: old typo,
                # kept for compatibility): integer flags, empty before the
                # first slow frame
                with pd.option_context("future.no_silent_downcasting", True):
                    data.replace({col: {"": 0}}, inplace=True)
                data[col] = data[col].astype(int)

        return data

    def _convertModeFlagsToEvents(self):
        # parse changes in flightModeFlags column into its own dataframe
        flags = []
        lastFlags = 0
        for index, row in self.data.iterrows():
            # for some reason, flightModeFlags in the logs doesnt correspond to
            # flightModeFlags in betaflight, but to rcModeActivationMask...
            currentFlags = int(row['flightModeFlags'])
            e, d = IndiflightLog._getModeChanges(currentFlags, lastFlags)
            lastFlags = currentFlags

            if (len(e) + len(d)) > 0:
                flags.append({'loopIteration': index, 
                                'timeUs': int(row['timeUs']),
                                "enable": e, 
                                "disable": d})

        if (len(flags) == 0):
            df = pd.DataFrame(columns=["loopIteration", "timeUs", "enable", "disable"])
            return df

        df = pd.DataFrame(flags)
        df.set_index('loopIteration', inplace=True)
        return df

    @staticmethod
    def _getModeChanges(new, old=0):
        # find if bits have been turned on (enabled) or turned off (enabled) 
        # between two int32
        enabled = []
        disabled = []
        for i in range(32):
            bitSel = (1 << i)
            if (new & bitSel) and not (old & bitSel):
                enabled.append(i)
            elif not (new & bitSel) and (old & bitSel):
                disabled.append(i)

        return enabled, disabled

    def resetTime(self):
        self.data['timeS'] -= self.data['timeS'].iloc[0]
        self.data['timeMs'] -= self.data['timeMs'].iloc[0]
        self.data['timeUs'] -= self.data['timeUs'].iloc[0]

    def plot(self):
        with plt.rc_context(rc=local_rc):
            # plot some overview stuff
            f, axs = plt.subplots(4, 4, figsize=(12,9), sharex='all', sharey='row')
            axs[2, 3].axis('off')
            axs[3, 3].axis('off')

            for i in range(4):
                line1, = axs[0, i].plot(self.data['timeMs'], self.data[f'omega[{i}]'], label=f'onboard rpm omega[{i}]')

                yyax = axs[0, i].twinx()
                line2, = yyax.plot(self.data['timeMs'], self.data[f'u[{i}]'], label=f'command u[{i}]', color='orange')
                yyax.tick_params('y', colors='orange')
                yyax.set_ylim(bottom=-0.1, top=1.1)

                lines = [line1, line2]
                labels = [line.get_label() for line in lines]

                axs[0, i].legend(lines, labels)
                axs[0, i].set_ylim(bottom=-0.1, top=1.1)
                if (i==0):
                    axs[0, i].set_ylabel("Motor command/output [-], [rad/s]")

            for i in range(4):
                axs[1, i].plot(self.data['timeMs'], self.data[f'omega_dot[{i}]'], label=f'onboard drpm omega_dot[{i}]')
                axs[1, i].legend()
                if (i==0):
                    axs[1, i].set_ylabel("Motor acceleration [rad/s/s]")
                if (i==3):
                    axs[1, i].set_xlabel("Time [ms]")


            for i in range(3):
                axs[2, i].plot(self.data['timeMs'], self.data[f'alpha[{i}]'], label=f'onboard angular accel alpha[{i}]')
                axs[2, i].legend()
                if (i==0):
                    axs[2, i].set_ylabel("Angular acceleration [rad/s/s]")

            for i in range(3):
                axs[3, i].plot(self.data['timeMs'], self.data[f'accSmooth[{i}]'], label=f'onboard linear accSmooth[{i}]')
                axs[3, i].legend()
                axs[3, i].set_xlabel("Time [ms]")
                if (i==0):
                    axs[3, i].set_ylabel("Specific force [N/kg]")

            # Maximize the window on Linux
            mgr = plt.get_current_fig_manager()
            mgr.resize(1920, 1080)

            f.show()
            return f

    def compare(self, other, other_offset=0, self_name='A', other_name='B'):
        a = self_name
        b = other_name

        with plt.rc_context(rc=local_rc):
            f, axs = plt.subplots(4, 4, figsize=(12,9), sharex='all', sharey='row')
            f.suptitle(f"Log comparison -- {a} vs {b}")
            axs[2, 3].axis('off')
            axs[3, 3].axis('off')

            otherTimeMs = other.data['timeMs'] - other_offset;

            for i in range(4):
                line1, = axs[0, i].plot(self.data['timeMs'], self.data[f'omega[{i}]'], label=f'{a}: onboard rpm omega[{i}]')
                line1b, = axs[0, i].plot(otherTimeMs, other.data[f'omega[{i}]'], linestyle='--', label=f'{b}: onboard rpm omega[{i}]')

                yyax = axs[0, i].twinx()
                line2, = yyax.plot(self.data['timeMs'], self.data[f'u[{i}]'], label=f'{a}: command u[{i}]', color='green')
                line2b, = yyax.plot(otherTimeMs, other.data[f'u[{i}]'], linestyle='--', label=f'{b}: command u[{i}]', color='black')
                yyax.tick_params('y', colors='green')
                yyax.set_ylim(bottom=0)

                lines = [line1, line1b, line2, line2b]
                labels = [line.get_label() for line in lines]

                axs[0, i].legend(lines, labels)
                axs[0, i].set_ylim(bottom=0)
                if (i==0):
                    axs[0, i].set_ylabel("Motor command/output [-], [rad/s]")

            for i in range(4):
                axs[1, i].plot(self.data['timeMs'], self.data[f'omega_dot[{i}]'], label=f'{a}: onboard drpm omega_dot[{i}]')
                axs[1, i].plot(otherTimeMs, other.data[f'omega_dot[{i}]'], linestyle='--', label=f'{b}: onboard drpm omega_dot[{i}]')
                axs[1, i].legend()
                if (i==0):
                    axs[1, i].set_ylabel("Motor acceleration [rad/s/s]")
                if (i==3):
                    axs[1, i].set_xlabel("Time [ms]")

            for i in range(3):
                axs[2, i].plot(self.data['timeMs'], self.data[f'alpha[{i}]'], label=f'{a}: onboard angular accel alpha[{i}]')
                axs[2, i].plot(otherTimeMs, other.data[f'alpha[{i}]'], linestyle='--', label=f'{b}: onboard angular accel alpha[{i}]')
                axs[2, i].legend()
                if (i==0):
                    axs[2, i].set_ylabel("Angular acceleration [rad/s/s]")

            for i in range(3):
                axs[3, i].plot(self.data['timeMs'], self.data[f'accSmooth[{i}]'], label=f'{a}: onboard linear accSmooth[{i}]')
                axs[3, i].plot(otherTimeMs, other.data[f'accSmooth[{i}]'], linestyle='--', label=f'{b}: onboard linear accSmooth[{i}]')
                axs[3, i].legend()
                axs[3, i].set_xlabel("Time [ms]")
                if (i==0):
                    axs[3, i].set_ylabel("Specific force [N/kg]")

            # Maximize the window on Linux
            mgr = plt.get_current_fig_manager()
            mgr.resize(1920, 1080)

            f.show()
            return f
