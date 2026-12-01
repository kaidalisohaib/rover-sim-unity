using System;
using System.Collections.Generic;
using System.IO;
using Newtonsoft.Json;
using Newtonsoft.Json.Serialization;
using UnityEngine;

namespace Rover.Core
{
    /// <summary>
    /// Runtime configuration. Defaults live here; sim_config.json and CLI flags override them.
    /// JSON keys are snake_case versions of the field names (e.g. RosIp -> "ros_ip").
    /// </summary>
    [Serializable]
    public class SimConfig
    {
        public RosSection Ros = new RosSection();
        public string Scenario = "compound_demolition_2027";
        public int Seed = 0;
        public bool PhysicsOnly = false;
        public float TimeScale = 1f;
        public string Quality = "medium";
        [Tooltip("Frame rate cap for the window (0 = uncapped). Frames above this cost CPU and GPU without helping the sim.")]
        public int MaxFps = 90;
        public PhysicsSection Physics = new PhysicsSection();
        public RoverSection Rover = new RoverSection();
        public GnssSection Gnss = new GnssSection();
        public ImuSection Imu = new ImuSection();
        public CameraSection Cameras = new CameraSection();
        public TfSection Tf = new TfSection();
        public TopicSection Topics = new TopicSection();

        [Serializable] public class RosSection
        {
            public string Ip = "127.0.0.1";
            public int Port = 10000;
            public bool ConnectOnStart = true;
            public bool ShowHud = false;
        }

        [Serializable] public class PhysicsSection
        {
            public float Timestep = 0.005f;
            public int SolverIterations = 16;
            public int SolverVelocityIterations = 4;
        }

        [Serializable] public class RoverSection
        {
            /// <summary>skid | 4ws</summary>
            public string SteeringMode = "skid";
            public float ExtraMassKg = 0f;
            /// <summary>Motor RPM / wheel RPM. Unknown on the real rover; 1.0 means /sim/esc/rpm_cmd is wheel RPM.</summary>
            public float GearRatio = 1f;
            public float MaxWheelTorqueNm = 20f;
            public float MaxWheelSpeedRadS = 10f;
            public float WheelAccelRadS2 = 20f;
            public float MaxSteerRateDegS = 120f;
            public float SteerTorqueNm = 30f;
            public int EncoderTicksPerRev = 4096;
            public float CmdTimeoutS = 0.5f;
            public float WheelFriction = 1.0f;
        }

        [Serializable] public class GnssSection
        {
            /// <summary>standalone | sbas | rtk_float | rtk_fixed</summary>
            public string Mode = "standalone";
            /// <summary>none | dual_antenna</summary>
            public string Heading = "none";
            public float DualAntennaBaselineM = 1.0f;
            public bool BaseStationLinked = true;
            public bool SkyMask = true;
            public bool PublishLegacy = true;
            public float RateHz = 10f;
        }

        [Serializable] public class ImuSection
        {
            /// <summary>relative | enu</summary>
            public string OrientationMode = "enu";
            public float RateHz = 100f;
            public bool PublishMag = false;
        }

        [Serializable] public class CameraSection
        {
            public bool D455Enabled = true;
            public float D455RateHz = 10f;
            public int D455Width = 848;
            public int D455Height = 480;
            public bool D455PointCloud = false;
            public bool WebcamsEnabled = true;
            [Tooltip("Number of front-to-rear webcams to create: 1 = front, 2 = front + arm, 3 = all cameras.")]
            public int WebcamCount = 2;
            public float WebcamRateHz = 10f;
            public int WebcamWidth = 640;
            public int WebcamHeight = 480;
            [Tooltip("Sensor camera renders allowed per frame. Higher keeps real time on slower machines; the D455 always renders on its own frame.")]
            public int MaxCapturesPerFrame = 3;
            [Tooltip("True: camera rates stay exact in sim time, so the sim slows down when frames are too slow. False: the sim keeps real time and cameras publish less often on slow machines.")]
            public bool ExactRates = true;
        }

        [Serializable] public class TfSection
        {
            public bool PublishOdom = true;
        }

        /// <summary>Every ROS topic name the sim uses. Change them here (sim_config.json, the Rover > Sim Settings
        /// window, or the ROS tab in the sim) to match your stack; they apply at the next start.</summary>
        [Serializable] public class TopicSection
        {
            [Header("Drive and arm (sim subscribes)")]
            public string CmdVel = "/cmd_vel";
            public string WheelCmd = "/drive/wheel_cmd";
            public string SteeringMode = "/drive/steering_mode";
            public string EscRpm = "/sim/esc/rpm_cmd";
            public string EscSteer = "/sim/esc/steer_cmd";
            public string Estop = "/sim/estop";
            public string ArmCmd = "/arm/joint_cmd";
            [Header("Sensors (sim publishes)")]
            public string Imu = "/imu/data";
            public string GpsFix = "/gps/fix";
            public string GpsVel = "/gps/vel";
            public string GpsHeading = "/gps/heading";
            public string GpsLegacy = "roverGPSData";
            public string WheelOdom = "/odom/wheels";
            public string JointStates = "/joint_states";
            public string Tf = "/tf";
            /// <summary>D455 namespace, realsense2_camera layout below it (color/image_raw, depth/image_rect_raw, ...).</summary>
            public string D455Namespace = "/camera/camera";
            /// <summary>Webcam i publishes {WebcamPrefix}{i}/image_raw/compressed and {WebcamPrefix}{i}/camera_info.</summary>
            public string WebcamPrefix = "/webcam_";
            [Header("Sim tools")]
            public string GroundTruthOdom = "/sim/ground_truth/odom";
            public string GroundTruthFix = "/sim/ground_truth/fix";
            public string ScenarioInfo = "/sim/scenario/info";
            public string Reset = "/sim/reset";
            public string RefereeMark = "/sim/referee/mark";
            public string RefereeResult = "/sim/referee/result";
            public string RefereeState = "/sim/referee/state";
            public string Command = "/sim/command";
            public string CommandResult = "/sim/command/result";
            public string Status = "/sim/status";
            [Header("Overlays (sim subscribes, VIEW tab)")]
            public string LocalizationOdom = "/odometry/filtered";
            public string NavPlan = "/plan";
            public string NavGoal = "/goal_pose";
        }

        // ------------------------------------------------------------------

        public static readonly JsonSerializerSettings JsonSettings = new JsonSerializerSettings
        {
            ContractResolver = new DefaultContractResolver { NamingStrategy = new SnakeCaseNamingStrategy() },
            Formatting = Formatting.Indented,
            ObjectCreationHandling = ObjectCreationHandling.Replace,
            MissingMemberHandling = MissingMemberHandling.Ignore,
        };

        static SimConfig _current;
        public static SimConfig Current => _current ??= Load();

        /// <summary>Forget the cached config, so the next Play (or Current) reads the file again.</summary>
        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
        public static void ResetCache() { _current = null; LoadedFrom = "defaults"; }

        public string ToJson() => JsonConvert.SerializeObject(this, JsonSettings);

        /// <summary>Write to path (default: the per-user settings file that both the Editor and players read).</summary>
        public void Save(string path = null)
        {
            path ??= DefaultPath;
            Directory.CreateDirectory(Path.GetDirectoryName(path));
            File.WriteAllText(path, ToJson());
        }

        /// <summary>Read a file without the command line (Editor settings window).</summary>
        public static SimConfig FromFile(string path)
        {
            var cfg = new SimConfig();
            if (path != null && File.Exists(path))
            {
                var populate = new JsonSerializerSettings(JsonSettings) { ObjectCreationHandling = ObjectCreationHandling.Auto };
                JsonConvert.PopulateObject(File.ReadAllText(path), cfg, populate);
            }
            return cfg;
        }
        public static string LoadedFrom { get; private set; } = "defaults";

        public static string DefaultPath => Path.Combine(Application.persistentDataPath, "sim_config.json");

        public static SimConfig Load()
        {
            var cfg = new SimConfig();
            string path = CommandLine.Get("-config") ?? (File.Exists(DefaultPath) ? DefaultPath : null);
            if (path != null)
            {
                try
                {
                    var populate = new JsonSerializerSettings(JsonSettings) { ObjectCreationHandling = ObjectCreationHandling.Auto };
                    JsonConvert.PopulateObject(File.ReadAllText(path), cfg, populate);
                    LoadedFrom = path;
                }
                catch (Exception e)
                {
                    Debug.LogError($"[SimConfig] Could not read {path}: {e.Message}. Using defaults.");
                }
            }
            cfg.ApplyCommandLine();
            return cfg;
        }

        void ApplyCommandLine()
        {
            Ros.Ip = CommandLine.Get("-ros-ip") ?? Ros.Ip;
            if (int.TryParse(CommandLine.Get("-ros-port"), out int port)) Ros.Port = port;
            Scenario = CommandLine.Get("-scenario") ?? Scenario;
            if (int.TryParse(CommandLine.Get("-seed"), out int seed)) Seed = seed;
            if (CommandLine.Has("-physics-only")) PhysicsOnly = true;
            if (float.TryParse(CommandLine.Get("-timescale"), System.Globalization.NumberStyles.Float,
                    System.Globalization.CultureInfo.InvariantCulture, out float ts)) TimeScale = ts;
            Quality = CommandLine.Get("-quality") ?? Quality;
            if (int.TryParse(CommandLine.Get("-max-fps"), out int maxFps)) MaxFps = maxFps;
            Rover.SteeringMode = CommandLine.Get("-steering") ?? Rover.SteeringMode;
            Gnss.Mode = CommandLine.Get("-gnss-mode") ?? Gnss.Mode;
            Gnss.Heading = CommandLine.Get("-gnss-heading") ?? Gnss.Heading;
            if (Application.isBatchMode && SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null)
                PhysicsOnly = true; // -nographics: cameras would only produce black frames
        }
    }

    public static class CommandLine
    {
        static string[] _args;
        static string[] Args => _args ??= Environment.GetCommandLineArgs();

        public static string Get(string flag)
        {
            for (int i = 0; i < Args.Length - 1; i++)
                if (string.Equals(Args[i], flag, StringComparison.OrdinalIgnoreCase)) return Args[i + 1];
            return null;
        }

        public static bool Has(string flag)
        {
            foreach (var a in Args) if (string.Equals(a, flag, StringComparison.OrdinalIgnoreCase)) return true;
            return false;
        }
    }
}
