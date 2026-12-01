using System.Collections.Generic;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Sensors.Physics;
using Ros2UnitySensors.Sensors.Vision;
using Rover.Core;
using UnityEngine;
using UnityEngine.Rendering.Universal;

namespace Rover.Sim
{
    /// <summary>
    /// Adds and configures the rover's sensors at runtime from SimConfig, on the URDF link transforms.
    /// Cameras are skipped entirely in physics-only mode.
    /// </summary>
    public class RoverSensorRig : MonoBehaviour
    {
        public ImuSensor Imu { get; private set; }
        public MagnetometerSensor Mag { get; private set; }
        public GnssSensor Gnss { get; private set; }
        public RealSenseD455Sensor D455 { get; private set; }
        public readonly List<CompressedWebcamSensor> Webcams = new List<CompressedWebcamSensor>();

        Transform Find(string link)
        {
            foreach (var t in GetComponentsInChildren<Transform>(true)) if (t.name == link) return t;
            Debug.LogWarning($"[RoverSensorRig] link '{link}' not found");
            return null;
        }

        void Awake()
        {
            var cfg = SimConfig.Current;
            int roverLayerMask = (1 << gameObject.layer) | (1 << global::Rover.Vehicle.RoverModel.ArmLayer);

            var imuLink = Find("imu_link");
            if (imuLink != null)
            {
                Imu = imuLink.gameObject.AddComponent<ImuSensor>();
                Imu.TopicName = cfg.Topics.Imu;
                Imu.PublishRate = cfg.Imu.RateHz;
                Imu.OrientationMode = cfg.Imu.OrientationMode == "relative" ? ImuOrientationMode.Relative : ImuOrientationMode.Enu;
                if (cfg.Imu.PublishMag) Mag = imuLink.gameObject.AddComponent<MagnetometerSensor>();
            }

            var gpsLink = Find("gps_link");
            if (gpsLink != null)
            {
                Gnss = gpsLink.gameObject.AddComponent<GnssSensor>();
                ApplyGnss(cfg.Gnss);
                Gnss.SecondaryAntenna = Find("gps_aux_link");
                Gnss.SkyMaskLayers = ~roverLayerMask;
                Gnss.TopicName = cfg.Topics.GpsFix;
                Gnss.VelocityTopic = cfg.Topics.GpsVel;
                Gnss.HeadingTopic = cfg.Topics.GpsHeading;
                Gnss.LegacyTopic = cfg.Topics.GpsLegacy;
                Gnss.GroundTruthTopic = cfg.Topics.GroundTruthFix;
            }

            if (cfg.PhysicsOnly) return;

            var camLink = Find("camera_link");
            if (camLink != null && cfg.Cameras.D455Enabled)
            {
                D455 = camLink.gameObject.AddComponent<RealSenseD455Sensor>();
                D455.TopicName = cfg.Topics.D455Namespace;
                D455.PublishRate = cfg.Cameras.D455RateHz;
                D455.ColorResolution = new Vector2Int(cfg.Cameras.D455Width, cfg.Cameras.D455Height);
                D455.DepthResolution = new Vector2Int(cfg.Cameras.D455Width, cfg.Cameras.D455Height);
                D455.PublishPointCloud = cfg.Cameras.D455PointCloud;
                ConfigureSensorCameraCull(D455.ColorCamera, 400f, 26f, shadows: true, postProcess: true);
                ConfigureSensorCameraCull(D455.DepthCamera, 20f, 8f, shadows: false, postProcess: false);
                SensorCameraFx.Attach(D455.ColorCamera, SensorCameraFx.Kind.D455);
                D455.EnableExposureNoise = true;
            }

            if (cfg.Cameras.WebcamsEnabled)
            {
                int webcamCount = Mathf.Clamp(cfg.Cameras.WebcamCount, 0, 3);
                for (int i = 0; i < webcamCount; i++)
                {
                    var link = Find($"webcam_{i}_link");
                    if (link == null) continue;
                    var go = new GameObject($"webcam_{i}_camera");
                    go.transform.SetParent(link, false);
                    go.layer = gameObject.layer;
                    var cam = go.AddComponent<Camera>();
                    cam.enabled = false; // rendered on demand by CameraRenderManager
                    ConfigureSensorCameraCull(cam, 150f, 16f, shadows: false, postProcess: false);
                    SensorCameraFx.Attach(cam, SensorCameraFx.Kind.Webcam);
                    var w = go.AddComponent<CompressedWebcamSensor>();
                    w.SetWebcamIndex(i);
                    w.TopicName = $"{cfg.Topics.WebcamPrefix}{i}/image_raw"; // ROS 2 names cannot start a token with a digit
                    w.PublishRate = cfg.Cameras.WebcamRateHz;
                    w.Resolution = new Vector2Int(cfg.Cameras.WebcamWidth, cfg.Cameras.WebcamHeight);
                    w.JpegQuality = 85; // C920 MJPEG at 640x480 shows little blocking
                    // Slow auto-exposure drift; per-pixel noise mostly comes from the GPU grain in SensorCameraFx.
                    w.EnableExposureNoise = true;
                    w.ExposureGainSigma = 0.04f;
                    w.ReadNoiseSigma = 3.0f; // C920 in daylight: ~2-4 counts of noise in flat sky after MJPEG
                    Webcams.Add(w);
                }
            }
        }

        void Start()
        {
            if (D455 != null)
            {
                D455.JpegQuality = 90;
                ConfigureSensorCameraCull(D455.ColorCamera, 400f, 26f, shadows: true, postProcess: true);
                ConfigureSensorCameraCull(D455.DepthCamera, 20f, 8f, shadows: false, postProcess: false);
                SensorCameraFx.Attach(D455.ColorCamera, SensorCameraFx.Kind.D455);
            }
        }

        static void ConfigureSensorCameraCull(Camera cam, float farClip, float scatterCullDist, bool shadows, bool postProcess)
        {
            if (cam == null) return;
            cam.farClipPlane = farClip;
            cam.allowMSAA = false;
            cam.allowHDR = postProcess;
            var dists = new float[32];
            dists[10] = scatterCullDist; // Layer 10 = small cobble scatter
            cam.layerCullDistances = dists;
            var uac = cam.GetUniversalAdditionalCameraData();
            if (uac != null)
            {
                uac.renderShadows = shadows;
                uac.renderPostProcessing = postProcess;
                uac.volumeLayerMask = ~0;
                uac.antialiasing = AntialiasingMode.None;
                uac.requiresColorOption = CameraOverrideOption.Off;
                uac.requiresDepthOption = CameraOverrideOption.Off;
            }
        }

        public void ApplyGnss(SimConfig.GnssSection g)
        {
            if (Gnss == null) return;
            Gnss.enabled = g.Mode != "off" && g.Mode != "none";
            switch (g.Mode)
            {
                case "sbas": Gnss.Mode = GnssMode.Sbas; break;
                case "rtk_float": Gnss.Mode = GnssMode.RtkFloat; break;
                case "rtk_fixed": case "rtk": Gnss.Mode = GnssMode.RtkFixed; break;
                default: Gnss.Mode = GnssMode.Standalone; break;
            }
            switch (g.Heading)
            {
                case "dual_antenna": Gnss.HeadingSource = HeadingSource.DualAntenna; break;
                case "course_over_ground": case "cog": Gnss.HeadingSource = HeadingSource.CourseOverGround; break;
                default: Gnss.HeadingSource = HeadingSource.None; break;
            }
            Gnss.DualAntennaBaselineM = g.DualAntennaBaselineM;
            Gnss.BaseStationLinked = g.BaseStationLinked;
            Gnss.EnableSkyMask = g.SkyMask;
            Gnss.PublishLegacyRoverGpsData = g.PublishLegacy;
            Gnss.PublishRate = g.RateHz;
        }
    }
}
