# Rover Sim Sensors (com.ros2unity.sensors 1.1.0)

All sensor code lives in the UPM package [ros2-unity-sensors](https://github.com/kaidalisohaib/ros2-unity-sensors) (manifest entry `"com.ros2unity.sensors": "https://github.com/kaidalisohaib/ros2-unity-sensors.git#v1.1.0"`). This file lists the components, every parameter with its default, the runtime API the rover app calls, and the one-time URP step. Topic names, rates and frames follow `docs/INTERFACES.md`.

## 1. Setup

1. **Connector.** The package needs the McGill ROS-TCP-Connector fork v0.7.0-mcgill.3 (`MessagePool`, `RosTopicState.SetMessagePool`, `CompressedImageMsg.dataLength`). It is already in the manifest. UPM packages cannot list git dependencies, so it is not in the package's `package.json`.
2. **ROS 2 define.** Set the connector to ROS 2 (Robotics > ROS Settings > Protocol ROS2, which adds the `ROS2` scripting define). Without it, `TimeMsg` is the ROS 1 layout. The package compiles both ways.
3. **URP depth (D455, depth and RGB-D cameras).** No change is strictly needed. Depth sensors register their cameras, and the package enqueues its RenderGraph pass from `RenderPipelineManager.beginCameraRendering`, only for those cameras. To make the dependency explicit in the renderer asset (recommended, and required if you set `UrpLinearDepth.AutoInject = false`), do one of these:
   - Menu **Ros2UnitySensors > Setup URP Depth Feature**. It adds `SensorDepthRendererFeature` to every renderer of the active URP asset and is safe to run twice.
   - By hand: select `Assets/Settings/PC_Renderer.asset` > Inspector > **Add Renderer Feature** > **Sensor Depth Renderer Feature**. Leave *Pass Event* at `AfterRenderingTransparents`. Do the same for `Mobile_Renderer.asset` if that quality level is used.

   The pass and the feature never double-enqueue. Cameras without a depth sensor pay nothing.
4. **Tests.** Add `"testables": ["com.ros2unity.sensors"]` to `Packages/manifest.json` to see the package's EditMode tests (`Ros2UnitySensors.Tests.Editor`) in the Test Runner.
5. **Physics rate.** The IMU runs at 100 Hz, so set `Time.fixedDeltaTime` to 0.01 s or less. A sensor whose rate is above the physics rate publishes once per step and logs a warning. `SimulationClock` can set the physics rate itself (`_overridePhysicsTiming`), but it is off so that the rover app owns it.

## 2. Global API (namespace `Ros2UnitySensors.Core`)

| API | What it does |
|---|---|
| `SimulationClock` (MonoBehaviour) | Place **one** in the scene. Advances `SimClock` right after every physics step and publishes `rosgraph_msgs/Clock` on `TopicName` (default `/clock`), capped by `MaxPublishRateHz` (default 200). It publishes `t = 0` at Start. Time starts at 0 on every launch and is never persisted. Fields: `PublishClock` (true), `TopicName`, `MaxPublishRateHz`, `_overridePhysicsTiming` (false), `_physicsRateHz` (100), `_timeScale` (1). |
| `SimClock.Now` | New `builtin_interfaces/Time` with the current sim time. It allocates. |
| `SimClock.Stamp(TimeMsg)` / `SimClock.Stamp(HeaderMsg)` | Zero-allocation fill. Use it for every stamp the rover app publishes. |
| `SimClock.Seconds`, `SimClock.Nanoseconds` | Current sim time. Integer nanoseconds inside, so it does not drift. |
| `SimClock.Reset()` | Sets the time back to 0. Nothing calls it: `/clock` stays monotonic across scenario resets. |
| `SimClock.AdvanceStep(dt)` | Only if you step physics manually (`Physics.simulationMode = Script`) and have no `SimulationClock`. |
| `GeoReference.SetDatum(latDeg, lonDeg, ellipsoidalAltM)` | Call when a scenario loads. The Unity world origin is the datum, +X east, +Z north (true north at the datum), +Y up. The altitude is **ellipsoidal** (WGS84). Add the geoid undulation to an orthometric (CGVD2013) height. |
| `GeoReference.HasDatum`, `DatumLat`, `DatumLon`, `DatumAlt`, `event DatumChanged` | |
| `GeoReference.UnityToGeodetic(Vector3, out lat, out lon, out alt)` / `GeodeticToUnity(lat, lon, alt)` | Exact conversion through ECEF and the local ENU tangent plane, in double precision. Round trips are below 0.1 mm within 5 km (tested). Double overloads: `EnuToGeodetic(e, n, u, ...)` and `GeodeticToEnu(...)`. |
| `GeoReference.TrueBearingDeg(Vector3 unityForward)` | 0 = north, 90 = east, datum north. The overload `TrueBearingDeg(forward, position)` also corrects meridian convergence (about 0.06 deg per km east-west at 51 N). `NorthBearingAtRad(position)` returns that correction. |
| `GeoDatumSource` (MonoBehaviour, optional) | Sets the datum from inspector values in Awake. Defaults: 51.47, -112.7, 680 m. These are placeholders; the scenario datum wins. |
| `SensorRandom.GlobalSeed` (get/set) | Setting it, even to the same value, restarts every sensor's noise stream and raises `Reseeded`. Each sensor's stream is `Mix(GlobalSeed, StableSensorId)`, where the id is a hash of the component type and topic plus `SeedOffset`, so adding a sensor does not change the others. Default seed 1. |
| `SensorRandom.CreateStream(int id)` -> `Numerics.SensorRng` | `Gaussian()`, `Gaussian(sigma)`, `NextDouble()`, `NextUInt()`, `Range(a, b)`, `Chance(p)`. Use it for scenario randomisation too. `SensorRandom.StableId(string)` gives run-stable ids. |
| `SensorRuntime.PublishingEnabled` (true) | Master switch for all sensor messages. |
| `SensorRuntime.RequireConnection` (true) | Publish only while `ROSConnection.IsConnected`. Sensors keep sampling, so bias states stay continuous. |
| `SensorRuntime.CamerasEnabled` (true) | Set false for `-physics-only`. No camera renders or GPU readbacks. Renders are also skipped automatically on a null graphics device (`-nographics`). |
| `CameraRenderManager.MaxCapturesPerFrame` (0 = unlimited) | Spreads camera renders across frames. The manager is created automatically. |

## 3. Common sensor parameters (`Ros2SensorBase`)

Every sensor is a MonoBehaviour. Every field below is a serialized field with a public property of the same name, settable from code right after `AddComponent` (before `Start`) or at any time later.

| Property | Meaning |
|---|---|
| `TopicName` | Main topic. Setting it after Start re-advertises the sensor's topics. The D455 uses it as its namespace (`/camera/camera`). |
| `FrameId` | `header.frame_id` |
| `PublishRate` | Hz, 0.1 to 1000. Physics sensors sample in FixedUpdate. Cameras capture on this rate in sim time. |
| `Enabled` | false = no sampling and no publishing. |
| `SeedOffset` | Added to the stable id. Change it to get a different noise realisation for one sensor only. |

Defaults are set in each component's constructor, so `AddComponent<T>()` at runtime gets the rover-ready values below. Serialized inspector values override them.

The simulator defaults to a 10 Hz D455 and two 10 Hz webcams (front and arm). Set `cameras.webcam_count` to 1
for front only or 3 to include the rear camera. These values, camera resolution and the per-frame capture budget
are in `SimConfig.CameraSection`; saved `sim_config.json` values override those defaults.

## 4. Components

### 4.1 `ImuSensor` (Sensors.Physics), `sensor_msgs/Imu`
Put it on the `imu_link` transform under the chassis Rigidbody. Without a Rigidbody it differentiates the transform, which is noisier.

| Field / property | Default | Notes |
|---|---|---|
| TopicName / FrameId / PublishRate | `/imu/data` / `imu_link` / 100 | |
| `TargetRigidbody` | parent Rigidbody | The IMU point velocity is differentiated every physics step. Lever-arm (centripetal and tangential) effects come in automatically. |
| `DelaySeconds` | 0 | Uses the Rigidbody's `SensorDelayBuffer`. |
| `IncludeGravity` | true | Specific force `a - g`. At rest the reading is +9.81 on body z. |
| `EnableNoise` | true | |
| `Gyro` (`ImuNoiseParams`) | density 1.2e-4 rad/s/sqrt(Hz), random walk 2e-5 rad/s^2/sqrt(Hz), instability 4e-5 rad/s, tau 100 s, turn-on 5e-4 rad/s | Defaults approximate an MTi-630-class unit. Per-sample white sigma = density / sqrt(1/rate). |
| `Accel` (`ImuNoiseParams`) | density 6e-4 m/s^2/sqrt(Hz), random walk 1e-4, instability 1.5e-4 m/s^2, tau 300 s, turn-on 0.01 m/s^2 | Bias instability is a Gauss-Markov process with that stationary sigma. |
| `PublishOrientation` | true | false sets `orientation_covariance[0] = -1`. |
| `OrientationMode` (`ImuOrientationMode`) | `Enu` | `Enu`: orientation of imu_link in ENU, true-north heading (meridian convergence applied through GeoReference). `Relative`: roll and pitch stay gravity-referenced, yaw = 0 at start. `ResetRelativeHeading()` re-zeroes the yaw. |
| `RollNoiseDeg` / `PitchNoiseDeg` / `YawNoiseDeg` | 0.2 / 0.2 / 0.3 | White, 1 sigma. |
| `YawBiasSigmaDeg` / `YawBiasTau` | 1.0 / 300 s | Correlated heading error, like magnetometer disturbance. |

Covariances, all diagonal per axis: angular velocity and acceleration = white sigma squared. Orientation = (roll^2, pitch^2, yaw_white^2 + yaw_bias^2) in rad^2.
Read-backs: `LastLinearAcceleration`, `LastAngularVelocity` (Unity local axes), `LastOrientation` (`DQuat`, ROS frame), `LastTrueYawEnu` (rad, noise-free).

### 4.2 `MagnetometerSensor` (Sensors.Physics), `sensor_msgs/MagneticField`. Off unless added.
| Field / property | Default |
|---|---|
| TopicName / FrameId / PublishRate | `/imu/mag` / `imu_link` / 50 |
| `TotalFieldMicroTesla` / `InclinationDeg` / `DeclinationDeg` | 56 / 73 / +13 (east). Approximate field at 51.47 N 112.7 W. |
| `EnableNoise` / `NoiseMicroTesla` | true / 0.3 |
| `HardIronMicroTesla` | (0,0,0), FLU |
| `DisturbanceMicroTesla` (runtime only) | Set it from motor currents for the "motor disturbance" term. FLU, microtesla. |
Output is in tesla, in the sensor's FLU frame. Meridian convergence is ignored for the field direction (under 0.1 deg within 2 km).

### 4.3 `GnssSensor` (Sensors.Physics), `/gps/fix`, `/gps/vel`, `/gps/heading`, `roverGPSData`
Put it on `gps_link`. It needs `GeoReference.SetDatum` and warns once if the datum is missing.

| Field / property | Default | Notes |
|---|---|---|
| TopicName / FrameId / PublishRate | `/gps/fix` / `gps_link` / 10 | NavSatFix, float64 lat/lon/alt (ellipsoidal). |
| `Mode` (`GnssMode`) | `Standalone` | `Standalone`, `Sbas`, `RtkFloat`, `RtkFixed` (requested solution). |
| `BaseStationLinked` | true | The host toggles it (radio link model). RTK needs it. |
| `BaseStation` (Transform) | null | If set, RTK also needs a clear ray from the antenna to it (`_baseStationLosMask`, all layers). |
| `FallbackWithoutCorrections` | `Standalone` | Solution used when RTK is requested without corrections (or without enough satellites for float). |
| `RtkFixAcquisitionTime` | 15 s | Time in RTK float after corrections return before RTK fixed. |
| `VerticalScale` | 1.7 | Vertical sigma = horizontal per-axis sigma times this. |
| `EnableNoise` | true | |
| `NoFixBehavior` | `PublishNoFixStatus` | `STATUS_NO_FIX` with NaN position and covariance type UNKNOWN. `DropMessage` publishes nothing. |
| `StandaloneProfile` | CEP 1.5 m, bias fraction 0.85, tau 120 s, 16 sats | `GnssModeProfile { horizontalCep, biasVarianceFraction, biasTimeConstant, openSkySatellites }` |
| `SbasProfile` | CEP 1.0 m, 0.8, 90 s, 16 | |
| `RtkFloatProfile` | CEP 0.3 m, 0.7, 30 s, 16 | |
| `RtkFixedProfile` | CEP 0.012 m, 0.5, 10 s, 16 | |
| `PublishVelocity` / `VelocityTopic` / `VelocitySigma` | true / `/gps/vel` / 0.05 m/s | `TwistWithCovarianceStamped`. Linear = ENU velocity of the antenna (x east, y north, z up). Angular covariance 1e6 (unknown). Frame id = `FrameId`. |
| `HeadingSource` | `None` | `DualAntenna` or `CourseOverGround` publishes `sensor_msgs/Imu` on `HeadingTopic` (`/gps/heading`). Orientation is yaw only, ENU, true north. Covariance: roll and pitch 1e6, yaw sigma^2. `angular_velocity_covariance[0]` and `linear_acceleration_covariance[0]` are -1. |
| `SecondaryAntenna` | null | Transform of `gps_aux_link`. Null uses a virtual antenna at +forward x `DualAntennaBaselineM`. |
| `DualAntennaBaselineM` | 1.0 | Getter returns the real distance when `SecondaryAntenna` is set. |
| `HeadingOffsetDeg` | 0 | Added to the baseline bearing so the heading equals vehicle forward (e.g. -90 if the secondary antenna is on the right). |
| `HeadingSigmaFromFix` / `HeadingRelativeSigmaM` | false / 0.01 m | Heading sigma = sqrt(2) x sigma / baseline. Default sigma = moving-base relative accuracy (RTK-grade baseline, as on a u-blox F9P moving base). With `HeadingSigmaFromFix = true` it uses the current fix's horizontal sigma instead (the direct fix-based formula, very noisy in standalone mode). |
| `CogMinSpeed` | 0.3 m/s | COG heading is published only above this speed. Sigma = velocity sigma / speed. |
| `EnableSkyMask` | false | Raycasts the antenna toward a fixed pseudo-constellation in world ENU. |
| `SkyMaskLayers` | all | **Exclude the rover's own colliders** (put the rover on its own layer). |
| `_skyMaskRayLength` | 300 m | |
| `SetSkyConstellation(elev[], satsPerBand[])` | elevations 10/25/40/55/70/85 deg with 8/8/6/5/3/1 satellites (31 directions) | Bands are staggered in azimuth. |
| `MinSatsForFix` / `MinSatsForRtkFloat` / `MinSatsForRtkFixed` | 4 / 7 / 10 | Visible satellites = open-sky count x clear fraction. Below the thresholds the mode degrades, or there is no fix. Sigma is inflated by sqrt(open / visible), capped at `_maxSigmaInflation` = 6. |
| `PublishLegacyRoverGpsData` / `LegacyTopic` | false / `roverGPSData` | `std_msgs/Float32MultiArray [sats, lat, lon, heading_deg]` as float32 (quantisation kept on purpose, about 1 m in longitude). Heading is the true bearing in degrees, NaN unless a heading source is valid. Without a fix: `[0, 0, 0, NaN]`. |
| `GroundTruthTopic` | "" (off) | Set to `/sim/ground_truth/fix` for a noise-free NavSatFix of `gps_link` (status GBAS_FIX, zero covariance). |
| `_service` | GPS + GLONASS + Galileo (11) | `NavSatStatus.service` |

Error model, per ENU axis: a first-order Gauss-Markov bias plus white noise, with total per-axis sigma = CEP / 1.1774. The bias takes `biasVarianceFraction` of the variance. When the solution changes (e.g. RTK fixed is acquired), the bias is rescaled so it stays stationary for the new sigma.
Status: standalone = `STATUS_FIX`, SBAS = `STATUS_SBAS_FIX`, RTK float and fixed = `STATUS_GBAS_FIX` (same as `nmea_navsat_driver`). Covariance = diag(sigma_h^2, sigma_h^2, sigma_v^2), `COVARIANCE_TYPE_DIAGONAL_KNOWN`.
Read-backs: `EffectiveFix` (`GnssFixType`), `SatellitesVisible`, `CurrentHorizontalSigma`, `CurrentVerticalSigma`, `LastLatitude`, `LastLongitude`, `LastAltitude`, `LastHeadingDeg`, `SkyDirections`.

### 4.4 `RealSenseD455Sensor` (Sensors.Vision)
Put it on `camera_link` (or the colour optical-frame transform). Unity +Z must point along the optical axis. It uses two child cameras, created automatically if `_colorCamera` / `_depthCamera` are empty. Assign your own to place the depth imager at its URDF pose (`_autoDepthOffset` is the offset of an auto-created depth camera, default 0).

| Field / property | Default | Notes |
|---|---|---|
| TopicName (namespace) / FrameId (= `ColorFrameId`) / PublishRate | `/camera/camera` / `camera_color_optical_frame` / 15 | |
| `DepthFrameId` | `camera_depth_optical_frame` | |
| `ColorResolution` / `ColorHfovDeg` | 1280x720 / 90 | fx = fy = 640 at 1280x720. Use 848x480 for fx about 424. |
| `PublishColorRaw` / `PublishColorCompressed` / `JpegQuality` | true / true / 80 | `{ns}/color/image_raw` rgb8 and `{ns}/color/image_raw/compressed` jpeg. `{ns}/color/camera_info` is always published. |
| `EnableExposureNoise` (+ `_exposureGainSigma` 0.03, `_exposureGainTau` 2 s, `_readNoiseSigma` 1.5) | false | |
| `DepthResolution` / `DepthHfovDeg` | 848x480 / 87 | fx = fy = 446.8 px, giving a vertical FOV of 56.5 deg (square pixels; the datasheet says 58). |
| `PublishDepth` | true | `{ns}/depth/image_rect_raw` 16UC1 mm, plus `{ns}/depth/camera_info`. |
| `PublishAlignedDepth` | true | `{ns}/aligned_depth_to_color/image_raw` 16UC1 mm and its camera_info. Rendered from the colour camera with colour intrinsics. |
| `PublishPointCloud` / `PointCloudRate` | false / 5 Hz | `{ns}/depth/color/points` XYZRGB, organised, NaN for no return, colour optical frame. |
| `EnableDepthNoise` | true | |
| `BaselineM` / `Subpixel` | 0.095 / 0.08 | Disparity d = fB/z + N(0, subpixel). Expected RMS: `ExpectedDepthRms(z)`, about 30 mm at 4 m. |
| `MinZ` / `MaxRange` | 0.4 / 6.0 m | Outside the range -> 0. |
| `HoleFraction` | 0.005 | Random invalid pixels. |
| `EdgeDropoutProbability` / `EdgeRelativeJump` | 0.3 / 0.05 | Dropout where a neighbour differs by more than 5 % of the depth. |
| `LeftInvalidBandPx` | 0 | Invalid left band of the depth image (left-imager origin). |
| `PreviewRequested` | false | Keeps rendering while ROS is disconnected (UI preview of `ColorTexture`). |

All images in one capture share one stamp: the sim time at capture.

### 4.5 `CompressedWebcamSensor` (Sensors.Vision; subclass of `RgbCameraSensor`)
Needs a `Camera` on the same GameObject (`webcam_N_optical_frame`, Unity +Z = optical axis). Call `SetWebcamIndex(N)` to get `/webcam/N/image_raw/compressed`, `/webcam/N/camera_info` and frame `webcam_N_optical_frame`.

| Field / property | Default |
|---|---|
| TopicName / FrameId / PublishRate | `/webcam/0/image_raw` (compressed published on `.../compressed`) / `webcam_0_optical_frame` / 20 |
| `Resolution` | 640x480 |
| `HorizontalFovDeg` | 54.4 (fx = fy, about 622 px: C920 in 4:3) |
| `SetIntrinsics(fx, fy, cx, cy)` | explicit pinhole intrinsics (ROS pixel convention, cx/cy < 0 = centred). The Unity projection matrix is set to match. |
| `PublishRawImage` / `PublishCompressed` / `JpegQuality` | false / true / 80 |
| `EnableExposureNoise` / `ExposureGainSigma` / `ExposureGainTau` / `ReadNoiseSigma` | true / 0.03 / 2 s / 1.5 counts |
| `NearClip` / `FarClip` | 0.05 / 500 m |
| `RenderWhenNotPublishing`, `PreviewRequested` | false, false |

`RgbCameraSensor` is the same component with generic defaults: raw off, compressed on, HFOV 70, JPEG 75, no exposure noise. Topics: raw on `TopicName` (advertised only when `PublishRawImage`), JPEG on `TopicName/compressed`, camera_info on `<TopicName without /image_raw>/camera_info`.

### 4.6 Other components (not used by the rover contract)
- `DepthCameraSensor`: 32FC1 m (NaN = no return) or 16UC1 mm (`Encoding`), `MinRange` 0.1, `MaxRange` 50, optional PNG `/compressed`, camera_info.
- `RgbdCameraSensor`: organised XYZRGB PointCloud2, `MinRange` 0.1, `MaxRange` 20.
- `RaycastLidarSensor`: XYZI PointCloud2. `InvalidPointMode`: `Drop` (default, dense unorganised cloud) or `NaN` (fixed size). Noise is seeded.
- `OdometrySensor`, `FluidPressureSensor`, `RangefinderSensor`, `DvlSensor`, `TfBroadcaster`: unchanged apart from sim-time stamps, seeded noise and connection gating. The sim's TF comes from `robot_state_publisher` (INTERFACES.md), so leave `TfBroadcaster` out.

## 5. How the rover app should wire and configure them

```csharp
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Sensors.Physics;
using Ros2UnitySensors.Sensors.Vision;

// Once per launch (scene bootstrap)
SensorRandom.GlobalSeed = cli.Seed ?? 1;
SensorRuntime.CamerasEnabled = !cli.PhysicsOnly;
// SimulationClock: one component in the bootstrap scene.

// On scenario load
GeoReference.SetDatum(sc.datum.lat, sc.datum.lon, sc.datum.alt_ellipsoidal);
SensorRandom.GlobalSeed = sc.seed;            // optional; restarts every noise stream

// IMU on imu_link
var imu = imuLink.gameObject.AddComponent<ImuSensor>();
imu.OrientationMode = cfg.imu.orientation_mode == "relative" ? ImuOrientationMode.Relative : ImuOrientationMode.Enu;
imu.Gyro = new ImuNoiseParams(cfg.imu.gyro_noise_density, cfg.imu.gyro_random_walk, cfg.imu.gyro_bias_instability, cfg.imu.gyro_bias_tau, cfg.imu.gyro_turn_on);

// GNSS on gps_link
var gnss = gpsLink.gameObject.AddComponent<GnssSensor>();
gnss.Mode = GnssMode.RtkFixed;                // from cfg.gnss.mode
gnss.BaseStationLinked = true;                // toggle at runtime from the radio model
gnss.HeadingSource = HeadingSource.DualAntenna;
gnss.SecondaryAntenna = gpsAuxLink;           // or DualAntennaBaselineM = 1.0f
gnss.EnableSkyMask = true; gnss.SkyMaskLayers = ~LayerMask.GetMask("Rover");
gnss.PublishLegacyRoverGpsData = true;
gnss.GroundTruthTopic = "/sim/ground_truth/fix";

// D455 on camera_link
var d455 = cameraLink.gameObject.AddComponent<RealSenseD455Sensor>();
d455.ColorResolution = new Vector2Int(848, 480);   // before or after Start
d455.PublishPointCloud = false;

// Webcams (each GameObject has a Camera)
for (int i = 0; i < 3; i++)
{
    var cam = webcamLinks[i].gameObject.AddComponent<CompressedWebcamSensor>();
    cam.SetWebcamIndex(i);
}
```

- Every property can be set right after `AddComponent` (before Start) or later at runtime. Topic changes re-advertise. Resolution changes rebuild the render targets.
- Map JSON `_deg` fields straight to the `...Deg` properties. Everything else is SI.
- Mount transforms must match the URDF frames (`imu_link`, `gps_link`, `gps_aux_link`, `camera_*_optical_frame`, `webcam_N_optical_frame`). For cameras, Unity +Z is the optical axis and the published frame is the optical frame.
- Rigidbody interpolation: cameras render in LateUpdate and are stamped with the post-step sim time, which equals the last `/clock`. With interpolation on, the rendered pose can lag the physics pose by up to one step. Turn interpolation off on the chassis for exact camera poses.

## 6. Timing contract

- `/clock` is published right after each physics step, at the time of that step's resulting state (k x dt), and at 0 on Start.
- FixedUpdate sensors (IMU, GNSS, magnetometer) read the state after k steps and stamp k x dt. That is the last published `/clock`, never ahead of it.
- Cameras capture in LateUpdate, after the physics step, and stamp `SimClock` at capture, which again equals the last `/clock`. The stamp is taken before `Camera.Render` and travels with the asynchronous readback.
- Rates are drift-free: the accumulator subtracts the period. Cameras are scheduled in sim time, so they follow `timeScale`.
- Sensor images use their own camera frustum, a coarser terrain LOD and simplified terrain shading suited to 480p output, plus a 16 m limit for small scatter. The terrain collider and world height queries keep the full source resolution.

## 7. API notes for the rover app (requested names)

All requested names exist as specified:
- `SimClock.Now`, `SimClock.Stamp(TimeMsg)`, `SimClock.Seconds`, `SimClock.Reset()` and the `SimulationClock` MonoBehaviour (topic `/clock`) are in `Ros2UnitySensors.Core`.
- `GeoReference.SetDatum`, `DatumLat`, `DatumLon`, `DatumAlt`, `HasDatum`, `UnityToGeodetic(Vector3, out, out, out)`, `GeodeticToUnity`, `TrueBearingDeg(Vector3)` and `event Action DatumChanged` are in `Ros2UnitySensors.Core`.
- `SensorRandom.GlobalSeed`, `CreateStream(int)` and `event Action Reseeded` are in `Ros2UnitySensors.Core`. The stream type is `Ros2UnitySensors.Numerics.SensorRng`.
- Every sensor has `TopicName`, `FrameId`, `PublishRate` and `Enabled`.
- GNSS has `BaseStationLinked`, `Mode` (`GnssMode`: Standalone, Sbas, RtkFloat, RtkFixed), `HeadingSource` (`HeadingSource`: None, DualAntenna, plus CourseOverGround), `DualAntennaBaselineM`, `SecondaryAntenna` and `PublishLegacyRoverGpsData`.
- The IMU has `OrientationMode` (`ImuOrientationMode`: Relative, Enu).

Differences from the request:
- The enums `GnssMode`, `HeadingSource` and `ImuOrientationMode` live in `Ros2UnitySensors.Sensors.Physics`, next to their sensors, not in `Core`.
- `HeadingSource` has an extra value, `CourseOverGround`.
- The IMU's orientation-mode property is named `OrientationMode`; the enum type is `ImuOrientationMode`.

## 8. Status and limits

- Verified: the package compiles with zero errors in the rover project (Unity 6000.6.11f1, URP 17.6, USING_URP active). The 16 EditMode math tests (CEP to sigma, geodetic round trip, ENU heading, disparity noise growth with z^2, Gauss-Markov stationarity, RNG determinism) pass under plain dotnet. They are the same source files.
- Not yet verified in Play mode: the URP RenderGraph depth pass output (orientation and values), D455/webcam image orientation, and the JPEG path at runtime. A one-minute check: a D455 facing a wall at 2 m should give an aligned depth of about 2000 mm with a sigma of about 8 mm (848x480 depth).
- Lens distortion is not rendered (`D` = 0, `plumb_bob`).
- The HDRP depth path is kept but was not compile-checked in this project (no HDRP installed).
- The GNSS sky mask uses a fixed pseudo-constellation in world ENU. It does not move over time.
- With `InvalidPointMode.Drop`, the LiDAR point cloud array is reallocated when the point count changes, because PointCloud2 has no length field.
