using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using Ros2UnitySensors.Core;
using Rover.Core;
using Rover.Scenario;
using Unity.Profiling;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Rover.Sim
{
    /// <summary>
    /// First thing to run in the Sim scene. Applies SimConfig (physics, time scale, quality, seed, cameras),
    /// configures the ROS-TCP connection before anything connects, makes sure exactly one SimulationClock exists,
    /// then loads the start scenario.
    /// </summary>
    [DefaultExecutionOrder(-1000)]
    public class SimBootstrap : MonoBehaviour
    {
        public static SimBootstrap Instance { get; private set; }
        public ScenarioManager Scenarios;

        void Awake()
        {
            Instance = this;
            var cfg = SimConfig.Current;
            Debug.Log($"[Sim] config from {SimConfig.LoadedFrom}; scenario={cfg.Scenario} seed={cfg.Seed} physics_only={cfg.PhysicsOnly} ros={cfg.Ros.Ip}:{cfg.Ros.Port}");

            Time.fixedDeltaTime = cfg.Physics.Timestep;
            ApplyFrameBudget();
            Physics.defaultSolverIterations = cfg.Physics.SolverIterations;
            Physics.defaultSolverVelocityIterations = cfg.Physics.SolverVelocityIterations;
            Time.timeScale = Mathf.Clamp(cfg.TimeScale, 0.05f, 20f);
            Application.runInBackground = true;
            ApplyQuality(cfg.Quality);
            ApplyFrameCap();

            SensorRandom.GlobalSeed = cfg.Seed;
            SensorRuntime.CamerasEnabled = !cfg.PhysicsOnly;
            SensorRuntime.RequireConnection = true;

            var ros = FindAnyObjectByType<ROSConnection>();
            if (ros == null) ros = new GameObject("ROSConnection").AddComponent<ROSConnection>();
            ros.RosIPAddress = cfg.Ros.Ip;
            ros.RosPort = cfg.Ros.Port;
            ros.ConnectOnStart = cfg.Ros.ConnectOnStart;
            ros.ShowHud = cfg.Ros.ShowHud && !cfg.PhysicsOnly;
            ros.listenForTFMessages = false;

            if (FindObjectsByType<SimulationClock>(FindObjectsSortMode.None).Length == 0)
                new GameObject("SimulationClock").AddComponent<SimulationClock>();

            if (Scenarios == null) Scenarios = FindAnyObjectByType<ScenarioManager>();
            if (FindAnyObjectByType<SimControl>() == null) gameObject.AddComponent<SimControl>();
            if (CommandLine.Has("-perf-log")) { gameObject.AddComponent<PhysicsStepCounter>(); PerfPhases.Install(); }
        }

        /// <summary>
        /// Sensor cameras render through a per-frame budget (CameraRenderManager). With exact rates, the sim step per
        /// frame (Time.maximumDeltaTime) is capped so that budget still covers every capture in sim time: the sim
        /// slows down rather than skipping camera frames. Webcams share a frame (up to the budget); the D455 renders
        /// two cameras and gets a frame of its own. With exact rates off, the cap is loose (0.1 s) and cameras just
        /// publish less often when frames are slow.
        /// </summary>
        public static void ApplyFrameBudget()
        {
            var cfg = SimConfig.Current;
            int budget = Mathf.Clamp(cfg.Cameras.MaxCapturesPerFrame, 1, 8);
            CameraRenderManager.MaxCapturesPerFrame = budget;
            float framesPerSecondNeeded = 0f;
            if (!cfg.PhysicsOnly)
            {
                if (cfg.Cameras.D455Enabled) framesPerSecondNeeded += cfg.Cameras.D455RateHz;
                if (cfg.Cameras.WebcamsEnabled)
                    framesPerSecondNeeded += cfg.Cameras.WebcamRateHz * Mathf.Clamp(cfg.Cameras.WebcamCount, 0, 3) / budget;
            }
            float step = cfg.Physics.Timestep;
            if (!cfg.Cameras.ExactRates || framesPerSecondNeeded <= 0) Time.maximumDeltaTime = Mathf.Max(0.1f, step * 4);
            else Time.maximumDeltaTime = Mathf.Max(step, 0.92f / framesPerSecondNeeded);
        }

        /// <summary>Window frame cap from SimConfig.MaxFps (headless and physics-only runs are never capped).</summary>
        public static void ApplyFrameCap()
        {
            var cfg = SimConfig.Current;
            bool headless = Application.isBatchMode || cfg.PhysicsOnly;
            Application.targetFrameRate = headless || cfg.MaxFps <= 0 ? -1 : Mathf.Max(cfg.MaxFps, 30);
            if (headless) QualitySettings.vSyncCount = 0;
        }

        /// <summary>Lowest frame rate at which the sim still runs in real time (exact camera rates).</summary>
        public static float RealTimeMinFps => 1f / Mathf.Max(1e-4f, Time.maximumDeltaTime);

        IEnumerator Start()
        {
            // Start runs after every Awake (sensors exist) and before the first physics step, so the datum is set
            // before any GNSS sample.
            int? seedOverride = CommandLine.Has("-seed") ? SimConfig.Current.Seed : (int?)null;
            if (Scenarios != null && !Scenarios.Load(SimConfig.Current.Scenario, SimConfig.Current.Seed, seedOverride))
            {
                Debug.LogWarning("[Sim] falling back to scenario 'flat_primitives'");
                Scenarios.Load("flat_primitives", SimConfig.Current.Seed, seedOverride);
            }
            if (CommandLine.Has("-hide-terrain"))
            {
                foreach (var terrain in FindObjectsByType<Terrain>(FindObjectsSortMode.None)) terrain.drawHeightmap = false;
                Debug.Log("[Sim] terrain rendering hidden for profiling; collision and height queries remain enabled");
            }
            yield return null;
            HideDebugLayerFromSensors();
            string perfPath = CommandLine.Get("-perf-log");
            if (!string.IsNullOrEmpty(perfPath)) StartCoroutine(RecordPerfLog(perfPath));
            string shotPath = CommandLine.Get("-screenshot");
            if (!string.IsNullOrEmpty(shotPath)) StartCoroutine(CaptureStandaloneShot(shotPath));
            ReviewCapture.StartFromCommandLine(this);
        }

        static IEnumerator CaptureStandaloneShot(string path)
        {
            yield return new WaitForSecondsRealtime(3.5f);
            SimScreenshot.CaptureFromRover(path, new Vector3(-4.2f, 0.4f, 1.75f), new Vector3(6f, 0f, 0.7f));
            Debug.Log("[Sim] standalone screenshot -> " + path);
        }

        public static IEnumerator RecordPerfLog(string path)
        {
            yield return new WaitForSecondsRealtime(4.0f);
            var drawRec = ProfilerRecorder.StartNew(ProfilerCategory.Render, "Draw Calls Count");
            var triRec = ProfilerRecorder.StartNew(ProfilerCategory.Render, "Triangles Count");
            var spRec = ProfilerRecorder.StartNew(ProfilerCategory.Render, "SetPass Calls Count");
            var gcRec = ProfilerRecorder.StartNew(ProfilerCategory.Memory, "GC Allocated In Frame");
            var mainRec = ProfilerRecorder.StartNew(ProfilerCategory.Internal, "CPU Main Thread Frame Time");
            var rtRec = ProfilerRecorder.StartNew(ProfilerCategory.Internal, "CPU Render Thread Frame Time");
            var gpuRec = ProfilerRecorder.StartNew(ProfilerCategory.Internal, "GPU Frame Time");
            const int n = 240;
            var mains = new List<double>(n); var rts = new List<double>(n); var gpus = new List<double>(n); var steps = new List<double>(n);
            int fixedSteps0 = PhysicsStepCounter.Count;
            PerfPhases.Reset();
            var dts = new List<double>(n);
            var draws = new List<double>(n);
            var tris = new List<double>(n);
            var sps = new List<double>(n);
            var gcs = new List<double>(n);
            double t0Real = Time.realtimeSinceStartupAsDouble;
            double t0Sim = SimTime.Seconds;
            for (int i = 0; i < n; i++)
            {
                yield return null;
                dts.Add(Time.unscaledDeltaTime * 1000.0);
                if (drawRec.Valid) draws.Add(drawRec.LastValue);
                if (triRec.Valid) tris.Add(triRec.LastValue);
                if (spRec.Valid) sps.Add(spRec.LastValue);
                if (gcRec.Valid) gcs.Add(gcRec.LastValue);
                if (mainRec.Valid && mainRec.LastValue > 0) mains.Add(mainRec.LastValue * 1e-6);
                if (rtRec.Valid && rtRec.LastValue > 0) rts.Add(rtRec.LastValue * 1e-6);
                if (gpuRec.Valid && gpuRec.LastValue > 0) gpus.Add(gpuRec.LastValue * 1e-6);
                steps.Add(PhysicsStepCounter.Count - fixedSteps0); fixedSteps0 = PhysicsStepCounter.Count;
            }
            mainRec.Dispose(); rtRec.Dispose(); gpuRec.Dispose();
            double elapsedReal = Time.realtimeSinceStartupAsDouble - t0Real;
            double elapsedSim = SimTime.Seconds - t0Sim;
            drawRec.Dispose(); triRec.Dispose(); spRec.Dispose(); gcRec.Dispose();

            string Stats(List<double> list)
            {
                if (list.Count == 0) return "null";
                var s = list.OrderBy(v => v).ToList();
                var ic = CultureInfo.InvariantCulture;
                return "{\"min\":" + s[0].ToString("F2", ic)
                    + ",\"p50\":" + s[s.Count / 2].ToString("F2", ic)
                    + ",\"avg\":" + s.Average().ToString("F2", ic)
                    + ",\"p95\":" + s[(int)(s.Count * 0.95)].ToString("F2", ic)
                    + ",\"p99\":" + s[(int)(s.Count * 0.99)].ToString("F2", ic)
                    + ",\"max\":" + s[s.Count - 1].ToString("F2", ic) + "}";
            }

            var ic0 = CultureInfo.InvariantCulture;
            double fps = n / System.Math.Max(0.001, elapsedReal);
            double rtf = elapsedSim / System.Math.Max(0.001, elapsedReal);
            string json = "{\n"
                + "  \"frames\": " + n + ",\n"
                + "  \"avgFps\": " + fps.ToString("F2", ic0) + ",\n"
                + "  \"realTimeFactor\": " + rtf.ToString("F3", ic0) + ",\n"
                + "  \"frameMs\": " + Stats(dts) + ",\n"
                + "  \"drawCalls\": " + Stats(draws) + ",\n"
                + "  \"triangles\": " + Stats(tris) + ",\n"
                + "  \"setPassCalls\": " + Stats(sps) + ",\n"
                + "  \"gcAllocBytes\": " + Stats(gcs) + ",\n"
                + "  \"mainThreadMs\": " + Stats(mains) + ",\n"
                + "  \"renderThreadMs\": " + Stats(rts) + ",\n"
                + "  \"gpuMs\": " + Stats(gpus) + ",\n"
                + "  \"physicsStepsPerFrame\": " + Stats(steps) + ",\n"
                + "  \"mainThreadStepsMsPerFrame\": " + PerfPhases.Json(n) + "\n"
                + "}\n";
            File.WriteAllText(path, json);
            Debug.Log($"[Perf] avgFps={fps:F1} rtf={rtf:F3} -> {path}");
        }

        /// <summary>Sensor cameras must never see debug ghosts (waypoint discs, etc.).</summary>
        public static void HideDebugLayerFromSensors()
        {
            int mask = ~PropFactory.DebugMask;
            foreach (var cam in FindObjectsByType<Camera>(FindObjectsInactive.Include, FindObjectsSortMode.None))
                if (cam.GetComponentInParent<Vehicle.RoverModel>() != null) cam.cullingMask &= mask;
        }

        public static string NormalizeQuality(string q)
        {
            q = (q ?? "medium").Trim().ToLowerInvariant();
            return q == "low" || q == "high" ? q : "medium";
        }

        public static int TerrainPixelError(string quality, bool lowResolution, bool reliefDetail)
        {
            switch (NormalizeQuality(quality))
            {
                case "low": return 16;
                case "high": return lowResolution ? 14 : reliefDetail ? 3 : 11;
                default: return lowResolution ? 14 : reliefDetail ? 3 : 11;
            }
        }

        public static void ApplyQuality(string q)
        {
            q = NormalizeQuality(q);
            var names = QualitySettings.names;
            int idx = q == "low" ? 0 : q == "medium" ? names.Length / 2 : names.Length - 1;
            for (int i = 0; i < names.Length; i++)
                if (names[i].ToLowerInvariant().Contains(q)) { idx = i; break; }
            QualitySettings.SetQualityLevel(Mathf.Clamp(idx, 0, names.Length - 1), true);

            QualitySettings.shadowDistance = q == "low" ? 35f : q == "medium" ? 70f : 120f;
            ApplyViewerScatterCull(q);
            var world = FindAnyObjectByType<Rover.World.WorldBuilder>();
            if (world != null) world.ApplyRenderQuality(q);
            foreach (var terrain in FindObjectsByType<Terrain>(FindObjectsSortMode.None))
                terrain.heightmapPixelError = TerrainPixelError(q,
                    terrain.terrainData != null && terrain.terrainData.heightmapResolution <= 513,
                    terrain.terrainData != null && terrain.terrainData.heightmapResolution > 513);
            foreach (var field in FindObjectsByType<Rover.World.GrassField>(FindObjectsSortMode.None))
                ApplyGrassQuality(field, q);
        }

        public static void ApplyGrassQuality(Rover.World.GrassField field, string quality)
        {
            if (field == null) return;
            switch (NormalizeQuality(quality))
            {
                case "low":
                    field.NearM = 3f; field.FarM = 26f;
                    field.SensorNearM = 2f; field.SensorFarM = 14f;
                    break;
                case "high":
                    field.NearM = 8f; field.FarM = 60f;
                    field.SensorNearM = 4f; field.SensorFarM = 30f;
                    break;
                default:
                    field.NearM = 5f; field.FarM = 45f;
                    field.SensorNearM = 3f; field.SensorFarM = 20f;
                    break;
            }
        }

        static void ApplyViewerScatterCull(string quality)
        {
            var camera = Camera.main;
            if (camera == null) return;
            // Layer 10 contains the combined static cobble, sage and rubble meshes. Sensor cameras have
            // their own tighter cull distance in RoverSensorRig; this range is for the desktop viewer.
            var distances = camera.layerCullDistances;
            if (distances == null || distances.Length != 32) distances = new float[32];
            distances[10] = NormalizeQuality(quality) switch
            {
                "low" => 45f,
                "high" => 180f,
                _ => 90f,
            };
            camera.layerCullDistances = distances;
            camera.layerCullSpherical = true;
        }
    }

    /// <summary>Counts physics steps (perf log).</summary>
    public class PhysicsStepCounter : MonoBehaviour
    {
        public static int Count;
        void FixedUpdate() => Count++;
    }
}
