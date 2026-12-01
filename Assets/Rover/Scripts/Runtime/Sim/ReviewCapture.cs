using System.Collections;
using System.Collections.Generic;
using System.IO;
using Newtonsoft.Json.Linq;
using Rover.Core;
using Rover.Scenario;
using Rover.World;
using UnityEngine;

namespace Rover.Sim
{
    /// <summary>
    /// Renders a fixed list of shots for visual reviews, then quits:
    /// <c>RoverSim -review-capture shots.json -review-out dir</c>.
    /// Shot kinds: "world" (e, n, height above ground, bearing, pitch, fov), "rover" (FLU offset and look point
    /// relative to base_link), "sensor" (a rover camera: d455_color, webcam_0..2). Shots are grouped by
    /// scenario + preset so each scenario loads once. Writes one PNG per shot and manifest.json.
    /// </summary>
    public class ReviewCapture : MonoBehaviour
    {
        public static bool Active { get; private set; }

        public static void StartFromCommandLine(MonoBehaviour host)
        {
            string shots = CommandLine.Get("-review-capture");
            if (string.IsNullOrEmpty(shots)) return;
            string outDir = CommandLine.Get("-review-out");
            if (string.IsNullOrEmpty(outDir)) outDir = Path.Combine(Path.GetDirectoryName(Path.GetFullPath(shots)) ?? ".", "capture");
            Active = true;
            host.StartCoroutine(Run(shots, outDir));
        }

        static IEnumerator Run(string shotsPath, string outDir)
        {
            Directory.CreateDirectory(outDir);
            var spec = JObject.Parse(File.ReadAllText(shotsPath));
            int w = (int?)spec["width"] ?? 1280, h = (int?)spec["height"] ?? 720;
            float settle = (float?)spec["settle_s"] ?? 3f;
            var manifest = new JArray();
            var sm = ScenarioManager.Instance;
            var env = FindAnyObjectByType<EnvironmentController>();
            var cam = Camera.main;
            var viewer = cam != null ? cam.GetComponent<UI.ViewerCamera>() : null;
            var hud = FindAnyObjectByType<UI.SimHud>();
            if (hud != null) hud.Visible = false;
            string loadedKey = null;

            foreach (JObject s in (JArray)spec["shots"])
            {
                string id = (string)s["id"];
                string scenario = (string)s["scenario"] ?? (string)spec["scenario"] ?? "compound_demolition_2027";
                string preset = (string)s["preset"] ?? "";
                string key = scenario + "|" + preset;
                if (key != loadedKey)
                {
                    if (sm == null || !sm.Load(scenario, (int?)spec["seed"] ?? 1, (int?)spec["seed"] ?? 1))
                    {
                        Debug.LogError("[Review] cannot load " + scenario);
                        continue;
                    }
                    if (!string.IsNullOrEmpty(preset) && env != null && sm.Current != null)
                    {
                        var e = JObject.FromObject(sm.Current.Environment).ToObject<EnvironmentSpec>();
                        bool samePreset = preset == sm.Current.Environment.Preset;
                        e.Preset = preset; e.Time = (string)s["time"] ?? (samePreset ? sm.Current.Environment.Time : "");
                        e.Wetness = -1; e.Haze = -1;
                        env.Apply(e);
                    }
                    SimBootstrap.HideDebugLayerFromSensors();
                    loadedKey = key;
                    yield return new WaitForSecondsRealtime(settle);
                }

                string kind = (string)s["kind"] ?? "world";
                Camera shotCam = cam;
                int sw = w, sh = h;
                if (viewer != null) viewer.enabled = false;
                var rover = sm != null ? sm.Rover : null;
                var b = rover != null ? (rover.BaseLink != null ? rover.BaseLink : rover.transform) : null;
                float fov = (float?)s["fov"] ?? 60f;

                if (kind == "world")
                {
                    float e = (float)s["e"], n = (float)s["n"], hag = (float?)s["h"] ?? 1.6f;
                    float y = GroundY(e, n) + hag;
                    cam.transform.position = new Vector3(e, y, n);
                    cam.transform.rotation = Quaternion.Euler(-((float?)s["pitch"] ?? 0f), (float)s["bearing"], 0f);
                    cam.fieldOfView = fov;
                }
                else if (kind == "rover" && b != null)
                {
                    var yaw = Quaternion.Euler(0, b.eulerAngles.y, 0);
                    cam.transform.position = b.position + yaw * Frames.FluToUnity(Vec(s["offset"]));
                    cam.transform.LookAt(b.position + yaw * Frames.FluToUnity(Vec(s["look"])));
                    cam.fieldOfView = fov;
                }
                else if (kind == "sensor")
                {
                    shotCam = FindSensorCamera((string)s["camera"]);
                    if (shotCam == null) { Debug.LogError("[Review] no sensor camera " + s["camera"]); continue; }
                    if (shotCam.targetTexture != null) { sw = shotCam.targetTexture.width; sh = shotCam.targetTexture.height; }
                }

                int mask = shotCam.cullingMask;
                shotCam.cullingMask &= ~PropFactory.DebugMask;
                yield return new WaitForEndOfFrame();
                string file = id + ".png";
                SimScreenshot.Capture(Path.Combine(outDir, file), sw, sh, shotCam);
                shotCam.cullingMask = mask;
                // Review sensor frames the way the ROS topics carry them: the sensor's read noise, then its JPEG.
                if (kind == "sensor")
                {
                    SensorOutput((string)s["camera"], out float noise, out int quality);
                    JpegRoundTrip(Path.Combine(outDir, file), quality, noise, id.GetHashCode());
                }
                manifest.Add(new JObject
                {
                    ["id"] = id, ["file"] = file, ["kind"] = kind, ["scenario"] = scenario,
                    ["preset"] = env != null ? env.Preset : preset, ["width"] = sw, ["height"] = sh,
                    ["camera_position"] = new JArray(shotCam.transform.position.x, shotCam.transform.position.y, shotCam.transform.position.z),
                    ["note"] = (string)s["note"],
                });
                Debug.Log($"[Review] {id} -> {file}");
            }

            var meta = new JObject
            {
                ["shots"] = manifest,
                ["unity"] = Application.unityVersion,
                ["gpu"] = SystemInfo.graphicsDeviceName,
                ["graphics_api"] = SystemInfo.graphicsDeviceType.ToString(),
                ["quality"] = SimBootstrap.NormalizeQuality(SimConfig.Current.Quality),
                ["screen"] = $"{Screen.width}x{Screen.height}",
            };
            File.WriteAllText(Path.Combine(outDir, "manifest.json"), meta.ToString());

            if (spec["perf"] != null && (bool)spec["perf"] && viewer != null)
            {
                viewer.enabled = true;
                yield return SimBootstrap.RecordPerfLog(Path.Combine(outDir, "perf.json"));
            }
            Debug.Log("[Review] done -> " + outDir);
            Active = false;
            if (!Application.isEditor) Application.Quit(0);
        }

        static float GroundY(float e, float n)
        {
            var o = new Vector3(e, 5000f, n);
            // Lowest static hit = the ground (rocks and props sit above it).
            float best = 0; bool hit = false;
            foreach (var rh in Physics.RaycastAll(o, Vector3.down, 10000f, ~0, QueryTriggerInteraction.Ignore))
            {
                if (rh.collider.attachedArticulationBody != null || rh.collider.attachedRigidbody != null) continue;
                if (!hit || rh.point.y < best) { best = rh.point.y; hit = true; }
            }
            return hit ? best : 0f;
        }

        /// <summary>Read noise (1 sigma, 8-bit counts) and JPEG quality of a rover camera's ROS output.</summary>
        static void SensorOutput(string name, out float noise, out int quality)
        {
            var rig = FindAnyObjectByType<RoverSensorRig>();
            noise = 1.5f; quality = 90; // RealSenseD455Sensor defaults (read noise is not exposed)
            if (rig == null) return;
            if (name == "d455_color" && rig.D455 != null) { quality = rig.D455.JpegQuality; return; }
            foreach (var w in rig.Webcams)
                if (w != null && name.StartsWith("webcam_") && w.name.StartsWith(name)) { noise = w.ReadNoiseSigma; quality = w.JpegQuality; return; }
        }

        static void JpegRoundTrip(string path, int quality, float noise = 0f, int seed = 1)
        {
            if (!File.Exists(path)) return;
            var t = new Texture2D(2, 2, TextureFormat.RGB24, false);
            t.LoadImage(File.ReadAllBytes(path));
            if (noise > 0f)
            {
                var px = t.GetPixels32();
                var rng = new System.Random(seed);
                for (int i = 0; i < px.Length; i++)
                {
                    // Box-Muller; mostly luma noise with a little independent chroma, like a Bayer sensor after demosaic.
                    double u1 = 1.0 - rng.NextDouble(), u2 = rng.NextDouble();
                    float g = (float)(System.Math.Sqrt(-2.0 * System.Math.Log(u1)) * System.Math.Cos(2.0 * System.Math.PI * u2)) * noise;
                    var c = px[i];
                    c.r = (byte)Mathf.Clamp(c.r + g + (float)(rng.NextDouble() - 0.5) * noise, 0, 255);
                    c.g = (byte)Mathf.Clamp(c.g + g, 0, 255);
                    c.b = (byte)Mathf.Clamp(c.b + g + (float)(rng.NextDouble() - 0.5) * noise, 0, 255);
                    px[i] = c;
                }
                t.SetPixels32(px); t.Apply();
            }
            t.LoadImage(t.EncodeToJPG(quality));
            File.WriteAllBytes(path, t.EncodeToPNG());
            Destroy(t);
        }

        static Vector3 Vec(JToken t) => t is JArray a && a.Count >= 3 ? new Vector3((float)a[0], (float)a[1], (float)a[2]) : Vector3.zero;

        static Camera FindSensorCamera(string name)
        {
            var rig = FindAnyObjectByType<RoverSensorRig>();
            if (name == "d455_color" && rig != null && rig.D455 != null) return rig.D455.ColorCamera;
            foreach (var c in FindObjectsByType<Camera>(FindObjectsInactive.Include, FindObjectsSortMode.None))
                if (c.name.StartsWith(name)) return c;
            return null;
        }
    }
}
