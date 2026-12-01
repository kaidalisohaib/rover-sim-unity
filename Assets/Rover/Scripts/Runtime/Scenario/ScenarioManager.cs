using System;
using System.Collections.Generic;
using System.IO;
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;
using Ros2UnitySensors.Core;
using RosMessageTypes.Std;
using Rover.Core;
using Rover.Drive;
using Rover.Sim;
using Rover.Vehicle;
using Rover.World;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Rover.Scenario
{
    /// <summary>
    /// Loads a scenario (StreamingAssets/Scenarios/&lt;name&gt;.json or a path), sets the GNSS datum, builds the world and
    /// task objects, places the rover, and publishes /sim/scenario/info. /sim/reset reloads it.
    /// </summary>
    public class ScenarioManager : MonoBehaviour
    {
        public static ScenarioManager Instance { get; private set; }

        public WorldBuilder World;
        public RoverModel Rover;
        public string InfoTopic = "/sim/scenario/info";
        public string ResetTopic = "/sim/reset";

        public ScenarioData Current { get; private set; }
        public string CurrentName { get; private set; }
        public int Seed { get; private set; }
        public readonly List<ScenarioObject> Objects = new List<ScenarioObject>();
        public event Action Loaded;

        /// <summary>Approximate base_link height above the contact patch with the suspension at rest.</summary>
        public const float BaseLinkHeight = 0.6146f;

        Transform _objectsRoot;
        RosPub<StringMsg> _info;
        string _infoJson;
        float _infoTimer; double _infoLast;
        string _pendingReset;
        int? _pendingSeed;

        public static string ScenarioDir => Path.Combine(Application.streamingAssetsPath, "Scenarios");

        public static IEnumerable<string> Available()
        {
            if (!Directory.Exists(ScenarioDir)) yield break;
            foreach (var f in Directory.GetFiles(ScenarioDir, "*.json")) yield return Path.GetFileNameWithoutExtension(f);
        }

        void Awake()
        {
            Instance = this;
            if (World == null) World = FindAnyObjectByType<WorldBuilder>();
            if (Rover == null) Rover = FindAnyObjectByType<RoverModel>();
        }

        void Start()
        {
            var tp = global::Rover.Core.SimConfig.Current.Topics;
            InfoTopic = tp.ScenarioInfo; ResetTopic = tp.Reset;
            _info = new RosPub<StringMsg>(InfoTopic, 1, true);
            ROSConnection.GetOrCreateInstance().Subscribe<StringMsg>(ResetTopic, OnReset);
        }

        void OnReset(StringMsg m)
        {
            // Defer to Update: the callback can arrive mid-frame.
            string s = (m.data ?? "").Trim();
            _pendingSeed = null;
            if (s.StartsWith("{"))
            {
                try
                {
                    var j = JObject.Parse(s);
                    if (j["seed"] != null) _pendingSeed = (int)j["seed"];
                    s = (string)j["scenario"] ?? "";
                }
                catch (Exception e) { Debug.LogWarning("[Scenario] bad /sim/reset JSON: " + e.Message); s = ""; }
            }
            _pendingReset = s;
        }

        void Update()
        {
            if (_pendingReset != null)
            {
                string name = _pendingReset.Length > 0 ? _pendingReset : CurrentName;
                _pendingReset = null;
                Load(name, Seed, _pendingSeed);
            }
            // 1 Hz in sim time (the contract rate), plus once right after each load.
            if (_infoJson != null && (_infoTimer < 0 || SimTime.Seconds - _infoLast >= 1.0))
            {
                _infoTimer = 0; _infoLast = SimTime.Seconds;
                _info.Publish(new StringMsg(_infoJson));
            }
        }

        public static ScenarioData Parse(string nameOrPath)
        {
            string path = nameOrPath;
            if (!File.Exists(path)) path = Path.Combine(ScenarioDir, nameOrPath.EndsWith(".json") ? nameOrPath : nameOrPath + ".json");
            if (!File.Exists(path)) throw new FileNotFoundException($"scenario '{nameOrPath}' not found in {ScenarioDir}");
            var sc = JsonConvert.DeserializeObject<ScenarioData>(File.ReadAllText(path), SimConfig.JsonSettings);
            if (string.IsNullOrEmpty(sc.Name) || sc.Name == "unnamed") sc.Name = Path.GetFileNameWithoutExtension(path);
            return sc;
        }

        /// <summary>Seed precedence: explicit override (CLI -seed, /sim/reset {"seed"}) &gt; scenario "seed" &gt; defaultSeed.</summary>
        public bool Load(string nameOrPath, int defaultSeed, int? seedOverride = null)
        {
            ScenarioData sc;
            try { sc = Parse(nameOrPath); }
            catch (Exception e)
            {
                Debug.LogError($"[Scenario] {e.Message}");
                return false;
            }
            CurrentName = nameOrPath;
            Seed = seedOverride ?? sc.Seed ?? defaultSeed;
            Current = sc;
            SensorRandom.GlobalSeed = Seed;

            // 1) Datum. Terrain worlds use the tile centre so terrain heights line up with GNSS altitude.
            if (sc.World.Type == "terrain")
            {
                var meta = TerrainTileMeta.Load(WorldBuilder.TerrainDir(sc.World.Site));
                GeoReference.SetDatum(meta.CenterLat, meta.CenterLon, meta.DatumAlt);
                if (sc.Datum != null) Debug.Log("[Scenario] terrain world: the 'datum' field is ignored, the tile centre is the datum");
            }
            else
            {
                var d = sc.Datum ?? new Datum { Lat = 51.4705, Lon = -112.7522, Alt = 672.6 };
                GeoReference.SetDatum(d.Lat, d.Lon, d.Alt);
            }

            // 2) World and props.
            if (World != null) World.Build(sc, Seed);
            BuildObjects(sc);

            // 3) Environment.
            var env = FindAnyObjectByType<EnvironmentController>();
            if (env != null) env.Apply(sc.Environment);

            // 4) Rover config overrides and placement.
            if (Rover != null)
            {
                var drive = Rover.GetComponent<RoverDriveController>();
                if (drive != null)
                {
                    drive.ResetState();
                    drive.SetMode(sc.Rover.SteeringMode ?? SimConfig.Current.Rover.SteeringMode);
                }
                Rover.SetExtraMass(sc.Rover.ExtraMassKg ?? SimConfig.Current.Rover.ExtraMassKg);
                var rig = Rover.GetComponent<RoverSensorRig>();
                if (rig != null)
                {
                    rig.ApplyGnss(sc.Gnss ?? SimConfig.Current.Gnss);
                    if (rig.Imu != null) rig.Imu.ResetRelativeHeading();
                }
                PlaceRover(sc.Rover.Spawn);
                var arm = Rover.GetComponent<ArmController>();
                if (arm != null) arm.ResetState();
                var state = Rover.GetComponent<RoverStatePublisher>();
                if (state != null) state.ResetOdometry();
            }

            _infoJson = BuildInfo(sc);
            _infoTimer = -1f;
            Debug.Log($"[Scenario] loaded '{sc.Name}' (seed {Seed}), {Objects.Count} objects");
            Loaded?.Invoke();
            return true;
        }

        void BuildObjects(ScenarioData sc)
        {
            if (_objectsRoot != null) Destroy(_objectsRoot.gameObject);
            Objects.Clear();
            _objectsRoot = new GameObject("ScenarioObjects").transform;
            foreach (var o in sc.Objects)
            {
                var go = PropFactory.Build(o, _objectsRoot);
                var so = go.GetComponent<ScenarioObject>();
                Objects.Add(so);
                if (o.Type == "light_trail") continue; // positioned by its own points
                if (!TryObjectXZ(o, out var p)) p = Vector2.zero;
                float y = World != null ? World.GroundHeight(p.x, p.y) : 0f;
                go.transform.SetPositionAndRotation(new Vector3(p.x, y, p.y), Quaternion.Euler(0, o.FacingDeg, 0));
            }
        }

        /// <summary>Horizontal Unity position (x = east, y = north) of an object spec.</summary>
        public static bool TryObjectXZ(ObjectSpec o, out Vector2 p)
        {
            if (o.Lat.HasValue && o.Lon.HasValue && GeoReference.HasDatum)
            {
                var u = GeoReference.GeodeticToUnity(o.Lat.Value, o.Lon.Value, GeoReference.DatumAlt);
                p = new Vector2(u.x, u.z); return true;
            }
            if (o.E.HasValue || o.N.HasValue) { p = new Vector2((float)(o.E ?? 0), (float)(o.N ?? 0)); return true; }
            p = Vector2.zero;
            return o.Type != "light_trail";
        }

        public void PlaceRover(Pose spawn)
        {
            Vector2 p;
            if (spawn.Lat.HasValue && spawn.Lon.HasValue)
            {
                var u = GeoReference.GeodeticToUnity(spawn.Lat.Value, spawn.Lon.Value, GeoReference.DatumAlt);
                p = new Vector2(u.x, u.z);
            }
            else p = new Vector2((float)(spawn.E ?? 0), (float)(spawn.N ?? 0));
            float ground = World != null ? World.GroundHeight(p.x, p.y) : 0f;
            // Use the highest ground under the footprint so no wheel starts buried on rough terrain.
            if (World != null && World.Terrain != null)
                for (int i = 0; i < 8; i++)
                {
                    float a = i * Mathf.PI / 4f;
                    ground = Mathf.Max(ground, World.GroundHeight(p.x + 0.55f * Mathf.Cos(a), p.y + 0.55f * Mathf.Sin(a)));
                }
            var up = World != null ? World.GroundNormal(p.x, p.y) : Vector3.up;
            // Unity yaw about +Y turns +Z (north) toward +X (east): same sense as a true bearing.
            var rot = Quaternion.FromToRotation(Vector3.up, up) * Quaternion.Euler(0, spawn.BearingDeg, 0);
            Rover.Teleport(new Vector3(p.x, ground + BaseLinkHeight + spawn.DropM, p.y), rot);
        }

        string BuildInfo(ScenarioData sc)
        {
            var objs = new JArray();
            foreach (var so in Objects)
            {
                var t = so.Target != null ? so.Target : so.transform;
                GeoReference.UnityToGeodetic(t.position, out double lat, out double lon, out double alt);
                GeoReference.UnityToEnu(t.position, out double e, out double n, out double u);
                var j = new JObject
                {
                    ["type"] = so.Spec.Type, ["name"] = so.Key,
                    ["lat"] = Math.Round(lat, 8), ["lon"] = Math.Round(lon, 8), ["alt"] = Math.Round(alt, 3),
                    ["e"] = Math.Round(e, 3), ["n"] = Math.Round(n, 3), ["u"] = Math.Round(u, 3),
                    ["facing_deg"] = so.Spec.FacingDeg,
                };
                if (so.MarkerIds.Count > 0) j["marker_ids"] = new JArray(so.MarkerIds);
                if (so.Spec.Type == "aruco_tower" || so.Spec.Type == "aruco_board" || so.Spec.Type == "marker_row") j["marker_size_m"] = so.Spec.MarkerSizeM;
                objs.Add(j);
            }
            var cfg = SimConfig.Current;
            var g = sc.Gnss ?? cfg.Gnss;
            var info = new JObject
            {
                ["name"] = sc.Name,
                ["description"] = sc.Description,
                ["seed"] = Seed,
                ["datum"] = new JObject { ["lat"] = GeoReference.DatumLat, ["lon"] = GeoReference.DatumLon, ["alt"] = Math.Round(GeoReference.DatumAlt, 3) },
                ["world"] = new JObject { ["type"] = sc.World.Type, ["site"] = sc.World.Type == "terrain" ? sc.World.Site : null, ["surface"] = sc.World.Surface },
                ["environment"] = new JObject { ["preset"] = sc.Environment.Preset, ["date"] = sc.Environment.Date, ["time"] = sc.Environment.Time },
                ["gnss"] = new JObject { ["mode"] = g.Mode, ["heading"] = g.Heading, ["rate_hz"] = g.RateHz },
                ["steering_mode"] = sc.Rover.SteeringMode ?? cfg.Rover.SteeringMode,
                ["physics_only"] = cfg.PhysicsOnly,
                ["objects"] = objs,
                ["tasks"] = JArray.FromObject(sc.Tasks, JsonSerializer.Create(SimConfig.JsonSettings)),
                ["referee"] = JObject.FromObject(sc.Referee, JsonSerializer.Create(SimConfig.JsonSettings)),
            };
            return info.ToString(Formatting.None);
        }

        public ScenarioObject FindObject(string keyOrType)
        {
            if (string.IsNullOrEmpty(keyOrType)) return null;
            foreach (var o in Objects) if (o.Key == keyOrType) return o;
            foreach (var o in Objects) if (o.Spec.Type == keyOrType) return o;
            return null;
        }
    }
}
