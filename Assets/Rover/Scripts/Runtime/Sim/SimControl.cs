using System;
using System.Collections.Generic;
using System.Linq;
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;
using RosMessageTypes.Std;
using Rover.Core;
using Rover.Drive;
using Rover.Scenario;
using Rover.Vehicle;
using Rover.World;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Rover.Sim
{
    /// <summary>
    /// One place for everything you can change in a running sim: the sim window's panel calls these methods, and
    /// ROS can call all of them through a JSON command topic, so tests can script the sim.
    ///
    ///   /sim/command         std_msgs/String  {"cmd": "...", ...}   (topic names in SimConfig.Topics)
    ///   /sim/command/result  std_msgs/String  {"ok": true/false, "cmd": "...", "msg": "..."}
    ///   /sim/status          std_msgs/String  sim state, sensors and active faults, 2 Hz
    ///
    /// Commands: help, status, pause, resume, timescale{value}, reset, load{scenario, seed?},
    /// environment{preset}, steering{mode}, estop{on}, gnss{mode?, heading?}, sensor{name, enabled},
    /// teleport{e, n | lat, lon, bearing_deg?}, arm{targets[6]}, arm_stow,
    /// fault{type: gnss_outage{seconds} | command_dropout{seconds} | motor{wheel, mode} | grip{value} |
    /// payload{kg} | clear}.
    /// </summary>
    public class SimControl : MonoBehaviour
    {
        public static SimControl Instance { get; private set; }

        public static readonly string[] SensorNames = { "imu", "gnss", "odom", "joint_states", "d455", "d455_points", "webcam_0", "webcam_1", "webcam_2" };
        public static readonly string[] WheelNames = { "fl", "fr", "bl", "br" };
        public static readonly string[] EnvPresets = { "midday", "golden_hour", "overcast", "wet", "night" };
        public static readonly string[] GnssModes = { "off", "standalone", "sbas", "rtk_float", "rtk_fixed" };
        public static readonly string[] GnssHeadings = { "none", "dual_antenna", "course_over_ground" };

        RoverModel _rover; RoverDriveController _drive; RoverSensorRig _rig; ScenarioManager _sm; EnvironmentController _env;
        ArmController _arm; RoverStatePublisher _state; Referee _ref;
        RosPub<StringMsg> _result, _status;
        readonly Queue<string> _pending = new Queue<string>();
        double _nextStatus;

        SimConfig.GnssSection _gnss;
        double _gnssOutageUntil = -1;
        float _payloadKg;

        /// <summary>The GNSS setup currently applied (scenario's, then whatever was changed).</summary>
        public SimConfig.GnssSection Gnss => _gnss ??= CloneGnss();
        public double GnssOutageLeft => Math.Max(0, _gnssOutageUntil - SimTime.Seconds);
        public double CommandDropoutLeft => Math.Max(0, SimFaults.CommandDropoutUntil - SimTime.Seconds);
        public float PayloadKg => _payloadKg;

        void Awake()
        {
            Instance = this;
            _payloadKg = SimConfig.Current.Rover.ExtraMassKg;
        }

        void Start()
        {
            _rover = FindAnyObjectByType<RoverModel>();
            _drive = FindAnyObjectByType<RoverDriveController>();
            _rig = FindAnyObjectByType<RoverSensorRig>();
            _sm = FindAnyObjectByType<ScenarioManager>();
            _env = FindAnyObjectByType<EnvironmentController>();
            _arm = FindAnyObjectByType<ArmController>();
            _state = FindAnyObjectByType<RoverStatePublisher>();
            _ref = FindAnyObjectByType<Referee>();
            _lastScale = Time.timeScale > 0 ? Time.timeScale : 1f;
            var tp = SimConfig.Current.Topics;
            _result = new RosPub<StringMsg>(tp.CommandResult, 10);
            _status = new RosPub<StringMsg>(tp.Status, 2);
            // Callbacks arrive off the main loop's order; run them in Update.
            ROSConnection.GetOrCreateInstance().Subscribe<StringMsg>(tp.Command, m => { lock (_pending) _pending.Enqueue(m.data); });
            if (_sm != null) _sm.Loaded += OnScenarioLoaded;
        }

        void OnDestroy()
        {
            if (_sm != null) _sm.Loaded -= OnScenarioLoaded;
            if (Instance == this) Instance = null;
        }

        void OnScenarioLoaded()
        {
            // A (re)load restores the scenario's own GNSS and clears injected faults.
            _gnss = null;
            ClearFaults();
        }

        void Update()
        {
            while (true)
            {
                string cmd;
                lock (_pending) { if (_pending.Count == 0) break; cmd = _pending.Dequeue(); }
                var reply = Execute(cmd);
                _result.Publish(new StringMsg(reply.ToString(Formatting.None)));
            }
            if (_gnssOutageUntil >= 0 && SimTime.Seconds >= _gnssOutageUntil)
            {
                _gnssOutageUntil = -1;
                if (_rig != null) _rig.ApplyGnss(Gnss);
            }
            if (Time.unscaledTimeAsDouble >= _nextStatus)
            {
                _nextStatus = Time.unscaledTimeAsDouble + 0.5;
                if (RosPub<StringMsg>.Connected) _status.Publish(new StringMsg(Status().ToString(Formatting.None)));
            }
        }

        // ------------------------------------------------------------------ API (panel + ROS)

        public void SetPaused(bool paused) => Time.timeScale = paused ? 0f : Mathf.Max(0.125f, _lastScale);
        float _lastScale = 1f;
        public void SetTimeScale(float s) { _lastScale = Mathf.Clamp(s, 0.125f, 8f); Time.timeScale = _lastScale; }
        public bool Paused => Time.timeScale == 0f;

        public bool LoadScenario(string name, int? seed = null)
        {
            if (_sm == null) return false;
            int sd = seed ?? _sm.Seed;
            return _sm.Load(name, sd, sd);
        }

        public void ResetScenario() { if (_sm != null) _sm.Load(_sm.CurrentName, _sm.Seed, _sm.Seed); }

        public bool SetEnvironment(string preset)
        {
            if (_env == null || Array.IndexOf(EnvPresets, preset) < 0) return false;
            var spec = _sm?.Current?.Environment;
            _env.Apply(new EnvironmentSpec { Preset = preset, Date = spec?.Date ?? "2027-08-07", UtcOffsetH = spec?.UtcOffsetH ?? -6f });
            return true;
        }

        public bool SetGnss(string mode, string heading)
        {
            if (_rig == null || _rig.Gnss == null) return false;
            if (mode != null && Array.IndexOf(GnssModes, mode) < 0) return false;
            if (heading != null && Array.IndexOf(GnssHeadings, heading) < 0) return false;
            if (mode != null) Gnss.Mode = mode;
            if (heading != null) Gnss.Heading = heading;
            if (_gnssOutageUntil < 0) _rig.ApplyGnss(Gnss);
            return true;
        }

        public bool? GetSensor(string name)
        {
            switch (name)
            {
                case "imu": return _rig?.Imu?.Enabled;
                case "gnss": return _rig?.Gnss != null ? _rig.Gnss.enabled : (bool?)null;
                case "odom": return _state?.OdomEnabled;
                case "joint_states": return _state?.JointStatesEnabled;
                case "d455": return _rig?.D455?.Enabled;
                case "d455_points": return _rig?.D455?.PublishPointCloud;
            }
            var w = Webcam(name);
            return w?.Enabled;
        }

        public bool SetSensor(string name, bool on)
        {
            switch (name)
            {
                case "imu": if (_rig?.Imu == null) return false; _rig.Imu.Enabled = on; return true;
                case "gnss": return SetGnss(on ? (Gnss.Mode == "off" ? "standalone" : Gnss.Mode) : "off", null);
                case "odom": if (_state == null) return false; _state.OdomEnabled = on; return true;
                case "joint_states": if (_state == null) return false; _state.JointStatesEnabled = on; return true;
                case "d455": if (_rig?.D455 == null) return false; _rig.D455.Enabled = on; return true;
                case "d455_points": if (_rig?.D455 == null) return false; _rig.D455.PublishPointCloud = on; return true;
            }
            var w = Webcam(name);
            if (w == null) return false;
            w.Enabled = on;
            return true;
        }

        Ros2UnitySensors.Sensors.Vision.CompressedWebcamSensor Webcam(string name) =>
            _rig == null || !name.StartsWith("webcam_") ? null : _rig.Webcams.FirstOrDefault(x => x != null && x.name.StartsWith(name + "_"));

        /// <summary>Move the rover (E, N in metres from the scenario datum, bearing = true heading in degrees).</summary>
        public bool Teleport(double? e, double? n, double? lat, double? lon, float bearingDeg)
        {
            if (_sm == null) return false;
            _sm.PlaceRover(new Scenario.Pose { E = e, N = n, Lat = lat, Lon = lon, BearingDeg = bearingDeg });
            _drive?.ResetState();
            _state?.ResetOdometry();
            return true;
        }

        public void TeleportToSpawn()
        {
            var sp = _sm?.Current?.Rover?.Spawn;
            if (sp != null) Teleport(sp.E, sp.N, sp.Lat, sp.Lon, sp.BearingDeg);
        }

        // ---- faults
        public void GnssOutage(double seconds)
        {
            if (_rig == null || _rig.Gnss == null) return;
            if (seconds <= 0) { _gnssOutageUntil = -1; _rig.ApplyGnss(Gnss); return; }
            _gnssOutageUntil = SimTime.Seconds + seconds;
            _rig.Gnss.enabled = false;
        }

        public void CommandDropout(double seconds) => SimFaults.CommandDropoutUntil = seconds > 0 ? SimTime.Seconds + seconds : -1;

        public bool SetMotorFault(string wheel, string mode)
        {
            if (_rover == null) return false;
            RoverModel.MotorFault f;
            switch (mode)
            {
                case "none": case "ok": f = RoverModel.MotorFault.None; break;
                case "stuck": f = RoverModel.MotorFault.Stuck; break;
                case "free": f = RoverModel.MotorFault.Free; break;
                case "weak": f = RoverModel.MotorFault.Weak; break;
                default: return false;
            }
            if (wheel == "all") { for (int i = 0; i < 4; i++) _rover.WheelFault[i] = f; return true; }
            int k = Array.IndexOf(WheelNames, wheel);
            if (k < 0) return false;
            _rover.WheelFault[k] = f;
            return true;
        }

        public void SetGrip(float g) { if (_rover != null) _rover.SetTireGrip(Mathf.Clamp(g, 0.05f, 2f)); }

        public void SetPayload(float kg)
        {
            _payloadKg = Mathf.Clamp(kg, 0f, 50f);
            if (_rover != null) _rover.SetExtraMass(_payloadKg);
        }

        public void ClearFaults()
        {
            SimFaults.Clear();
            if (_gnssOutageUntil >= 0) { _gnssOutageUntil = -1; if (_rig != null) _rig.ApplyGnss(Gnss); }
            if (_rover != null)
            {
                for (int i = 0; i < 4; i++) _rover.WheelFault[i] = RoverModel.MotorFault.None;
                _rover.SetTireGrip(SimConfig.Current.Rover.WheelFriction);
            }
            SetPayload(SimConfig.Current.Rover.ExtraMassKg);
        }

        SimConfig.GnssSection CloneGnss()
        {
            var src = _sm?.Current?.Gnss ?? SimConfig.Current.Gnss;
            var g = JsonConvert.DeserializeObject<SimConfig.GnssSection>(JsonConvert.SerializeObject(src, SimConfig.JsonSettings), SimConfig.JsonSettings);
            if (_rig != null && _rig.Gnss != null && !_rig.Gnss.enabled) g.Mode = "off";
            return g;
        }

        // ------------------------------------------------------------------ status

        public JObject Status()
        {
            var o = new JObject
            {
                ["t"] = Math.Round(SimTime.Seconds, 3),
                ["paused"] = Paused,
                ["timescale"] = Time.timeScale,
                ["scenario"] = _sm?.CurrentName,
                ["seed"] = _sm?.Seed,
                ["environment"] = _env?.Preset,
            };
            if (_drive != null)
            {
                o["steering"] = _drive.Mode == DriveKinematics.Mode.Skid ? "skid" : "4ws";
                o["drive_source"] = _drive.ActiveSource.ToString();
                o["drive_controller"] = _drive.ExternalController;
                o["estop"] = _drive.Estopped;
            }
            o["gnss"] = new JObject { ["mode"] = Gnss.Mode, ["heading"] = Gnss.Heading, ["enabled"] = _rig?.Gnss != null && _rig.Gnss.enabled };
            var sens = new JObject();
            foreach (var n in SensorNames) { var v = GetSensor(n); if (v.HasValue) sens[n] = v.Value; }
            o["sensors"] = sens;
            var motors = new JObject();
            if (_rover != null) for (int i = 0; i < 4; i++) motors[WheelNames[i]] = _rover.WheelFault[i].ToString().ToLowerInvariant();
            o["faults"] = new JObject
            {
                ["gnss_outage_s"] = Math.Round(GnssOutageLeft, 1),
                ["command_dropout_s"] = Math.Round(CommandDropoutLeft, 1),
                ["motors"] = motors,
                ["grip"] = _rover != null ? _rover.TireGrip : 1f,
                ["payload_kg"] = _payloadKg,
            };
            if (_rover != null)
            {
                var b = _rover.BaseLink != null ? _rover.BaseLink : _rover.transform;
                o["pose"] = new JObject
                {
                    ["e"] = Math.Round(b.position.x, 3), ["n"] = Math.Round(b.position.z, 3),
                    ["bearing_deg"] = Math.Round(Frames.TrueBearingDeg(b.TransformDirection(Frames.FluToUnity(Vector3.right))), 2),
                };
            }
            if (_ref != null) o["referee"] = _ref.ActiveCmd ?? "idle";
            return o;
        }

        // ------------------------------------------------------------------ JSON commands

        static readonly string Help =
            "help | status | pause | resume | timescale{value} | reset | load{scenario,seed?} | environment{preset} | " +
            "steering{mode: skid|4ws} | estop{on} | gnss{mode?,heading?} | sensor{name,enabled} | " +
            "teleport{e,n | lat,lon, bearing_deg?} | arm{targets[6]} | arm_stow | " +
            "fault{type: gnss_outage{seconds} | command_dropout{seconds} | motor{wheel: fl|fr|bl|br|all, mode: none|stuck|free|weak} | grip{value} | payload{kg} | clear}";

        public JObject Execute(string json)
        {
            JObject j;
            try { j = JObject.Parse(json); }
            catch (Exception e) { return Reply(false, null, "bad JSON: " + e.Message); }
            string cmd = (string)j["cmd"];
            try { return Run(cmd, j); }
            catch (Exception e) { return Reply(false, cmd, e.Message); }
        }

        JObject Run(string cmd, JObject j)
        {
            switch (cmd)
            {
                case "help": return Reply(true, cmd, Help);
                case "status": { var r = Reply(true, cmd, "ok"); r["status"] = Status(); return r; }
                case "pause": SetPaused(true); return Reply(true, cmd, "paused");
                case "resume": SetPaused(false); return Reply(true, cmd, "running");
                case "timescale": SetTimeScale((float)j["value"]); return Reply(true, cmd, $"x{Time.timeScale}");
                case "reset": ResetScenario(); return Reply(true, cmd, "reset " + _sm?.CurrentName);
                case "load":
                {
                    string name = (string)j["scenario"];
                    bool ok = LoadScenario(name, (int?)j["seed"]);
                    return Reply(ok, cmd, ok ? "loaded " + name : "unknown scenario " + name + " (have: " + string.Join(", ", ScenarioManager.Available()) + ")");
                }
                case "environment": { string p = (string)j["preset"]; bool ok = SetEnvironment(p); return Reply(ok, cmd, ok ? p : "presets: " + string.Join(", ", EnvPresets)); }
                case "steering": if (_drive == null) return Reply(false, cmd, "no drive"); _drive.SetMode((string)j["mode"]); return Reply(true, cmd, _drive.Mode.ToString());
                case "estop": if (_drive == null) return Reply(false, cmd, "no drive"); _drive.SetEstop((bool?)j["on"] ?? true); return Reply(true, cmd, _drive.Estopped ? "on" : "off");
                case "gnss": { bool ok = SetGnss((string)j["mode"], (string)j["heading"]); return Reply(ok, cmd, ok ? $"{Gnss.Mode} / {Gnss.Heading}" : $"modes: {string.Join(", ", GnssModes)}; headings: {string.Join(", ", GnssHeadings)}"); }
                case "sensor":
                {
                    string n = (string)j["name"]; bool on = (bool?)j["enabled"] ?? true;
                    bool ok = SetSensor(n, on);
                    return Reply(ok, cmd, ok ? $"{n} {(on ? "on" : "off")}" : "sensors: " + string.Join(", ", SensorNames));
                }
                case "teleport":
                {
                    float brg = (float?)j["bearing_deg"] ?? 0f;
                    bool ok = Teleport((double?)j["e"], (double?)j["n"], (double?)j["lat"], (double?)j["lon"], brg);
                    return Reply(ok, cmd, ok ? "moved" : "no scenario");
                }
                case "arm":
                {
                    if (_arm == null) return Reply(false, cmd, "no arm");
                    var t = j["targets"] as JArray;
                    if (t == null || t.Count < 6) return Reply(false, cmd, "targets: [waist, shoulder, elbow, wrist_pitch, wrist_roll (rad), gripper 0..1]");
                    for (int i = 0; i < 6; i++) _arm.SetTarget(i, (double)t[i]);
                    return Reply(true, cmd, "ok");
                }
                case "arm_stow": if (_arm == null) return Reply(false, cmd, "no arm"); for (int i = 0; i < 6; i++) _arm.SetTarget(i, ArmController.StowPose[i]); return Reply(true, cmd, "ok");
                case "fault": return Fault(j);
                default: return Reply(false, cmd, "unknown command. " + Help);
            }
        }

        JObject Fault(JObject j)
        {
            string type = (string)j["type"];
            switch (type)
            {
                case "gnss_outage": { double s = (double?)j["seconds"] ?? 10; GnssOutage(s); return Reply(true, "fault", $"GNSS off for {s} s"); }
                case "command_dropout": { double s = (double?)j["seconds"] ?? 5; CommandDropout(s); return Reply(true, "fault", $"ROS drive/arm commands dropped for {s} s"); }
                case "motor": { string w = (string)j["wheel"] ?? "all", m = (string)j["mode"] ?? "none"; bool ok = SetMotorFault(w, m); return Reply(ok, "fault", ok ? $"motor {w}: {m}" : "wheel: fl|fr|bl|br|all, mode: none|stuck|free|weak"); }
                case "grip": SetGrip((float?)j["value"] ?? 1f); return Reply(true, "fault", $"grip {_rover?.TireGrip}");
                case "payload": SetPayload((float?)j["kg"] ?? 0f); return Reply(true, "fault", $"payload {_payloadKg} kg");
                case "clear": ClearFaults(); return Reply(true, "fault", "cleared");
                default: return Reply(false, "fault", "types: gnss_outage, command_dropout, motor, grip, payload, clear");
            }
        }

        static JObject Reply(bool ok, string cmd, string msg) => new JObject { ["ok"] = ok, ["cmd"] = cmd, ["msg"] = msg };
    }
}
