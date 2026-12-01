using System;
using System.Collections.Generic;
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;
using Ros2UnitySensors.Core;
using RosMessageTypes.Std;
using Rover.Core;
using Rover.Vehicle;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Rover.Scenario
{
    /// <summary>
    /// Judges CIRC 2027 autonomy commands from ground truth. A client sends
    /// {"op":"begin","cmd":"drive_forward","arg":3} on /sim/referee/mark, runs its behaviour, then {"op":"end"}
    /// (optionally with "answer": [...] for read_markers). The verdict goes to /sim/referee/result.
    /// Judged commands: drive_forward, drive_backward, rotate (deg, + = CCW/left), face_bearing (deg true),
    /// drive_to_waypoint (name | {"lat","lon"} | none = nearest), drive_to_marker (id | name), read_markers,
    /// press_button (index), place_object ({"object","zone" | "e","n","radius"}). Anything else is measured only.
    /// </summary>
    public class Referee : MonoBehaviour
    {
        public static Referee Instance { get; private set; }
        public string MarkTopic = "/sim/referee/mark";
        public string ResultTopic = "/sim/referee/result";
        public string StateTopic = "/sim/referee/state";
        public float StateRateHz = 2f;

        public RoverModel Rover;

        // Live measurements
        public double Odometer { get; private set; }          // over-terrain path length since begin (m)
        public double TotalOdometer { get; private set; }     // since scenario load
        public double YawChangeDeg { get; private set; }      // unwrapped, + = CCW, since begin
        public double BearingDeg { get; private set; }        // true bearing of the rover's forward axis
        public double AutonomyTime => _autoStart < 0 ? 0 : SimTime.Seconds - _autoStart;
        public string ActiveCmd => _op?.Cmd;
        public string LastResultJson { get; private set; }
        public bool? LastPass { get; private set; }

        class Op
        {
            public string Cmd; public JToken Arg;
            public double T0; public Vector3 P0; public double Bearing0;
            public double SignedForward; // projection of travel on the start heading
        }

        Op _op;
        Vector3 _lastPos; double _lastBearing; bool _havePrev;
        double _autoStart = -1;
        RosPub<StringMsg> _result, _state;
        RateTimer _stateTimer;
        readonly Queue<string> _pendingMarks = new Queue<string>();

        void Awake()
        {
            Instance = this;
            if (Rover == null) Rover = FindAnyObjectByType<RoverModel>();
        }

        void Start()
        {
            var tp = global::Rover.Core.SimConfig.Current.Topics;
            MarkTopic = tp.RefereeMark; ResultTopic = tp.RefereeResult; StateTopic = tp.RefereeState;
            _result = new RosPub<StringMsg>(ResultTopic, 10);
            _state = new RosPub<StringMsg>(StateTopic, 2);
            _stateTimer = new RateTimer(StateRateHz);
            ROSConnection.GetOrCreateInstance().Subscribe<StringMsg>(MarkTopic, m => _pendingMarks.Enqueue(m.data));
            if (ScenarioManager.Instance != null) ScenarioManager.Instance.Loaded += ResetAll;
        }

        public void ResetAll()
        {
            _op = null; _havePrev = false; TotalOdometer = 0; Odometer = 0; YawChangeDeg = 0; _autoStart = -1;
            LastResultJson = null; LastPass = null;
            foreach (var b in FindObjectsByType<SimButton>(FindObjectsSortMode.None)) b.ResetButton();
        }

        Transform Base => Rover != null ? (Rover.BaseLink != null ? Rover.BaseLink : Rover.transform) : null;

        static double ForwardBearing(Transform t) => Frames.TrueBearingDeg(t.TransformDirection(Frames.FluToUnity(Vector3.right)));

        void FixedUpdate()
        {
            var b = Base;
            if (b == null) return;
            var p = b.position;
            double bearing = ForwardBearing(b);
            if (_havePrev)
            {
                var d = p - _lastPos;
                float step = d.magnitude;
                if (step > 1e-4f && step < 1f) // ignore teleports
                {
                    TotalOdometer += step;
                    if (_op != null)
                    {
                        Odometer += step;
                        var fwd0 = Quaternion.Euler(0, (float)_op.Bearing0, 0) * Vector3.forward;
                        _op.SignedForward += Vector3.Dot(new Vector3(d.x, 0, d.z), fwd0) * (step / Mathf.Max(1e-6f, new Vector2(d.x, d.z).magnitude));
                    }
                }
                // Bearing is clockwise; yaw (CCW) change is its negative.
                if (_op != null) YawChangeDeg -= Frames.WrapDeg180(bearing - _lastBearing);
            }
            _lastPos = p; _lastBearing = bearing; _havePrev = true;
            BearingDeg = bearing;
        }

        void Update()
        {
            while (_pendingMarks.Count > 0) HandleMark(_pendingMarks.Dequeue());
            if (_stateTimer.Tick(SimTime.Seconds)) _state.Publish(new StringMsg(StateJson()));
        }

        public void HandleMark(string json)
        {
            JObject j;
            try { j = JObject.Parse(json); }
            catch (Exception e) { Publish(new JObject { ["error"] = "bad JSON: " + e.Message }); return; }
            string opName = (string)j["op"] ?? "begin";
            if (opName == "begin") Begin((string)j["cmd"], j["arg"]);
            else if (opName == "end") End(j);
            else if (opName == "reset") ResetAll();
            else Publish(new JObject { ["error"] = $"unknown op '{opName}'" });
        }

        public void Begin(string cmd, JToken arg)
        {
            var b = Base;
            if (b == null || string.IsNullOrEmpty(cmd)) return;
            if (_autoStart < 0) _autoStart = SimTime.Seconds;
            _op = new Op { Cmd = cmd, Arg = arg, T0 = SimTime.Seconds, P0 = b.position, Bearing0 = ForwardBearing(b) };
            Odometer = 0; YawChangeDeg = 0;
            if (cmd == "press_button") foreach (var sb in FindObjectsByType<SimButton>(FindObjectsSortMode.None)) sb.ResetButton();
        }

        public void End(JObject endMsg = null)
        {
            if (_op == null) { Publish(new JObject { ["error"] = "end without begin" }); return; }
            var r = Judge(_op, endMsg);
            _op = null;
            Publish(r);
        }

        void Publish(JObject r)
        {
            LastResultJson = r.ToString(Formatting.None);
            LastPass = r["pass"]?.Type == JTokenType.Boolean ? (bool?)r["pass"] : null;
            _result.Publish(new StringMsg(LastResultJson));
            Debug.Log("[Referee] " + LastResultJson);
        }

        static double Num(JToken t, double def = double.NaN)
        {
            if (t == null) return def;
            if (t.Type == JTokenType.Integer || t.Type == JTokenType.Float) return (double)t;
            if (t.Type == JTokenType.String && double.TryParse((string)t, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var v)) return v;
            return def;
        }

        JObject Judge(Op op, JObject endMsg)
        {
            var b = Base;
            var rs = ScenarioManager.Instance != null && ScenarioManager.Instance.Current != null ? ScenarioManager.Instance.Current.Referee : new RefereeSpec();
            var p = b.position;
            var disp = p - op.P0;
            double straight = new Vector2(disp.x, disp.z).magnitude;
            double bearing = ForwardBearing(b);
            var r = new JObject
            {
                ["cmd"] = op.Cmd,
                ["arg"] = op.Arg,
                ["duration_s"] = Math.Round(SimTime.Seconds - op.T0, 3),
                ["odometer_m"] = Math.Round(Odometer, 3),
                ["displacement_m"] = Math.Round(straight, 3),
                ["forward_m"] = Math.Round(op.SignedForward, 3),
                ["yaw_change_deg"] = Math.Round(YawChangeDeg, 2),
                ["start_bearing_deg"] = Math.Round(op.Bearing0, 2),
                ["final_bearing_deg"] = Math.Round(bearing, 2),
            };
            GeoReference.UnityToGeodetic(p, out double lat, out double lon, out _);
            r["final_lat"] = Math.Round(lat, 8); r["final_lon"] = Math.Round(lon, 8);

            switch (op.Cmd)
            {
                case "drive_forward":
                case "drive_backward":
                {
                    double raw = Num(op.Arg, 1);
                    double want = Math.Abs(raw);
                    double dir = (op.Cmd == "drive_backward") != (raw < 0) ? -1 : 1;
                    double got = dir * op.SignedForward; // progress along the start heading, in the commanded direction
                    double tol = Math.Max(rs.DistanceTolFrac * want, rs.DistanceTolM);
                    // Over-terrain distance is what judges measure with a tape; the net progress must agree too.
                    double err = Odometer - want;
                    r["error_m"] = Math.Round(err, 3);
                    r["progress_m"] = Math.Round(got, 3);
                    r["tolerance_m"] = Math.Round(tol, 3);
                    r["pass"] = Math.Abs(err) <= tol && Math.Abs(got - want) <= tol;
                    break;
                }
                case "rotate":
                {
                    double want = Num(op.Arg, 90);
                    double err = YawChangeDeg - want;
                    r["error_deg"] = Math.Round(err, 2);
                    r["tolerance_deg"] = rs.RotateTolDeg;
                    r["pass"] = Math.Abs(err) <= rs.RotateTolDeg;
                    break;
                }
                case "face_bearing":
                {
                    double want = Num(op.Arg, 0);
                    double err = Frames.WrapDeg180(bearing - want);
                    r["error_deg"] = Math.Round(err, 2);
                    r["tolerance_deg"] = rs.BearingTolDeg;
                    r["pass"] = Math.Abs(err) <= rs.BearingTolDeg;
                    break;
                }
                case "drive_to_waypoint":
                case "drive_to_gnss":
                {
                    Vector3? target = null; float radius = rs.WaypointRadiusM; string name = null;
                    if (op.Arg is JObject ja)
                    {
                        double la = Num(ja["lat"]), lo = Num(ja["lon"]);
                        if (double.IsNaN(la) || double.IsNaN(lo)) { r["error"] = "arg needs numeric \"lat\" and \"lon\""; break; }
                        target = GeoReference.GeodeticToUnity(la, lo, GeoReference.DatumAlt);
                        name = "gnss";
                    }
                    else
                    {
                        var so = FindTarget(op.Arg, "waypoint", p);
                        if (so != null) { target = TargetPos(so); radius = so.Spec.RadiusM ?? radius; name = so.Key; }
                    }
                    if (target == null) { r["error"] = "no waypoint target"; break; }
                    double d = Horizontal(p, target.Value);
                    r["target"] = name; r["distance_m"] = Math.Round(d, 3); r["tolerance_m"] = radius;
                    r["pass"] = d <= radius;
                    break;
                }
                case "drive_to_marker":
                case "drive_to_aruco":
                {
                    var so = FindTarget(op.Arg, "aruco_tower", p, true);
                    if (so == null) { r["error"] = "no marker target"; break; }
                    var tp = TargetPos(so);
                    double dc = Horizontal(p, tp);
                    double de = NearestRoverDistance(tp);
                    float radius = so.Spec.RadiusM ?? rs.MarkerRadiusM;
                    r["target"] = so.Key; r["center_distance_m"] = Math.Round(dc, 3); r["distance_m"] = Math.Round(de, 3);
                    r["tolerance_m"] = radius;
                    r["pass"] = de <= radius;
                    break;
                }
                case "read_markers":
                {
                    var so = FindTarget(op.Arg, "marker_row", p);
                    var ans = endMsg?["answer"] as JArray;
                    if (so == null) { r["error"] = "no marker_row in scenario"; break; }
                    r["target"] = so.Key;
                    r["expected"] = new JArray(so.MarkerIds);
                    r["answer"] = ans;
                    if (ans == null) { r["error"] = "end message has no \"answer\": [ids]"; r["pass"] = false; break; }
                    var got = new List<int>();
                    foreach (var a in ans) got.Add((int)Num(a, -1));
                    int correct = 0;
                    for (int i = 0; i < Math.Min(got.Count, so.MarkerIds.Count); i++) if (got[i] == so.MarkerIds[i]) correct++;
                    r["correct"] = correct;
                    r["pass"] = correct == so.MarkerIds.Count && got.Count == so.MarkerIds.Count;
                    break;
                }
                case "press_button":
                {
                    int idx = (int)Num(op.Arg, 0);
                    var buttons = FindObjectsByType<SimButton>(FindObjectsSortMode.None);
                    var pressed = new JArray();
                    bool ok = false, wrong = false;
                    foreach (var sb in buttons)
                        if (sb.Pressed) { pressed.Add(sb.Index); if (sb.Index == idx) ok = true; else wrong = true; }
                    r["pressed"] = pressed;
                    r["pass"] = ok && !wrong;
                    break;
                }
                case "place_object":
                {
                    var ja = op.Arg as JObject;
                    var obj = FindTarget(ja?["object"], "tnt", p);
                    Vector3? zone = null; float radius = (float)Num(ja?["radius"], 0.5);
                    if (ja?["zone"] != null) { var z = ScenarioManager.Instance?.FindObject((string)ja["zone"]); if (z != null) { zone = TargetPos(z); radius = z.Spec.RadiusM ?? radius; } }
                    else if (!double.IsNaN(Num(ja?["e"])) && !double.IsNaN(Num(ja?["n"]))) zone = new Vector3((float)Num(ja["e"]), 0, (float)Num(ja["n"]));
                    if (obj == null || zone == null) { r["error"] = "need {\"object\":..., \"zone\": name | \"e\",\"n\"}"; break; }
                    double d = Horizontal(TargetPos(obj), zone.Value);
                    r["object"] = obj.Key; r["distance_m"] = Math.Round(d, 3); r["tolerance_m"] = radius;
                    r["pass"] = d <= radius;
                    break;
                }
                default:
                    r["note"] = "not judged; measurements only";
                    break;
            }
            return r;
        }

        static double Horizontal(Vector3 a, Vector3 b) => new Vector2(a.x - b.x, a.z - b.z).magnitude;
        static Vector3 TargetPos(ScenarioObject so) => (so.Target != null ? so.Target : so.transform).position;

        /// <summary>Horizontal distance from a point to the nearest part of the rover (its colliders).</summary>
        double NearestRoverDistance(Vector3 point)
        {
            double best = double.MaxValue;
            foreach (var c in Rover.GetComponentsInChildren<Collider>())
            {
                if (!c.enabled || c.isTrigger) continue;
                var q = new Vector3(point.x, c.bounds.center.y, point.z);
                var cp = c.ClosestPoint(q);
                best = Math.Min(best, Horizontal(cp, point));
            }
            return best == double.MaxValue ? Horizontal(Base.position, point) : best;
        }

        /// <summary>Find a target by name, marker id, or (no arg) the nearest object of a type.</summary>
        ScenarioObject FindTarget(JToken arg, string defaultType, Vector3 from, bool byMarkerId = false)
        {
            var sm = ScenarioManager.Instance;
            if (sm == null) return null;
            bool hasArg = arg != null && arg.Type != JTokenType.Null;
            if (hasArg && byMarkerId && !double.IsNaN(Num(arg)))
            {
                int id = (int)Num(arg);
                foreach (var o in sm.Objects) if (o.Spec.Type == defaultType && o.MarkerIds.Contains(id)) return o;
                foreach (var o in sm.Objects) if (o.MarkerIds.Contains(id)) return o;
                return null;
            }
            if (hasArg && arg.Type == JTokenType.String) return sm.FindObject((string)arg);
            if (hasArg && arg.Type != JTokenType.Object) return null; // an explicit target that matched nothing
            ScenarioObject best = null; double bd = double.MaxValue;
            foreach (var o in sm.Objects)
            {
                if (o.Spec.Type != defaultType) continue;
                double d = Horizontal(TargetPos(o), from);
                if (d < bd) { bd = d; best = o; }
            }
            return best;
        }

        public string StateJson()
        {
            var b = Base;
            var j = new JObject
            {
                ["t"] = Math.Round(SimTime.Seconds, 3),
                ["active_cmd"] = _op?.Cmd,
                ["active_arg"] = _op?.Arg,
                ["odometer_m"] = Math.Round(Odometer, 3),
                ["total_odometer_m"] = Math.Round(TotalOdometer, 2),
                ["yaw_change_deg"] = Math.Round(YawChangeDeg, 2),
                ["bearing_deg"] = Math.Round(BearingDeg, 2),
                ["autonomy_time_s"] = Math.Round(AutonomyTime, 1),
            };
            var sm = ScenarioManager.Instance;
            if (b != null && sm != null)
            {
                var targets = new JObject();
                foreach (var o in sm.Objects)
                {
                    if (o.Spec.Type == "light_trail") continue;
                    targets[o.Key] = Math.Round(Horizontal(b.position, TargetPos(o)), 2);
                }
                j["target_distances_m"] = targets;
            }
            return j.ToString(Formatting.None);
        }
    }
}
