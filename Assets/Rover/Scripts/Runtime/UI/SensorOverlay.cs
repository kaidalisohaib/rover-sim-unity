using System.Collections.Generic;
using Rover.Core;
using Rover.Drive;
using Rover.Vehicle;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.Sensor;
using Ros2UnitySensors.Core;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.Rendering;

namespace Rover.UI
{
    /// <summary>
    /// Debug drawing in the 3D view (VIEW tab): true path, wheel odometry, GNSS fixes, the localization estimate
    /// and nav plan/goal from the autonomy stack, camera frustums and TF frames. Everything is on the SimDebug
    /// layer, which the rover's sensor cameras do not render, so nothing here reaches a published image.
    /// GNSS, localization and nav come from the ROS topics (what the stack really sees and produces), so they
    /// need a ROS connection; the rest is drawn from the sim directly.
    /// </summary>
    public class SensorOverlay : MonoBehaviour
    {
        public enum Layer { Truth, WheelOdom, Gnss, Localization, NavPlan, Frustums, Frames }
        public static readonly Layer[] All = { Layer.Truth, Layer.WheelOdom, Layer.Gnss, Layer.Localization, Layer.NavPlan, Layer.Frustums, Layer.Frames };

        public static string Label(Layer l) => l switch
        {
            Layer.Truth => "True path",
            Layer.WheelOdom => "Wheel odometry",
            Layer.Gnss => "GNSS fixes",
            Layer.Localization => "Localization (EKF)",
            Layer.NavPlan => "Nav plan + goal",
            Layer.Frustums => "Camera frustums",
            Layer.Frames => "Frames (x red, y green, z blue)",
            _ => l.ToString(),
        };

        public static Color Colour(Layer l) => l switch
        {
            Layer.Truth => new Color(1f, 1f, 1f, 0.9f),
            Layer.WheelOdom => new Color(1f, 0.55f, 0.1f, 0.95f),
            Layer.Gnss => new Color(0.2f, 0.85f, 1f, 0.95f),
            Layer.Localization => new Color(0.3f, 1f, 0.35f, 0.95f),
            Layer.NavPlan => new Color(1f, 0.3f, 0.9f, 0.95f),
            Layer.Frustums => new Color(1f, 0.92f, 0.2f, 0.8f),
            _ => Color.grey,
        };

        public float TrailStepM = 0.10f;
        public int MaxTrailPoints = 6000;
        public int MaxGnssPoints = 1500;
        public float FrustumDepthM = 3f;
        public float AxisLengthM = 0.3f;

        static readonly string[] FrameLinks = { "base_link", "imu_link", "gps_link", "gps_aux_link", "camera_link", "camera_color_optical_frame", "webcam_0_link", "webcam_1_link", "webcam_2_link" };

        readonly bool[] _on = new bool[All.Length];
        readonly Dictionary<Layer, GameObject> _roots = new Dictionary<Layer, GameObject>();
        Material _mat;
        int _debugLayer, _groundMask;
        RoverModel _rover;
        RoverStatePublisher _state;
        ViewerCamera _cam;

        // Trails
        readonly List<Vector3> _truth = new List<Vector3>(), _odom = new List<Vector3>(), _loc = new List<Vector3>();
        readonly List<Vector3> _gnss = new List<Vector3>();
        LineRenderer _truthLr, _odomLr, _locLr, _planLr, _goalLr;
        readonly List<GameObject> _gnssDots = new List<GameObject>();
        int _gnssNext;
        readonly List<LineRenderer> _frustumLr = new List<LineRenderer>();
        readonly List<(Transform t, LineRenderer x, LineRenderer y, LineRenderer z)> _axes = new List<(Transform, LineRenderer, LineRenderer, LineRenderer)>();
        Mesh _dotMesh;

        // Odom frame origin in the world (ENU plane): base_link pose when wheel odometry last restarted.
        Vector2 _odomOriginEnu; float _odomOriginYaw; bool _odomOriginPending = true;

        // Messages from ROS (main thread; ROS-TCP-Connector calls back on the main thread).
        readonly Queue<NavSatFixMsg> _fixQ = new Queue<NavSatFixMsg>();
        OdometryMsg _locMsg; bool _locDirty;
        PathMsg _planMsg; bool _planDirty;
        PoseStampedMsg _goalMsg; bool _goalDirty;
        bool _subscribed;

        public bool IsOn(Layer l) => _on[(int)l];

        public void Set(Layer l, bool on)
        {
            _on[(int)l] = on;
            if (_roots.TryGetValue(l, out var r)) r.SetActive(on);
            if (on) Subscribe();
        }

        /// <summary>Forget the trails (path, odometry, GNSS, localization).</summary>
        public void ClearTrails()
        {
            _truth.Clear(); _odom.Clear(); _loc.Clear(); _gnss.Clear();
            foreach (var d in _gnssDots) d.SetActive(false);
            _gnssNext = 0;
            Apply(_truthLr, _truth); Apply(_odomLr, _odom); Apply(_locLr, _loc);
        }

        void Awake()
        {
            _debugLayer = Scenario.PropFactory.DebugLayer >= 0 ? Scenario.PropFactory.DebugLayer : 0;
            var sh = Shader.Find("Sprites/Default") ?? Shader.Find("Universal Render Pipeline/Unlit");
            _mat = new Material(sh) { name = "OverlayLines", renderQueue = 3100 };
            foreach (var l in All)
            {
                var go = new GameObject("Overlay " + l) { layer = _debugLayer };
                go.transform.SetParent(transform, false);
                go.SetActive(false);
                _roots[l] = go;
            }
            _truthLr = Line(Layer.Truth, "path", 0.035f);
            _odomLr = Line(Layer.WheelOdom, "path", 0.035f);
            _locLr = Line(Layer.Localization, "path", 0.035f);
            _planLr = Line(Layer.NavPlan, "plan", 0.06f);
            _goalLr = Line(Layer.NavPlan, "goal", 0.05f);
            _dotMesh = BuildDotMesh();
        }

        void Start()
        {
            _rover = FindAnyObjectByType<RoverModel>();
            _state = FindAnyObjectByType<RoverStatePublisher>();
            _cam = FindAnyObjectByType<ViewerCamera>();
            if (_state != null) _state.OdometryReset += () => { _odomOriginPending = true; _odom.Clear(); _truth.Clear(); };
            int scatter = LayerMask.NameToLayer("Scatter");
            _groundMask = ~((1 << _debugLayer) | (scatter >= 0 ? 1 << scatter : 0) | (_rover != null ? 1 << _rover.gameObject.layer : 0) | (1 << RoverModel.ArmLayer));
            BuildFrustums();
            BuildAxes();
        }

        void Subscribe()
        {
            if (_subscribed) return;
            _subscribed = true;
            var tp = SimConfig.Current.Topics;
            var ros = ROSConnection.GetOrCreateInstance();
            ros.Subscribe<NavSatFixMsg>(tp.GpsFix, m => { if (_on[(int)Layer.Gnss]) _fixQ.Enqueue(m); });
            ros.Subscribe<OdometryMsg>(tp.LocalizationOdom, m => { _locMsg = m; _locDirty = true; });
            ros.Subscribe<PathMsg>(tp.NavPlan, m => { _planMsg = m; _planDirty = true; });
            ros.Subscribe<PoseStampedMsg>(tp.NavGoal, m => { _goalMsg = m; _goalDirty = true; });
        }

        void LateUpdate()
        {
            if (_rover == null) return;
            var tf = _rover.transform;
            if (_odomOriginPending)
            {
                _odomOriginPending = false;
                Vector3 e = Frames.UnityToEnu(tf.position);
                Vector3 f = Frames.UnityToEnu(tf.forward);
                _odomOriginEnu = new Vector2(e.x, e.y);
                _odomOriginYaw = Mathf.Atan2(f.y, f.x);
            }

            // Trails are recorded even while hidden, so turning one on shows the run so far.
            if (AddIfMoved(_truth, Ground(tf.position))) Apply(_truthLr, _truth);
            if (_state != null)
            {
                var o = _state.OdomPose;
                if (AddIfMoved(_odom, Ground(OdomToWorld(o.x, o.y)))) Apply(_odomLr, _odom);
            }
            while (_fixQ.Count > 0) AddFix(_fixQ.Dequeue());
            if (_locDirty) { _locDirty = false; AddLocalization(_locMsg); }
            if (_planDirty) { _planDirty = false; DrawPlan(_planMsg); }
            if (_goalDirty) { _goalDirty = false; DrawGoal(_goalMsg); }
            if (_on[(int)Layer.Frustums]) UpdateFrustums();
            if (_on[(int)Layer.Frames]) UpdateAxes();
        }

        // ---- frames ---------------------------------------------------------------------------------------------
        Vector3 OdomToWorld(float x, float y)
        {
            float c = Mathf.Cos(_odomOriginYaw), s = Mathf.Sin(_odomOriginYaw);
            var e = new Vector2(_odomOriginEnu.x + c * x - s * y, _odomOriginEnu.y + s * x + c * y);
            return Frames.EnuToUnity(new Vector3(e.x, e.y, _rover.transform.position.y));
        }

        /// <summary>A pose from a ROS message (map or odom frame) in Unity world.</summary>
        Vector3 RosToWorld(string frame, double x, double y, double z)
        {
            if (frame == "odom" || frame.EndsWith("/odom")) return OdomToWorld((float)x, (float)y);
            return Frames.EnuToUnity(new Vector3((float)x, (float)y, (float)z));
        }

        Vector3 Ground(Vector3 p)
        {
            if (Physics.Raycast(new Vector3(p.x, p.y + 50f, p.z), Vector3.down, out var hit, 200f, _groundMask, QueryTriggerInteraction.Ignore))
                return hit.point + Vector3.up * 0.06f;
            return p;
        }

        bool AddIfMoved(List<Vector3> pts, Vector3 p)
        {
            if (pts.Count > 0 && (pts[pts.Count - 1] - p).sqrMagnitude < TrailStepM * TrailStepM) return false;
            pts.Add(p);
            if (pts.Count > MaxTrailPoints) pts.RemoveRange(0, pts.Count - MaxTrailPoints);
            return true;
        }

        // ---- ROS layers -----------------------------------------------------------------------------------------
        void AddFix(NavSatFixMsg m)
        {
            if (m.status.status < NavSatStatusMsg.STATUS_FIX || !GeoReference.HasDatum) return;
            if (double.IsNaN(m.latitude) || double.IsNaN(m.longitude)) return;
            GeoReference.Plane.GeodeticToEnu(m.latitude, m.longitude, m.altitude, out double e, out double n, out double u);
            var p = Ground(Frames.EnuToUnity(new Vector3((float)e, (float)n, (float)u)));
            if (_gnssDots.Count < MaxGnssPoints)
            {
                var d = new GameObject("fix") { layer = _debugLayer };
                d.transform.SetParent(_roots[Layer.Gnss].transform, false);
                d.AddComponent<MeshFilter>().sharedMesh = _dotMesh;
                var mr = d.AddComponent<MeshRenderer>();
                mr.sharedMaterial = _mat; mr.shadowCastingMode = ShadowCastingMode.Off; mr.receiveShadows = false;
                _gnssDots.Add(d);
            }
            var dot = _gnssDots[_gnssNext % _gnssDots.Count];
            _gnssNext++;
            dot.transform.position = p;
            dot.transform.localScale = Vector3.one * 0.12f;
            dot.SetActive(true);
        }

        void AddLocalization(OdometryMsg m)
        {
            var q = m.pose.pose.position;
            if (AddIfMoved(_loc, Ground(RosToWorld(m.header.frame_id, q.x, q.y, q.z)))) Apply(_locLr, _loc);
        }

        void DrawPlan(PathMsg m)
        {
            var pts = new List<Vector3>(m.poses.Length);
            foreach (var ps in m.poses)
            {
                var p = ps.pose.position;
                string frame = string.IsNullOrEmpty(ps.header.frame_id) ? m.header.frame_id : ps.header.frame_id;
                pts.Add(Ground(RosToWorld(frame, p.x, p.y, p.z)) + Vector3.up * 0.04f);
            }
            Apply(_planLr, pts);
        }

        void DrawGoal(PoseStampedMsg m)
        {
            var p = m.pose.position;
            var c = Ground(RosToWorld(m.header.frame_id, p.x, p.y, p.z));
            var o = m.pose.orientation;
            float yaw = Mathf.Atan2(2f * (float)(o.w * o.z + o.x * o.y), 1f - 2f * (float)(o.y * o.y + o.z * o.z));
            Vector3 dir = Frames.EnuToUnity(new Vector3(Mathf.Cos(yaw), Mathf.Sin(yaw), 0));
            var pts = new List<Vector3>();
            for (int i = 0; i <= 24; i++)
            {
                float a = i * Mathf.PI * 2f / 24f;
                pts.Add(c + new Vector3(Mathf.Cos(a), 0, Mathf.Sin(a)) * 0.5f);
            }
            pts.Add(c); pts.Add(c + Vector3.up * 1.5f); pts.Add(c); pts.Add(c + dir * 0.9f);
            Apply(_goalLr, pts);
        }

        // ---- sim layers -----------------------------------------------------------------------------------------
        void BuildFrustums()
        {
            if (_cam == null) return;
            foreach (var c in _cam.SensorCams) _frustumLr.Add(Line(Layer.Frustums, "frustum " + c.name, 0.015f));
        }

        void UpdateFrustums()
        {
            var cams = _cam != null ? _cam.SensorCams : null;
            if (cams == null) return;
            var corners = new Vector3[4];
            for (int i = 0; i < _frustumLr.Count && i < cams.Count; i++)
            {
                var c = cams[i];
                if (c == null) continue;
                float d = Mathf.Min(FrustumDepthM, c.farClipPlane);
                c.CalculateFrustumCorners(new Rect(0, 0, 1, 1), d, Camera.MonoOrStereoscopicEye.Mono, corners);
                var t = c.transform;
                Vector3 a = t.position;
                Vector3 w(int k) => t.TransformPoint(corners[k]);
                var pts = new List<Vector3> { a, w(0), w(1), a, w(1), w(2), a, w(2), w(3), a, w(3), w(0) };
                Apply(_frustumLr[i], pts);
            }
        }

        void BuildAxes()
        {
            if (_rover == null) return;
            var all = _rover.GetComponentsInChildren<Transform>(true);
            foreach (var name in FrameLinks)
            {
                Transform t = null;
                foreach (var x in all) if (x.name == name) { t = x; break; }
                if (t == null) continue;
                var x1 = Line(Layer.Frames, name + " x", 0.02f, new Color(1f, 0.2f, 0.2f));
                var y1 = Line(Layer.Frames, name + " y", 0.02f, new Color(0.2f, 1f, 0.2f));
                var z1 = Line(Layer.Frames, name + " z", 0.02f, new Color(0.3f, 0.5f, 1f));
                _axes.Add((t, x1, y1, z1));
            }
        }

        void UpdateAxes()
        {
            foreach (var (t, x, y, z) in _axes)
            {
                if (t == null) continue;
                Vector3 o = t.position;
                bool optical = t.name.EndsWith("optical_frame");
                // FLU links: x = Unity forward, y = Unity left, z = Unity up. Optical frames (REP-103): z forward,
                // x right, y down.
                Vector3 ax = optical ? t.right : t.forward, ay = optical ? -t.up : -t.right, az = optical ? t.forward : t.up;
                x.positionCount = 2; x.SetPosition(0, o); x.SetPosition(1, o + ax * AxisLengthM);
                y.positionCount = 2; y.SetPosition(0, o); y.SetPosition(1, o + ay * AxisLengthM);
                z.positionCount = 2; z.SetPosition(0, o); z.SetPosition(1, o + az * AxisLengthM);
            }
        }

        // ---- helpers --------------------------------------------------------------------------------------------
        LineRenderer Line(Layer l, string name, float width, Color? colour = null)
        {
            var go = new GameObject(name) { layer = _debugLayer };
            go.transform.SetParent(_roots[l].transform, false);
            var lr = go.AddComponent<LineRenderer>();
            lr.sharedMaterial = _mat;
            lr.useWorldSpace = true;
            lr.widthMultiplier = width;
            lr.numCapVertices = 2;
            lr.shadowCastingMode = ShadowCastingMode.Off;
            lr.receiveShadows = false;
            lr.positionCount = 0;
            lr.startColor = lr.endColor = colour ?? Colour(l);
            return lr;
        }

        static void Apply(LineRenderer lr, List<Vector3> pts)
        {
            if (lr == null) return;
            lr.positionCount = pts.Count;
            for (int i = 0; i < pts.Count; i++) lr.SetPosition(i, pts[i]);
        }

        Mesh BuildDotMesh()
        {
            // Small octahedron with the GNSS colour baked into the vertices (the line material uses vertex colour).
            var v = new[] { Vector3.up, Vector3.down, Vector3.left, Vector3.right, Vector3.forward, Vector3.back };
            int[] tri = { 0, 4, 3, 0, 3, 5, 0, 5, 2, 0, 2, 4, 1, 3, 4, 1, 5, 3, 1, 2, 5, 1, 4, 2 };
            var m = new Mesh { name = "OverlayDot", vertices = v, triangles = tri };
            var c = new Color[v.Length];
            for (int i = 0; i < c.Length; i++) c[i] = Colour(Layer.Gnss);
            m.colors = c;
            m.RecalculateNormals();
            return m;
        }
    }
}
