using System;
using System.Collections.Generic;
using RosMessageTypes.Geometry;
using RosMessageTypes.Nav;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using RosMessageTypes.Tf2;
using Rover.Core;
using Rover.Vehicle;
using UnityEngine;

namespace Rover.Drive
{
    /// <summary>
    /// Publishes what the rover's own encoders and joints would report, plus test-only ground truth:
    ///   /odom/wheels (encoder odometry, drifts with slip), TF odom->base_link, /joint_states,
    ///   /sim/ground_truth/odom (map->base_link true pose, ENU).
    /// </summary>
    [RequireComponent(typeof(RoverModel))]
    public class RoverStatePublisher : MonoBehaviour
    {
        public float OdomRateHz = 50f;
        public float JointRateHz = 50f;
        public float GroundTruthRateHz = 50f;
        public bool PublishOdomTf = true;
        /// <summary>UI switches: wheel odometry (+ its TF) and /joint_states.</summary>
        public bool OdomEnabled = true, JointStatesEnabled = true;
        public int EncoderTicksPerRev = 4096;
        public string OdomFrame = "odom", BaseFrame = "base_link", MapFrame = "map";

        RoverModel _rover;
        RosPub<OdometryMsg> _odomPub, _gtPub;
        RosPub<JointStateMsg> _jsPub;
        RosPub<TFMessageMsg> _tfPub;
        RateTimer _odomTimer, _jsTimer, _gtTimer;

        // Encoder state
        readonly double[] _lastTicksAngle = new double[4];
        readonly double[] _encVel = new double[4];
        readonly double[] _steer = new double[4];
        readonly double[] _wx = new double[4], _wy = new double[4];
        double _lastOdomTime = -1;

        // Integrated wheel odometry (odom frame, 2D)
        double _ox, _oy, _oyaw;
        Vector3 _lastBodyTwist;

        OdometryMsg _odomMsg, _gtMsg;
        JointStateMsg _jsMsg;
        TFMessageMsg _tfMsg;
        readonly List<string> _jointNames = new List<string>();
        readonly List<Func<double>> _jointPos = new List<Func<double>>();
        readonly List<Func<double>> _jointVel = new List<Func<double>>();
        readonly List<Func<double>> _jointEff = new List<Func<double>>();

        public Vector3 OdomPose => new Vector3((float)_ox, (float)_oy, (float)_oyaw);
        public Vector3 OdomTwist => _lastBodyTwist;

        void Awake() { _rover = GetComponent<RoverModel>(); _drive = GetComponent<RoverDriveController>(); }
        RoverDriveController _drive;

        void Start()
        {
            var cfg = SimConfig.Current;
            PublishOdomTf = cfg.Tf.PublishOdom;
            EncoderTicksPerRev = Mathf.Max(1, cfg.Rover.EncoderTicksPerRev);
            var tp = cfg.Topics;
            _odomPub = new RosPub<OdometryMsg>(tp.WheelOdom);
            _gtPub = new RosPub<OdometryMsg>(tp.GroundTruthOdom);
            _jsPub = new RosPub<JointStateMsg>(tp.JointStates);
            _tfPub = new RosPub<TFMessageMsg>(tp.Tf, 100);
            _odomTimer = new RateTimer(OdomRateHz, 0.1);
            _jsTimer = new RateTimer(JointRateHz, 0.3);
            _gtTimer = new RateTimer(GroundTruthRateHz, 0.6);
            for (int i = 0; i < 4; i++) { _wx[i] = _rover.WheelPosFlu[i].x; _wy[i] = _rover.WheelPosFlu[i].y; }
            BuildJointList();
            AllocMessages();
            ResetOdometry();
        }

        void BuildJointList()
        {
            for (int i = 0; i < 4; i++)
            {
                int k = i;
                string w = RoverModel.WheelNames[i];
                Add($"{w}_steer_joint", () => _rover.SteerAngle(k), () => _rover.SteerVelocity(k), () => 0);
                Add($"{w}_wheel_joint", () => _rover.WheelPosition(k), () => _rover.WheelVelocity(k), () => _rover.WheelEffort(k));
            }
            Add("left_rocker_joint", () => _rover.RockerAngle(true), () => _rover.RockerVelocity(true), () => 0);
            Add("right_rocker_joint", () => _rover.RockerAngle(false), () => _rover.RockerVelocity(false), () => 0);
            Add("diff_joint", () => _rover.DiffAngle, () => 0, () => 0);
            Add("left_diff_rod_joint", () => -_rover.DiffAngle, () => 0, () => 0);
            Add("right_diff_rod_joint", () => -_rover.DiffAngle, () => 0, () => 0);
            foreach (var j in _rover.ArmJoints)
            {
                var b = j.Body;
                if (b == null) continue;
                Add(j.Name, () => b.jointPosition.dofCount > 0 ? b.jointPosition[0] : 0,
                    () => b.jointVelocity.dofCount > 0 ? b.jointVelocity[0] : 0,
                    () => b.driveForce.dofCount > 0 ? b.driveForce[0] : 0);
            }
        }

        void Add(string n, Func<double> p, Func<double> v, Func<double> e)
        {
            _jointNames.Add(n); _jointPos.Add(p); _jointVel.Add(v); _jointEff.Add(e);
        }

        void AllocMessages()
        {
            _odomMsg = NewOdom(OdomFrame, BaseFrame);
            _gtMsg = NewOdom(MapFrame, BaseFrame);
            int n = _jointNames.Count;
            _jsMsg = new JointStateMsg
            {
                header = new HeaderMsg { frame_id = "" },
                name = _jointNames.ToArray(),
                position = new double[n], velocity = new double[n], effort = new double[n],
            };
            _tfMsg = new TFMessageMsg(new[]
            {
                new TransformStampedMsg
                {
                    header = new HeaderMsg { frame_id = OdomFrame },
                    child_frame_id = BaseFrame,
                    transform = new TransformMsg(new Vector3Msg(), new QuaternionMsg(0, 0, 0, 1)),
                }
            });
        }

        static OdometryMsg NewOdom(string frame, string child)
        {
            var o = new OdometryMsg
            {
                header = new HeaderMsg { frame_id = frame },
                child_frame_id = child,
                pose = new PoseWithCovarianceMsg(new PoseMsg(new PointMsg(), new QuaternionMsg(0, 0, 0, 1)), new double[36]),
                twist = new TwistWithCovarianceMsg(new TwistMsg(new Vector3Msg(), new Vector3Msg()), new double[36]),
            };
            return o;
        }

        /// <summary>Raised when wheel odometry restarts from zero (scenario reset, teleport).</summary>
        public event System.Action OdometryReset;

        public void ResetOdometry()
        {
            OdometryReset?.Invoke();
            _ox = _oy = _oyaw = 0;
            _lastBodyTwist = Vector3.zero;
            for (int i = 0; i < 4; i++) _lastTicksAngle[i] = Quantize(_rover.WheelPosition(i));
            _lastOdomTime = -1;
        }

        double Quantize(double angle)
        {
            double tick = 2 * Math.PI / EncoderTicksPerRev;
            return Math.Round(angle / tick) * tick;
        }

        void FixedUpdate()
        {
            double now = SimTime.Seconds;
            UpdateEncodersAndIntegrate(now);
            if (_odomTimer.Tick(now) && OdomEnabled) PublishOdom();
            if (_jsTimer.Tick(now) && JointStatesEnabled) PublishJointStates();
            if (_gtTimer.Tick(now)) PublishGroundTruth();
        }

        void UpdateEncodersAndIntegrate(double now)
        {
            if (_lastOdomTime < 0) { _lastOdomTime = now; return; }
            double dt = now - _lastOdomTime;
            if (dt <= 0) return;
            _lastOdomTime = now;
            for (int i = 0; i < 4; i++)
            {
                double a = Quantize(_rover.WheelPosition(i));
                _encVel[i] = (a - _lastTicksAngle[i]) / dt;
                _lastTicksAngle[i] = a;
                _steer[i] = _rover.SteerAngle(i);
            }
            bool skid = _drive != null && _drive.Mode == DriveKinematics.Mode.Skid;
            DriveKinematics.Forward(_encVel, _steer, _wx, _wy, _rover.WheelRadius, out double vx, out double vy, out double wz, skid);
            _lastBodyTwist = new Vector3((float)vx, (float)vy, (float)wz);
            // Midpoint integration in the odom plane.
            double yawMid = _oyaw + 0.5 * wz * dt;
            _ox += (vx * Math.Cos(yawMid) - vy * Math.Sin(yawMid)) * dt;
            _oy += (vx * Math.Sin(yawMid) + vy * Math.Cos(yawMid)) * dt;
            _oyaw = Frames.WrapPi(_oyaw + wz * dt);
        }

        void PublishOdom()
        {
            SimTime.Stamp(_odomMsg.header.stamp);
            var p = _odomMsg.pose.pose;
            p.position.x = _ox; p.position.y = _oy; p.position.z = 0;
            p.orientation.x = 0; p.orientation.y = 0;
            p.orientation.z = Math.Sin(_oyaw / 2); p.orientation.w = Math.Cos(_oyaw / 2);
            var c = _odomMsg.pose.covariance;
            c[0] = c[7] = 0.01; c[14] = c[21] = c[28] = 1e6; c[35] = 0.05;
            var t = _odomMsg.twist.twist;
            t.linear.x = _lastBodyTwist.x; t.linear.y = _lastBodyTwist.y; t.angular.z = _lastBodyTwist.z;
            var tc = _odomMsg.twist.covariance;
            tc[0] = 0.0025; tc[7] = 0.0025; tc[14] = tc[21] = tc[28] = 1e6; tc[35] = 0.01;
            _odomPub.Publish(_odomMsg);

            if (PublishOdomTf)
            {
                var ts = _tfMsg.transforms[0];
                ts.header.stamp = _odomMsg.header.stamp;
                ts.transform.translation.x = _ox; ts.transform.translation.y = _oy; ts.transform.translation.z = 0;
                ts.transform.rotation.x = 0; ts.transform.rotation.y = 0;
                ts.transform.rotation.z = p.orientation.z; ts.transform.rotation.w = p.orientation.w;
                _tfPub.Publish(_tfMsg);
            }
        }

        void PublishJointStates()
        {
            SimTime.Stamp(_jsMsg.header.stamp);
            for (int i = 0; i < _jointNames.Count; i++)
            {
                _jsMsg.position[i] = _jointPos[i]();
                _jsMsg.velocity[i] = _jointVel[i]();
                _jsMsg.effort[i] = _jointEff[i]();
            }
            _jsPub.Publish(_jsMsg);
        }

        void PublishGroundTruth()
        {
            SimTime.Stamp(_gtMsg.header.stamp);
            var tf = _rover.BaseLink;
            Vector3 enu = Frames.UnityToEnu(tf.position);
            var p = _gtMsg.pose.pose;
            p.position.x = enu.x; p.position.y = enu.y; p.position.z = enu.z;
            Frames.UnityBodyRotationToEnu(tf.rotation, out double qx, out double qy, out double qz, out double qw);
            p.orientation.x = qx; p.orientation.y = qy; p.orientation.z = qz; p.orientation.w = qw;
            // Twist in the child (body) frame, per nav_msgs/Odometry convention.
            Vector3 v = Frames.WorldToBodyFlu(tf, _rover.Root.linearVelocity);
            Vector3 w = Frames.UnityToFlu(tf.InverseTransformDirection(_rover.Root.angularVelocity));
            // Unity angular velocity is left-handed; convert to right-handed.
            w = -w;
            var t = _gtMsg.twist.twist;
            t.linear.x = v.x; t.linear.y = v.y; t.linear.z = v.z;
            t.angular.x = w.x; t.angular.y = w.y; t.angular.z = w.z;
            _gtPub.Publish(_gtMsg);
        }
    }
}
