using RosMessageTypes.Std;
using Rover.Core;
using Rover.Vehicle;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

namespace Rover.Drive
{
    /// <summary>
    /// /arm/joint_cmd (std_msgs/Float64MultiArray): [waist, shoulder, elbow, wrist_pitch, wrist_roll (rad), gripper 0=open..1=closed].
    /// Position targets on the arm ArticulationBody drives, rate limited and clamped to the joint limits. The gripper
    /// is a parallel gripper: two jaws slide toward each other (prismatic joints, metres per jaw; 0 = closed).
    /// Arm joint states go out on /joint_states.
    /// </summary>
    [RequireComponent(typeof(RoverModel))]
    public class ArmController : MonoBehaviour
    {
        public string Topic = "/arm/joint_cmd";
        public float MaxJointRateRadS = 1.0f;
        /// <summary>Gripper joint speed (m/s per jaw).</summary>
        public float GripperRateMS = 0.05f;
        /// <summary>Jaw travel from closed to fully open (m per jaw), from the joint limit.</summary>
        public float GripperOpenM { get; private set; } = 0.045f;

        static readonly string[] Order = { "arm_waist_joint", "arm_shoulder_joint", "arm_elbow_joint", "arm_wrist_pitch_joint", "arm_wrist_roll_joint", "arm_gripper_joint" };
        /// <summary>Compact driving/stowed pose (rad; gripper 0..1) with clean elbow clearance and zero D455 FOV occlusion.</summary>
        public static readonly double[] StowPose = { 0.0, -0.32, 1.00, 0.45, 0.0, 0.25 };
        RoverModel _rover;
        ArticulationBody[] _joints;
        ArticulationBody _mirror;
        readonly double[] _target = new double[6], _out = new double[6];

        void Awake()
        {
            _rover = GetComponent<RoverModel>();
            _joints = new ArticulationBody[Order.Length];
            foreach (var j in _rover.ArmJoints)
            {
                int k = System.Array.IndexOf(Order, j.Name);
                if (k >= 0) _joints[k] = j.Body;
                if (j.Name == "arm_gripper_mirror_joint") _mirror = j.Body;
            }
            IgnoreMountContacts();
            var g = _joints[5];
            if (g != null && g.jointType == ArticulationJointType.PrismaticJoint && g.xDrive.upperLimit > 0) GripperOpenM = g.xDrive.upperLimit;
            ApplyStowImmediate();
        }

        /// <summary>
        /// The waist and shoulder links sit in the mount on the chassis: their collision meshes touch the chassis box
        /// by design, which would jam the shoulder. They skip contacts with the rover body; the forearm, wrist and jaws
        /// still collide with it (and with each other), so the arm cannot fold through the rover.
        /// </summary>
        void IgnoreMountContacts()
        {
            var body = new System.Collections.Generic.List<Collider>();
            foreach (var c in _rover.GetComponentsInChildren<Collider>(true))
                if (c.gameObject.layer != RoverModel.ArmLayer) body.Add(c);
            for (int i = 0; i < 2; i++)
            {
                if (_joints[i] == null) continue;
                foreach (var a in _joints[i].GetComponentsInChildren<Collider>(true))
                {
                    if (a.attachedArticulationBody != _joints[i]) continue;
                    foreach (var b in body) Physics.IgnoreCollision(a, b, true);
                }
            }
        }

        bool Prismatic(int i) => _joints != null && _joints[i] != null && _joints[i].jointType == ArticulationJointType.PrismaticJoint;
        /// <summary>Gripper 0 = open .. 1 = closed to the jaw joint value (m).</summary>
        double GripToJoint(double g) => (1.0 - Mathf.Clamp01((float)g)) * GripperOpenM;
        double JointToGrip(double q) => GripperOpenM > 0 ? 1.0 - q / GripperOpenM : 0;
        /// <summary>Drive target units: metres for the jaws, degrees for revolute joints.</summary>
        float DriveUnits(int i, double v) => Prismatic(i) ? (float)v : (float)(v * Mathf.Rad2Deg);

        double ClampToLimits(int i, double v)
        {
            if (i == 5 || _joints == null || _joints[i] == null) return v;
            var lim = Limits(i);
            return System.Math.Max(lim.x, System.Math.Min(lim.y, v));
        }

        void Start()
        {
            Topic = global::Rover.Core.SimConfig.Current.Topics.ArmCmd;
            ROSConnection.GetOrCreateInstance().Subscribe<Float64MultiArrayMsg>(Topic, m => { if (!global::Rover.Core.SimFaults.CommandDropout) OnCmd(m); });
        }

        void OnCmd(Float64MultiArrayMsg m)
        {
            if (m.data == null) return;
            for (int i = 0; i < Mathf.Min(6, m.data.Length); i++)
            {
                double v = m.data[i];
                if (double.IsNaN(v) || double.IsInfinity(v)) return;
                _target[i] = i == 5 ? GripToJoint(v) : ClampToLimits(i, v);
            }
        }

        /// <summary>Set targets directly (tests). Gripper in 0..1.</summary>
        public void SetTargets(double waist, double shoulder, double elbow, double wristPitch, double wristRoll, double gripper)
        {
            OnCmd(new Float64MultiArrayMsg { data = new[] { waist, shoulder, elbow, wristPitch, wristRoll, gripper } });
        }

        public void ResetState() => ApplyStowImmediate();

        public static string JointName(int i) => Order[i];
        /// <summary>Commanded target (rad; gripper 0..1).</summary>
        public double Target(int i) => i == 5 ? JointToGrip(_target[5]) : _target[i];
        /// <summary>Measured joint position (rad; gripper 0..1).</summary>
        public double Position(int i)
        {
            if (_joints == null || _joints[i] == null || _joints[i].jointPosition.dofCount == 0) return 0;
            double p = _joints[i].jointPosition[0];
            return i == 5 ? JointToGrip(p) : p;
        }
        /// <summary>Joint limits (rad; gripper 0..1). Falls back to +-pi when the joint is free.</summary>
        public Vector2 Limits(int i)
        {
            if (i == 5) return new Vector2(0, 1);
            if (_joints == null || _joints[i] == null) return new Vector2(-Mathf.PI, Mathf.PI);
            var d = _joints[i].xDrive;
            if (_joints[i].twistLock == ArticulationDofLock.FreeMotion || d.upperLimit <= d.lowerLimit) return new Vector2(-Mathf.PI, Mathf.PI);
            return new Vector2(d.lowerLimit * Mathf.Deg2Rad, d.upperLimit * Mathf.Deg2Rad);
        }
        /// <summary>Set one target (rad; gripper 0..1).</summary>
        public void SetTarget(int i, double v)
        {
            if (double.IsNaN(v) || double.IsInfinity(v)) return;
            _target[i] = i == 5 ? GripToJoint(v) : ClampToLimits(i, v);
        }

        void ApplyStowImmediate()
        {
            for (int i = 0; i < 6; i++)
            {
                double v = StowPose != null && i < StowPose.Length ? StowPose[i] : 0;
                double q = i == 5 ? GripToJoint(v) : v;
                _target[i] = _out[i] = q;
                if (_joints != null && _joints[i] != null)
                {
                    var d = _joints[i].xDrive;
                    d.target = DriveUnits(i, q);
                    _joints[i].xDrive = d;
                }
            }
            if (_mirror != null)
            {
                var d = _mirror.xDrive; d.target = DriveUnits(5, _out[5]); _mirror.xDrive = d;
            }
        }

        void FixedUpdate()
        {
            for (int i = 0; i < 6; i++)
            {
                double step = (i == 5 && Prismatic(5) ? GripperRateMS : MaxJointRateRadS) * Time.fixedDeltaTime;
                _out[i] += System.Math.Max(-step, System.Math.Min(step, _target[i] - _out[i]));
                if (_joints[i] == null) continue;
                var d = _joints[i].xDrive;
                d.target = DriveUnits(i, _out[i]);
                _joints[i].xDrive = d;
            }
            if (_mirror != null)
            {
                var d = _mirror.xDrive; d.target = DriveUnits(5, _out[5]); _mirror.xDrive = d;
            }
        }
    }
}
