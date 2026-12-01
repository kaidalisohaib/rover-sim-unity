using System;
using System.Collections.Generic;
using UnityEngine;

namespace Rover.Vehicle
{
    /// <summary>
    /// Runtime handle on the articulated rover built from the URDF by the editor builder.
    /// Owns the joint references and the physical joint models (wheel motors, steering servos,
    /// rocker differential). Drive logic lives in RoverDriveController.
    /// Wheel order everywhere: FL, FR, BL, BR.
    /// </summary>
    [DefaultExecutionOrder(-50)]
    public class RoverModel : MonoBehaviour
    {
        [Serializable]
        public class JointRef
        {
            public string Name;
            public ArticulationBody Body;
            /// <summary>Visual-only joints (no ArticulationBody) are driven kinematically.</summary>
            public Transform Visual;
            public Vector3 VisualAxisLocal;
            public Quaternion VisualRestRotation;
        }

        [Header("Built from URDF")]
        public ArticulationBody Root;
        public Transform BaseLink;
        public ArticulationBody[] Wheels = new ArticulationBody[4];
        public ArticulationBody[] Steers = new ArticulationBody[4];
        public ArticulationBody LeftRocker, RightRocker;
        public List<JointRef> ArmJoints = new List<JointRef>();
        public Transform DiffVisual;
        public float WheelRadius = 0.1465f;
        public float WheelWidth = 0.14f;
        /// <summary>Wheel contact positions in base_link FLU (x fwd, y left).</summary>
        public Vector2[] WheelPosFlu = new Vector2[4];
        public float BaseMass;

        [Header("Rocker differential")]
        public float DiffStiffness = 2500f;  // N m / rad
        public float DiffDamping = 100f;     // N m s / rad
        public float DiffForceLimit = 2000f; // N m

        [Header("Motors")]
        public float WheelDamping = 1e4f;    // velocity drive gain (Unity units)
        /// <summary>Position hold at zero commanded speed, like the ESC's speed loop holding 0 RPM through a geared
        /// motor. Damping alone lets a parked wheel creep under the tread preload. Engages once the wheel has slowed
        /// below WheelHoldSpeed so a stop from speed is still a damped stop, not a spring snap-back.</summary>
        public float WheelHoldStiffness = 2e5f;
        public float WheelHoldSpeed = 0.05f; // rad/s
        public float SteerStiffness = 2e3f;
        public float SteerDamping = 1e2f;

        public static readonly string[] WheelNames = { "fl", "fr", "bl", "br" };

        readonly double[] _wheelTarget = new double[4];
        readonly double[] _steerTarget = new double[4];
        readonly float[] _holdDeg = new float[4];
        readonly bool[] _holding = new bool[4];
        float _maxTorque = 20f, _steerTorque = 30f;

        public event Action PhysicsStep;

        /// <summary>Use the isotropic Coulomb tire model (WheelGroundContact). False = plain PhysX patch friction.</summary>
        public bool CoulombTires = true;
        public WheelGroundContact[] Tires { get; private set; } = new WheelGroundContact[4];

        void Awake()
        {
            if (Root == null) Root = GetComponent<ArticulationBody>();
            ApplyMotorLimits(20f, 30f);
            if (CoulombTires) SetupTires();
        }

        void SetupTires()
        {
            var frictionless = new PhysicsMaterial("WheelFrictionless")
            {
                dynamicFriction = 0f, staticFriction = 0f, bounciness = 0f,
                frictionCombine = PhysicsMaterialCombine.Minimum, bounceCombine = PhysicsMaterialCombine.Minimum,
            };
            for (int i = 0; i < 4; i++)
            {
                if (Wheels[i] == null) continue;
                foreach (var c in Wheels[i].GetComponentsInChildren<Collider>())
                    if (c.attachedArticulationBody == Wheels[i]) c.sharedMaterial = frictionless;
                Tires[i] = Wheels[i].gameObject.GetComponent<WheelGroundContact>() ?? Wheels[i].gameObject.AddComponent<WheelGroundContact>();
            }
            UpdateTireMass();
        }

        /// <summary>Physics layer of the arm links (collides with the chassis, unlike the rest of the rover).</summary>
        public const int ArmLayer = 11;

        public enum MotorFault { None, Stuck, Free, Weak }
        /// <summary>Injected drive motor faults (FL, FR, BL, BR): Stuck = seized (wheel locked), Free = no torque
        /// (broken coupling, wheel coasts), Weak = 30% torque (overheated or under-volted motor).</summary>
        public readonly MotorFault[] WheelFault = new MotorFault[4];
        public float TireGrip { get; private set; } = 1f;

        public void SetTireGrip(float grip)
        {
            TireGrip = grip;
            foreach (var t in Tires) if (t != null) t.Grip = grip;
        }

        public void ApplyMotorLimits(float maxWheelTorqueNm, float steerTorqueNm)
        {
            _maxTorque = maxWheelTorqueNm;
            _steerTorque = steerTorqueNm;
            for (int i = 0; i < 4; i++)
            {
                if (Wheels[i] != null)
                {
                    var d = Wheels[i].xDrive;
                    d.driveType = ArticulationDriveType.Force;
                    d.stiffness = 0f;
                    d.damping = WheelDamping;
                    d.forceLimit = maxWheelTorqueNm;
                    Wheels[i].xDrive = d;
                }
                if (Steers[i] != null)
                {
                    var s = Steers[i].xDrive;
                    s.driveType = ArticulationDriveType.Force;
                    s.stiffness = SteerStiffness;
                    s.damping = SteerDamping;
                    s.forceLimit = steerTorqueNm;
                    Steers[i].xDrive = s;
                }
            }
        }

        public void SetExtraMass(float kg)
        {
            if (Root != null && BaseMass > 0) Root.mass = BaseMass + Mathf.Max(0, kg);
            UpdateTireMass();
        }

        /// <summary>
        /// Mass each tire's tread spring acts on. The four contacts work in parallel on the rover's free ground-plane
        /// motions: sliding (M / 4 per wheel) and yawing (I_yaw / sum r^2 per wheel, about 2.5 kg here, well under a
        /// quarter of the mass because the wheels sit far from the centre). Tuning on the smaller of the two keeps the
        /// explicit spring stable in yaw; tuned on M / 4 it overshot and the parked rover twisted back and forth.
        /// </summary>
        public void UpdateTireMass()
        {
            if (Root == null) return;
            var bodies = Root.GetComponentsInChildren<ArticulationBody>();
            float m = 0f; Vector3 com = Vector3.zero;
            foreach (var b in bodies) { m += b.mass; com += b.mass * b.worldCenterOfMass; }
            if (m <= 0f) return;
            com /= m;
            Vector3 up = Root.transform.up;
            float iYaw = 0f;
            foreach (var b in bodies)
            {
                Vector3 a = Quaternion.Inverse(b.transform.rotation * b.inertiaTensorRotation) * up;
                Vector3 i = b.inertiaTensor;
                Vector3 d = Vector3.ProjectOnPlane(b.worldCenterOfMass - com, up);
                iYaw += i.x * a.x * a.x + i.y * a.y * a.y + i.z * a.z * a.z + b.mass * d.sqrMagnitude;
            }
            float r2 = 0f; int n = 0;
            foreach (var t in Tires) if (t != null) { r2 += Vector3.ProjectOnPlane(t.transform.position - com, up).sqrMagnitude; n++; }
            if (n == 0) return;
            float meff = m / n;
            if (r2 > 1e-4f) meff = Mathf.Min(meff, iYaw / r2);
            foreach (var t in Tires) if (t != null) t.EffectiveMass = meff;
        }

        /// <summary>Wheel speed target (rad/s, positive = rolls the rover forward).</summary>
        public void SetWheelTarget(int i, double radS) => _wheelTarget[i] = radS;
        public void SetSteerTarget(int i, double rad) => _steerTarget[i] = rad;
        public double GetSteerTarget(int i) => _steerTarget[i];

        bool _brake;

        public void SetBrake(bool on)
        {
            _brake = on;
            for (int i = 0; i < 4; i++)
            {
                if (Wheels[i] == null) continue;
                var d = Wheels[i].xDrive;
                d.forceLimit = on ? _maxTorque * 2f : _maxTorque;
                Wheels[i].xDrive = d;
            }
        }

        /// <summary>Measured wheel angular velocity (rad/s, positive forward).</summary>
        public double WheelVelocity(int i) => Wheels[i] != null && Wheels[i].jointVelocity.dofCount > 0 ? Wheels[i].jointVelocity[0] : 0;
        public double WheelPosition(int i) => Wheels[i] != null && Wheels[i].jointPosition.dofCount > 0 ? Wheels[i].jointPosition[0] : 0;
        public double WheelEffort(int i) => Wheels[i] != null && Wheels[i].driveForce.dofCount > 0 ? Wheels[i].driveForce[0] : 0;
        public double SteerAngle(int i) => Steers[i] != null && Steers[i].jointPosition.dofCount > 0 ? Steers[i].jointPosition[0] : 0;
        public double SteerVelocity(int i) => Steers[i] != null && Steers[i].jointVelocity.dofCount > 0 ? Steers[i].jointVelocity[0] : 0;
        public double RockerAngle(bool left)
        {
            var b = left ? LeftRocker : RightRocker;
            return b != null && b.jointPosition.dofCount > 0 ? b.jointPosition[0] : 0;
        }
        public double RockerVelocity(bool left)
        {
            var b = left ? LeftRocker : RightRocker;
            return b != null && b.jointVelocity.dofCount > 0 ? b.jointVelocity[0] : 0;
        }
        /// <summary>Differential bar angle (rad), half the rocker angle difference.</summary>
        public double DiffAngle => Math.Asin(Math.Max(-1.0, Math.Min(1.0, (0.114 / 0.328) * Math.Sin(0.5 * (RockerAngle(true) - RockerAngle(false))))));

        void FixedUpdate()
        {
            PhysicsStep?.Invoke();

            for (int i = 0; i < 4; i++)
            {
                if (Wheels[i] != null)
                {
                    var d = Wheels[i].xDrive;
                    d.targetVelocity = (float)(_wheelTarget[i] * Mathf.Rad2Deg);
                    var fault = WheelFault[i];
                    bool hold = fault == MotorFault.Stuck ||
                                fault != MotorFault.Free && Math.Abs(_wheelTarget[i]) < 1e-3 && (_holding[i] || Math.Abs(WheelVelocity(i)) < WheelHoldSpeed);
                    if (hold && !_holding[i]) _holdDeg[i] = (float)(WheelPosition(i) * Mathf.Rad2Deg);
                    _holding[i] = hold;
                    d.stiffness = hold ? WheelHoldStiffness : 0f;
                    d.target = hold ? _holdDeg[i] : 0f;
                    d.damping = fault == MotorFault.Free ? 0f : WheelDamping;
                    d.forceLimit = fault == MotorFault.Free ? 0f : fault == MotorFault.Weak ? 0.3f * _maxTorque : fault == MotorFault.Stuck ? 1e4f : _brake ? 2f * _maxTorque : _maxTorque;
                    if (fault == MotorFault.Stuck) d.targetVelocity = 0f;
                    Wheels[i].xDrive = d;
                }
                if (Steers[i] != null)
                {
                    var s = Steers[i].xDrive;
                    s.target = (float)(_steerTarget[i] * Mathf.Rad2Deg);
                    Steers[i].xDrive = s;
                }
            }

            // Rocker differential: keeps left = -right via implicit xDrive coupling (target = -other angle,
            // targetVelocity = -other velocity), holding the chassis level without resisting anti-symmetric
            // terrain articulation (L = -R).
            if (LeftRocker != null && RightRocker != null)
            {
                float lDeg = (float)(RockerAngle(true) * Mathf.Rad2Deg);
                float rDeg = (float)(RockerAngle(false) * Mathf.Rad2Deg);
                float lVelDeg = (float)(RockerVelocity(true) * Mathf.Rad2Deg);
                float rVelDeg = (float)(RockerVelocity(false) * Mathf.Rad2Deg);

                var dl = LeftRocker.xDrive;
                dl.driveType = ArticulationDriveType.Force;
                dl.stiffness = DiffStiffness;
                dl.damping = DiffDamping;
                dl.forceLimit = DiffForceLimit;
                dl.target = -rDeg;
                dl.targetVelocity = -rVelDeg;
                LeftRocker.xDrive = dl;

                var dr = RightRocker.xDrive;
                dr.driveType = ArticulationDriveType.Force;
                dr.stiffness = DiffStiffness;
                dr.damping = DiffDamping;
                dr.forceLimit = DiffForceLimit;
                dr.target = -lDeg;
                dr.targetVelocity = -lVelDeg;
                RightRocker.xDrive = dr;
            }

            if (DiffVisual != null)
            {
                // URDF axis +z (FLU) is -Y in Unity for a right-handed angle (see RoverPrefabBuilder.ConfigureJoint).
                float deg = (float)(DiffAngle * Mathf.Rad2Deg);
                DiffVisual.localRotation = Quaternion.AngleAxis(deg, Vector3.down) * _diffRest;
                if (_leftDiffRod != null) _leftDiffRod.localRotation = Quaternion.AngleAxis(-deg, Vector3.down) * _leftDiffRodRest;
                if (_rightDiffRod != null) _rightDiffRod.localRotation = Quaternion.AngleAxis(-deg, Vector3.down) * _rightDiffRodRest;
            }
        }

        Quaternion _diffRest = Quaternion.identity;
        Transform _leftDiffRod, _rightDiffRod;
        Quaternion _leftDiffRodRest = Quaternion.identity, _rightDiffRodRest = Quaternion.identity;
        void Start()
        {
            if (DiffVisual != null)
            {
                _diffRest = DiffVisual.localRotation;
                _leftDiffRod = DiffVisual.Find("left_diff_rod_link");
                _rightDiffRod = DiffVisual.Find("right_diff_rod_link");
                if (_leftDiffRod != null) _leftDiffRodRest = _leftDiffRod.localRotation;
                if (_rightDiffRod != null) _rightDiffRodRest = _rightDiffRod.localRotation;
            }
        }

        /// <summary>Teleport the whole articulation (scenario reset).</summary>
        public void Teleport(Vector3 position, Quaternion rotation)
        {
            if (Root == null) return;
            // TeleportRoot is applied at the next physics step, and a sleeping articulation does not take it at
            // all: the call would stay pending, then a later load applies the stale target and the rover ends up
            // somewhere else. Wake it first so the old pose is flushed before the new one is queued.
            Root.WakeUp();
            Root.TeleportRoot(position, rotation);
            Root.WakeUp();
            Root.linearVelocity = Vector3.zero;
            Root.angularVelocity = Vector3.zero;
            foreach (var b in GetComponentsInChildren<ArticulationBody>())
            {
                if (b.isRoot) continue;
                b.jointPosition = new ArticulationReducedSpace(0f);
                b.jointVelocity = new ArticulationReducedSpace(0f);
            }
            for (int i = 0; i < 4; i++) { _wheelTarget[i] = 0; _steerTarget[i] = 0; _holding[i] = false; }
            if (LeftRocker != null) { var d = LeftRocker.xDrive; d.target = 0f; d.targetVelocity = 0f; LeftRocker.xDrive = d; }
            if (RightRocker != null) { var d = RightRocker.xDrive; d.target = 0f; d.targetVelocity = 0f; RightRocker.xDrive = d; }
            foreach (var t in Tires) if (t != null) t.ResetContact();
        }

    }
}
