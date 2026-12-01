using System;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Rover.Core;
using Rover.Vehicle;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.InputSystem;

namespace Rover.Drive
{
    /// <summary>
    /// Turns commands into wheel speed and steering targets. Sources, highest priority first:
    /// e-stop, local manual teleop (keyboard/gamepad, when enabled), /drive/wheel_cmd (low level),
    /// /sim/esc/rpm_cmd (team's CAN path through fake_esc), /cmd_vel. Every command source times out.
    /// </summary>
    [RequireComponent(typeof(RoverModel))]
    public class RoverDriveController : MonoBehaviour
    {
        public enum Source { None, Estop, Manual, WheelCmd, EscRpm, CmdVel }

        [Header("Topics")]
        public string CmdVelTopic = "/cmd_vel";
        public string WheelCmdTopic = "/drive/wheel_cmd";
        public string SteeringModeTopic = "/drive/steering_mode";
        public string EscRpmTopic = "/sim/esc/rpm_cmd";
        public string EscSteerTopic = "/sim/esc/steer_cmd";
        public string EstopTopic = "/sim/estop";

        [Header("Behaviour")]
        public DriveKinematics.Mode Mode = DriveKinematics.Mode.Skid;
        public float CmdTimeout = 0.5f;
        public float MaxWheelSpeed = 10f;   // rad/s
        public float WheelAccel = 20f;      // rad/s^2
        public float MaxSteerRate = 120f;   // deg/s
        public float MaxSteer = 90f;        // deg
        public float GearRatio = 1f;        // motor RPM per wheel RPM (for the ESC path)
        /// <summary>When steering is far from its target, slow the wheels so the rover does not scrub.</summary>
        public float SteerAlignThresholdDeg = 10f;

        [Header("Manual teleop (local keyboard / gamepad)")]
        public bool ManualEnabled = true;
        public float ManualSpeed = 0.8f;    // m/s
        public float ManualTurn = 0.9f;     // rad/s

        public Source ActiveSource { get; private set; }
        public bool Estopped { get; private set; }
        public Vector3 CommandTwist { get; private set; } // vx, vy, wz (FLU)

        RoverModel _rover;
        readonly double[] _wx = new double[4], _wy = new double[4];
        readonly double[] _wheelCmd = new double[4], _steerCmd = new double[4];
        readonly double[] _wheelOut = new double[4], _steerOut = new double[4];
        readonly double[] _lowWheel = new double[4], _lowSteer = new double[4];
        readonly double[] _escRpm = new double[4], _escSteerDeg = new double[4], _steerErr = new double[4];
        double _cmdVelTime = -1, _wheelCmdTime = -1, _escTime = -1, _escSteerTime = -1, _manualTime = -1;
        bool _escSteerReceived;
        bool _cmdVelLocal;                 // last /cmd_vel came from SetCmdVel (panel, scripted driver), not the topic
        double _extCtrlTime = -1;          // last heartbeat from a ROS drive controller (<steering_mode>_state)
        ROSConnection _ros;
        Vector3 _cmdVel;
        Vector3 _manualTwist;
        bool _manualActive;

        // ESC order on the real rover: drive [RF, LF, LB, RB], steer [RF, RB, LB, LF]. Map to FL, FR, BL, BR.
        static readonly int[] EscToWheel = { DriveKinematics.FR, DriveKinematics.FL, DriveKinematics.BL, DriveKinematics.BR };
        static readonly int[] EscSteerToWheel = { DriveKinematics.FR, DriveKinematics.BR, DriveKinematics.BL, DriveKinematics.FL };

        void Awake()
        {
            _rover = GetComponent<RoverModel>();
            // Config in Awake so a scenario loaded in SimBootstrap.Start can override it afterwards.
            var cfg = SimConfig.Current.Rover;
            Mode = DriveKinematics.ParseMode(cfg.SteeringMode);
            CmdTimeout = cfg.CmdTimeoutS;
            MaxWheelSpeed = cfg.MaxWheelSpeedRadS;
            WheelAccel = cfg.WheelAccelRadS2;
            MaxSteerRate = cfg.MaxSteerRateDegS;
            GearRatio = cfg.GearRatio;
            _rover.ApplyMotorLimits(cfg.MaxWheelTorqueNm, cfg.SteerTorqueNm);
            _rover.SetExtraMass(cfg.ExtraMassKg);
            _rover.SetTireGrip(cfg.WheelFriction);

            for (int i = 0; i < 4; i++) { _wx[i] = _rover.WheelPosFlu[i].x; _wy[i] = _rover.WheelPosFlu[i].y; }
        }

        void Start()
        {

            var tp = SimConfig.Current.Topics;
            CmdVelTopic = tp.CmdVel; WheelCmdTopic = tp.WheelCmd; SteeringModeTopic = tp.SteeringMode;
            EscRpmTopic = tp.EscRpm; EscSteerTopic = tp.EscSteer; EstopTopic = tp.Estop;
            var ros = _ros = ROSConnection.GetOrCreateInstance();
            ros.Subscribe<TwistMsg>(CmdVelTopic, OnCmdVel);
            ros.Subscribe<Float64MultiArrayMsg>(WheelCmdTopic, OnWheelCmd);
            ros.Subscribe<StringMsg>(SteeringModeTopic, m => ApplyMode(m.data));
            // A ROS drive controller (rover_drive_control) republishes its mode at 1 Hz: while it does, it owns
            // /cmd_vel (it turns it into /drive/wheel_cmd) and the panel's steering buttons are sent to it.
            ros.Subscribe<StringMsg>(SteeringModeTopic + "_state", m => { _extCtrlTime = SimTime.Seconds; ApplyMode(m.data, false); });
            ros.RegisterPublisher<StringMsg>(SteeringModeTopic);
            ros.Subscribe<Float32MultiArrayMsg>(EscRpmTopic, OnEscRpm);
            ros.Subscribe<Float32MultiArrayMsg>(EscSteerTopic, OnEscSteer);
            ros.Subscribe<BoolMsg>(EstopTopic, m => Estopped = m.data);
        }

        /// <summary>True while a ROS drive controller is running (heartbeat within 3 s).</summary>
        public bool ExternalController => _extCtrlTime >= 0 && SimTime.Seconds - _extCtrlTime < 3.0;

        /// <summary>Steering mode from the panel or /sim/command. With a ROS drive controller running it is also
        /// sent to the controller, which does the kinematics.</summary>
        public void SetMode(string mode)
        {
            ApplyMode(mode);
            if (ExternalController && _ros != null)
                _ros.Publish(SteeringModeTopic, new StringMsg(Mode == DriveKinematics.Mode.Skid ? "skid" : "4ws"));
        }

        void ApplyMode(string mode, bool log = true)
        {
            var m = DriveKinematics.ParseMode(mode);
            if (log || m != Mode) Debug.Log($"[Drive] steering mode = {m}");
            Mode = m;
        }

        public void SetEstop(bool on) => Estopped = on;

        /// <summary>Programmatic /cmd_vel (HUD buttons, tests). Same timeout as the topic.</summary>
        static bool Finite(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        public void SetCmdVel(float vx, float vy, float wz)
        {
            if (!Finite(vx) || !Finite(vy) || !Finite(wz)) return;
            _cmdVel = new Vector3(vx, vy, wz);
            _cmdVelTime = SimTime.Seconds;
            _cmdVelLocal = true;
        }

        void OnCmdVel(TwistMsg m)
        {
            if (SimFaults.CommandDropout) return;
            if (!Finite(m.linear.x) || !Finite(m.linear.y) || !Finite(m.angular.z)) return;
            _cmdVel = new Vector3((float)m.linear.x, (float)m.linear.y, (float)m.angular.z);
            _cmdVelTime = SimTime.Seconds;
            _cmdVelLocal = false;
        }

        void OnWheelCmd(Float64MultiArrayMsg m)
        {
            if (SimFaults.CommandDropout) return;
            if (m.data == null || m.data.Length < 4) return;
            foreach (var v in m.data) if (!Finite(v)) return;
            for (int i = 0; i < 4; i++)
            {
                _lowWheel[i] = m.data[i];
                _lowSteer[i] = m.data.Length >= 8 ? m.data[4 + i] : 0;
            }
            _wheelCmdTime = SimTime.Seconds;
        }

        void OnEscRpm(Float32MultiArrayMsg m)
        {
            if (SimFaults.CommandDropout) return;
            if (m.data == null || m.data.Length < 4) return;
            foreach (var v in m.data) if (!Finite(v)) return;
            bool moving = false;
            for (int k = 0; k < 4; k++) { _escRpm[EscToWheel[k]] = m.data[k]; moving |= Math.Abs(m.data[k]) > 0.5f; }
            // The team drive script streams zero RPM at 5 Hz while the gamepad is idle. Zeros must not lock out
            // /cmd_vel (autonomy), so only non-zero RPM claims the drive; zeros still stop the wheels until it times out.
            if (moving) _escTime = SimTime.Seconds;
        }

        void OnEscSteer(Float32MultiArrayMsg m)
        {
            if (SimFaults.CommandDropout) return;
            if (m.data == null || m.data.Length < 4) return;
            foreach (var v in m.data) if (!Finite(v)) return;
            for (int k = 0; k < 4; k++) _escSteerDeg[EscSteerToWheel[k]] = m.data[k];
            _escSteerReceived = true;
            _escSteerTime = SimTime.Seconds;
        }

        void Update()
        {
            ReadManualInput();
        }

        void ReadManualInput()
        {
            _manualActive = false;
            if (!ManualEnabled) return;
            float fwd = 0, turn = 0, strafe = 0;
            var kb = Keyboard.current;
            if (kb != null && !UI.SimHud.KeyboardCaptured)
            {
                if (kb.wKey.isPressed || kb.upArrowKey.isPressed) fwd += 1;
                if (kb.sKey.isPressed || kb.downArrowKey.isPressed) fwd -= 1;
                if (kb.aKey.isPressed || kb.leftArrowKey.isPressed) turn += 1;
                if (kb.dKey.isPressed || kb.rightArrowKey.isPressed) turn -= 1;
                if (kb.qKey.isPressed) strafe += 1;
                if (kb.eKey.isPressed) strafe -= 1;
                if (kb.spaceKey.wasPressedThisFrame) Estopped = !Estopped;
                if (kb.leftShiftKey.isPressed) { fwd *= 1.8f; turn *= 1.5f; }
            }
            var gp = Gamepad.current;
            if (gp != null)
            {
                Vector2 l = gp.leftStick.ReadValue(), r = gp.rightStick.ReadValue();
                if (l.sqrMagnitude > 0.01f || r.sqrMagnitude > 0.01f)
                {
                    fwd += l.y; turn -= r.x; strafe -= l.x * (Mode == DriveKinematics.Mode.FourWheelSteer ? 1 : 0);
                }
            }
            if (Mathf.Abs(fwd) + Mathf.Abs(turn) + Mathf.Abs(strafe) > 0.01f)
            {
                _manualActive = true;
                _manualTwist = new Vector3(fwd * ManualSpeed, strafe * ManualSpeed, turn * ManualTurn);
                _manualTime = SimTime.Seconds;
            }
        }

        void FixedUpdate()
        {
            double now = SimTime.Seconds;
            double dt = Time.fixedDeltaTime;
            bool fresh(double t) => t >= 0 && now - t <= CmdTimeout;

            if (Estopped)
            {
                ActiveSource = Source.Estop;
                // Brakes on now: no deceleration ramp.
                for (int i = 0; i < 4; i++) { _wheelCmd[i] = 0; _wheelOut[i] = 0; }
                CommandTwist = Vector3.zero;
            }
            else if (_manualActive || fresh(_manualTime) && now - _manualTime < 0.15)
            {
                ActiveSource = Source.Manual;
                FromTwist(_manualTwist);
            }
            else if (fresh(_wheelCmdTime))
            {
                ActiveSource = Source.WheelCmd;
                for (int i = 0; i < 4; i++) { _wheelCmd[i] = _lowWheel[i]; _steerCmd[i] = _lowSteer[i]; }
                CommandTwist = Vector3.zero;
            }
            else if (fresh(_escTime) || fresh(_escSteerTime))
            {
                ActiveSource = Source.EscRpm;
                double k = 2 * Math.PI / 60.0 / Math.Max(1e-6, GearRatio);
                bool hasRpm = fresh(_escTime);
                for (int i = 0; i < 4; i++)
                {
                    _wheelCmd[i] = hasRpm ? _escRpm[i] * k : 0;
                    _steerCmd[i] = _escSteerReceived ? _escSteerDeg[i] * Mathf.Deg2Rad : 0;
                }
                CommandTwist = Vector3.zero;
            }
            else if (fresh(_cmdVelTime) && (_cmdVelLocal || !ExternalController))
            {
                ActiveSource = Source.CmdVel;
                FromTwist(_cmdVel);
            }
            else
            {
                ActiveSource = Source.None;
                for (int i = 0; i < 4; i++) _wheelCmd[i] = 0;
                CommandTwist = Vector3.zero;
            }
            // Per-wheel (/drive/wheel_cmd) and CAN steering commands move the steering motors whatever the steering
            // mode: like on the real rover, the mode only shapes twist commands (/cmd_vel, keyboard, gamepad).

            // Steering: rate-limited servo targets.
            double maxStep = MaxSteerRate * Mathf.Deg2Rad * dt;
            double maxSteer = MaxSteer * Mathf.Deg2Rad;
            for (int i = 0; i < 4; i++)
            {
                double target = Math.Max(-maxSteer, Math.Min(maxSteer, _steerCmd[i]));
                double cur = _steerOut[i];
                cur += Math.Max(-maxStep, Math.Min(maxStep, target - cur));
                _steerOut[i] = cur;
                _rover.SetSteerTarget(i, cur);
                _steerErr[i] = Math.Abs(_rover.SteerAngle(i) - target);
            }

            // Wheels: acceleration-limited speed targets. A wheel whose steering is still far from its target
            // drives slower (cos of its own angle error, never below 35%), so it does not scrub sideways, but the
            // rover keeps rolling while you steer. Only the twist paths (manual, /cmd_vel) are shaped this way;
            // per-wheel and CAN commands go to the motors as given.
            bool shape = ActiveSource == Source.Manual || ActiveSource == Source.CmdVel;
            double maxDv = WheelAccel * dt;
            for (int i = 0; i < 4; i++)
            {
                double align = shape && _steerErr[i] * Mathf.Rad2Deg > SteerAlignThresholdDeg ? Math.Max(0.35, Math.Cos(_steerErr[i])) : 1.0;
                double target = Math.Max(-MaxWheelSpeed, Math.Min(MaxWheelSpeed, _wheelCmd[i])) * align;
                double cur = _wheelOut[i];
                cur += Math.Max(-maxDv, Math.Min(maxDv, target - cur));
                _wheelOut[i] = cur;
                _rover.SetWheelTarget(i, cur);
            }
            _rover.SetBrake(Estopped || ActiveSource == Source.None);
        }

        void FromTwist(Vector3 twist)
        {
            CommandTwist = twist;
            DriveKinematics.Inverse(Mode, twist.x, twist.y, twist.z, _wx, _wy, _rover.WheelRadius,
                MaxSteer * Mathf.Deg2Rad, _wheelCmd, _steerCmd);
            for (int i = 0; i < 4; i++)
                if (double.IsNaN(_steerCmd[i])) _steerCmd[i] = _steerOut[i];
        }

        /// <summary>Clear all command state (scenario reset).</summary>
        public void ResetState()
        {
            _cmdVelTime = _wheelCmdTime = _escTime = _escSteerTime = _manualTime = -1;
            _escSteerReceived = false;
            for (int i = 0; i < 4; i++) { _wheelOut[i] = _steerOut[i] = _wheelCmd[i] = _steerCmd[i] = _escSteerDeg[i] = 0; }
            Estopped = false;
        }
    }
}
