using System.Collections.Generic;
using Rover.Drive;
using UnityEngine;

namespace Rover.Sim
{
    /// <summary>Plays a list of timed twist commands through RoverDriveController.SetCmdVel (tests, demos).</summary>
    public class ScriptedDriver : MonoBehaviour
    {
        public struct Step { public float Vx, Vy, Wz, Duration; }
        readonly Queue<Step> _steps = new Queue<Step>();
        RoverDriveController _drive;
        Step _cur; float _left; bool _active;
        public bool Busy => _active || _steps.Count > 0;
        public float Elapsed { get; private set; }

        public void Add(float vx, float vy, float wz, float seconds) => _steps.Enqueue(new Step { Vx = vx, Vy = vy, Wz = wz, Duration = seconds });
        public void Clear() { _steps.Clear(); _active = false; Elapsed = 0; }

        void FixedUpdate()
        {
            if (_drive == null) _drive = FindAnyObjectByType<RoverDriveController>();
            if (_drive == null) return;
            while (!_active && _steps.Count > 0)
            {
                _cur = _steps.Dequeue(); _left = _cur.Duration; _active = _left > 0;
            }
            if (!_active) return;
            _drive.SetCmdVel(_cur.Vx, _cur.Vy, _cur.Wz);
            _left -= Time.fixedDeltaTime; Elapsed += Time.fixedDeltaTime;
            if (_left <= 0)
            {
                _active = false;
                if (_steps.Count == 0) _drive.SetCmdVel(0, 0, 0); // stop now, not after the command timeout
            }
        }
    }
}
