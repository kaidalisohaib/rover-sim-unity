using RosMessageTypes.BuiltinInterfaces;
using UnityEngine;

namespace Rover.Core
{
    /// <summary>
    /// Single place the rover app reads simulation time from. Sim time is fixed-step physics time since
    /// launch (Time.fixedTimeAsDouble at the start of the current step); /clock is published from the same source.
    /// </summary>
    public static class SimTime
    {
        /// <summary>Sim seconds; forwards to the sensor package's SimClock so every stamp shares one source.</summary>
        public static double Seconds => Ros2UnitySensors.Core.SimClock.Seconds;

        public static TimeMsg Now()
        {
            var t = new TimeMsg();
            Stamp(t);
            return t;
        }

        public static void Stamp(TimeMsg target) => Ros2UnitySensors.Core.SimClock.Stamp(target);
    }

    /// <summary>Fixed-rate scheduler for publishers driven from FixedUpdate (drift-free accumulator).</summary>
    public struct RateTimer
    {
        double _interval, _next;
        public RateTimer(double hz, double phase = 0) { _interval = hz > 0 ? 1.0 / hz : double.MaxValue; _next = phase * _interval; }
        public void SetRate(double hz) { _interval = hz > 0 ? 1.0 / hz : double.MaxValue; }
        /// <summary>True once per period. Call once per physics step.</summary>
        public bool Tick(double now)
        {
            if (now + 1e-9 < _next) return false;
            _next += _interval;
            if (_next < now) _next = now + _interval; // skip missed periods instead of bursting
            return true;
        }
    }
}
