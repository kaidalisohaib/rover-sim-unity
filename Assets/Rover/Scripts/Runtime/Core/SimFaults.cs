namespace Rover.Core
{
    /// <summary>Global injected faults that several components check (set by Sim.SimControl).</summary>
    public static class SimFaults
    {
        /// <summary>Sim time (s) until which incoming drive and arm commands from ROS are dropped, like a lost
        /// command link. Keyboard / gamepad and e-stop still work.</summary>
        public static double CommandDropoutUntil = -1;
        public static bool CommandDropout => SimTime.Seconds < CommandDropoutUntil;

        public static void Clear() { CommandDropoutUntil = -1; }
    }
}
