using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using UnityEngine.LowLevel;

namespace Rover.Sim
{
    /// <summary>
    /// Main-thread time per player-loop step (physics, scripts, UI, rendering), measured in release players where
    /// profiler markers are not available. A timestamp runs between every step of the loop; the gap between two
    /// timestamps is charged to the step between them. Only installed with -perf-log.
    /// </summary>
    public static class PerfPhases
    {
        static readonly Stopwatch Clock = Stopwatch.StartNew();
        static readonly Dictionary<string, double> Total = new Dictionary<string, double>();
        static long _last;
        static string _pending;
        static bool _installed;

        struct Mark { }

        public static void Install()
        {
            if (_installed) return;
            _installed = true;
            var loop = PlayerLoop.GetCurrentPlayerLoop();
            var phases = loop.subSystemList.ToList();
            for (int p = 0; p < phases.Count; p++)
            {
                var phase = phases[p];
                var subs = phase.subSystemList?.ToList() ?? new List<PlayerLoopSystem>();
                var outList = new List<PlayerLoopSystem>();
                string phaseName = phase.type != null ? phase.type.Name : "phase" + p;
                for (int i = 0; i < subs.Count; i++)
                {
                    string n = phaseName + "/" + (subs[i].type != null ? subs[i].type.Name : "?");
                    outList.Add(Marker(n));
                    outList.Add(subs[i]);
                }
                outList.Add(Marker(phaseName + "/(gap)"));
                phase.subSystemList = outList.ToArray();
                phases[p] = phase;
            }
            loop.subSystemList = phases.ToArray();
            PlayerLoop.SetPlayerLoop(loop);
        }

        static PlayerLoopSystem Marker(string chargeNext)
        {
            return new PlayerLoopSystem
            {
                type = typeof(Mark),
                updateDelegate = () =>
                {
                    long now = Clock.ElapsedTicks;
                    if (_pending != null)
                    {
                        Total.TryGetValue(_pending, out double t);
                        Total[_pending] = t + (now - _last) * 1000.0 / Stopwatch.Frequency;
                    }
                    _pending = chargeNext;
                    _last = Clock.ElapsedTicks;
                },
            };
        }

        public static void Reset() => Total.Clear();

        /// <summary>Top steps by average ms per frame, as a JSON object.</summary>
        public static string Json(int frames, int top = 25)
        {
            int f = System.Math.Max(1, frames);
            var ic = System.Globalization.CultureInfo.InvariantCulture;
            var rows = Total.OrderByDescending(kv => kv.Value).Take(top)
                .Select(kv => "    \"" + kv.Key + "\": " + (kv.Value / f).ToString("F3", ic));
            return "{\n" + string.Join(",\n", rows) + "\n  }";
        }
    }
}
