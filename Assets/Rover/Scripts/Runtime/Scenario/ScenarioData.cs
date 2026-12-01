using System;
using System.Collections.Generic;

namespace Rover.Scenario
{
    /// <summary>
    /// Scenario file (StreamingAssets/Scenarios/*.json, snake_case keys). See docs/SCENARIOS.md.
    /// Positions are local ENU metres from the datum ("e", "n"), or WGS84 ("lat", "lon") when given.
    /// </summary>
    [Serializable]
    public class ScenarioData
    {
        public string Name = "unnamed";
        public string Description = "";
        public int? Seed;
        public WorldSpec World = new WorldSpec();
        public Datum Datum;
        public EnvironmentSpec Environment = new EnvironmentSpec();
        public RoverSpec Rover = new RoverSpec();
        public global::Rover.Core.SimConfig.GnssSection Gnss;
        public List<ObjectSpec> Objects = new List<ObjectSpec>();
        public ScatterSpec Scatter = new ScatterSpec();
        public RefereeSpec Referee = new RefereeSpec();
        /// <summary>Informational judge sequence, shown in the HUD and published in /sim/scenario/info.</summary>
        public List<TaskStep> Tasks = new List<TaskStep>();
    }

    [Serializable] public class WorldSpec
    {
        /// <summary>flat | terrain</summary>
        public string Type = "flat";
        /// <summary>Terrain tile folder under StreamingAssets/Terrain (compound, first_st, rosedale, circ_central).</summary>
        public string Site = "compound";
        /// <summary>full (2049, 1 m) | low (513, 4 m)</summary>
        public string Lod = "full";
        /// <summary>Flat world size (m).</summary>
        public float SizeM = 600f;
        /// <summary>Terrain crop: only build this many metres around the datum (0 = whole tile).</summary>
        public float CropM = 0f;
        /// <summary>dry_clay | gravel | wet_clay | sand (sets ground friction).</summary>
        public string Surface = "dry_clay";
    }

    [Serializable] public class Datum
    {
        public double Lat, Lon;
        /// <summary>Ellipsoidal (WGS84) altitude of the Unity origin, metres.</summary>
        public double Alt;
    }

    [Serializable] public class EnvironmentSpec
    {
        /// <summary>midday | golden_hour | night | overcast | wet | custom</summary>
        public string Preset = "midday";
        public string Date = "2027-08-07";
        /// <summary>Local clock time HH:MM (MDT).</summary>
        public string Time = "";
        public float UtcOffsetH = -6f;
        public float Wetness = -1f;   // -1 = from preset
        public float Haze = -1f;
        public bool SunFromClock = true;
    }

    [Serializable] public class RoverSpec
    {
        public Pose Spawn = new Pose();
        public string SteeringMode;
        public float? ExtraMassKg;
    }

    [Serializable] public class Pose
    {
        public double? E, N, Lat, Lon;
        /// <summary>Heading of the rover's forward axis, true bearing (0 = north, 90 = east).</summary>
        public float BearingDeg = 0f;
        /// <summary>Height above ground for the spawn drop.</summary>
        public float DropM = 0.05f;
    }

    [Serializable] public class ObjectSpec
    {
        /// <summary>
        /// aruco_tower | aruco_board | marker_row | button_panel | gate | crate | light_trail | tnt |
        /// waypoint | rock | post | box
        /// </summary>
        public string Type;
        public string Name;
        public int? Id;
        public List<int> Ids;
        public double? E, N, Lat, Lon;
        /// <summary>Bearing the object's front faces (towards the viewer), degrees true.</summary>
        public float FacingDeg = 180f;
        public float MarkerSizeM = 0.2f;
        public float HeightM = 1.0f;
        public float WidthM = 1.5f;
        public float SizeM = 0.5f;
        /// <summary>red | blue | ir | white (light trails, LEDs).</summary>
        public string Color = "red";
        /// <summary>For light_trail: polyline vertices [[e, n], ...] relative to the datum.</summary>
        public List<double[]> Points;
        public float SpacingM = 3f;
        /// <summary>Referee target radius override (m).</summary>
        public float? RadiusM;
    }

    [Serializable] public class ScatterSpec
    {
        public float RocksPerHa = 350f;
        public float BouldersPerHa = 8f;
        public float ShrubsPerHa = 220f;
        public float ClearRadiusM = 4f;
        public float AreaM = 160f;
        public int Seed = 1;
    }

    [Serializable] public class RefereeSpec
    {
        public float DistanceTolFrac = 0.10f;
        public float DistanceTolM = 0.25f;
        public float BearingTolDeg = 5f;
        public float RotateTolDeg = 5f;
        public float WaypointRadiusM = 3f;
        public float MarkerRadiusM = 1f;
    }

    [Serializable] public class TaskStep
    {
        public string Cmd;
        public double? Arg;
        public string Target;
        public string Note;
    }
}
