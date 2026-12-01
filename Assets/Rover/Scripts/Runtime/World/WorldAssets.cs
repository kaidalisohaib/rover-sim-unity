using UnityEngine;

namespace Rover.World
{
    /// <summary>References the world builder needs at runtime. Lives at Resources/WorldAssets (built by Rover > Build World Assets).</summary>
    [CreateAssetMenu(menuName = "Rover/World Assets")]
    public class WorldAssets : ScriptableObject
    {
        [Header("Terrain layers (order matters, see TerrainBuilder)")]
        public TerrainLayer Drivable;   // compacted clay-silt flats
        public TerrainLayer Scree;      // loose gravel on slopes
        public TerrainLayer Sandstone;  // steep pale walls
        public TerrainLayer Mudstone;   // grey bentonite / mudstone bands
        public TerrainLayer Grass;      // olive August grass
        public TerrainLayer Coal;       // dark coal seams

        [Header("Terrain material (URP Terrain/Lit), referenced here so players keep the shader")]
        public Material TerrainMaterial;

        [Header("Flat world")]
        public Material FlatGround;

        [Header("Scatter")]
        public GameObject[] Cobbles;
        public GameObject[] Boulders;
        public GameObject[] Shrubs;
        public GameObject[] GrassClumps;
        public Material GrassCard;
        public GameObject[] Pebbles;

        [Header("Sky")]
        public Material ProceduralSky;
        public Material[] HdriSkies; // midday, golden, overcast

        [Header("Physics")]
        public PhysicsMaterial DryClay, Gravel, WetClay, Sand;

        [Header("Props")]
        public Material Plywood, PaintRed, PaintOrange, Metal, DarkMetal, MarkerUnlit, DebugGhost;

        static WorldAssets _instance;
        public static WorldAssets Instance => _instance != null ? _instance : (_instance = Resources.Load<WorldAssets>("WorldAssets"));

        public PhysicsMaterial SurfaceMaterial(string surface)
        {
            switch (surface)
            {
                case "gravel": return Gravel;
                case "wet_clay": case "wet": return WetClay;
                case "sand": return Sand;
                default: return DryClay;
            }
        }
    }
}
