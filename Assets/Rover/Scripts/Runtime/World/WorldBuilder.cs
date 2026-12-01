using System;
using System.IO;
using Newtonsoft.Json.Linq;
using Rover.Core;
using Rover.Scenario;
using UnityEngine;
using UnityEngine.Rendering;

namespace Rover.World
{
    /// <summary>Metadata of a terrain tile (StreamingAssets/Terrain/&lt;site&gt;/meta.json, written by tools/make_terrain.py).</summary>
    public class TerrainTileMeta
    {
        public string Site;
        public double CenterLat, CenterLon;
        public double SizeM, ResolutionM;
        public int Samples;
        public double MinH, MaxH, CenterH;
        public double GeoidSepWgs84;
        /// <summary>WGS84 ellipsoidal altitude of the Unity origin (tile centre on the ground).</summary>
        public double DatumAlt => CenterH + GeoidSepWgs84;

        public static TerrainTileMeta Load(string dir)
        {
            var j = JObject.Parse(File.ReadAllText(Path.Combine(dir, "meta.json")));
            return new TerrainTileMeta
            {
                Site = (string)j["site"],
                CenterLat = (double)j["center_lat"], CenterLon = (double)j["center_lon"],
                SizeM = (double)j["size_m"], ResolutionM = (double)j["resolution_m"], Samples = (int)j["samples"],
                MinH = (double)j["min_h_m"], MaxH = (double)j["max_h_m"], CenterH = (double)j["center_h_m"],
                GeoidSepWgs84 = (double?)j["geoid_sep_wgs84_m"] ?? -18.95,
            };
        }
    }

    /// <summary>
    /// Builds the ground: a flat plane, or a real Drumheller lidar tile (1 m HRDEM) as a Unity Terrain with
    /// slope/curvature/canopy/strata-driven texturing, seeded rock and shrub scatter, and surface friction.
    /// The Unity origin is always the scenario datum. For terrain worlds the datum is the tile centre on the ground.
    /// </summary>
    public class WorldBuilder : MonoBehaviour
    {
        public const int GroundLayer = 0;
        /// <summary>Radius (m) of the drivable clay yard around spawn kept free of shrubs and grass tufts.</summary>
        public const float YardClearM = 10f;

        public Terrain Terrain { get; private set; }
        public TerrainTileMeta Meta { get; private set; }
        public GameObject Ground { get; private set; }
        TerrainData _groundData;
        float[,] _groundHeights;
        float _terrainPixelError = 9f;
        float _terrainLite = 1f;
        Camera _sensorLodCamera;
        public Transform ScatterRoot { get; private set; }
        PhysicsMaterial _surface;
        /// <summary>Scenario surface friction material (dry); wetness may swap in WetClay temporarily.</summary>
        public PhysicsMaterial SurfaceMaterial => _surface;
        /// <summary>Terrain layers as built (unmodified WorldAssets layers).</summary>
        public TerrainLayer[] BaseLayers { get; private set; }
        readonly System.Collections.Generic.List<UnityEngine.Object> _owned = new System.Collections.Generic.List<UnityEngine.Object>();
        Material _terrainMat;
        Texture2D _macroMap;
        float[,] _macroHeights; // normalized 0..1 at _macroRes for fast far-shadow raymarching
        int _macroRes;
        float _macroSizeM;
        float _terrainSizeM, _terrainHRange;
        Color32[] _macroPixels;

        public static string TerrainDir(string site) => Path.Combine(Application.streamingAssetsPath, "Terrain", site);

        void OnEnable()
        {
            RenderPipelineManager.beginCameraRendering += OnBeginCameraRendering;
            RenderPipelineManager.endCameraRendering += OnEndCameraRendering;
        }

        void OnDisable()
        {
            RenderPipelineManager.beginCameraRendering -= OnBeginCameraRendering;
            RenderPipelineManager.endCameraRendering -= OnEndCameraRendering;
            RestoreTerrainLod();
        }

        void OnBeginCameraRendering(ScriptableRenderContext context, Camera camera)
        {
            if (Terrain == null || camera == null || _sensorLodCamera != null) return;
            string name = camera.name;
            if (!name.StartsWith("webcam") && !name.StartsWith("D455")) return;
            _sensorLodCamera = camera;
            Terrain.heightmapPixelError = Mathf.Max(_terrainPixelError, 20f);
            if (_terrainMat != null) _terrainMat.SetFloat("_TerrainLite", 1f);
        }

        void OnEndCameraRendering(ScriptableRenderContext context, Camera camera)
        {
            if (_sensorLodCamera != camera) return;
            RestoreTerrainLod();
        }

        void RestoreTerrainLod()
        {
            if (Terrain != null) Terrain.heightmapPixelError = _terrainPixelError;
            if (_terrainMat != null) _terrainMat.SetFloat("_TerrainLite", _terrainLite);
            _sensorLodCamera = null;
        }

        /// <summary>
        /// GLSL/HLSL-style smoothstep: 0 at e0, 1 at e1 (works with e0 &gt; e1 for a falling edge).
        /// NOTE: Unity's Mathf.SmoothStep(from, to, t) is an INTERPOLATOR (returns a value between from and to for
        /// t in 0..1), not an edge function. Using it as smoothstep(e0, e1, x) silently returned values in [e0, e1]:
        /// that saturated the spawn grass mask (green turf under the rover), carved flutes on every flat beyond
        /// 30 m (swirly fingerprints), and capped tire tracks at 8% strength.
        /// </summary>
        static float Smooth(float e0, float e1, float x)
        {
            float t = Mathf.Clamp01((x - e0) / (e1 - e0));
            return t * t * (3f - 2f * t);
        }

        public void Clear()
        {
            for (int i = transform.childCount - 1; i >= 0; i--) Destroy(transform.GetChild(i).gameObject);
            // Runtime TerrainData (tens of MB) and materials are not freed with the GameObjects.
            foreach (var o in _owned) if (o != null) Destroy(o);
            _owned.Clear();
            Terrain = null; Ground = null; Meta = null; ScatterRoot = null; BaseLayers = null;
            _groundData = null; _groundHeights = null;
            _sensorLodCamera = null;
            _terrainMat = null; _macroMap = null; _macroHeights = null; _macroPixels = null;
        }

        public void Build(ScenarioData sc, int seed)
        {
            Clear();
            var wa = WorldAssets.Instance;
            _surface = wa != null ? wa.SurfaceMaterial(sc.World.Surface) : null;
            if (sc.World.Type == "terrain") BuildTerrain(sc.World, sc);
            else BuildFlat(sc.World);
            Scatter(sc, seed);
        }

        // ------------------------------------------------------------------ flat

        void BuildFlat(WorldSpec w)
        {
            var go = GameObject.CreatePrimitive(PrimitiveType.Plane); // 10 x 10 m
            go.name = "FlatGround";
            go.transform.SetParent(transform, false);
            go.transform.localScale = new Vector3(w.SizeM / 10f, 1, w.SizeM / 10f);
            Destroy(go.GetComponent<MeshCollider>());
            var box = go.AddComponent<BoxCollider>();
            box.center = new Vector3(0, -0.5f / 1f, 0);
            box.size = new Vector3(10, 1, 10);
            box.sharedMaterial = _surface;
            var wa = WorldAssets.Instance;
            var r = go.GetComponent<MeshRenderer>();
            if (wa != null && wa.FlatGround != null)
            {
                r.sharedMaterial = new Material(wa.FlatGround);
                _owned.Add(r.sharedMaterial);
                r.sharedMaterial.SetTextureScale("_BaseMap", new Vector2(w.SizeM / 6.5f, w.SizeM / 6.5f));
                r.sharedMaterial.SetTextureScale("_BumpMap", new Vector2(w.SizeM / 6.5f, w.SizeM / 6.5f));
            }
            go.layer = GroundLayer;
            Ground = go;
        }

        // ------------------------------------------------------------------ terrain

        void BuildTerrain(WorldSpec w, ScenarioData sc)
        {
            string dir = TerrainDir(w.Site);
            Meta = TerrainTileMeta.Load(dir);
            bool low = w.Lod == "low";
            int srcN = low ? (Meta.Samples - 1) / 4 + 1 : Meta.Samples;
            double res = Meta.SizeM / (srcN - 1);
            byte[] raw = File.ReadAllBytes(Path.Combine(dir, low ? "height_513.r16" : "height.r16"));
            if (raw.Length < srcN * srcN * 2) throw new Exception($"terrain {w.Site}: r16 too small ({raw.Length} bytes)");

            // Crop to a power-of-two-plus-one window around the centre.
            int n = srcN;
            if (w.CropM > 0)
            {
                int want = Mathf.CeilToInt((float)(w.CropM / res));
                int p = 32; while (p < want && p < srcN - 1) p *= 2;
                n = Mathf.Min(srcN, p + 1);
            }
            int off = (srcN - n) / 2;
            float sizeM = (float)((n - 1) * res);

            var heights = new float[n, n];
            for (int r = 0; r < n; r++)
            {
                int row = (r + off) * srcN;
                for (int c = 0; c < n; c++)
                {
                    int i = (row + c + off) * 2;
                    heights[r, c] = (raw[i] | (raw[i + 1] << 8)) / 65535f;
                }
            }

            // Enhance 1 m DEM with sharp vertical badlands rain-erosion flutes on steep hill walls (dist > 38 m)
            // and subtle distant valley rim bluffs on open flat edges (dist > 155 m, outside all mission tasks).
            float hRange = (float)(Meta.MaxH - Meta.MinH);
            float centerHNorm = (float)((Meta.CenterH - Meta.MinH) / Math.Max(1.0, Meta.MaxH - Meta.MinH));
            if (hRange > 1f && !low)
            {
                var orig = (float[,])heights.Clone();
                float invRange = 1f / hRange;
                float halfN = (n - 1) * 0.5f;
                for (int r = 1; r < n - 1; r++)
                for (int c = 1; c < n - 1; c++)
                {
                    float wx = (c - halfN) * (float)res;
                    float wz = (r - halfN) * (float)res;
                    float dist = Mathf.Sqrt(wx * wx + wz * wz);
                    float h = orig[r, c];

                    // Smooth distant valley rim bluffs along open flat far edges (dist > 155 m) with ZERO vertical cliff steps.
                    if (dist > 155f)
                    {
                        float lowMask = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(centerHNorm + 14f * invRange, centerHNorm + 1.5f * invRange, h));
                        if (lowMask > 0.001f)
                        {
                            float edgeT = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(155f, 230f, dist));
                            float nMacro = Mathf.PerlinNoise(wx * 0.011f + 4.2f, wz * 0.011f + 8.7f);
                            float nDetail = Mathf.PerlinNoise(wx * 0.032f + 1.1f, wz * 0.032f + 3.9f);
                            float ridge = Mathf.Clamp01(nMacro * 1.10f + nDetail * 0.22f - 0.30f);
                            float bluffM = Mathf.Min(16f, ridge * 22f) * edgeT * lowMask;
                            h = Mathf.Clamp01(h + bluffM * invRange);
                        }
                    }

                    heights[r, c] = h;
                }
            }

            // Hill-slope rills as geometry: on the 512 m review/competition crop the 1 m DEM is upsampled to the grid
            // of the baked rill relief (tools/make_rill_map.py, 0.5 or 0.25 m, zero on the flat yard and apron) and the
            // relief is added, so silhouettes and shadows carry the dissection instead of only the shading.
            int hn = n;
            string geoPath = Path.Combine(dir, "relief_geo.r16");
            if (!low && hRange > 1f && Math.Abs(res - 1.0) < 1e-6 && n == 513 && off == (srcN - n) / 2 && File.Exists(geoPath))
            {
                byte[] geo = File.ReadAllBytes(geoPath);
                int gm = (int)Math.Round(Math.Sqrt(geo.Length / 2.0));
                int f = (gm - 1) / (n - 1);
                if (gm * gm * 2 == geo.Length && f >= 2 && f <= 4 && (f & (f - 1)) == 0 && (n - 1) * f + 1 == gm)
                {
                    int cur = n;
                    for (; cur < gm; cur = 2 * cur - 1) heights = Upsample2x(heights, cur);
                    AddRelief(heights, gm, geo, 1f / hRange);
                    hn = gm;
                }
            }

            // Keep the full relief grid for physics and world queries. Medium and High render at full source
            // resolution to preserve the original terrain appearance; only Low uses a smaller render grid.
            var td = new TerrainData();
            _owned.Add(td);
            td.heightmapResolution = hn;
            td.size = new Vector3(sizeM, hRange, sizeM);
            td.SetHeights(0, 0, heights);
            _groundData = td;
            _groundHeights = heights;

            int renderRes = TerrainRenderResolution(SimConfig.Current.Quality, hn);
            var renderData = new TerrainData();
            _owned.Add(renderData);
            renderData.heightmapResolution = renderRes;
            renderData.size = td.size;
            renderData.SetHeights(0, 0, DownsampleHeights(heights, renderRes));
            int alphaRes = Mathf.Clamp(Mathf.NextPowerOfTwo((int)sizeM), 256, 1024);
            renderData.alphamapResolution = alphaRes;
            renderData.baseMapResolution = 512;

            var wa = WorldAssets.Instance;
            if (wa != null)
            {
                // Keep <= 4 TerrainLayers so Unity NEVER invokes a 2nd Terrain AddPass (cuts terrain tris & draws in half!).
                renderData.terrainLayers = new[] { wa.Drivable, wa.Scree, wa.Sandstone, wa.Grass };
                BaseLayers = renderData.terrainLayers;
                Paint(renderData, td, dir, n, off, srcN, res, SpawnXZ(sc), sizeM);
            }

            var go = Terrain.CreateTerrainGameObject(renderData);
            go.name = "Terrain_" + w.Site;
            go.transform.SetParent(transform, false);
            float half = sizeM / 2f;
            // Sample (r, c) is at x = c*res - size/2, y = r*res - size/2 (local aeqd). Heights relative to the tile centre.
            go.transform.position = new Vector3(-half, (float)(Meta.MinH - Meta.CenterH), -half);
            Terrain = go.GetComponent<Terrain>();
            _terrainPixelError = Rover.Sim.SimBootstrap.TerrainPixelError(SimConfig.Current.Quality, renderRes <= 513, renderRes > 513);
            Terrain.heightmapPixelError = _terrainPixelError;
            Terrain.basemapDistance = 400;
            // Instanced GPU terrain (DrumhellerTerrain.shader computes normals directly from _TerrainHeightmapTexture
            // central differences, so standalone builds stay 140+ FPS with zero stripped-normalmap issues).
            Terrain.drawInstanced = true;
            if (wa != null && wa.TerrainMaterial != null)
            {
                _terrainMat = new Material(wa.TerrainMaterial);
                _owned.Add(_terrainMat);
                Terrain.materialTemplate = _terrainMat;
            }
            if (Terrain.materialTemplate == null)
            {
                var sh = Shader.Find("Rover/DrumhellerTerrain") ?? Shader.Find("Universal Render Pipeline/Terrain/Lit");
                if (sh != null) { _terrainMat = new Material(sh); _owned.Add(_terrainMat); Terrain.materialTemplate = _terrainMat; }
            }
            _terrainSizeM = sizeM;
            _terrainHRange = hRange;
            BakeMacroMap(td, sc, sizeM, hRange);
            if (_terrainMat != null)
            {
                _terrainMat.SetVector("_TerrainParams", new Vector4(-half, -half, 1f / sizeM, 0f));
                if (_macroMap != null) _terrainMat.SetTexture("_MacroMap", _macroMap);
                LoadFlowMap(dir);
                LoadRillMap(dir);
                BakeTrackMap(sc);
            }
            ApplyTerrainMaterialQuality(SimConfig.Current.Quality);
            var tc = go.GetComponent<TerrainCollider>();
            tc.terrainData = _groundData;
            tc.sharedMaterial = _surface;
            Debug.Log($"[World] terrain render grid={Terrain.terrainData.heightmapResolution}, collision grid={tc.terrainData.heightmapResolution}, quality={Rover.Sim.SimBootstrap.NormalizeQuality(SimConfig.Current.Quality)}");
            go.layer = GroundLayer;
            Ground = go;
        }

        /// <summary>Heightmap resolution used for drawing; the terrain collider and queries always retain full detail.</summary>
        static int TerrainRenderResolution(string quality, int sourceResolution)
        {
            int target = Rover.Sim.SimBootstrap.NormalizeQuality(quality) switch
            {
                "low" => 257,
                _ => sourceResolution,
            };
            return Mathf.Min(sourceResolution, target);
        }

        /// <summary>Low-pass filter while reducing relief samples so sub-pixel rills do not alias into the render mesh.</summary>
        static float[,] DownsampleHeights(float[,] source, int targetResolution)
        {
            int sourceResolution = source.GetLength(0);
            if (sourceResolution == targetResolution) return source;
            int scale = (sourceResolution - 1) / (targetResolution - 1);
            var result = new float[targetResolution, targetResolution];
            int radius = Mathf.Max(1, scale);
            for (int y = 0; y < targetResolution; y++)
            for (int x = 0; x < targetResolution; x++)
            {
                int sy = y * scale, sx = x * scale;
                float total = 0f, weightSum = 0f;
                for (int oy = -radius + 1; oy < radius; oy++)
                for (int ox = -radius + 1; ox < radius; ox++)
                {
                    float weight = (radius - Mathf.Abs(ox)) * (radius - Mathf.Abs(oy));
                    int iy = Mathf.Clamp(sy + oy, 0, sourceResolution - 1);
                    int ix = Mathf.Clamp(sx + ox, 0, sourceResolution - 1);
                    total += source[iy, ix] * weight;
                    weightSum += weight;
                }
                result[y, x] = total / weightSum;
            }
            return result;
        }

        /// <summary>Adjusts render mesh density at runtime without changing the high-resolution collider data.</summary>
        public void ApplyRenderQuality(string quality)
        {
            if (Terrain == null || Terrain.terrainData == null || _groundData == null || _groundHeights == null) return;
            var renderData = Terrain.terrainData;
            int renderRes = TerrainRenderResolution(quality, _groundData.heightmapResolution);
            if (renderData.heightmapResolution != renderRes)
            {
                renderData.heightmapResolution = renderRes;
                renderData.SetHeights(0, 0, DownsampleHeights(_groundHeights, renderRes));
                Terrain.Flush();
            }
            _terrainPixelError = Rover.Sim.SimBootstrap.TerrainPixelError(quality, renderRes <= 513, renderRes > 513);
            Terrain.heightmapPixelError = _terrainPixelError;
            ApplyTerrainMaterialQuality(quality);
        }

        void ApplyTerrainMaterialQuality(string quality)
        {
            if (Terrain == null || _terrainMat == null) return;
            // Keep the original detailed look for Medium/High. Low and rover sensor cameras use the inexpensive
            // surface branch; the desktop viewer retains per-pixel rill, strata, track and procedural detail.
            _terrainLite = Rover.Sim.SimBootstrap.NormalizeQuality(quality) == "low" ? 1f : 0f;
            _terrainMat.SetFloat("_TerrainLite", _terrainLite);
            Terrain.materialTemplate = _terrainMat;
        }

        /// <summary>
        /// Vehicle and rover tracks on the apron, baked into a 2048 x 2048 RGBA map over the central 256 m (12.5 cm a
        /// texel): a few service-vehicle paths (paired ruts 1.7 m apart, 0.35 m wide) wandering across the site and
        /// a few rover runs near the yard (0.8 m gauge, 0.16 m wide). Tracks only print on gentle ground off the grass.
        /// The terrain shader reads it as compacted, darker, smoother ground with a few centimetres of rut relief.
        /// Visual only: the collider keeps the survey heights.
        /// </summary>
        void BakeTrackMap(ScenarioData sc)
        {
            const int R = 2048;
            const float SizeM = 256f, Px = SizeM / R;
            Vector2 spawn = sc != null ? SpawnXZ(sc) : Vector2.zero;
            Vector2 origin = spawn - new Vector2(SizeM * 0.5f, SizeM * 0.5f);
            // RGBA: R rut mask, G position across the rut (0 = left edge, 255 = right edge), B/A cos/sin of the
            // along-track phase (0.5 m period) so the shader can draw tread lugs finer than a texel.
            var map = new Color32[R * R];
            var rng = new System.Random((sc?.Seed ?? 1) * 7 + 3);

            void Stamp(Vector2 p, Vector2 dir, float alongM, float radiusM, float strength)
            {
                int cx = Mathf.FloorToInt((p.x - origin.x) / Px), cy = Mathf.FloorToInt((p.y - origin.y) / Px);
                int rr = Mathf.CeilToInt(radiusM / Px) + 1;
                var perp = new Vector2(-dir.y, dir.x);
                for (int y = cy - rr; y <= cy + rr; y++)
                for (int x = cx - rr; x <= cx + rr; x++)
                {
                    if ((uint)x >= R || (uint)y >= R) continue;
                    var off = new Vector2((x + 0.5f) * Px + origin.x - p.x, (y + 0.5f) * Px + origin.y - p.y);
                    float d = off.magnitude;
                    float v = Mathf.Clamp01((radiusM - d) / (Px * 0.6f) + 0.5f) * strength;
                    byte b = (byte)Mathf.RoundToInt(v * 255f);
                    ref Color32 c = ref map[y * R + x];
                    if (b <= c.r) continue;
                    float across = Mathf.Clamp(Vector2.Dot(off, perp) / radiusM, -1f, 1f);
                    float ph = (alongM + Vector2.Dot(off, dir)) / 0.5f * 2f * Mathf.PI;
                    c = new Color32(b, (byte)Mathf.RoundToInt((across * 0.5f + 0.5f) * 255f),
                                    (byte)Mathf.RoundToInt((Mathf.Cos(ph) * 0.5f + 0.5f) * 255f),
                                    (byte)Mathf.RoundToInt((Mathf.Sin(ph) * 0.5f + 0.5f) * 255f));
                }
            }

            void Drive(Vector2 start, Vector2 target, float lengthM, float gauge, float width, float strength, float wander)
            {
                var pos = start;
                float heading = Mathf.Atan2(target.y - start.y, target.x - start.x);
                float seed = (float)rng.NextDouble() * 100f;
                for (float t = 0; t < lengthM; t += 0.1f)
                {
                    float want = Mathf.Atan2(target.y - pos.y, target.x - pos.x);
                    heading = Mathf.LerpAngle(heading * Mathf.Rad2Deg, want * Mathf.Rad2Deg, 0.004f) * Mathf.Deg2Rad
                            + (Mathf.PerlinNoise(t * 0.02f, seed) - 0.5f) * wander;
                    var dir = new Vector2(Mathf.Cos(heading), Mathf.Sin(heading));
                    pos += dir * 0.1f;
                    if ((pos - target).sqrMagnitude < 4f) target = spawn + Random2(rng, 90f);
                    if (SlopeDeg(pos.x, pos.y) > 9f || GrassWeightAt(pos.x, pos.y) > 0.25f) continue;
                    var perp = new Vector2(-dir.y, dir.x) * (gauge * 0.5f);
                    // Ruts fade in and out (dust, firmer patches) along the path.
                    float s = strength * Mathf.Lerp(0.45f, 1f, Mathf.PerlinNoise(t * 0.05f, seed + 7f));
                    Stamp(pos + perp, dir, t, width * 0.5f, s);
                    Stamp(pos - perp, dir, t, width * 0.5f, s);
                }
            }

            // A few distinct tracks, as on the site apron (more crossed into a web once the ruts were visible).
            for (int i = 0; i < 2; i++)
            {
                var a0 = spawn + Random2(rng, 1f).normalized * 125f;
                Drive(a0, spawn + Random2(rng, 18f), 420f, 1.7f, 0.35f, (float)rng.NextDouble() * 0.4f + 0.5f, 0.012f);
            }
            for (int i = 0; i < 3; i++)
                Drive(spawn + Random2(rng, 3f), spawn + Random2(rng, 40f), 90f, 0.8f, 0.16f, 0.6f, 0.012f);

            int lit = 0; foreach (var v in map) if (v.r > 64) lit++;
            Debug.Log($"[WorldBuilder] track map: {lit * Px * Px:F0} m2 of ruts");
            var tex = new Texture2D(R, R, TextureFormat.RGBA32, true, true);
            tex.SetPixelData(map, 0);
            tex.wrapMode = TextureWrapMode.Clamp;
            tex.filterMode = FilterMode.Bilinear;
            tex.Apply(true, true);
            _owned.Add(tex);
            _terrainMat.SetTexture("_TrackMap", tex);
            _terrainMat.SetVector("_TrackParams", new Vector4(origin.x, origin.y, 1f / SizeM, 1f));
        }

        static Vector2 Random2(System.Random rng, float r)
        {
            float a = (float)(rng.NextDouble() * 2.0 * System.Math.PI), d = r * Mathf.Sqrt((float)rng.NextDouble());
            return new Vector2(Mathf.Cos(a) * d, Mathf.Sin(a) * d);
        }

        /// <summary>
        /// flow.png from tools/make_surface_maps.py: the central 1024 m of the tile at 1 m (downslope direction, flow
        /// accumulation, slope). Drives the flow-aligned rill detail in the terrain shader; without it rills are off.
        /// </summary>
        // Side of the square around the tile centre that tools/make_rill_map.py bakes (its --window).
        const float RillWindowM = 512f;

        /// <summary>Runoff-eroded rill relief for the terrain shader (tools/make_rill_map.py). Visual only.</summary>
        void LoadRillMap(string dir)
        {
            string path = Path.Combine(dir, "rill.png");
            if (!File.Exists(path)) { _terrainMat.SetVector("_RillParams", Vector4.zero); return; }
            var tex = new Texture2D(2, 2, TextureFormat.RGBA32, true, true);
            tex.LoadImage(File.ReadAllBytes(path));
            tex.wrapMode = TextureWrapMode.Clamp;
            tex.filterMode = FilterMode.Trilinear;
            tex.anisoLevel = 4;
            tex.Apply(true, true);
            _owned.Add(tex);
            _terrainMat.SetTexture("_RillMap", tex);
            _terrainMat.SetVector("_RillParams", new Vector4(-RillWindowM * 0.5f, -RillWindowM * 0.5f, 1f / RillWindowM, 1f));
        }

        void LoadFlowMap(string dir)
        {
            string path = Path.Combine(dir, "flow.png");
            if (!File.Exists(path)) { _terrainMat.SetVector("_FlowParams", new Vector4(-512, -512, 1f / 1024f, 0)); return; }
            var tex = new Texture2D(2, 2, TextureFormat.RGBA32, true, true);
            tex.LoadImage(File.ReadAllBytes(path));
            tex.wrapMode = TextureWrapMode.Clamp;
            tex.filterMode = FilterMode.Bilinear;
            tex.Apply(true, true);
            _owned.Add(tex);
            float size = tex.width;
            _terrainMat.SetTexture("_FlowMap", tex);
            _terrainMat.SetVector("_FlowParams", new Vector4(-size * 0.5f, -size * 0.5f, 1f / size, 1f));
        }

        /// <summary>
        /// Bakes a 512x512 RGBA MacroMap for DrumhellerTerrain.shader:
        /// R = Heightmap ray-marched far sun shadow, G = Multi-scale hydraulic cavity AO,
        /// B = Prairie vegetation turf mask, A = Alkali crust & compacted rover wheel tracks.
        /// </summary>
        void BakeMacroMap(TerrainData td, ScenarioData sc, float sizeM, float hRange)
        {
            const int res = 512;
            _macroRes = res;
            _macroSizeM = sizeM;
            _macroHeights = new float[res, res];
            _macroPixels = new Color32[res * res];
            float half = sizeM * 0.5f;
            Vector2 spawn = sc != null ? SpawnXZ(sc) : Vector2.zero;

            for (int y = 0; y < res; y++)
            for (int x = 0; x < res; x++)
            {
                float u = (x + 0.5f) / res;
                float v = (y + 0.5f) / res;
                _macroHeights[y, x] = td.GetInterpolatedHeight(u, v) / Mathf.Max(0.01f, hRange);
            }

            float cellM = sizeM / res;
            int rNear = Mathf.Max(1, Mathf.RoundToInt(3.5f / cellM));
            int rFar = Mathf.Max(2, Mathf.RoundToInt(11.0f / cellM));

            for (int y = 0; y < res; y++)
            for (int x = 0; x < res; x++)
            {
                float h0 = _macroHeights[y, x] * hRange;
                // Multi-scale hydraulic cavity AO: compare local height against 8-point rings at 3.5 m and 11 m.
                float sumNear = 0f, sumFar = 0f;
                for (int d = 0; d < 8; d++)
                {
                    int dx = d == 0 || d == 4 ? 0 : (d < 4 ? 1 : -1);
                    int dy = d == 2 || d == 6 ? 0 : (d > 2 && d < 6 ? -1 : 1);
                    sumNear += _macroHeights[Mathf.Clamp(y + dy * rNear, 0, res - 1), Mathf.Clamp(x + dx * rNear, 0, res - 1)] * hRange;
                    sumFar  += _macroHeights[Mathf.Clamp(y + dy * rFar, 0, res - 1),  Mathf.Clamp(x + dx * rFar, 0, res - 1)] * hRange;
                }
                float diff = (h0 - sumNear * 0.125f) * 0.55f + (h0 - sumFar * 0.125f) * 0.45f;
                float cavAO = Mathf.Clamp01(0.72f + diff * 0.18f);

                float wx = (x + 0.5f) / res * sizeM - half;
                float wz = (y + 0.5f) / res * sizeM - half;
                float gw = _grassWeights != null ? GrassWeightAt(wx, wz) : 0f;
                // Keep the inner ~11 m yard apron pure bentonite clay + pebbles (zero green stain under the rover).
                float spawnDist = Vector2.Distance(new Vector2(wx, wz), spawn);
                gw *= Smooth(11.0f, 17.0f, spawnDist);

                // Alkali desiccation crust variation.
                float crust = 0.50f + (Mathf.PerlinNoise(wx * 0.045f + 5.1f, wz * 0.045f + 8.3f) - 0.5f) * 0.55f;
                float trackCrust = Mathf.Clamp01(crust);

                _macroPixels[y * res + x] = new Color32(
                    255, // R filled by ApplyShaderEnvironment raymarch
                    (byte)Mathf.Clamp(Mathf.RoundToInt(cavAO * 255f), 0, 255),
                    (byte)Mathf.Clamp(Mathf.RoundToInt(gw * 255f), 0, 255),
                    (byte)Mathf.Clamp(Mathf.RoundToInt(trackCrust * 255f), 0, 255));
            }

            _macroMap = new Texture2D(res, res, TextureFormat.RGBA32, false, true);
            _macroMap.wrapMode = TextureWrapMode.Clamp;
            _macroMap.filterMode = FilterMode.Bilinear;
            _owned.Add(_macroMap);
            // Upload with neutral far shadows (R = 255). ScenarioManager runs EnvironmentController.Apply right after
            // World.Build, which raymarches the exact NOAA sun once (no wasted default-sun raymarch here).
            _macroMap.SetPixels32(_macroPixels);
            _macroMap.Apply(false, false);
        }

        /// <summary>Updates ray-marched far terrain sun shadows, wetness, and aerial haze on the DrumhellerTerrain shader.</summary>
        public void ApplyShaderEnvironment(Vector3 sunForward, float wetness, Color hazeColor)
        {
            if (_terrainMat != null)
            {
                _terrainMat.SetFloat("_Wetness", Mathf.Clamp01(wetness));
                _terrainMat.SetColor("_HazeColor", hazeColor);
            }
            if (_macroMap == null || _macroHeights == null || _macroPixels == null) return;

            // Light travels along sunForward; raymarch TOWARD the sun (-sunForward).
            // Orientation: macro texel (x, y) = world (X, Z) = terrain UV (u, v) (row y = +Z north), exactly how the
            // shader samples it: terrainUV = (posWS.xz - origin) / size. So a world step (dX, dZ) is a texel step (dX, dZ).
            Vector3 toSun = -sunForward.normalized;
            if (toSun.y <= 0.01f)
            {
                // Sun at/below the horizon: no direct light anywhere; leave far shadows neutral.
                for (int i = 0; i < _macroPixels.Length; i++) { var q = _macroPixels[i]; q.r = 255; _macroPixels[i] = q; }
                _macroMap.SetPixels32(_macroPixels);
                _macroMap.Apply(false, false);
                return;
            }
            Vector2 horiz = new Vector2(toSun.x, toSun.z);
            float hMag = horiz.magnitude;
            if (hMag > 1e-4f) horiz /= hMag; else horiz = new Vector2(0, 1);
            float tanElev = toSun.y / Mathf.Max(0.02f, hMag);

            int res = _macroRes;
            float cellM = _terrainSizeM / res;
            float invHR = 1f / Mathf.Max(0.01f, _terrainHRange);
            // Self-shadow bias (~0.35 m + texel slope) so sunlit flats/benches never pick up speckled acne.
            float startBias = (0.35f + cellM * 0.5f * tanElev) * invHR;
            // Penumbra width grows with distance to the occluder (~0.8 m at 10 m, ~9 m at 400 m).
            const int Steps = 80;

            for (int y = 0; y < res; y++)
            for (int x = 0; x < res; x++)
            {
                float hStart = _macroHeights[y, x] + startBias;
                float lit = 1.0f;
                float fx = x, fy = y;
                float travelled = 0f; // texels
                float stepCells = 0.75f;
                for (int step = 0; step < Steps; step++)
                {
                    fx += horiz.x * stepCells;
                    fy += horiz.y * stepCells;
                    travelled += stepCells;
                    stepCells *= 1.045f; // geometric steps: 0.75 texel near contact -> ~25 texels at step 80 (~550 texels = 550 m reach)
                    if (fx < 0f || fx > res - 1 || fy < 0f || fy > res - 1) break;
                    float rayH = hStart + travelled * cellM * tanElev * invHR;
                    if (rayH > 1.02f) break; // above every peak on the tile
                    float terrainH = SampleMacroHeight(fx, fy);
                    float occ = (terrainH - rayH) * _terrainHRange; // metres the terrain pokes above the ray
                    if (occ > 0f)
                    {
                        // Only terrain that actually pokes above the ray darkens: sunlit flats stay exactly 1.0.
                        float penumbraM = 0.6f + travelled * cellM * 0.022f;
                        float shadow = Mathf.Clamp01(1f - occ / penumbraM);
                        if (shadow < lit) lit = shadow;
                        if (lit <= 0.02f) { lit = 0f; break; }
                    }
                }
                var px = _macroPixels[y * res + x];
                px.r = (byte)Mathf.Clamp(Mathf.RoundToInt(lit * 255f), 0, 255);
                _macroPixels[y * res + x] = px;
            }
            _macroMap.SetPixels32(_macroPixels);
            _macroMap.Apply(false, false);
        }

        float SampleMacroHeight(float fx, float fy)
        {
            int x0 = (int)fx, y0 = (int)fy;
            int x1 = Mathf.Min(x0 + 1, _macroRes - 1), y1 = Mathf.Min(y0 + 1, _macroRes - 1);
            float tx = fx - x0, ty = fy - y0;
            float a = Mathf.Lerp(_macroHeights[y0, x0], _macroHeights[y0, x1], tx);
            float b = Mathf.Lerp(_macroHeights[y1, x0], _macroHeights[y1, x1], tx);
            return Mathf.Lerp(a, b, ty);
        }

        static float[,] LoadPngChannel(string path, int outN, float f0, float span, int channel = 0)
        {
            if (!File.Exists(path)) return null;
            var tex = new Texture2D(2, 2, TextureFormat.R8, false, true);
            tex.LoadImage(File.ReadAllBytes(path));
            var res = new float[outN, outN];
            // PNG rows are north-up; LoadImage puts v=0 at the bottom (south), matching row 0 = south.
            for (int y = 0; y < outN; y++)
            for (int x = 0; x < outN; x++)
            {
                float u = f0 + (x + 0.5f) / outN * span, v = f0 + (y + 0.5f) / outN * span;
                res[y, x] = tex.GetPixelBilinear(u, v)[channel];
            }
            Destroy(tex);
            return res;
        }

        /// <summary>Adds a relief grid (uint16 LE, row 0 = south, metres = v / 65535 * 8 - 4) to normalised heights.</summary>
        static void AddRelief(float[,] h, int m, byte[] relief, float invRange)
        {
            for (int r = 0; r < m; r++)
            for (int c = 0; c < m; c++)
            {
                int i = (r * m + c) * 2;
                float dm = (relief[i] | (relief[i + 1] << 8)) / 65535f * 8f - 4f;
                h[r, c] = Mathf.Clamp01(h[r, c] + dm * invRange);
            }
        }

        /// <summary>2x Catmull-Rom upsample of a square height grid (even samples keep the source values).</summary>
        static float[,] Upsample2x(float[,] src, int n)
        {
            int m = 2 * n - 1;
            float Mid(float a, float b, float c, float d) => (-a + 9f * b + 9f * c - d) * 0.0625f;
            var rows = new float[n, m];
            for (int r = 0; r < n; r++)
            for (int c = 0; c < m; c++)
            {
                int k = c >> 1;
                rows[r, c] = (c & 1) == 0 ? src[r, k]
                    : Mid(src[r, Math.Max(0, k - 1)], src[r, k], src[r, Math.Min(n - 1, k + 1)], src[r, Math.Min(n - 1, k + 2)]);
            }
            var outH = new float[m, m];
            for (int r = 0; r < m; r++)
            {
                int k = r >> 1;
                for (int c = 0; c < m; c++)
                {
                    outH[r, c] = (r & 1) == 0 ? rows[k, c]
                        : Mid(rows[Math.Max(0, k - 1), c], rows[k, c], rows[Math.Min(n - 1, k + 1), c], rows[Math.Min(n - 1, k + 2), c]);
                }
            }
            return outH;
        }

        void Paint(TerrainData renderData, TerrainData sourceData, string dir, int n, int off, int srcN, double res, Vector2 spawn, float sizeM)
        {
            int a = renderData.alphamapResolution;
            // Sample source maps (2049 grid) into the alpha grid, scaled to the cropped window.
            float span = (float)(n - 1) / (srcN - 1);
            float f0 = off / (float)(srcN - 1);
            var slope = LoadPngChannel(Path.Combine(dir, "slope.png"), a, f0, span);
            var curv = LoadPngChannel(Path.Combine(dir, "curvature.png"), a, f0, span);
            var canopy = LoadPngChannel(Path.Combine(dir, "canopy.png"), a, f0, span);
            var flowAcc = LoadPngChannel(Path.Combine(dir, "flow.png"), a, f0, span, 2); // log10(catchment m2) / 5
            var maps = new float[a, a, 4];
            float hRange = (float)(Meta.MaxH - Meta.MinH);
            for (int y = 0; y < a; y++)
            for (int x = 0; x < a; x++)
            {
                float u = (x + 0.5f) / a, v = (y + 0.5f) / a;
                float hNorm = sourceData.GetInterpolatedHeight(u, v) / hRange;
                float h = (float)Meta.MinH + hNorm * hRange;
                float sDeg = slope != null ? slope[y, x] * 90f : sourceData.GetSteepness(u, v);
                float cv = curv != null ? (curv[y, x] * 255f - 128f) / 635f : 0f;
                float can = canopy != null ? canopy[y, x] * 255f * 0.05f : 0f;
                float noise = Mathf.PerlinNoise(x * 0.07f + 13.1f, y * 0.07f + 7.7f);
                float noise2 = Mathf.PerlinNoise(x * 0.013f + 3.3f, y * 0.013f + 91.1f);

                float sDegLive = sourceData.GetSteepness(u, v);
                float sEff = Mathf.Max(sDeg, sDegLive);
                float steep = Mathf.SmoothStep(0, 1, Mathf.InverseLerp(13f, 23f, sEff));
                float mid = Mathf.InverseLerp(7f, 17f, sEff) * (1 - steep);
                float scree = Mathf.Clamp01(mid * (0.70f + Mathf.Clamp01(-cv * 6f)) + Mathf.Clamp01(-cv * 3f) * 0.30f * (1 - steep));
                float flat = Mathf.Clamp01(1 - steep - scree);
                float vegCan = can > 0.10f && can < 2.2f ? Mathf.InverseLerp(0.10f, 0.70f, can) : 0f;
                float mesaCap = Mathf.InverseLerp((float)Meta.CenterH + 4.5f, (float)Meta.CenterH + 13f, h) * Mathf.InverseLerp(22f, 10f, sEff) * (0.72f + 0.28f * noise);
                // Prairie grass belts strictly on hilltops, canopy zones, and outer hill-toe belts (keep flat yard pure clay!).
                float toeBelt = Mathf.InverseLerp(4.5f, 11.5f, sEff) * Mathf.InverseLerp(19f, 11.5f, sEff) * (0.50f + 0.50f * noise);
                float grassy = Mathf.Clamp01(vegCan * (0.60f + 0.40f * noise) + Mathf.Clamp01((noise2 - 0.64f) * 2.2f) + toeBelt * 0.55f) * Mathf.InverseLerp(18f, 6f, sEff) * 0.72f;
                // Ridge crests and convex shoulders keep their sod (the bare faces are the steep, actively eroding
                // flanks), as on the hills around the site.
                float ridgeCap = Mathf.Clamp01(cv * 25f) * Mathf.InverseLerp(30f, 15f, sEff)
                               * Mathf.InverseLerp((float)Meta.CenterH + 2.5f, (float)Meta.CenterH + 7f, h) * (0.55f + 0.45f * noise);
                // Runoff keeps gully floors and slope toes moist: grass and sage climb into them (site photos).
                float gully = flowAcc != null ? Mathf.InverseLerp(0.42f, 0.62f, flowAcc[y, x]) * Mathf.InverseLerp(28f, 12f, sEff) * (0.6f + 0.4f * noise) : 0f;
                // Benches and the lower hill slopes above the apron carry a broken grass mantle (40-70% in the site
                // photos); only the steep eroding faces are bare. Judged on the 1 m DEM slope, not the rilled mesh.
                float bench = Mathf.InverseLerp((float)Meta.CenterH + 2.0f, (float)Meta.CenterH + 5.0f, h)
                            * Mathf.InverseLerp(24f, 12f, sDeg)
                            * Mathf.Clamp01((noise * 0.6f + noise2 * 0.4f - 0.30f) * 2.2f);
                float grass = Mathf.Clamp01(flat * grassy + mesaCap * 0.92f + ridgeCap * 0.85f + gully * 0.8f + bench * 0.7f);
                // Keep the ~11 m drivable clay yard around spawn free of turf (this also steers shrub/grass scatter);
                // the natural prairie belts resume from ~17 m out. Previously only the macro mask was cleared (and that
                // with a broken Mathf.SmoothStep), so this grass splat showed through under the rover.
                float pwx = u * sizeM - sizeM * 0.5f, pwz = v * sizeM - sizeM * 0.5f;
                float yard = Smooth(11f, 17f, Vector2.Distance(new Vector2(pwx, pwz), spawn));
                grass *= yard;
                float clay = Mathf.Clamp01(flat * (1 - grassy) * (1 - mesaCap * 0.90f));
                clay = Mathf.Max(clay, flat * (1f - yard));
                float sand = steep * Mathf.Clamp01(1 - mesaCap * 0.85f - ridgeCap * 0.7f - gully * 0.6f);
                scree *= (1 - mesaCap * 0.75f);
                float sum = clay + scree + sand + grass + 1e-5f;
                maps[y, x, 0] = clay / sum; maps[y, x, 1] = scree / sum;
                maps[y, x, 2] = sand / sum; maps[y, x, 3] = grass / sum;
            }
            renderData.SetAlphamaps(0, 0, maps);
            _canopy = canopy; _canopyRes = a;
            _grassWeights = new float[a, a];
            for (int y = 0; y < a; y++)
            for (int x = 0; x < a; x++)
                _grassWeights[y, x] = maps[y, x, 3];
        }

        float[,] _canopy; int _canopyRes;
        float[,] _grassWeights;

        float GrassWeightAt(float x, float z)
        {
            if (_grassWeights == null || Terrain == null) return 0f;
            var td = Terrain.terrainData; var p = Terrain.transform.position;
            int cx = Mathf.Clamp((int)((x - p.x) / td.size.x * _canopyRes), 0, _canopyRes - 1);
            int cz = Mathf.Clamp((int)((z - p.z) / td.size.z * _canopyRes), 0, _canopyRes - 1);
            return _grassWeights[cz, cx];
        }

        // ------------------------------------------------------------------ queries

        /// <summary>Ground height (Unity Y) at a horizontal position, ignoring props and the rover.</summary>
        public float GroundHeight(float x, float z)
        {
            if (Terrain != null && _groundData != null)
            {
                var p = Terrain.transform.position;
                float u = Mathf.Clamp01((x - p.x) / _groundData.size.x);
                float v = Mathf.Clamp01((z - p.z) / _groundData.size.z);
                return _groundData.GetInterpolatedHeight(u, v) + p.y;
            }
            return 0f;
        }

        public Vector3 GroundNormal(float x, float z)
        {
            if (Terrain == null) return Vector3.up;
            var td = _groundData != null ? _groundData : Terrain.terrainData;
            var p = Terrain.transform.position;
            return td.GetInterpolatedNormal((x - p.x) / td.size.x, (z - p.z) / td.size.z);
        }

        float SlopeDeg(float x, float z) => Vector3.Angle(GroundNormal(x, z), Vector3.up);

        float CanopyAt(float x, float z)
        {
            if (_canopy == null || Terrain == null) return 0;
            var td = Terrain.terrainData; var p = Terrain.transform.position;
            int cx = Mathf.Clamp((int)((x - p.x) / td.size.x * _canopyRes), 0, _canopyRes - 1);
            int cz = Mathf.Clamp((int)((z - p.z) / td.size.z * _canopyRes), 0, _canopyRes - 1);
            return _canopy[cz, cx] * 255f * 0.05f;
        }

        // ------------------------------------------------------------------ scatter

        void Scatter(ScenarioData sc, int seed)
        {
            var wa = WorldAssets.Instance;
            if (wa == null) return;
            var s = sc.Scatter;
            ScatterRoot = new GameObject("Scatter").transform;
            ScatterRoot.SetParent(transform, false);
            var rng = new System.Random(seed * 7919 + s.Seed);
            float half = s.AreaM / 2f;
            float ha = s.AreaM * s.AreaM / 10000f;
            Vector2 spawn = SpawnXZ(sc);
            var keepClear = new System.Collections.Generic.List<Vector2> { spawn };
            foreach (var o in sc.Objects)
                if (ScenarioManager.TryObjectXZ(o, out var p)) keepClear.Add(p);

            bool Clear(Vector2 p, float extra)
            {
                foreach (var k in keepClear) if ((p - k).sqrMagnitude < (s.ClearRadiusM + extra) * (s.ClearRadiusM + extra)) return false;
                return true;
            }

            GameObject SpawnOne(GameObject[] set, Vector2 p, float minS, float maxS, bool sinkIn, bool plant)
            {
                float sc01 = (float)rng.NextDouble();
                var prefab = set[rng.Next(set.Length)];
                float yaw = (float)rng.NextDouble() * 360f;
                float tilt = (float)rng.NextDouble() * 25f;
                if (prefab == null || !Clear(p, plant ? 0 : maxS)) return null;
                float slope = SlopeDeg(p.x, p.y);
                if (plant && slope > 24f) return null;
                if (!plant && Terrain != null && slope > 30f) return null;
                float size = Mathf.Lerp(minS, maxS, sc01 * sc01);
                var go = Instantiate(prefab, ScatterRoot);
                go.transform.localScale = Vector3.one * size;
                float y = GroundHeight(p.x, p.y);
                var up = GroundNormal(p.x, p.y);
                go.transform.SetPositionAndRotation(new Vector3(p.x, y, p.y),
                    Quaternion.FromToRotation(Vector3.up, up) * Quaternion.Euler(plant ? 0 : tilt, yaw, 0));
                if (sinkIn)
                {
                    var rend = go.GetComponentInChildren<Renderer>();
                    if (rend != null) go.transform.position -= Vector3.up * rend.bounds.size.y * 0.18f;
                }
                go.isStatic = true;
                return go;
            }

            void PlaceClustered(GameObject[] set, int totalCount, int clusterMin, int clusterMax, float clusterRadius, float minS, float maxS, bool sinkIn, bool plant, bool preferGrass, bool preferSlopeToe, System.Action<GameObject, Vector2> onPlaced = null)
            {
                if (set == null || set.Length == 0 || totalCount <= 0) return;
                int placed = 0;
                int attempts = 0;
                int maxAttempts = totalCount * 6;
                while (placed < totalCount && attempts++ < maxAttempts)
                {
                    var center = new Vector2(spawn.x + (float)(rng.NextDouble() * 2 - 1) * half, spawn.y + (float)(rng.NextDouble() * 2 - 1) * half);
                    if (preferGrass && Terrain != null)
                    {
                        if ((center - spawn).sqrMagnitude < YardClearM * YardClearM) continue; // Keep the inner drivable yard clear clay + pebbles
                        float gw = GrassWeightAt(center.x, center.y);
                        if (gw < 0.14f && rng.NextDouble() > 0.03) continue;
                    }
                    if (preferSlopeToe && Terrain != null)
                    {
                        float sl = SlopeDeg(center.x, center.y);
                        if (sl < 5f && rng.NextDouble() > 0.25) continue;
                    }
                    int nInCluster = clusterMin + rng.Next(Mathf.Max(1, clusterMax - clusterMin + 1));
                    for (int k = 0; k < nInCluster && placed < totalCount; k++)
                    {
                        float r = clusterRadius * Mathf.Sqrt((float)rng.NextDouble());
                        float th = (float)(rng.NextDouble() * 2.0 * System.Math.PI);
                        var pt = center + new Vector2(Mathf.Cos(th) * r, Mathf.Sin(th) * r);
                        placed++;
                        if (preferGrass && (pt - spawn).sqrMagnitude < YardClearM * YardClearM) continue;
                        var spawned = SpawnOne(set, pt, minS, maxS, sinkIn, plant);
                        if (spawned != null) onPlaced?.Invoke(spawned, pt);
                    }
                }
            }

            // Clustered rubble cobbles (sandstone + rust-red ironstone) along aprons/toes + sparse yard stones.
            int cobbles = Mathf.RoundToInt(s.RocksPerHa * ha);
            PlaceClustered(wa.Cobbles, cobbles, 3, 7, 2.5f, 0.60f, 1.75f, true, false, false, true);
            // Boulders: singletons & pairs near hill toes.
            int boulders = Mathf.RoundToInt(s.BouldersPerHa * ha);
            PlaceClustered(wa.Boulders, boulders, 1, 2, 3.0f, 0.22f, 0.58f, true, false, false, true);
            // Dense foreground angular 8-tri pebbles, mud clods & rusty ironstone chips across the clay apron (circ2025_mm_butte!).
            if (wa.Pebbles != null && wa.Pebbles.Length > 0 && s.RocksPerHa > 0)
            {
                // 1) Foreground stones and clods inside 26 m radius (3-24 cm); the terrain shader adds the finer gravel.
                for (int i = 0; i < 1200; i++)
                {
                    // Mix organic clustered wash patches (60%) with scattered individual bentonite clods (40%).
                    float r = 1.4f + Mathf.Sqrt((float)rng.NextDouble()) * 25f;
                    float th = (float)(rng.NextDouble() * 2.0 * System.Math.PI);
                    var pt = spawn + new Vector2(Mathf.Cos(th) * r, Mathf.Sin(th) * r);
                    // Mild clustering pull using smooth Perlin so pebbles form natural rain-wash streaks
                    float wash = Mathf.PerlinNoise(pt.x * 0.22f + 4.1f, pt.y * 0.22f + 9.3f);
                    if (wash < 0.36f && rng.NextDouble() > 0.35) continue;
                    float sl = SlopeDeg(pt.x, pt.y);
                    if (sl > 30f) continue;
                    var prefab = wa.Pebbles[rng.Next(wa.Pebbles.Length)];
                    float sz = Mathf.Lerp(0.35f, 1.4f, (float)(rng.NextDouble() * rng.NextDouble()));
                    var go = Instantiate(prefab, ScatterRoot);
                    go.transform.localScale = new Vector3(sz, sz * (0.62f + (float)rng.NextDouble() * 0.25f), sz);
                    float y = GroundHeight(pt.x, pt.y);
                    // Lie nearly flat & sink ~30% into the clay (meshes are modelled with an embedded base).
                    go.transform.SetPositionAndRotation(new Vector3(pt.x, y - 0.005f * sz, pt.y),
                        Quaternion.FromToRotation(Vector3.up, GroundNormal(pt.x, pt.y)) * Quaternion.Euler((float)rng.NextDouble() * 7f, (float)rng.NextDouble() * 360f, (float)rng.NextDouble() * 5f));
                }
                // 2) Armor low foreground dirt mounds & slope toes with dense ironstone/shale rubble (circ2023_bentonite_rubble!).
                for (int i = 0; i < 2400; i++)
                {
                    float r = 6f + Mathf.Sqrt((float)rng.NextDouble()) * 42f;
                    float th = (float)(rng.NextDouble() * 2.0 * System.Math.PI);
                    var pt = spawn + new Vector2(Mathf.Cos(th) * r, Mathf.Sin(th) * r);
                    float sl = SlopeDeg(pt.x, pt.y);
                    if (sl < 6.5f || sl > 32f) continue;
                    var prefab = wa.Pebbles[rng.Next(wa.Pebbles.Length)];
                    float sz = Mathf.Lerp(0.95f, 2.60f, (float)(rng.NextDouble() * rng.NextDouble()));
                    var go = Instantiate(prefab, ScatterRoot);
                    go.transform.localScale = new Vector3(sz, sz * 0.70f, sz);
                    float y = GroundHeight(pt.x, pt.y);
                    go.transform.SetPositionAndRotation(new Vector3(pt.x, y - 0.007f * sz, pt.y),
                        Quaternion.FromToRotation(Vector3.up, GroundNormal(pt.x, pt.y)) * Quaternion.Euler((float)rng.NextDouble() * 12f, (float)rng.NextDouble() * 360f, 0));
                }
                PlaceClustered(wa.Pebbles, 1600, 14, 24, 3.0f, 0.85f, 2.20f, false, false, false, true);
            }
            // Silver sagebrush in clusters on the vegetated belts; each bush also thickens the grass around it.
            var bushes = new System.Collections.Generic.List<Vector2>();
            // Silver sage is the dominant shrub in the grass (0.5-1.2 m, site photos).
            // Bushes stay near their modelled size (scaling a bush scales its leaves too, and past ~1.4x the 2-5 cm
            // leaves read as broad cards); cover comes from more bushes instead.
            int shrubs = Mathf.Clamp(Mathf.RoundToInt(s.ShrubsPerHa * ha * 2.6f), 900, 2000);
            PlaceClustered(wa.Shrubs, shrubs, 4, 10, 4.5f, 0.8f, 1.4f, false, true, true, false, (go, at) => bushes.Add(at));
            if (wa.GrassClumps != null && wa.GrassClumps.Length > 0 && s.ShrubsPerHa > 0)
                PlantGrass(wa.GrassClumps, wa.GrassCard, spawn, keepClear, s.ClearRadiusM, bushes, seed);

            // Combine ALL Layer 10 (Scatter) visual meshes into spatial grid cells (24 m cells for crisp culling & near contact shadows).
            CombineScatterCells(ScatterRoot, 24f, spawn);
        }

        /// <summary>Macro cavity AO at a world position (0.72 = flat; lower in hollows where runoff lingers).</summary>
        float CavityAt(float wx, float wz)
        {
            if (_macroPixels == null || _macroRes <= 0 || _macroSizeM <= 0f) return 0.72f;
            int x = Mathf.Clamp(Mathf.FloorToInt((wx / _macroSizeM + 0.5f) * _macroRes), 0, _macroRes - 1);
            int y = Mathf.Clamp(Mathf.FloorToInt((wz / _macroSizeM + 0.5f) * _macroRes), 0, _macroRes - 1);
            return _macroPixels[y * _macroRes + x].g / 255f;
        }

        /// <summary>
        /// Prairie grass, drawn by <see cref="GrassField"/> (instanced clumps near, crossed cards far). Cover per
        /// 2 m patch follows the grass splat weight (belts, hill toes, mesa caps, canopy zones), clumps up at a 2-4 m
        /// scale, thickens around sagebrush, leaves a few sparse tufts on the bare apron, and stays off the spawn
        /// yard and task props.
        /// </summary>
        void PlantGrass(GameObject[] clumps, Material cardMat, Vector2 spawn, System.Collections.Generic.List<Vector2> keepClear,
                        float clearR, System.Collections.Generic.List<Vector2> bushes, int seed)
        {
            if (Terrain == null) return;
            // Clumps a..e: the wide ones (e, d) give the most cover per triangle, c adds variety; a and b are unused.
            var use = new System.Collections.Generic.List<GameObject>();
            foreach (var c in clumps) if (c != null && (c.name.EndsWith("_c") || c.name.EndsWith("_d") || c.name.EndsWith("_e"))) use.Add(c);
            if (use.Count == 0) use.AddRange(clumps);
            float[] share = use.Count == 3 ? new[] { 0.2f, 0.22f, 0.58f } : null;

            var nearBush = new System.Collections.Generic.HashSet<long>();
            foreach (var b in bushes)
            {
                int bx = Mathf.FloorToInt(b.x / 2f), bz = Mathf.FloorToInt(b.y / 2f);
                for (int dz = -1; dz <= 1; dz++)
                for (int dx = -1; dx <= 1; dx++) nearBush.Add(((long)(bx + dx) << 32) ^ (uint)(bz + dz));
            }
            int apronSeed = seed * 31 + 7;
            float Density(float wx, float wz)
            {
                var p = new Vector2(wx, wz);
                if ((p - spawn).sqrMagnitude < YardClearM * YardClearM) return 0f;
                foreach (var k in keepClear) if ((p - k).sqrMagnitude < clearR * clearR) return 0f;
                // Warp the lookup by a few metres so belt edges are ragged instead of following the mask contour.
                float wxw = wx + (Mathf.PerlinNoise(wx * 0.15f + 5.1f, wz * 0.15f + 2.2f) - 0.5f) * 8f;
                float wzw = wz + (Mathf.PerlinNoise(wx * 0.15f + 9.7f, wz * 0.15f + 6.3f) - 0.5f) * 8f;
                float gw = GrassWeightAt(wxw, wzw);
                // No grass on the steep bare walls.
                float slopeCut = Smooth(30f, 21f, SlopeDeg(wx, wz));
                if (slopeCut <= 0f) return 0f;
                if (gw < 0.08f)
                {
                    // Belt fringe: within ~8 m of a belt the sward thins out gradually into scattered tufts instead
                    // of stopping at the mask contour.
                    float fringe = 0f;
                    for (int d = 0; d < 6; d++)
                    {
                        float ang = d * 1.0472f + 0.4f;
                        float dx = Mathf.Cos(ang), dz = Mathf.Sin(ang);
                        fringe = Mathf.Max(fringe, GrassWeightAt(wxw + dx * 2.5f, wzw + dz * 2.5f),
                                           GrassWeightAt(wxw + dx * 5f, wzw + dz * 5f) * 0.65f,
                                           GrassWeightAt(wxw + dx * 8f, wzw + dz * 8f) * 0.35f);
                    }
                    // Bare apron: plants come in patches of a few to a dozen (1-3 m across) where water lingers, never
                    // as single tufts at even spacing. Patch centres sit on a jittered 6 m lattice; a lattice cell holds
                    // a patch with a probability raised along runoff lines and crack seams (warped ridged noise,
                    // 25-40 m apart), in loose colonies, in cavity-map hollows and toward a belt. Bentonite slopes
                    // above ~12 deg stay bare (only the belt fringe reaches onto them).
                    float flat = Smooth(14f, 8f, SlopeDeg(wx, wz));
                    float dens = 0f;
                    int ci = Mathf.FloorToInt(wx / 6f), cj = Mathf.FloorToInt(wz / 6f);
                    for (int dj = -1; dj <= 1; dj++)
                    for (int di = -1; di <= 1; di++)
                    {
                        int ii = ci + di, jj = cj + dj;
                        float Hash(float k) => Mathf.Abs(Mathf.Sin(ii * 12.9898f + jj * 78.233f + apronSeed + k * 4.1414f) * 43758.5453f) % 1f;
                        float cx = (ii + 0.15f + 0.7f * Hash(1f)) * 6f, cz = (jj + 0.15f + 0.7f * Hash(2f)) * 6f;
                        float colony = Mathf.PerlinNoise(cx * 0.09f + 31.7f, cz * 0.09f + 12.9f);
                        float lw = Mathf.PerlinNoise(cx * 0.021f + 3.3f, cz * 0.021f + 8.8f) * 9f;
                        float ridge = 1f - Mathf.Abs(2f * Mathf.PerlinNoise(cx * 0.034f + lw * 0.09f + 51.3f, cz * 0.034f - lw * 0.07f + 27.1f) - 1f);
                        float line = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(0.90f, 0.975f, ridge));
                        float wet = Mathf.InverseLerp(0.70f, 0.58f, CavityAt(cx, cz));
                        float pPatch = 0.015f + line * 0.45f + Mathf.Clamp01((colony - 0.70f) * 2.0f) + wet * 0.25f;
                        if (Hash(3f) >= pPatch) continue;
                        float r = Mathf.Lerp(1.0f, 3.0f, Hash(4f));
                        float d = Mathf.Sqrt((wx - cx) * (wx - cx) + (wz - cz) * (wz - cz));
                        dens = Mathf.Max(dens, Mathf.Lerp(3.5f, 8f, Hash(5f)) * Smooth(r + 0.6f, r * 0.3f, d));
                    }
                    // Belt edge: the sward thins over the last 2-4 m as a ragged band, not as scattered single tufts.
                    float edge = Smooth(0.22f, 0.6f, fringe) * 4f + gw * 6f;
                    return Mathf.Max(dens * flat, edge) * slopeCut;
                }
                float patch = Mathf.PerlinNoise(wx * 0.06f + 3.7f, wz * 0.06f + 1.3f);
                float clumpN = Mathf.PerlinNoise(wx * 0.38f + 11.1f, wz * 0.38f + 4.4f);
                float cover = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(0.08f, 0.55f, gw)) * (0.55f + 0.65f * patch)
                            * Mathf.Lerp(0.55f, 1.35f, clumpN);
                if (nearBush.Contains(((long)Mathf.FloorToInt(wx / 2f) << 32) ^ (uint)Mathf.FloorToInt(wz / 2f)))
                    cover = Mathf.Max(cover, 0.55f);
                // up to ~7 clumps/m2 plus filler tufts (0.5 m clumps overlap into a sward); thin cover (under ~2 clumps
                // per 2 m cell) is dropped, since lone clumps at even spacing read as scatter.
                float dens2 = cover * 28f;
                return dens2 * Smooth(0.9f, 2.2f, dens2) * slopeCut;
            }

            // Apron tufts range from small wiry ones to full clumps (half to full size); stands keep their size.
            float Stature(float wx, float wz)
            {
                if (GrassWeightAt(wx, wz) >= 0.08f) return 1f;
                float h2 = Mathf.Abs(Mathf.Sin(wx * 39.346f + wz * 11.135f + apronSeed) * 24634.6345f) % 1f;
                return Mathf.Lerp(0.5f, 1.0f, h2 * h2);
            }

            var field = Terrain.gameObject.AddComponent<GrassField>();
            field.Density = Density;
            field.Stature = Stature;
            field.Height = GroundHeight;
            field.Normal = GroundNormal;
            field.Init(use.ToArray(), share, cardMat, seed);
            // The terrain's thatch and litter layer follows the planted grass itself (same warped density and belt
            // fringe), so the ground inside a stand is straw and litter, not bare clay, and none shows outside it.
            if (_macroPixels != null && _macroMap != null && _macroSizeM > 0f)
            {
                int res = _macroRes;
                float halfM = _macroSizeM * 0.5f;
                var cov = new float[res * res];
                for (int y = 0; y < res; y++)
                for (int x = 0; x < res; x++)
                    cov[y * res + x] = Mathf.Clamp01(Density((x + 0.5f) / res * _macroSizeM - halfM, (y + 0.5f) / res * _macroSizeM - halfM) / 14f);
                // Two 3x3 box passes: the litter fades out over ~2 m instead of ending in a hard outline.
                var tmp = new float[res * res];
                for (int pass = 0; pass < 2; pass++)
                {
                    for (int y = 0; y < res; y++)
                    for (int x = 0; x < res; x++)
                    {
                        float sum = 0f;
                        for (int dy = -1; dy <= 1; dy++)
                        for (int dx = -1; dx <= 1; dx++)
                            sum += cov[Mathf.Clamp(y + dy, 0, res - 1) * res + Mathf.Clamp(x + dx, 0, res - 1)];
                        tmp[y * res + x] = sum / 9f;
                    }
                    (cov, tmp) = (tmp, cov);
                }
                for (int i = 0; i < cov.Length; i++)
                {
                    var px = _macroPixels[i];
                    px.b = (byte)Mathf.Clamp(Mathf.RoundToInt(cov[i] * 255f), 0, 255);
                    _macroPixels[i] = px;
                }
                _macroMap.SetPixels32(_macroPixels);
                _macroMap.Apply(false, false);
            }
            Rover.Sim.SimBootstrap.ApplyGrassQuality(field, SimConfig.Current.Quality);
        }

        void CombineScatterCells(Transform root, float cellSize, Vector2 spawn)
        {
            if (root == null) return;
            var groups = new System.Collections.Generic.Dictionary<(int cx, int cz, Material mat), System.Collections.Generic.List<CombineInstance>>();
            var toStrip = new System.Collections.Generic.List<GameObject>();
            var toDestroy = new System.Collections.Generic.List<GameObject>();

            for (int i = 0; i < root.childCount; i++)
            {
                var child = root.GetChild(i).gameObject;
                if (child.layer != 10) continue; // Keep boulders (shadow casters on Default) separate
                var mfs = child.GetComponentsInChildren<MeshFilter>();
                bool hasCol = child.GetComponentInChildren<Collider>() != null;
                int cx = Mathf.FloorToInt(child.transform.position.x / cellSize);
                int cz = Mathf.FloorToInt(child.transform.position.z / cellSize);
                bool added = false;

                foreach (var mf in mfs)
                {
                    var mr = mf.GetComponent<MeshRenderer>();
                    if (mf.sharedMesh == null || !mf.sharedMesh.isReadable || mr == null) continue;
                    var mesh = mf.sharedMesh;
                    var mats = mr.sharedMaterials;
                    var mtx = root.worldToLocalMatrix * mf.transform.localToWorldMatrix;
                    for (int sm = 0; sm < mesh.subMeshCount; sm++)
                    {
                        var mat = mats[Mathf.Min(sm, mats.Length - 1)];
                        if (mat == null) continue;
                        var key = (cx, cz, mat);
                        if (!groups.TryGetValue(key, out var list))
                        {
                            list = new System.Collections.Generic.List<CombineInstance>(32);
                            groups[key] = list;
                        }
                        list.Add(new CombineInstance { mesh = mesh, subMeshIndex = sm, transform = mtx });
                        added = true;
                    }
                }
                if (added)
                {
                    if (hasCol) toStrip.Add(child);
                    else toDestroy.Add(child);
                }
            }

            foreach (var go in toDestroy) Destroy(go);
            foreach (var go in toStrip)
            {
                foreach (var lod in go.GetComponentsInChildren<LODGroup>()) Destroy(lod);
                foreach (var mr in go.GetComponentsInChildren<MeshRenderer>()) Destroy(mr);
                foreach (var mf in go.GetComponentsInChildren<MeshFilter>()) Destroy(mf);
            }

            foreach (var kv in groups)
            {
                var chunk = new GameObject($"ScatterCell_{kv.Key.cx}_{kv.Key.cz}_{kv.Key.mat.name}");
                chunk.layer = 10;
                chunk.isStatic = true;
                chunk.transform.SetParent(root, false);
                var combined = new Mesh { indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
                combined.CombineMeshes(kv.Value.ToArray(), true, true);
                combined.RecalculateBounds();
                _owned.Add(combined);
                chunk.AddComponent<MeshFilter>().sharedMesh = combined;
                var mr = chunk.AddComponent<MeshRenderer>();
                mr.sharedMaterial = kv.Key.mat;
                // Cast crisp contact shadows on near rubble/clod chunks (< 24 m) & near sagebrush chunks (< 42 m)!
                Vector2 cellCenter = new Vector2((kv.Key.cx + 0.5f) * cellSize, (kv.Key.cz + 0.5f) * cellSize);
                float distToSpawn = Vector2.Distance(cellCenter, spawn);
                bool isSage = kv.Key.mat.name.Contains("Sagebrush");
                bool isRubble = kv.Key.mat.name.Contains("Rubble");
                bool castShadow = (isRubble && distToSpawn < 24f) || (isSage && distToSpawn < 44f);
                mr.shadowCastingMode = castShadow ? UnityEngine.Rendering.ShadowCastingMode.On : UnityEngine.Rendering.ShadowCastingMode.Off;
                // Distance cull per 24 m chunk so distant scatter never wastes vertices.
                var lod = chunk.AddComponent<LODGroup>();
                lod.SetLODs(new[] { new LOD(isRubble ? 0.045f : 0.025f, new Renderer[] { mr }) });
                lod.RecalculateBounds();
            }
        }

        static Vector2 SpawnXZ(ScenarioData sc)
        {
            var sp = sc.Rover.Spawn;
            if (sp.Lat.HasValue && sp.Lon.HasValue && Ros2UnitySensors.Core.GeoReference.HasDatum)
            {
                var u = Ros2UnitySensors.Core.GeoReference.GeodeticToUnity(sp.Lat.Value, sp.Lon.Value, Ros2UnitySensors.Core.GeoReference.DatumAlt);
                return new Vector2(u.x, u.z);
            }
            return new Vector2((float)(sp.E ?? 0), (float)(sp.N ?? 0));
        }
    }
}
