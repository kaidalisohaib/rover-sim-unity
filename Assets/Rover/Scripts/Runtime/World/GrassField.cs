using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

namespace Rover.World
{
    /// <summary>
    /// GPU-instanced prairie grass with two levels of detail, drawn per camera:
    ///   near  (&lt; NearM)  the scanned 3D clump meshes,
    ///   far   (&lt; FarM)   three crossed tuft cards of the same size (6 triangles a clump).
    /// Smaller filler tufts (cards at every distance) fill the gaps between clumps so the sward reads continuous.
    /// Clumps are generated per 16 m cell on demand around the cameras (deterministic from the seed and the cell),
    /// so memory stays small on a 2 km site. Distances are per camera: the viewer gets the full range, the rover's
    /// lower-resolution sensor cameras less. Grass casts no shadows (the shader darkens the blade bases).
    /// </summary>
    public class GrassField : MonoBehaviour
    {
        public const float CellM = 16f;
        const float SubM = 2f;

        public float NearM = 8f;
        public float FarM = 70f;
        public float SensorNearM = 4f;
        public float SensorFarM = 30f;
        /// <summary>Filler tufts per clump.</summary>
        public float FillRatio = 3.0f;

        /// <summary>Expected clump count for a 2 x 2 m patch centred at (x, z).</summary>
        public Func<float, float, float> Density;
        /// <summary>Optional size multiplier per position (clumps and filler); 1 when unset.</summary>
        public Func<float, float, float> Stature;
        public Func<float, float, float> Height;
        public Func<float, float, Vector3> Normal;

        Mesh[] _meshes;
        Mesh[] _cards;
        Mesh _fillCard;
        Material _mat, _cardMat;
        float[] _share;
        Vector2 _minScale = new Vector2(1.1f, 1.2f), _maxScale = new Vector2(1.7f, 2.0f);
        int _seed;

        class Cell
        {
            public Bounds Bounds;
            public Matrix4x4[][] Mats; // per variant
            public Matrix4x4[] Fill;
            public int LastUsed;
        }

        readonly Dictionary<long, Cell> _cells = new Dictionary<long, Cell>();

        /// <summary>Clumps generated so far and clumps submitted for the last camera (near, far).</summary>
        public long BuiltInstances { get; private set; }
        public int LastNear { get; private set; }
        public int LastFar { get; private set; }
        readonly Plane[] _planes = new Plane[6];
        int _frame;

        public void Init(GameObject[] clumpPrefabs, float[] share, Material cardMat, int seed)
        {
            int n = clumpPrefabs.Length;
            _meshes = new Mesh[n];
            _cards = new Mesh[n];
            _share = share;
            _seed = seed;
            for (int i = 0; i < n; i++)
            {
                var mf = clumpPrefabs[i].GetComponent<MeshFilter>();
                _meshes[i] = mf.sharedMesh;
                if (_mat == null) _mat = clumpPrefabs[i].GetComponent<MeshRenderer>().sharedMaterial;
            }
            _cardMat = cardMat != null ? cardMat : _mat;
            // The tuft texture fills its card; the clump atlas fallback only uses its blade band.
            Vector2 vBand = cardMat != null ? new Vector2(0f, 1f) : new Vector2(0.10f, 0.98f);
            for (int i = 0; i < n; i++)
            {
                var b = _meshes[i].bounds;
                _cards[i] = CardMesh(Mathf.Max(b.size.x, b.size.z) * 1.25f, b.size.y * 1.1f, vBand, cardMat == null);
            }
            _fillCard = CardMesh(1f, 1f, vBand, cardMat == null);
        }

        void OnEnable() => RenderPipelineManager.beginCameraRendering += OnBeginCamera;
        void OnDisable() => RenderPipelineManager.beginCameraRendering -= OnBeginCamera;

        void OnDestroy()
        {
            if (_cards != null) foreach (var c in _cards) if (c != null) Destroy(c);
            if (_fillCard != null) Destroy(_fillCard);
        }

        /// <summary>
        /// Three vertical quads at 60 degrees (w x h, base at y = 0), each mapped onto the tuft texture, or onto a
        /// third of the clump atlas's blade band when there is no tuft texture.
        /// </summary>
        static Mesh CardMesh(float w, float h, Vector2 vBand, bool atlasThirds)
        {
            var v = new List<Vector3>(); var uv = new List<Vector2>(); var nrm = new List<Vector3>(); var tri = new List<int>();
            for (int k = 0; k < 3; k++)
            {
                float a = k * Mathf.PI / 3f;
                var d = new Vector3(Mathf.Cos(a), 0, Mathf.Sin(a)) * (w * 0.5f);
                var nOut = new Vector3(-Mathf.Sin(a), 0.6f, Mathf.Cos(a)).normalized;
                int i0 = v.Count;
                v.Add(-d); v.Add(d); v.Add(-d + Vector3.up * h); v.Add(d + Vector3.up * h);
                float u0 = atlasThirds ? k / 3f : 0f, u1 = atlasThirds ? u0 + 1f / 3f : 1f;
                if (k == 1 && !atlasThirds) { u0 = 1f; u1 = 0f; } // mirror one card so the tuft is less regular
                uv.Add(new Vector2(u0, vBand.x)); uv.Add(new Vector2(u1, vBand.x)); uv.Add(new Vector2(u0, vBand.y)); uv.Add(new Vector2(u1, vBand.y));
                for (int q = 0; q < 4; q++) nrm.Add(nOut);
                tri.Add(i0); tri.Add(i0 + 2); tri.Add(i0 + 1); tri.Add(i0 + 1); tri.Add(i0 + 2); tri.Add(i0 + 3);
            }
            var m = new Mesh { name = "grass_card" };
            m.SetVertices(v); m.SetUVs(0, uv); m.SetNormals(nrm); m.SetTriangles(tri, 0);
            m.RecalculateBounds();
            return m;
        }

        void OnBeginCamera(ScriptableRenderContext ctx, Camera cam)
        {
            if (_meshes == null || Density == null || cam.cameraType == CameraType.Preview) return;
            string nm = cam.name;
            bool sensor = nm.StartsWith("webcam") || nm.StartsWith("D455");
            float near = sensor ? SensorNearM : NearM;
            float far = Mathf.Min(sensor ? SensorFarM : FarM, cam.farClipPlane);
            if (far <= 0f) return;
            _frame++;
            LastNear = LastFar = 0;
            GeometryUtility.CalculateFrustumPlanes(cam, _planes);
            var p = cam.transform.position;
            int c0x = Mathf.FloorToInt((p.x - far) / CellM), c1x = Mathf.FloorToInt((p.x + far) / CellM);
            int c0z = Mathf.FloorToInt((p.z - far) / CellM), c1z = Mathf.FloorToInt((p.z + far) / CellM);
            for (int cz = c0z; cz <= c1z; cz++)
            for (int cx = c0x; cx <= c1x; cx++)
            {
                var centre = new Vector2((cx + 0.5f) * CellM, (cz + 0.5f) * CellM);
                float dist = Vector2.Distance(centre, new Vector2(p.x, p.z)) - CellM * 0.7f;
                if (dist > far) continue;
                var cell = GetCell(cx, cz);
                if (cell == null) continue;
                if (!GeometryUtility.TestPlanesAABB(_planes, cell.Bounds)) continue;
                cell.LastUsed = _frame;
                bool nearLod = dist < near;
                for (int v = 0; v < cell.Mats.Length; v++)
                {
                    var mats = cell.Mats[v];
                    if (mats == null || mats.Length == 0) continue;
                    Draw(cam, cell, nearLod ? _mat : _cardMat, nearLod ? _meshes[v] : _cards[v], mats);
                    if (nearLod) LastNear += mats.Length; else LastFar += mats.Length;
                }
                // Filler only in the nearer half of the range; beyond it the clumps alone read as a sward.
                if (cell.Fill != null && cell.Fill.Length > 0 && dist < far * 0.7f)
                {
                    Draw(cam, cell, _cardMat, _fillCard, cell.Fill);
                    LastFar += cell.Fill.Length;
                }
            }
            if (_cells.Count > 900) Evict();
        }

        static void Draw(Camera cam, Cell cell, Material mat, Mesh mesh, Matrix4x4[] mats)
        {
            var rp = new RenderParams(mat)
            {
                camera = cam, layer = 10, worldBounds = cell.Bounds,
                shadowCastingMode = ShadowCastingMode.Off, receiveShadows = true,
            };
            for (int start = 0; start < mats.Length; start += 1023)
                Graphics.RenderMeshInstanced(rp, mesh, 0, mats, Mathf.Min(1023, mats.Length - start), start);
        }

        void Evict()
        {
            var drop = new List<long>();
            foreach (var kv in _cells) if (_frame - kv.Value.LastUsed > 600) drop.Add(kv.Key);
            foreach (var k in drop) _cells.Remove(k);
        }

        Cell GetCell(int cx, int cz)
        {
            long key = ((long)cx << 32) ^ (uint)cz;
            if (_cells.TryGetValue(key, out var c)) return c.Mats == null ? null : c;
            c = Build(cx, cz);
            _cells[key] = c;
            return c.Mats == null ? null : c;
        }

        Cell Build(int cx, int cz)
        {
            var rng = new System.Random(unchecked(_seed * 73856093 ^ cx * 19349663 ^ cz * 83492791));
            int nv = _meshes.Length;
            var lists = new List<Matrix4x4>[nv];
            var fill = new List<Matrix4x4>();
            float yMin = float.MaxValue, yMax = float.MinValue;
            int per = Mathf.RoundToInt(CellM / SubM);
            for (int sz = 0; sz < per; sz++)
            for (int sx = 0; sx < per; sx++)
            {
                float x0 = cx * CellM + sx * SubM, z0 = cz * CellM + sz * SubM;
                float expected = Density(x0 + SubM * 0.5f, z0 + SubM * 0.5f);
                if (expected <= 0.01f) continue;
                float stat = Stature != null ? Stature(x0 + SubM * 0.5f, z0 + SubM * 0.5f) : 1f;
                int n = (int)expected + (rng.NextDouble() < expected - Math.Floor(expected) ? 1 : 0);
                for (int k = 0; k < n; k++)
                {
                    float x = x0 + (float)rng.NextDouble() * SubM, z = z0 + (float)rng.NextDouble() * SubM;
                    int v = Pick(rng);
                    float y = Height(x, z);
                    var up = Vector3.Slerp(Vector3.up, Normal(x, z), 0.5f);
                    float s = (float)rng.NextDouble();
                    // Stands grow taller or shorter over 10-20 m patches (soil moisture), as in the site meadows.
                    float stand = Mathf.Lerp(0.75f, 1.35f, Mathf.PerlinNoise(x * 0.07f + 17.3f, z * 0.07f + 3.9f));
                    float wS = Mathf.Lerp(_minScale.x, _maxScale.x, s), hS = Mathf.Lerp(_minScale.y, _maxScale.y, (s + (float)rng.NextDouble()) * 0.5f) * stand;
                    var rot = Quaternion.FromToRotation(Vector3.up, up) * Quaternion.Euler(0, (float)rng.NextDouble() * 360f, 0);
                    (lists[v] ??= new List<Matrix4x4>()).Add(Matrix4x4.TRS(new Vector3(x, y, z), rot, new Vector3(wS, hS, wS) * stat));
                    yMin = Mathf.Min(yMin, y); yMax = Mathf.Max(yMax, y + 1f);
                }
                // Filler tufts: a short sward between the clumps (0.15-0.5 m tall, 0.25-0.7 m wide), so the ground
                // inside a stand is mostly covered.
                float ef = expected * FillRatio;
                int nf = (int)ef + (rng.NextDouble() < ef - Math.Floor(ef) ? 1 : 0);
                for (int k = 0; k < nf; k++)
                {
                    float x = x0 + (float)rng.NextDouble() * SubM, z = z0 + (float)rng.NextDouble() * SubM;
                    float y = Height(x, z) - 0.02f;
                    var up = Vector3.Slerp(Vector3.up, Normal(x, z), 0.5f);
                    float s = (float)rng.NextDouble();
                    var rot = Quaternion.FromToRotation(Vector3.up, up) * Quaternion.Euler(0, (float)rng.NextDouble() * 360f, 0);
                    fill.Add(Matrix4x4.TRS(new Vector3(x, y, z), rot, new Vector3(Mathf.Lerp(0.25f, 0.7f, s), Mathf.Lerp(0.15f, 0.5f, (s + (float)rng.NextDouble()) * 0.5f), Mathf.Lerp(0.25f, 0.7f, s)) * stat));
                    yMin = Mathf.Min(yMin, y); yMax = Mathf.Max(yMax, y + 1f);
                }
            }
            var cell = new Cell { LastUsed = _frame };
            if (yMin > yMax) return cell; // empty
            cell.Mats = new Matrix4x4[nv][];
            for (int v = 0; v < nv; v++) { cell.Mats[v] = lists[v]?.ToArray(); BuiltInstances += lists[v]?.Count ?? 0; }
            cell.Fill = fill.ToArray();
            BuiltInstances += fill.Count;
            var ctr = new Vector3((cx + 0.5f) * CellM, (yMin + yMax) * 0.5f, (cz + 0.5f) * CellM);
            cell.Bounds = new Bounds(ctr, new Vector3(CellM + 2f, yMax - yMin + 1f, CellM + 2f));
            return cell;
        }

        int Pick(System.Random rng)
        {
            if (_share == null) return rng.Next(_meshes.Length);
            float r = (float)rng.NextDouble(), acc = 0f;
            for (int i = 0; i < _share.Length - 1; i++) { acc += _share[i]; if (r < acc) return i; }
            return _share.Length - 1;
        }
    }
}
