using System.Collections.Generic;
using Rover.World;
using UnityEngine;

namespace Rover.Scenario
{
    /// <summary>A spawned scenario object. The referee reads these.</summary>
    public class ScenarioObject : MonoBehaviour
    {
        public ObjectSpec Spec;
        public string Type => Spec.Type;
        public string Key => !string.IsNullOrEmpty(Spec.Name) ? Spec.Name : (Spec.Id.HasValue ? $"{Spec.Type}_{Spec.Id}" : Spec.Type);
        /// <summary>Point the referee measures to (marker centre, waypoint centre, ...).</summary>
        public Transform Target;
        public readonly List<int> MarkerIds = new List<int>();
    }

    /// <summary>A pressable button on the button panel. Pressed when anything but the ground pushes into it.</summary>
    public class SimButton : MonoBehaviour
    {
        public int Index;
        public bool Pressed { get; private set; }
        public double PressedAt = -1;
        public Renderer Led;
        void OnTriggerEnter(Collider c)
        {
            if (c.attachedArticulationBody == null && c.attachedRigidbody == null) return;
            Pressed = true; PressedAt = Core.SimTime.Seconds;
            if (Led != null) Led.material.SetColor("_EmissionColor", Color.green * 4f);
        }
        public void ResetButton() { Pressed = false; PressedAt = -1; if (Led != null) Led.material.SetColor("_EmissionColor", Color.black); }
    }

    /// <summary>
    /// Builds CIRC task props: ArUco towers/boards/rows (DICT_4X4_100), the button panel, gates, crates, TNT,
    /// light trails, waypoints and generic primitives. Debug-only visuals go on the SimDebug layer, which sensor
    /// cameras do not render.
    /// </summary>
    public static class PropFactory
    {
        public const string DebugLayerName = "SimDebug";
        /// <summary>SimDebug layer index, or -1 if the project lacks it (then debug visuals stay on Default).</summary>
        public static int DebugLayer => LayerMask.NameToLayer(DebugLayerName);
        public static int DebugMask => DebugLayer >= 0 ? 1 << DebugLayer : 0;

        /// <summary>A URP Lit material that works in players: cloned from a WorldAssets material (shader kept in the build).</summary>
        public static Material NewLit(Color color)
        {
            var wa = WorldAssets.Instance;
            Material m;
            if (wa != null && wa.Plywood != null) { m = new Material(wa.Plywood); m.SetTexture("_BaseMap", null); }
            else
            {
                var sh = Shader.Find("Universal Render Pipeline/Lit") ?? Shader.Find("Standard");
                m = new Material(sh);
            }
            m.SetColor("_BaseColor", color);
            return m;
        }

        static readonly Dictionary<int, Texture2D> s_markerTex = new Dictionary<int, Texture2D>();
        static readonly Dictionary<int, Material> s_markerMat = new Dictionary<int, Material>();

        /// <summary>Marker texture: 4x4 data + 1-cell black border + 1-cell white quiet zone = 8x8 cells.</summary>
        public static Texture2D MarkerTexture(int id)
        {
            if (s_markerTex.TryGetValue(id, out var t) && t != null) return t;
            const int cell = 16, cells = 8;
            t = new Texture2D(cell * cells, cell * cells, TextureFormat.RGB24, true) { filterMode = FilterMode.Bilinear, anisoLevel = 4, wrapMode = TextureWrapMode.Clamp, name = $"aruco_{id}" };
            var px = new Color32[t.width * t.height];
            for (int cy = 0; cy < cells; cy++)
            for (int cx = 0; cx < cells; cx++)
            {
                bool white;
                if (cx == 0 || cy == 0 || cx == cells - 1 || cy == cells - 1) white = true;      // quiet zone
                else if (cx == 1 || cy == 1 || cx == cells - 2 || cy == cells - 2) white = false; // border
                else white = ArucoDictionary.IsWhite(id, cells - 3 - cy, cx - 2);                   // texture v=0 is bottom
                var c = white ? new Color32(235, 235, 230, 255) : new Color32(12, 12, 12, 255);
                for (int y = 0; y < cell; y++)
                for (int x = 0; x < cell; x++)
                    px[(cy * cell + y) * t.width + cx * cell + x] = c;
            }
            t.SetPixels32(px); t.Apply(true, true);
            s_markerTex[id] = t;
            return t;
        }

        public static Material MarkerMaterial(int id)
        {
            if (s_markerMat.TryGetValue(id, out var m) && m != null) return m;
            m = NewLit(Color.white);
            m.SetTexture("_BaseMap", MarkerTexture(id));
            m.SetColor("_BaseColor", Color.white);
            m.SetFloat("_Smoothness", 0.15f);
            s_markerMat[id] = m;
            return m;
        }

        static Material Mat(Material m, Color fallback)
        {
            if (m != null) return m;
            return NewLit(fallback);
        }

        static GameObject Box(Transform parent, string name, Vector3 localPos, Vector3 size, Material mat, bool collider = true)
        {
            var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
            go.name = name;
            go.transform.SetParent(parent, false);
            go.transform.localPosition = localPos;
            go.transform.localScale = size;
            go.GetComponent<Renderer>().sharedMaterial = mat;
            if (!collider) Object.Destroy(go.GetComponent<Collider>());
            return go;
        }

        /// <summary>Marker quad of side (MarkerSizeM * 8/6) so the black square is exactly MarkerSizeM. Faces local -Z... flipped to +Z.</summary>
        static Transform MarkerQuad(Transform parent, int id, float markerSize, Vector3 localPos, Quaternion localRot)
        {
            var q = GameObject.CreatePrimitive(PrimitiveType.Quad);
            q.name = $"aruco_{id}";
            Object.Destroy(q.GetComponent<Collider>());
            q.transform.SetParent(parent, false);
            q.transform.localPosition = localPos;
            // Unity's quad faces -Z (visible from -Z looking +Z). Rotate 180 deg about Y so it is seen from +Z.
            q.transform.localRotation = localRot * Quaternion.Euler(0, 180, 0);
            float s = markerSize * 8f / 6f;
            q.transform.localScale = new Vector3(s, s, 1);
            q.GetComponent<Renderer>().sharedMaterial = MarkerMaterial(id);
            return q.transform;
        }

        static Mesh s_flagMesh;

        /// <summary>
        /// 0.24 x 0.16 m flag cloth hanging from the pole (local +X away from the pole, top edge at y = 0):
        /// two soft billows (sin wave growing away from the hoist), a little droop and a lifted fly end. Built once,
        /// double-sided via mirrored back faces so the opaque Lit paint material needs no Cull Off.
        /// </summary>
        static Mesh FlagMesh()
        {
            if (s_flagMesh != null) return s_flagMesh;
            const int nx = 7, ny = 3;
            const float len = 0.24f, hgt = 0.16f;
            var v = new List<Vector3>();
            var uv = new List<Vector2>();
            for (int side = 0; side < 2; side++)
            for (int j = 0; j < ny; j++)
            for (int i = 0; i < nx; i++)
            {
                float fu = i / (float)(nx - 1), fv = j / (float)(ny - 1);
                float x = fu * len;
                // Two billows; amplitude grows from the hoist (pinned) to the fly end
                float z = Mathf.Sin(fu * Mathf.PI * 2.0f + fv * 0.5f) * 0.022f * fu
                        + Mathf.Sin(fu * Mathf.PI * 0.5f) * 0.010f;
                float y = -fv * hgt - fu * fu * 0.018f * (0.4f + fv) + Mathf.Sin(fu * Mathf.PI * 2.0f) * 0.004f;
                v.Add(new Vector3(x, y, z + (side == 0 ? -0.0012f : 0.0012f))); // front faces -Z, back faces +Z
                uv.Add(new Vector2(fu, 1f - fv));
            }
            var tris = new List<int>();
            int back = nx * ny;
            for (int j = 0; j < ny - 1; j++)
            for (int i = 0; i < nx - 1; i++)
            {
                int a = j * nx + i, b = a + 1, c = a + nx, d = c + 1;
                tris.Add(a); tris.Add(b); tris.Add(c); tris.Add(b); tris.Add(d); tris.Add(c);                                   // front
                tris.Add(back + a); tris.Add(back + c); tris.Add(back + b); tris.Add(back + b); tris.Add(back + c); tris.Add(back + d); // back
            }
            s_flagMesh = new Mesh { name = "flag_cloth" };
            s_flagMesh.SetVertices(v);
            s_flagMesh.SetUVs(0, uv);
            s_flagMesh.SetTriangles(tris, 0);
            s_flagMesh.RecalculateNormals();
            s_flagMesh.RecalculateTangents();
            s_flagMesh.RecalculateBounds();
            return s_flagMesh;
        }

        public static GameObject Build(ObjectSpec o, Transform parent)
        {
            var wa = WorldAssets.Instance;
            var plywood = Mat(wa?.Plywood, new Color(0.62f, 0.51f, 0.37f));
            var red = Mat(wa?.PaintRed, new Color(0.62f, 0.16f, 0.15f));
            var orange = Mat(wa?.PaintOrange, new Color(0.72f, 0.35f, 0.14f));
            var metal = Mat(wa?.Metal, new Color(0.48f, 0.50f, 0.52f));
            var darkMetal = Mat(wa?.DarkMetal, new Color(0.23f, 0.25f, 0.27f));

            var root = new GameObject(string.IsNullOrEmpty(o.Name) ? o.Type : o.Name);
            root.transform.SetParent(parent, false);
            var so = root.AddComponent<ScenarioObject>();
            so.Spec = o;
            so.Target = root.transform;
            var t = root.transform;
            float ms = o.MarkerSizeM;

            switch (o.Type)
            {
                case "aruco_tower":
                {
                    // Square post with the same marker on all four faces near the top.
                    int id = o.Id ?? 3;
                    float w = Mathf.Max(ms * 8f / 6f + 0.04f, 0.3f), h = Mathf.Max(o.HeightM, w);
                    // Post continues 8 cm into the ground (top unchanged) so uneven clay never shows a floating gap.
                    const float bury = 0.08f;
                    Box(t, "post", new Vector3(0, (h - bury) / 2, 0), new Vector3(w, h + bury, w), plywood);
                    // Grounding: half-buried steel base flange plate + low steel collar hugging the post foot.
                    Box(t, "base_flange", new Vector3(0, 0.004f, 0), new Vector3(w + 0.16f, 0.024f, w + 0.16f), darkMetal, false);
                    Box(t, "collar", new Vector3(0, 0.05f, 0), new Vector3(w + 0.035f, 0.07f, w + 0.035f), metal, false);
                    float my = h - w / 2f - 0.02f;
                    for (int f = 0; f < 4; f++)
                    {
                        var rot = Quaternion.Euler(0, f * 90f, 0);
                        MarkerQuad(t, id, ms, rot * new Vector3(0, 0, w / 2 + 0.005f) + Vector3.up * my, rot);
                    }
                    so.MarkerIds.Add(id);
                    so.Target = new GameObject("target").transform; so.Target.SetParent(t, false); so.Target.localPosition = Vector3.up * my;
                    break;
                }
                case "aruco_board":
                {
                    int id = o.Id ?? 0;
                    float s = ms * 8f / 6f + 0.06f, h = Mathf.Max(o.HeightM, s);
                    Box(t, "leg", new Vector3(0, (h - s) / 2, -0.03f), new Vector3(0.05f, h - s + 0.02f, 0.05f), plywood);
                    Box(t, "board", new Vector3(0, h - s / 2, 0), new Vector3(s, s, 0.02f), plywood);
                    MarkerQuad(t, id, ms, new Vector3(0, h - s / 2, 0.014f), Quaternion.identity);
                    so.MarkerIds.Add(id);
                    so.Target = new GameObject("target").transform; so.Target.SetParent(t, false); so.Target.localPosition = new Vector3(0, h - s / 2, 0);
                    break;
                }
                case "marker_row":
                {
                    var ids = o.Ids ?? new List<int> { 10, 20, 30, 40, 50 };
                    float pitch = ms * 8f / 6f + 0.03f;
                    float w = pitch * ids.Count + 0.05f, bh = pitch + 0.05f, h = Mathf.Max(o.HeightM, bh);
                    Box(t, "legL", new Vector3(-w / 2 + 0.05f, (h - bh) / 2, -0.03f), new Vector3(0.05f, h - bh + 0.02f, 0.05f), plywood);
                    Box(t, "legR", new Vector3(w / 2 - 0.05f, (h - bh) / 2, -0.03f), new Vector3(0.05f, h - bh + 0.02f, 0.05f), plywood);
                    Box(t, "board", new Vector3(0, h - bh / 2, 0), new Vector3(w, bh, 0.02f), plywood);
                    for (int i = 0; i < ids.Count; i++)
                    {
                        // Left to right as seen from the front (+Z side): local x decreases... the viewer looks along -Z, so their left is +X.
                        float x = (ids.Count - 1) / 2f * pitch - i * pitch;
                        MarkerQuad(t, ids[i], ms, new Vector3(x, h - bh / 2, 0.014f), Quaternion.identity);
                        so.MarkerIds.Add(ids[i]);
                    }
                    so.Target = new GameObject("target").transform; so.Target.SetParent(t, false); so.Target.localPosition = new Vector3(0, h - bh / 2, 0);
                    break;
                }
                case "button_panel":
                {
                    // Plywood panel with 4 large push buttons, an ArUco marker next to each (ids from Ids or 1..4).
                    var ids = o.Ids ?? new List<int> { 1, 2, 3, 4 };
                    float w = Mathf.Max(o.WidthM, 0.8f), ph = 0.5f, h = Mathf.Max(o.HeightM, 0.8f);
                    Box(t, "stand", new Vector3(0, (h - ph) / 2, -0.06f), new Vector3(0.08f, h - ph, 0.08f), plywood);
                    Box(t, "panel", new Vector3(0, h - ph / 2, 0), new Vector3(w, ph, 0.03f), plywood);
                    for (int i = 0; i < ids.Count; i++)
                    {
                        float x = (ids.Count - 1) / 2f * (w / ids.Count) - i * (w / ids.Count);
                        float msm = Mathf.Min(ms, 0.1f);
                        MarkerQuad(t, ids[i], msm, new Vector3(x, h - 0.12f, 0.019f), Quaternion.identity);
                        so.MarkerIds.Add(ids[i]);
                        var btn = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                        btn.name = $"button_{i}";
                        btn.transform.SetParent(t, false);
                        btn.transform.localPosition = new Vector3(x, h - ph + 0.15f, 0.03f);
                        btn.transform.localRotation = Quaternion.Euler(90, 0, 0);
                        btn.transform.localScale = new Vector3(0.07f, 0.02f, 0.07f);
                        var mr = btn.GetComponent<Renderer>();
                        mr.material = new Material(red); mr.material.EnableKeyword("_EMISSION");
                        var col = btn.GetComponent<Collider>(); col.isTrigger = true;
                        var sb = btn.AddComponent<SimButton>(); sb.Index = i; sb.Led = mr;
                    }
                    break;
                }
                case "gate":
                {
                    float w = o.WidthM;
                    for (int s = -1; s <= 1; s += 2)
                    {
                        var post = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                        post.name = s < 0 ? "postL" : "postR";
                        post.transform.SetParent(t, false);
                        post.transform.localPosition = new Vector3(s * w / 2, o.HeightM / 2, 0);
                        post.transform.localScale = new Vector3(0.030f, o.HeightM / 2, 0.030f);
                        post.GetComponent<Renderer>().sharedMaterial = darkMetal;
                        // Weighted base plate collar grounding the pole into the clay
                        var baseCollar = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                        baseCollar.transform.SetParent(t, false);
                        baseCollar.transform.localPosition = new Vector3(s * w / 2, 0.015f, 0);
                        baseCollar.transform.localScale = new Vector3(0.14f, 0.015f, 0.14f);
                        baseCollar.GetComponent<Renderer>().sharedMaterial = metal;
                        Object.Destroy(baseCollar.GetComponent<Collider>());
                        // Weathered field flag with dark sleeve: a 2-segment billowing cloth mesh (double-sided, 1 draw call)
                        Box(t, "sleeve", new Vector3(s * w / 2, o.HeightM - 0.10f, 0), new Vector3(0.038f, 0.19f, 0.038f), darkMetal, false);
                        var flag = new GameObject("flag");
                        flag.transform.SetParent(t, false);
                        flag.transform.localPosition = new Vector3(s * w / 2 + s * 0.012f, o.HeightM - 0.02f, 0f);
                        // Both flags fly outward from the gate centre (as before); mirror the cloth for the left post.
                        flag.transform.localRotation = Quaternion.Euler(0, s < 0 ? 180f + 8f : -8f, 0);
                        flag.AddComponent<MeshFilter>().sharedMesh = FlagMesh();
                        flag.AddComponent<MeshRenderer>().sharedMaterial = red;
                    }
                    break;
                }
                case "crate":
                case "box":
                {
                    float sz = o.SizeM;
                    var b = Box(t, "box", new Vector3(0, sz / 2 + 0.03f, 0), Vector3.one * sz, o.Type == "crate" ? plywood : orange);
                    // Add dark steel top/bottom trim bands + timber skid runners so crates sit planted on site
                    Box(b.transform, "trim_top", new Vector3(0, 0.44f, 0), new Vector3(1.03f, 0.12f, 1.03f), darkMetal, false);
                    Box(b.transform, "trim_bot", new Vector3(0, -0.44f, 0), new Vector3(1.03f, 0.12f, 1.03f), darkMetal, false);
                    Box(t, "skid_l", new Vector3(-sz * 0.36f, 0.015f, 0), new Vector3(0.06f, 0.03f, sz * 1.08f), darkMetal, false);
                    Box(t, "skid_r", new Vector3(sz * 0.36f, 0.015f, 0), new Vector3(0.06f, 0.03f, sz * 1.08f), darkMetal, false);
                    var rb = b.AddComponent<Rigidbody>();
                    float density = o.Type == "crate" ? 150f : 300f;
                    rb.mass = Mathf.Max(0.2f, density * sz * sz * sz);
                    so.Target = b.transform;
                    break;
                }
                case "tnt":
                {
                    // Bundle of three weathered red tubes strapped with two dark tape bands, light enough for the arm.
                    var bundle = new GameObject("bundle"); bundle.transform.SetParent(t, false);
                    bundle.transform.localPosition = new Vector3(0, 0.035f, 0);
                    for (int i = 0; i < 3; i++)
                    {
                        var c = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                        c.transform.SetParent(bundle.transform, false);
                        c.transform.localRotation = Quaternion.Euler(0, 0, 90);
                        c.transform.localPosition = new Vector3(0, i == 2 ? 0.055f : 0, i == 2 ? 0 : (i == 0 ? -0.032f : 0.032f));
                        c.transform.localScale = new Vector3(0.065f, 0.1f, 0.065f);
                        c.GetComponent<Renderer>().sharedMaterial = red;
                    }
                    Box(bundle.transform, "strap_l", new Vector3(-0.055f, 0.022f, 0), new Vector3(0.024f, 0.122f, 0.132f), darkMetal, false);
                    Box(bundle.transform, "strap_r", new Vector3(0.055f, 0.022f, 0), new Vector3(0.024f, 0.122f, 0.132f), darkMetal, false);
                    var rb = bundle.AddComponent<Rigidbody>(); rb.mass = 0.3f;
                    so.Target = bundle.transform;
                    break;
                }
                case "light_trail":
                {
                    // Lights along a polyline. Points are relative ENU (e, n) from the datum, not from the object.
                    var col = o.Color == "blue" ? new Color(0.2f, 0.4f, 1f) : o.Color == "white" ? Color.white : o.Color == "ir" ? new Color(0.25f, 0f, 0f) : new Color(1f, 0.12f, 0.05f);
                    var pts = o.Points ?? new List<double[]>();
                    var em = NewLit(col * 0.6f); em.EnableKeyword("_EMISSION"); em.SetColor("_EmissionColor", col * 6f);
                    int k = 0;
                    for (int i = 0; i + 1 < pts.Count; i++)
                    {
                        var a = new Vector3((float)pts[i][0], 0, (float)pts[i][1]);
                        var b = new Vector3((float)pts[i + 1][0], 0, (float)pts[i + 1][1]);
                        float len = Vector3.Distance(a, b);
                        int n = Mathf.Max(1, Mathf.RoundToInt(len / Mathf.Max(0.3f, o.SpacingM)));
                        for (int j = 0; j < n || (i + 2 == pts.Count && j == n); j++)
                        {
                            var p = Vector3.Lerp(a, b, j / (float)n);
                            var lamp = GameObject.CreatePrimitive(PrimitiveType.Sphere);
                            lamp.name = $"lamp_{k++}";
                            Object.Destroy(lamp.GetComponent<Collider>());
                            lamp.transform.SetParent(t, false);
                            lamp.transform.position = p; // snapped later by GroundSnap
                            lamp.transform.localScale = Vector3.one * 0.06f;
                            lamp.GetComponent<Renderer>().sharedMaterial = em;
                            lamp.AddComponent<GroundSnap>().Offset = 0.05f;
                            if (o.Color != "ir")
                            {
                                var l = new GameObject("light").AddComponent<Light>();
                                l.transform.SetParent(lamp.transform, false);
                                l.type = LightType.Point; l.color = col; l.range = 3f; l.intensity = 1.5f; l.shadows = LightShadows.None;
                            }
                        }
                    }
                    break;
                }
                case "waypoint":
                {
                    float r = o.RadiusM ?? 3f;
                    var ring = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                    ring.name = "ghost";
                    Object.Destroy(ring.GetComponent<Collider>());
                    ring.transform.SetParent(t, false);
                    ring.transform.localPosition = new Vector3(0, 0.6f, 0);
                    ring.transform.localScale = new Vector3(r * 2, 0.6f, r * 2);
                    ring.GetComponent<Renderer>().sharedMaterial = Mat(wa?.DebugGhost, new Color(0.1f, 0.8f, 1f, 0.35f));
                    if (DebugLayer >= 0) ring.layer = DebugLayer;
                    break;
                }
                case "post":
                {
                    var p = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                    p.transform.SetParent(t, false);
                    p.transform.localPosition = new Vector3(0, o.HeightM / 2, 0);
                    p.transform.localScale = new Vector3(0.1f, o.HeightM / 2, 0.1f);
                    p.GetComponent<Renderer>().sharedMaterial = orange;
                    break;
                }
                case "rock":
                {
                    var set = wa != null ? wa.Boulders : null;
                    if (set != null && set.Length > 0 && set[0] != null)
                    {
                        var r = Object.Instantiate(set[Mathf.Abs(o.Id ?? 0) % set.Length], t);
                        r.transform.localScale = Vector3.one * o.SizeM;
                    }
                    break;
                }
                default:
                    Debug.LogWarning($"[PropFactory] unknown object type '{o.Type}'");
                    break;
            }
            return root;
        }
    }

    /// <summary>Drops a transform onto whatever is below it (terrain, plane) on Start.</summary>
    public class GroundSnap : MonoBehaviour
    {
        public float Offset;
        void Start()
        {
            // Ground only (not the rover, rocks or props): ask the world builder.
            var p = transform.position;
            var wb = FindAnyObjectByType<WorldBuilder>();
            float y = wb != null ? wb.GroundHeight(p.x, p.z) : 0f;
            transform.position = new Vector3(p.x, y + Offset, p.z);
        }
    }
}
