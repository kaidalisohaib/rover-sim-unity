using System.Collections.Generic;
using System.IO;
using Rover.World;
using UnityEditor;
using UnityEngine;

namespace Rover.EditorTools
{
    /// <summary>
    /// Turns the CC0 downloads in Assets/Rover/Art into URP-ready assets: texture import settings, packed mask maps,
    /// TerrainLayers tinted toward the measured Drumheller palette (docs/ASSETS.md), rock/plant prefabs, skies,
    /// physics materials and props materials. Output: Assets/Rover/Resources/WorldAssets.asset.
    /// </summary>
    public static class WorldAssetsBuilder
    {
        const string Art = "Assets/Rover/Art";
        const string Gen = "Assets/Rover/Generated/World";
        const string ResPath = "Assets/Rover/Resources/WorldAssets.asset";

        [MenuItem("Rover/Build World Assets")]
        public static void Build()
        {
            Ensure("Assets/Rover/Generated"); Ensure(Gen); Ensure(Gen + "/Masks"); Ensure(Gen + "/Textures"); Ensure(Gen + "/Prefabs"); Ensure("Assets/Rover/Resources");
            var wa = AssetDatabase.LoadAssetAtPath<WorldAssets>(ResPath);
            if (wa == null) { wa = ScriptableObject.CreateInstance<WorldAssets>(); AssetDatabase.CreateAsset(wa, ResPath); }

            // Tints calibrated to sunlit Drumheller bentonite clay & Horseshoe Canyon strata (circ2025_mm_butte / reactor_cliffs / boneyard_apron).
            wa.Drivable = LayerDrumhellerClay("#B4AB9C", 0.72f, 4.4f, 0.04f, 0.75f);
            wa.Scree = Layer("rocky_trail", "#B6AC9C", 1.38f, 4.8f, 0.08f, 1.25f, "Scree");
            wa.Sandstone = Layer("rock_boulder_dry", "#D4CEC2", 1.32f, 9.5f, 0.05f, 1.70f, "Sandstone");
            wa.Mudstone = Layer("quarry_wall", "#B2A89A", 1.52f, 7.5f, 0.08f, 1.65f, "Mudstone");
            wa.Grass = Layer("withered_grass", "#949B5C", 1.32f, 6.5f, 0.05f, 0.85f, "Grass");
            wa.Coal = Layer("quarry_wall", "#7C7266", 1.10f, 6.0f, 0.14f, 1.40f, "Coal");

            // Custom single-pass AAA URP Drumheller badlands shader (triplanar rills, aperiodic strata, far ray-marched shadows).
            wa.TerrainMaterial = MatAsset("TerrainLit", "Rover/DrumhellerTerrain");
            wa.TerrainMaterial.SetTexture("_ClayTex", wa.Drivable.diffuseTexture);
            wa.TerrainMaterial.SetTexture("_ClayNorm", wa.Drivable.normalMapTexture);
            wa.TerrainMaterial.SetTexture("_RockTex", Load(Tex("rock_boulder_dry", "albedo")));
            wa.TerrainMaterial.SetTexture("_RockNorm", Load(Tex("rock_boulder_dry", "normal"), normal: true));
            wa.TerrainMaterial.SetTexture("_GrassTex", Load(Tex("withered_grass", "albedo")));
            wa.TerrainMaterial.SetTexture("_GrassNorm", Load(Tex("withered_grass", "normal"), normal: true));
            wa.TerrainMaterial.SetTexture("_StrataLUT", StrataStrip("Assets/Rover/Art/Terrain/StrataLUT.png"));
            // Near-field clasts (tools/make_near_ground.py): parallax-mapped stones on the apron.
            wa.TerrainMaterial.SetTexture("_ClastTex", Load("Assets/Rover/Art/Terrain/ApronClasts.png"));
            wa.TerrainMaterial.enableInstancing = true;
            EditorUtility.SetDirty(wa.TerrainMaterial);

            wa.FlatGround = LitFromSet("Ground091", "FlatGround", "#B4AB9C", 0.92f, new Vector2(120, 120), 0.04f);

            // Share 3 authentic Drumheller rubble materials (pale sandstone, bentonite mud clods, rusty ironstone).
            // Dusty bentonite-coated tones: pale grey sandstone, warm clay clod, muted dark ironstone (no orange chips).
            var matRubblePale = RubbleMat("RubblePaleSandstone", "moon_rock_01", "#BDB8AC", 1.45f);
            var matRubbleClod = RubbleMat("RubbleMudClod", "moon_rock_03", "#A0937E", 1.38f);
            var matRubbleRust = RubbleMat("RubbleRustIronstone", "rock_07", "#7A6656", 1.32f);
            // Lit clods and concretions on the apron are only a little darker than the clay; at the baked tint they
            // read as holes from a few metres away.
            matRubbleClod.SetColor("_BaseColor", new Color(1.40f, 1.36f, 1.32f));
            matRubbleRust.SetColor("_BaseColor", new Color(1.45f, 1.38f, 1.32f));
            wa.Cobbles = new[]
            {
                CobblePrefabShared("moon_rock_01", matRubblePale),
                CobblePrefabShared("moon_rock_03", matRubbleClod),
                CobblePrefabShared("moon_rock_05", matRubbleRust),
                CobblePrefabShared("rock_07", matRubbleRust),
                CobblePrefabShared("rock_09", matRubblePale),
            };
            // Keep lean 2.3K-2.7K tri boulder meshes (avoid 8.8K boulder_02 shadow overhead).
            wa.Boulders = new[] { RockPrefab("namaqualand_boulder_04", "#D2D0C6", 2.7f), RockPrefab("namaqualand_boulder_05", "#BAA08C", 1.8f), RockPrefab("moon_rock_01", "#D4D2C8", 2.6f) };
            // Volumetric, velvety Drumheller silver-sagebrush (Artemisia cana, ~260 tris/bush, zero wispy alpha fade).
            wa.Shrubs = BuildSagebrushPrefabs();
            wa.GrassClumps = BuildGrassClumps();
            wa.GrassCard = BuildGrassCardMaterial();
            wa.Pebbles = BuildPebbles(matRubblePale, matRubbleClod, matRubbleRust);

            wa.ProceduralSky = SkyProcedural();
            wa.HdriSkies = new[]
            {
                SkyHdri("kloofendal_43d_clear_puresky_2k", 1.24f),
                SkyHdri("qwantani_sunset_puresky_2k", 1.0f),
                SkyHdri("kloofendal_overcast_puresky_2k", 1.0f),
                // Sun-side aerosol glow removed by tools/dehaze_hdri.py (--strength 0.6 --horizon 0.65 --flat 0.6), so the sky toward the sun stays blue, the low sky is not a white band and the zenith is not a dark ultramarine.
                SkyHdri("kloofendal_48d_partly_cloudy_puresky_2k", 1.38f, "_clear"),
            };

            wa.DryClay = Phys("DryClay", 0.75f, 0.85f);
            wa.Gravel = Phys("Gravel", 0.6f, 0.7f);
            wa.WetClay = Phys("WetClay", 0.25f, 0.3f);
            wa.Sand = Phys("Sand", 0.5f, 0.6f);

            // Desaturated, weathered field prop materials (matching real CIRC outdoor props).
            wa.Plywood = PlywoodMat();
            wa.PaintRed = Simple("PaintRed", "#9E2A26", 0f, 0.24f);
            wa.PaintOrange = Simple("PaintOrange", "#B85A22", 0f, 0.26f);
            wa.Metal = Simple("Metal", "#7A7E84", 0.72f, 0.38f);
            wa.DarkMetal = Simple("DarkMetal", "#3B4046", 0.65f, 0.34f);
            wa.MarkerUnlit = MarkerMat();
            wa.DebugGhost = Ghost();

            EditorUtility.SetDirty(wa);
            AssetDatabase.SaveAssets();
            Debug.Log("[WorldAssetsBuilder] WorldAssets built at " + ResPath);
        }

        // ---------------------------------------------------------------- textures

        static string Tex(string set, string kind)
        {
            foreach (var ext in new[] { ".jpg", ".png" })
            {
                string p = $"{Art}/Textures/{set}/{set}_{kind}{ext}";
                if (File.Exists(p)) return p;
            }
            return null;
        }

        /// <summary>1024x1 elevation colour strip from tools/make_surface_maps.py: sRGB, repeating, uncompressed.</summary>
        static Texture2D StrataStrip(string path)
        {
            var imp = AssetImporter.GetAtPath(path) as TextureImporter;
            if (imp == null) { Debug.LogWarning("[WorldAssetsBuilder] missing " + path + " (run tools/make_surface_maps.py)"); return null; }
            imp.textureType = TextureImporterType.Default;
            imp.sRGBTexture = true;
            imp.wrapModeU = TextureWrapMode.Repeat; imp.wrapModeV = TextureWrapMode.Clamp;
            imp.filterMode = FilterMode.Bilinear;
            imp.mipmapEnabled = true;
            imp.npotScale = TextureImporterNPOTScale.None;
            imp.textureCompression = TextureImporterCompression.Uncompressed;
            imp.SaveAndReimport();
            return AssetDatabase.LoadAssetAtPath<Texture2D>(path);
        }

        static Texture2D Load(string path, bool normal = false, bool linear = false, bool readable = false, bool plantAlpha = false)
        {
            if (path == null) return null;
            var imp = AssetImporter.GetAtPath(path) as TextureImporter;
            if (imp != null)
            {
                bool dirty = false;
                if (readable && !imp.isReadable) { imp.isReadable = true; dirty = true; }
                if (plantAlpha && !imp.mipMapsPreserveCoverage)
                {
                    imp.alphaIsTransparency = true; imp.mipMapsPreserveCoverage = true; imp.alphaTestReferenceValue = 0.35f; dirty = true;
                }
                if (normal && imp.textureType != TextureImporterType.NormalMap) { imp.textureType = TextureImporterType.NormalMap; dirty = true; }
                if (linear && imp.sRGBTexture) { imp.sRGBTexture = false; dirty = true; }
                if (!imp.isReadable && linear) { imp.isReadable = true; dirty = true; }
                if (imp.maxTextureSize > 2048) { imp.maxTextureSize = 2048; dirty = true; }
                if (dirty) imp.SaveAndReimport();
            }
            return AssetDatabase.LoadAssetAtPath<Texture2D>(path);
        }

        /// <summary>URP mask map: R metallic (0), G AO, B height, A smoothness (1 - roughness).</summary>
        static Texture2D MaskMap(string set, float smoothScale)
        {
            string outPath = $"{Gen}/Masks/{set}_mask.png";
            if (File.Exists(outPath)) return Load(outPath, linear: true);
            var ao = Load(Tex(set, "ao"), linear: true);
            var h = Load(Tex(set, "height"), linear: true);
            var r = Load(Tex(set, "roughness"), linear: true);
            int size = 1024;
            var outTex = new Texture2D(size, size, TextureFormat.RGBA32, false, true);
            var px = new Color[size * size];
            for (int y = 0; y < size; y++)
            for (int x = 0; x < size; x++)
            {
                float u = (x + 0.5f) / size, v = (y + 0.5f) / size;
                float a = ao != null ? ao.GetPixelBilinear(u, v).r : 1f;
                float hh = h != null ? h.GetPixelBilinear(u, v).r : 0.5f;
                float rr = r != null ? r.GetPixelBilinear(u, v).r : 0.85f;
                px[y * size + x] = new Color(0f, a, hh, Mathf.Clamp01((1f - rr) * smoothScale));
            }
            outTex.SetPixels(px);
            File.WriteAllBytes(outPath, outTex.EncodeToPNG());
            Object.DestroyImmediate(outTex);
            AssetDatabase.ImportAsset(outPath);
            var imp = (TextureImporter)AssetImporter.GetAtPath(outPath);
            imp.sRGBTexture = false; imp.SaveAndReimport();
            return AssetDatabase.LoadAssetAtPath<Texture2D>(outPath);
        }

        static Color Hex(string h) { ColorUtility.TryParseHtmlString(h, out var c); return c; }

        static TerrainLayer LayerDrumhellerClay(string tint, float gain, float tile, float smooth, float normalScale)
        {
            // Synthesize fine-scale 18-25 cm cracked warm-grey Drumheller bentonite clay + gravel grit,
            // luminance-normalized to the exact measured Drumheller albedo (no double-darkening!).
            string dst = $"{Gen}/Textures/drumheller_clay_v13_albedo.png";
            if (!File.Exists(dst))
            {
                var grit = Load(Tex("Ground091", "albedo"), readable: true);
                var crack = Load(Tex("mud_cracked_dry_riverbed_002", "albedo"), readable: true);
                int sz = 1024;
                var outTex = new Texture2D(sz, sz, TextureFormat.RGBA32, true);
                var linBuf = new Color[sz * sz];
                var px = new Color[sz * sz];
                var lin = Hex(tint).linear;
                double sumLum = 0.0;
                for (int y = 0; y < sz; y++)
                for (int x = 0; x < sz; x++)
                {
                    float u = (x + 0.5f) / sz, v = (y + 0.5f) / sz;
                    Color g1 = grit != null ? grit.GetPixelBilinear(u * 2f, v * 2f).linear : Color.gray;
                    Color c2 = crack != null ? crack.GetPixelBilinear(u, v).linear : Color.gray;
                    Color m = Color.Lerp(g1, c2, 0.30f);
                    float lum = 0.2126f * m.r + 0.7152f * m.g + 0.0722f * m.b;
                    m = Color.Lerp(m, new Color(lum, lum, lum, 1f), 0.62f);
                    linBuf[y * sz + x] = m;
                    sumLum += 0.2126f * m.r + 0.7152f * m.g + 0.0722f * m.b;
                }
                float meanLum = Mathf.Max(0.05f, (float)(sumLum / (sz * sz)));
                float norm = gain / meanLum;
                for (int y = 0; y < sz; y++)
                for (int x = 0; x < sz; x++)
                {
                    float u = (x + 0.5f) / sz, v = (y + 0.5f) / sz;
                    Color m = linBuf[y * sz + x];
                    // Subtle macro dusty bentonite mottling (light chalk patches + weathered clay streaks).
                    float macro = 0.90f + 0.20f * Mathf.PerlinNoise(u * 3.5f + 1.3f, v * 3.5f + 5.7f);
                    m.r = Mathf.Clamp01(m.r * norm * lin.r * macro);
                    m.g = Mathf.Clamp01(m.g * norm * lin.g * macro);
                    m.b = Mathf.Clamp01(m.b * norm * lin.b * macro);
                    var gm = m.gamma; gm.a = 1f;
                    px[y * sz + x] = gm;
                }
                outTex.SetPixels(px); outTex.Apply();
                Directory.CreateDirectory(Path.GetDirectoryName(dst));
                File.WriteAllBytes(dst, outTex.EncodeToPNG());
                Object.DestroyImmediate(outTex);
                AssetDatabase.ImportAsset(dst);
            }
            string path = $"{Gen}/DrumhellerClay.terrainlayer";
            var tl = AssetDatabase.LoadAssetAtPath<TerrainLayer>(path);
            if (tl == null) { tl = new TerrainLayer(); AssetDatabase.CreateAsset(tl, path); }
            tl.diffuseTexture = Load(dst);
            tl.normalMapTexture = Load(Tex("Ground091", "normal"), normal: true);
            tl.maskMapTexture = MaskMap("Ground091", 0.40f);
            tl.tileSize = new Vector2(tile, tile);
            tl.diffuseRemapMin = Vector4.zero;
            tl.diffuseRemapMax = new Vector4(1f, 1f, 1f, 1f);
            tl.maskMapRemapMin = Vector4.zero;
            tl.maskMapRemapMax = new Vector4(1, 1, 1, Mathf.Clamp01(smooth * 1.5f));
            tl.normalScale = normalScale;
            tl.smoothness = smooth;
            tl.metallic = 0f;
            EditorUtility.SetDirty(tl);
            return tl;
        }

        static TerrainLayer LayerDesat(string set, string tint, float gain, float tile, float smooth, float normalScale, float desat)
        {
            var tl = Layer(set, "#FFFFFF", 1.0f, tile, smooth, normalScale);
            string baked = $"{Gen}/Textures/{set}_desat_{tint.TrimStart('#')}_{gain:F2}_albedo.png";
            tl.diffuseTexture = BakeTint(Tex(set, "albedo"), baked, Hex(tint), gain, false, desat);
            tl.diffuseRemapMax = new Vector4(1f, 1f, 1f, 1f);
            EditorUtility.SetDirty(tl);
            return tl;
        }

        static TerrainLayer Layer(string set, string tint, float gain, float tile, float smooth, float normalScale = 1f, string layerName = null)
        {
            string path = $"{Gen}/{(string.IsNullOrEmpty(layerName) ? set : layerName)}.terrainlayer";
            var tl = AssetDatabase.LoadAssetAtPath<TerrainLayer>(path);
            if (tl == null) { tl = new TerrainLayer(); AssetDatabase.CreateAsset(tl, path); }
            tl.diffuseTexture = Load(Tex(set, "albedo"));
            tl.normalMapTexture = Load(Tex(set, "normal"), normal: true);
            tl.maskMapTexture = MaskMap(set, 0.6f);
            tl.tileSize = new Vector2(tile, tile);
            Color c = Hex(tint).linear * gain;
            tl.diffuseRemapMin = Vector4.zero;
            tl.diffuseRemapMax = new Vector4(c.r, c.g, c.b, 1f);
            tl.maskMapRemapMin = Vector4.zero;
            tl.maskMapRemapMax = new Vector4(1, 1, 1, Mathf.Clamp01(smooth * 1.5f));
            tl.normalScale = normalScale;
            tl.smoothness = smooth;
            tl.metallic = 0f;
            EditorUtility.SetDirty(tl);
            return tl;
        }

        static Material LitFromSet(string set, string name, string tint, float gain, Vector2 tiling, float smooth)
        {
            var m = MatAsset(name, "Universal Render Pipeline/Lit");
            var albedo = Load(Tex(set, "albedo"));
            m.SetTexture("_BaseMap", albedo);
            m.SetTextureScale("_BaseMap", tiling);
            var n = Load(Tex(set, "normal"), normal: true);
            if (n != null) { m.SetTexture("_BumpMap", n); m.EnableKeyword("_NORMALMAP"); m.SetTextureScale("_BumpMap", tiling); }
            var ao = Load(Tex(set, "ao"));
            if (ao != null) { m.SetTexture("_OcclusionMap", ao); m.EnableKeyword("_OCCLUSIONMAP"); }
            Color c = Hex(tint) * Mathf.Min(gain, 1.0f);
            m.SetColor("_BaseColor", c);
            m.SetFloat("_Smoothness", smooth);
            m.SetFloat("_Metallic", 0);
            EditorUtility.SetDirty(m);
            return m;
        }

        static Material MatAsset(string name, string shader)
        {
            string p = $"{Gen}/{name}.mat";
            var m = AssetDatabase.LoadAssetAtPath<Material>(p);
            if (m == null) { m = new Material(Shader.Find(shader)); AssetDatabase.CreateAsset(m, p); }
            else if (m.shader.name != shader) m.shader = Shader.Find(shader);
            return m;
        }

        static Material Simple(string name, string hex, float metal, float smooth)
        {
            var m = MatAsset(name, "Universal Render Pipeline/Lit");
            m.SetColor("_BaseColor", Hex(hex)); m.SetFloat("_Metallic", metal); m.SetFloat("_Smoothness", smooth);
            EditorUtility.SetDirty(m); return m;
        }

        /// <summary>
        /// Weathered exterior plywood: sun-bleached grey-tan face veneer with soft rotary-cut grain, darker early-wood
        /// streaks, a few knots/patches and dusty lower edges. Baked once to a texture on the shared Plywood
        /// material (0 extra draw calls; PropFactory.NewLit clears _BaseMap on its clones so markers stay clean).
        /// </summary>
        static Material PlywoodMat()
        {
            string texPath = $"{Gen}/Textures/plywood_weathered_v1.png";
            var tex = AssetDatabase.LoadAssetAtPath<Texture2D>(texPath);
            if (tex == null)
            {
                const int w = 256, h = 512;
                var t = new Texture2D(w, h, TextureFormat.RGBA32, true);
                var px = new Color[w * h];
                Color baseC = Hex("#A48C6A"), grainC = Hex("#7C6548"), greyC = Hex("#9A9284"), knotC = Hex("#5E4A34");
                var knots = new Vector3[] { new Vector3(0.28f, 0.22f, 0.035f), new Vector3(0.71f, 0.63f, 0.028f), new Vector3(0.44f, 0.86f, 0.022f) };
                for (int y = 0; y < h; y++)
                for (int x = 0; x < w; x++)
                {
                    float u = (x + 0.5f) / w, v = (y + 0.5f) / h;
                    // Grain runs along v; wavy rotary-cut figure from low-frequency warp
                    float warp = (Mathf.PerlinNoise(u * 3.0f + 1.1f, v * 1.2f + 4.4f) - 0.5f) * 0.18f;
                    foreach (var k in knots)
                    {
                        float dk = Vector2.Distance(new Vector2(u, v * 0.5f), new Vector2(k.x, k.y * 0.5f));
                        warp += k.z * 1.6f * Mathf.Exp(-dk * dk / (k.z * k.z * 6f)) * Mathf.Sign(u - k.x);
                    }
                    float g = Mathf.Sin((u + warp) * 92f + Mathf.PerlinNoise(u * 18f, v * 2.5f) * 3.0f);
                    float grain = Mathf.Pow(Mathf.Clamp01(g * 0.5f + 0.5f), 6f);
                    float fine = Mathf.PerlinNoise(u * 140f, v * 9f);
                    Color c = Color.Lerp(baseC, grainC, grain * 0.55f + (fine - 0.5f) * 0.18f);
                    // Patchy UV/rain greying, stronger toward the bottom where splash dust collects
                    float weather = Mathf.Clamp01(Mathf.PerlinNoise(u * 4f + 7.7f, v * 3f + 2.2f) * 0.8f + (1f - v) * 0.25f - 0.25f);
                    c = Color.Lerp(c, greyC, weather * 0.55f);
                    foreach (var k in knots)
                    {
                        float dk = Vector2.Distance(new Vector2(u, v * 0.5f), new Vector2(k.x, k.y * 0.5f));
                        c = Color.Lerp(c, knotC, Mathf.Clamp01(1f - dk / k.z) * 0.85f);
                    }
                    float dust = Mathf.Clamp01((0.08f - v) / 0.08f);
                    c = Color.Lerp(c, Hex("#B3A893"), dust * 0.6f);
                    c.a = 1f;
                    px[y * w + x] = c;
                }
                t.SetPixels(px); t.Apply();
                File.WriteAllBytes(texPath, t.EncodeToPNG());
                Object.DestroyImmediate(t);
                AssetDatabase.ImportAsset(texPath);
                tex = AssetDatabase.LoadAssetAtPath<Texture2D>(texPath);
            }
            var m = MatAsset("Plywood", "Universal Render Pipeline/Lit");
            m.SetTexture("_BaseMap", tex);
            m.SetTextureScale("_BaseMap", Vector2.one);
            m.SetColor("_BaseColor", Color.white);
            m.SetFloat("_Metallic", 0f);
            m.SetFloat("_Smoothness", 0.12f);
            EditorUtility.SetDirty(m);
            return m;
        }

        static Material MarkerMat()
        {
            var m = MatAsset("MarkerUnlit", "Universal Render Pipeline/Unlit");
            m.SetColor("_BaseColor", Color.white);
            EditorUtility.SetDirty(m); return m;
        }

        static Material Ghost()
        {
            var m = MatAsset("DebugGhost", "Universal Render Pipeline/Unlit");
            m.SetFloat("_Surface", 1); m.SetFloat("_Blend", 0);
            m.SetOverrideTag("RenderType", "Transparent");
            m.renderQueue = 3000;
            m.SetInt("_SrcBlend", (int)UnityEngine.Rendering.BlendMode.SrcAlpha);
            m.SetInt("_DstBlend", (int)UnityEngine.Rendering.BlendMode.OneMinusSrcAlpha);
            m.SetInt("_ZWrite", 0);
            m.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
            m.SetColor("_BaseColor", new Color(0.1f, 0.8f, 1f, 0.35f));
            EditorUtility.SetDirty(m); return m;
        }

        static PhysicsMaterial Phys(string name, float dyn, float stat)
        {
            string p = $"{Gen}/{name}.physicMaterial";
            var m = AssetDatabase.LoadAssetAtPath<PhysicsMaterial>(p);
            if (m == null) { m = new PhysicsMaterial(name); AssetDatabase.CreateAsset(m, p); }
            m.dynamicFriction = dyn; m.staticFriction = stat; m.bounciness = 0;
            m.frictionCombine = PhysicsMaterialCombine.Minimum; m.bounceCombine = PhysicsMaterialCombine.Minimum;
            EditorUtility.SetDirty(m); return m;
        }

        // ---------------------------------------------------------------- models

        static Material RubbleMat(string matName, string rockDirName, string tint, float gain)
        {
            string dir = $"{Art}/Rocks/{rockDirName}";
            var mat = MatAsset(matName, "Universal Render Pipeline/Lit");
            mat.SetTexture("_BaseMap", BakeTint($"{dir}/{rockDirName}_albedo.jpg", $"{Gen}/Textures/{matName}_{tint.TrimStart('#')}_{gain:F2}_albedo.png", Hex(tint), gain, false, 0.45f));
            var n = Load($"{dir}/{rockDirName}_normal.jpg", normal: true);
            if (n != null) { mat.SetTexture("_BumpMap", n); mat.EnableKeyword("_NORMALMAP"); }
            mat.SetColor("_BaseColor", Color.white);
            mat.SetFloat("_Smoothness", 0.08f);
            mat.enableInstancing = true;
            EditorUtility.SetDirty(mat);
            return mat;
        }

        static GameObject CobblePrefabShared(string name, Material sharedMat)
        {
            string dir = $"{Art}/Rocks/{name}";
            string objPath = $"{dir}/{name}.obj";
            var mi = AssetImporter.GetAtPath(objPath) as ModelImporter;
            if (mi != null && !mi.isReadable) { mi.isReadable = true; mi.SaveAndReimport(); }
            var model = AssetDatabase.LoadAssetAtPath<GameObject>(objPath);
            if (model == null) return null;
            var go = (GameObject)PrefabUtility.InstantiatePrefab(model);
            var rends = go.GetComponentsInChildren<MeshRenderer>();
            foreach (var r in rends)
            {
                r.sharedMaterials = new[] { sharedMat };
                r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            }
            foreach (var tf in go.GetComponentsInChildren<Transform>(true)) tf.gameObject.layer = 10;
            foreach (var mf in go.GetComponentsInChildren<MeshFilter>())
            {
                var mc = mf.gameObject.AddComponent<MeshCollider>();
                mc.sharedMesh = HullProxy(mf.sharedMesh, $"{Gen}/Prefabs/{name}_{mf.name}_hull.asset"); mc.convex = true;
            }
            var prefab = PrefabUtility.SaveAsPrefabAsset(go, $"{Gen}/Prefabs/{name}.prefab");
            Object.DestroyImmediate(go);
            return prefab;
        }

        /// <summary>
        /// Builds 6 lightweight (14-tri) rounded-angular river/shale pebble, clay clod and ironstone prefabs:
        /// a jittered 7-vertex girdle + offset crown + buried keel, flattened natural proportions, smooth-ish
        /// normals (no faceted diamonds) and ~30% of the height modelled BELOW y = 0 so they sit embedded in the clay.
        /// </summary>
        static GameObject[] BuildPebbles(Material paleMat, Material clodMat, Material rustMat)
        {
            var mats = new[] { paleMat, clodMat, rustMat };
            var res = new GameObject[6];
            const int Ring = 7;
            for (int vIdx = 0; vIdx < 6; vIdx++)
            {
                var rng = new System.Random(4099 + vIdx * 197);
                float sx = 0.045f + (float)rng.NextDouble() * 0.040f;      // half-length
                float sz = sx * (0.55f + (float)rng.NextDouble() * 0.35f);  // half-width (elongated river/shale shapes)
                float sy = sx * (0.38f + (float)rng.NextDouble() * 0.22f);  // flattened height
                bool shaleFlake = vIdx % 3 == 2;                             // ironstone/shale chips: thinner & more angular
                if (shaleFlake) sy *= 0.70f;

                // 0 = crown, 1..7 = girdle, 8 = keel (buried)
                var pos = new Vector3[Ring + 2];
                float girdleY = sy * 0.05f;
                pos[0] = new Vector3(((float)rng.NextDouble() - 0.5f) * sx * 0.45f, sy, ((float)rng.NextDouble() - 0.5f) * sz * 0.45f);
                for (int i = 0; i < Ring; i++)
                {
                    float a = i * (2f * Mathf.PI / Ring) + ((float)rng.NextDouble() - 0.5f) * 0.55f;
                    float rj = shaleFlake ? 0.72f + (float)rng.NextDouble() * 0.40f : 0.84f + (float)rng.NextDouble() * 0.22f;
                    pos[1 + i] = new Vector3(Mathf.Cos(a) * sx * rj, girdleY + ((float)rng.NextDouble() - 0.5f) * sy * 0.35f, Mathf.Sin(a) * sz * rj);
                }
                pos[Ring + 1] = new Vector3(0f, -sy * 0.55f, 0f);

                var tris = new List<int>();
                for (int i = 0; i < Ring; i++)
                {
                    int a = 1 + i, b = 1 + (i + 1) % Ring;
                    tris.Add(0); tris.Add(b); tris.Add(a);           // crown fan
                    tris.Add(Ring + 1); tris.Add(a); tris.Add(b);    // keel fan
                }

                // Shared vertices -> averaged normals, nudged toward up so pebbles catch sun like worn stones.
                var nrm = new Vector3[pos.Length];
                for (int f = 0; f < tris.Count; f += 3)
                {
                    Vector3 p0 = pos[tris[f]], p1 = pos[tris[f + 1]], p2 = pos[tris[f + 2]];
                    Vector3 fn = Vector3.Cross(p1 - p0, p2 - p0);
                    nrm[tris[f]] += fn; nrm[tris[f + 1]] += fn; nrm[tris[f + 2]] += fn;
                }
                var uvs = new Vector2[pos.Length];
                for (int i = 0; i < pos.Length; i++)
                {
                    nrm[i] = (nrm[i].normalized + Vector3.up * (shaleFlake ? 0.10f : 0.25f)).normalized;
                    uvs[i] = new Vector2(pos[i].x * 6.5f + vIdx * 0.17f, pos[i].z * 6.5f + pos[i].y * 3.0f + vIdx * 0.31f);
                }

                string mp = $"{Gen}/Prefabs/pebble_{vIdx}_mesh.asset";
                var m = AssetDatabase.LoadAssetAtPath<Mesh>(mp);
                bool cr = m == null;
                if (cr) m = new Mesh();
                m.Clear(); m.name = $"pebble_{vIdx}_mesh";
                m.SetVertices(pos); m.SetNormals(nrm); m.SetUVs(0, uvs); m.SetTriangles(tris, 0);
                m.RecalculateBounds();
                m.RecalculateTangents();
                if (cr) AssetDatabase.CreateAsset(m, mp); else EditorUtility.SetDirty(m);

                var go = new GameObject($"pebble_{vIdx}");
                go.layer = 10;
                go.AddComponent<MeshFilter>().sharedMesh = m;
                var r = go.AddComponent<MeshRenderer>();
                r.sharedMaterial = mats[vIdx % mats.Length];
                r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off; // near cells re-enabled after combining
                res[vIdx] = PrefabUtility.SaveAsPrefabAsset(go, $"{Gen}/Prefabs/pebble_{vIdx}.prefab");
                Object.DestroyImmediate(go);
            }
            return res;
        }

        /// <summary>
        /// Paints one Artemisia cana sprig (woody stem + 13 narrow fanned leaves) into the [u0, u0 + 0.5) half of the atlas.
        /// </summary>
        /// <summary>
        /// Builds 4 volumetric Drumheller silver sagebrush (Artemisia cana) prefabs (~560-680 tris each) matching
        /// circ2025_mm_butte.jpg and circ2024_grass_sage.jpg: dusty warm silver-olive-grey (no mint/cyan), a dark
        /// woody-olive shadow core (right half of the atlas), and irregular 2-4 lobe asymmetric silhouettes.
        /// </summary>
        static GameObject[] BuildSagebrushPrefabs()
        {
            // Fine-leaved sprig atlas painted by tools/make_plant_textures.py (left: sunlit sprig, right: shaded core).
            var sprigTex = Load("Assets/Rover/Art/Plants/sagebrush/sage_sprig.png", plantAlpha: true);

            // Two-sided leaf lighting with partial SSAO (Rover/Foliage): with URP Lit, sprigs inside a near bush went black.
            var mat = MatAsset("DrumhellerSagebrush", "Rover/Foliage");
            mat.SetTexture("_BaseMap", sprigTex);
            mat.SetColor("_BaseColor", new Color(0.84f, 0.85f, 0.84f));
            mat.SetFloat("_Cutoff", 0.35f);
            mat.enableInstancing = true;
            EditorUtility.SetDirty(mat);

            const int Variants = 4;
            var prefabs = new GameObject[Variants];
            for (int vIdx = 0; vIdx < Variants; vIdx++)
            {
                var rng = new System.Random(8123 + vIdx * 431);
                var verts = new List<Vector3>();
                var norms = new List<Vector3>();
                var uvs = new List<Vector2>();
                var triList = new List<int>();

                float bushRadius = 0.34f + (vIdx % 3) * 0.05f;
                float bushHeight = 0.46f + (vIdx % 3) * 0.08f;
                int sprigs = 140 + vIdx * 10; // 140..170 crossed sprigs -> 560..680 tris

                // 2-4 irregular lobes (sub-domes) of different heights/offsets -> organic, non-hemispherical silhouette
                int lobeCount = 2 + (vIdx + rng.Next(2)) % 3;
                var lobeC = new Vector3[lobeCount];
                var lobeR = new float[lobeCount];
                var lobeH = new float[lobeCount];
                float a0 = (float)(rng.NextDouble() * Mathf.PI * 2f);
                for (int l = 0; l < lobeCount; l++)
                {
                    float a = a0 + l * (Mathf.PI * 2f / lobeCount) + (float)(rng.NextDouble() - 0.5) * 0.9f;
                    float off = l == 0 ? bushRadius * 0.12f : bushRadius * (0.38f + (float)rng.NextDouble() * 0.25f);
                    lobeC[l] = new Vector3(Mathf.Cos(a) * off, 0f, Mathf.Sin(a) * off);
                    lobeR[l] = bushRadius * (l == 0 ? 0.80f : 0.50f + (float)rng.NextDouble() * 0.22f);
                    lobeH[l] = bushHeight * (l == 0 ? 1.0f : 0.58f + (float)rng.NextDouble() * 0.32f);
                }

                for (int sIdx = 0; sIdx < sprigs; sIdx++)
                {
                    // Bias more sprigs to the main lobe, the rest spread over side lobes
                    int l = rng.NextDouble() < 0.45 ? 0 : 1 + rng.Next(Mathf.Max(1, lobeCount - 1));
                    if (l >= lobeCount) l = 0;
                    float ring = Mathf.Sqrt((float)rng.NextDouble());
                    float theta = (float)(rng.NextDouble() * Mathf.PI * 2f);
                    float r = ring * lobeR[l] * 0.72f;
                    Vector3 radial = new Vector3(Mathf.Cos(theta), 0f, Mathf.Sin(theta));
                    Vector3 root = lobeC[l] + radial * r + Vector3.up * (-0.03f + (1f - ring) * 0.07f);

                    float tilt = Mathf.Lerp(0.15f, 0.95f, ring) + (float)(rng.NextDouble() - 0.5) * 0.35f;
                    float len = lobeH[l] * Mathf.Lerp(0.85f, 0.50f, ring) * (0.78f + (float)rng.NextDouble() * 0.44f);
                    float wid = len * (0.46f + (float)rng.NextDouble() * 0.18f);
                    // Outward lean measured from the BUSH centre (lobes splay away from each other)
                    Vector3 outDir = (root - Vector3.zero); outDir.y = 0f;
                    outDir = outDir.sqrMagnitude > 1e-6f ? outDir.normalized : radial;
                    outDir = (outDir + radial * 0.6f).normalized;
                    Vector3 upDir = (Vector3.up * Mathf.Cos(tilt) + outDir * Mathf.Sin(tilt)).normalized;
                    float spin = (float)(rng.NextDouble() * System.Math.PI);
                    Vector3 sideA = Vector3.Cross(upDir, new Vector3(Mathf.Cos(spin), 0.1f, Mathf.Sin(spin))).normalized;
                    Vector3 sideB = Vector3.Cross(upDir, sideA).normalized;

                    // Interior / low sprigs sample the dark woody-core half of the atlas
                    bool core = ring < 0.55f && rng.NextDouble() < 0.75 || (l == 0 && ring < 0.3f);
                    float u0 = core ? 0.5f : 0f;
                    Vector3 domeCenter = lobeC[l] + Vector3.up * (lobeH[l] * 0.15f);

                    for (int plane = 0; plane < 2; plane++)
                    {
                        Vector3 side = plane == 0 ? sideA : sideB;
                        int i0 = verts.Count;
                        Vector3 p0 = root - side * (wid * 0.45f);
                        Vector3 p1 = root + side * (wid * 0.45f);
                        Vector3 p2 = root + upDir * len - side * (wid * 0.55f);
                        Vector3 p3 = root + upDir * len + side * (wid * 0.55f);

                        // Lobe-centred dome normals with a milder up bias: sunlit crown, shaded flanks & underside
                        Vector3 n0 = (p0 - domeCenter + Vector3.up * 0.12f).normalized;
                        Vector3 n1 = (p1 - domeCenter + Vector3.up * 0.12f).normalized;
                        Vector3 n2 = (p2 - domeCenter + Vector3.up * 0.25f).normalized;
                        Vector3 n3 = (p3 - domeCenter + Vector3.up * 0.25f).normalized;

                        verts.Add(p0); norms.Add(n0); uvs.Add(new Vector2(u0, 0f));
                        verts.Add(p1); norms.Add(n1); uvs.Add(new Vector2(u0 + 0.5f, 0f));
                        verts.Add(p2); norms.Add(n2); uvs.Add(new Vector2(u0, 1f));
                        verts.Add(p3); norms.Add(n3); uvs.Add(new Vector2(u0 + 0.5f, 1f));

                        triList.Add(i0); triList.Add(i0 + 2); triList.Add(i0 + 1);
                        triList.Add(i0 + 1); triList.Add(i0 + 2); triList.Add(i0 + 3);
                    }
                }

                string mp = $"{Gen}/Prefabs/sagebrush_{vIdx}_mesh.asset";
                var m = AssetDatabase.LoadAssetAtPath<Mesh>(mp);
                bool cr = m == null;
                if (cr) m = new Mesh();
                m.Clear(); m.name = $"sagebrush_{vIdx}_mesh";
                m.SetVertices(verts); m.SetNormals(norms); m.SetUVs(0, uvs);
                m.SetTriangles(triList, 0);
                m.RecalculateBounds();
                if (cr) AssetDatabase.CreateAsset(m, mp); else EditorUtility.SetDirty(m);

                var go = new GameObject($"sagebrush_{vIdx}");
                go.layer = 10;
                go.AddComponent<MeshFilter>().sharedMesh = m;
                var rComp = go.AddComponent<MeshRenderer>();
                rComp.sharedMaterial = mat;
                rComp.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off; // near cells re-enabled after combining
                AddCullLod(go, new Renderer[] { rComp }, 0.015f);
                prefabs[vIdx] = PrefabUtility.SaveAsPrefabAsset(go, $"{Gen}/Prefabs/sagebrush_{vIdx}.prefab");
                Object.DestroyImmediate(go);
                Debug.Log($"[WorldAssetsBuilder] sagebrush_{vIdx}: {triList.Count / 3} tris, {lobeCount} lobes, size {m.bounds.size}");
            }
            return prefabs;
        }

        static GameObject CobblePrefab(string name, string tint, float gain) => ModelPrefab($"{Art}/Rocks/{name}", name, tint, gain, plant: false, cobble: true);
        static GameObject RockPrefab(string name, string tint, float gain) => ModelPrefab($"{Art}/Rocks/{name}", name, tint, gain, plant: false, cobble: false);
        static GameObject PlantPrefab(string name, string tint, float gain) => ModelPrefab($"{Art}/Plants/{name}", name, tint, gain, plant: true, cobble: false);

        /// <summary>
        /// Cuts a plant model that holds several clumps side by side along X into one prefab per clump. Triangles go
        /// to the slice that holds their centroid; each slice is recentred on its XZ mean (base height kept).
        /// edges are in the OBJ file's X; Unity's importer may mirror X, which is detected from the bounds.
        /// </summary>
        static GameObject[] SplitPlant(string name, string tint, float gain, float[] edges)
        {
            var whole = PlantPrefab(name, tint, gain);
            var mf = whole != null ? whole.GetComponentInChildren<MeshFilter>() : null;
            if (mf == null || mf.sharedMesh == null) return whole != null ? new[] { whole } : new GameObject[0];
            var src = mf.sharedMesh;
            var mats = mf.GetComponent<MeshRenderer>().sharedMaterials;
            var toRoot = whole.transform.worldToLocalMatrix * mf.transform.localToWorldMatrix;
            var sv = src.vertices; var sn = src.normals; var suv = src.uv;
            var v = new Vector3[sv.Length]; var nrm = new Vector3[sv.Length];
            float meanX = 0;
            for (int i = 0; i < sv.Length; i++)
            {
                v[i] = toRoot.MultiplyPoint3x4(sv[i]); meanX += v[i].x;
                nrm[i] = sn.Length == sv.Length ? toRoot.MultiplyVector(sn[i]).normalized : Vector3.up;
            }
            float sign = meanX / Mathf.Max(1, sv.Length) < 0 ? -1f : 1f;
            var result = new List<GameObject>();
            for (int b = 0; b + 1 < edges.Length; b++)
            {
                float lo = Mathf.Min(edges[b] * sign, edges[b + 1] * sign), hi = Mathf.Max(edges[b] * sign, edges[b + 1] * sign);
                var map = new Dictionary<int, int>();
                var nv = new List<Vector3>(); var nn = new List<Vector3>(); var nuv = new List<Vector2>();
                var subs = new List<int>[src.subMeshCount];
                int triCount = 0;
                for (int sm = 0; sm < src.subMeshCount; sm++)
                {
                    subs[sm] = new List<int>();
                    var t = src.GetTriangles(sm);
                    bool isLeaf = src.subMeshCount > 1 && sm > 0;
                    int localIdx = 0;
                    for (int k = 0; k + 2 < t.Length; k += 3)
                    {
                        float cx = (v[t[k]].x + v[t[k + 1]].x + v[t[k + 2]].x) / 3f;
                        if (cx < lo || cx >= hi) continue;
                        // Thin inner twigs 50%, keep 67% of outer silvery-olive leaves so bushes stay velvety & lean.
                        int idxNow = localIdx++;
                        if (isLeaf ? (idxNow % 3 == 2) : (idxNow % 2 == 1)) continue;
                        for (int q = 0; q < 3; q++)
                        {
                            int o = t[k + q];
                            if (!map.TryGetValue(o, out int idx))
                            {
                                idx = nv.Count; map[o] = idx;
                                nv.Add(v[o]); nn.Add(nrm[o]); nuv.Add(suv.Length == sv.Length ? suv[o] : Vector2.zero);
                            }
                            subs[sm].Add(idx);
                        }
                        triCount++;
                    }
                }
                if (triCount == 0) continue;
                Vector3 c = Vector3.zero;
                float maxY = 0.01f;
                foreach (var p in nv) { c += p; if (p.y > maxY) maxY = p.y; }
                c /= nv.Count; c.y = 0;
                Vector3 domeCenter = new Vector3(0f, maxY * 0.25f, 0f);
                for (int i = 0; i < nv.Count; i++)
                {
                    nv[i] -= c;
                    // Blend normals toward a soft upward-biased spherical dome so sagebrush reads as velvety rounded mounds.
                    Vector3 domeN = (nv[i] - domeCenter + Vector3.up * (maxY * 0.65f)).normalized;
                    nn[i] = Vector3.Lerp(nn[i], domeN, 0.78f).normalized;
                }

                string meshPath = $"{Gen}/Prefabs/{name}_{b}_mesh.asset";
                var m = AssetDatabase.LoadAssetAtPath<Mesh>(meshPath);
                bool create = m == null;
                if (create) m = new Mesh();
                m.Clear();
                m.name = $"{name}_{b}_mesh";
                m.indexFormat = nv.Count > 65000 ? UnityEngine.Rendering.IndexFormat.UInt32 : UnityEngine.Rendering.IndexFormat.UInt16;
                m.SetVertices(nv); m.SetNormals(nn); m.SetUVs(0, nuv);
                m.subMeshCount = src.subMeshCount;
                for (int sm = 0; sm < src.subMeshCount; sm++) m.SetTriangles(subs[sm], sm);
                m.RecalculateBounds(); m.RecalculateTangents();
                if (create) AssetDatabase.CreateAsset(m, meshPath); else EditorUtility.SetDirty(m);

                var go = new GameObject($"{name}_{b}");
                go.layer = 10; // Scatter layer
                go.AddComponent<MeshFilter>().sharedMesh = m;
                var r = go.AddComponent<MeshRenderer>();
                var sm2 = new Material[src.subMeshCount];
                // Give submesh 0 (woody inner stems) a weathered silvery-brown Drumheller sage stem tone!
                var woodMat = Simple("SagebrushWoodCore", "#6E6B5C", 0f, 0.08f);
                woodMat.enableInstancing = true;
                for (int k = 0; k < sm2.Length; k++)
                    sm2[k] = (src.subMeshCount > 1 && k == 0) ? woodMat : mats[Mathf.Min(k, mats.Length - 1)];
                r.sharedMaterials = sm2;
                r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off; // Grounded via SSAO; saves 4-cascade alpha-clip shadow cost
                AddCullLod(go, new Renderer[] { r }, 0.015f);
                result.Add(PrefabUtility.SaveAsPrefabAsset(go, $"{Gen}/Prefabs/{name}_{b}.prefab"));
                Object.DestroyImmediate(go);
                Debug.Log($"[WorldAssetsBuilder] {name}_{b}: {triCount} tris, x [{lo:0.00}, {hi:0.00}), size {m.bounds.size}");
            }
            return result.Count > 0 ? result.ToArray() : new[] { whole };
        }

        /// <summary>
        /// Prairie bunchgrass clumps for the terrain detail system (GPU instanced), from the CC0 Poly Haven
        /// grass_medium_02 scan: each clump mesh is baked upright at metre scale with its base at y = 0, and shares
        /// one Rover/PrairieGrass material that mixes the green and cured albedos by world patches.
        /// </summary>
        static GameObject[] BuildGrassClumps()
        {
            const string dir = "Assets/Rover/Art/Plants/grass_medium_02";
            string fbx = $"{dir}/grass_medium_02.fbx";
            var mi = AssetImporter.GetAtPath(fbx) as ModelImporter;
            if (mi == null) { Debug.LogWarning("[WorldAssetsBuilder] missing " + fbx); return new GameObject[0]; }
            if (!mi.isReadable || mi.materialImportMode != ModelImporterMaterialImportMode.None)
            {
                mi.isReadable = true;
                mi.materialImportMode = ModelImporterMaterialImportMode.None;
                mi.SaveAndReimport();
            }
            var model = AssetDatabase.LoadAssetAtPath<GameObject>(fbx);

            var green = Load($"{dir}/grass_medium_02_green.png", plantAlpha: true);
            var cured = Load($"{dir}/grass_medium_02_cured.png");
            var mat = MatAsset("PrairieGrassDetail", "Rover/PrairieGrass");
            mat.SetTexture("_BaseMap", green);
            mat.SetTexture("_DryMap", cured);
            mat.SetFloat("_Cutoff", 0.35f);
            mat.SetFloat("_DryAmount", 0.48f);
            mat.SetFloat("_RootDarken", 0.25f);
            mat.SetColor("_DryTint", new Color(1.22f, 1.45f, 1.32f, 1f));
            mat.enableInstancing = true;
            EditorUtility.SetDirty(mat);

            var prefabs = new List<GameObject>();
            foreach (var mf in model.GetComponentsInChildren<MeshFilter>())
            {
                var src = mf.sharedMesh;
                var t = mf.transform;
                var mtx = Matrix4x4.TRS(Vector3.zero, t.localRotation, t.localScale);
                var v = src.vertices;
                var nrm = src.normals;
                var min = new Vector3(float.MaxValue, float.MaxValue, float.MaxValue);
                var max = -min;
                for (int i = 0; i < v.Length; i++)
                {
                    v[i] = mtx.MultiplyPoint3x4(v[i]);
                    nrm[i] = mtx.MultiplyVector(nrm[i]).normalized;
                    min = Vector3.Min(min, v[i]); max = Vector3.Max(max, v[i]);
                }
                var shift = new Vector3(-(min.x + max.x) * 0.5f, -min.y - 0.03f, -(min.z + max.z) * 0.5f);
                for (int i = 0; i < v.Length; i++) v[i] += shift;

                string name = $"prairie_grass_{src.name.Substring(src.name.Length - 1)}";
                string meshPath = $"{Gen}/Prefabs/{name}_mesh.asset";
                var m = AssetDatabase.LoadAssetAtPath<Mesh>(meshPath);
                bool create = m == null;
                if (create) m = new Mesh();
                m.Clear();
                m.name = name + "_mesh";
                m.SetVertices(v); m.SetNormals(nrm); m.SetUVs(0, new List<Vector2>(src.uv));
                m.SetTriangles(src.triangles, 0);
                m.RecalculateBounds();
                if (create) AssetDatabase.CreateAsset(m, meshPath); else EditorUtility.SetDirty(m);

                var go = new GameObject(name);
                go.layer = 10; // Scatter layer
                go.AddComponent<MeshFilter>().sharedMesh = m;
                var r = go.AddComponent<MeshRenderer>();
                r.sharedMaterial = mat;
                // Thousands of instanced clumps in four shadow cascades cost more than they add; the shader darkens
                // the blade bases instead.
                r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
                prefabs.Add(PrefabUtility.SaveAsPrefabAsset(go, $"{Gen}/Prefabs/{name}.prefab"));
                Object.DestroyImmediate(go);
                Debug.Log($"[WorldAssetsBuilder] {name}: {src.triangles.Length / 3} tris, size {m.bounds.size}");
            }
            prefabs.Sort((a, b) => string.CompareOrdinal(a.name, b.name));
            return prefabs.ToArray();
        }

        /// <summary>
        /// Material for the crossed-card grass tufts (distant clumps and the filler tufts between the 3D clumps),
        /// painted by tools/make_plant_textures.py. The tuft colours are already the target straw and green.
        /// </summary>
        static Material BuildGrassCardMaterial()
        {
            const string dir = "Assets/Rover/Art/Plants/grass_tuft";
            var green = Load($"{dir}/tuft_green.png", plantAlpha: true);
            var cured = Load($"{dir}/tuft_cured.png");
            if (green == null || cured == null) return null;
            var mat = MatAsset("PrairieGrassCard", "Rover/PrairieGrass");
            mat.SetTexture("_BaseMap", green);
            mat.SetTexture("_DryMap", cured);
            mat.SetFloat("_Cutoff", 0.4f);
            mat.SetFloat("_DryAmount", 0.48f);
            mat.SetFloat("_RootDarken", 0.35f);
            mat.SetFloat("_Translucency", 0.2f);
            mat.SetColor("_GreenTint", new Color(0.85f, 0.85f, 0.8f, 1f));
            mat.SetColor("_DryTint", new Color(0.72f, 0.72f, 0.70f, 1f));
            mat.enableInstancing = true;
            EditorUtility.SetDirty(mat);
            return mat;
        }

        static void AddCullLod(GameObject go, Renderer[] renderers, float cullHeight)
        {
            var lod = go.GetComponent<LODGroup>();
            if (lod == null) lod = go.AddComponent<LODGroup>();
            lod.SetLODs(new[] { new LOD(cullHeight, renderers) });
            lod.RecalculateBounds();
        }

        static GameObject ModelPrefab(string dir, string name, string tint, float gain, bool plant, bool cobble)
        {
            string objPath = $"{dir}/{name}.obj";
            if (cobble)
            {
                var mi = AssetImporter.GetAtPath(objPath) as ModelImporter;
                if (mi != null && !mi.isReadable) { mi.isReadable = true; mi.SaveAndReimport(); }
            }
            var model = AssetDatabase.LoadAssetAtPath<GameObject>(objPath);
            if (model == null) { Debug.LogWarning("[WorldAssetsBuilder] missing " + objPath); return null; }
            var mat = MatAsset(name, "Universal Render Pipeline/Lit");
            string albedoPath = File.Exists($"{dir}/{name}_albedo.png") && plant ? $"{dir}/{name}_albedo.png" : $"{dir}/{name}_albedo.jpg";
            // The source albedos are much darker than the measured palette and a _BaseColor cannot exceed 1, so bake
            // the linear tint and gain into a generated texture and keep _BaseColor white.
            mat.SetTexture("_BaseMap", BakeTint(albedoPath, $"{Gen}/Textures/{name}_{tint.TrimStart('#')}_{gain:F1}_albedo.png", Hex(tint), gain, plant));
            var n = Load($"{dir}/{name}_normal.jpg", normal: true);
            if (n != null) { mat.SetTexture("_BumpMap", n); mat.EnableKeyword("_NORMALMAP"); }
            mat.SetColor("_BaseColor", Color.white);
            mat.SetFloat("_Smoothness", 0.08f);
            mat.enableInstancing = true;
            if (plant)
            {
                mat.SetFloat("_AlphaClip", 1); mat.SetFloat("_Cutoff", 0.16f); mat.EnableKeyword("_ALPHATEST_ON");
                mat.SetFloat("_Cull", 0);
            }
            EditorUtility.SetDirty(mat);

            var go = (GameObject)PrefabUtility.InstantiatePrefab(model);
            var rends = go.GetComponentsInChildren<MeshRenderer>();
            foreach (var r in rends)
            {
                // Keep one slot per submesh (the bush has twigs, leaves and stems).
                var mats = new Material[Mathf.Max(1, r.sharedMaterials.Length)];
                for (int k = 0; k < mats.Length; k++) mats[k] = mat;
                r.sharedMaterials = mats;
                if (cobble) r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            }
            if (cobble)
            {
                foreach (var tf in go.GetComponentsInChildren<Transform>(true)) tf.gameObject.layer = 10; // Scatter layer
                AddCullLod(go, rends, 0.022f);
            }
            else if (!plant)
            {
                AddCullLod(go, rends, 0.032f);
            }
            if (!plant)
            {
                foreach (var mf in go.GetComponentsInChildren<MeshFilter>())
                {
                    var mc = mf.gameObject.AddComponent<MeshCollider>();
                    mc.sharedMesh = HullProxy(mf.sharedMesh, $"{Gen}/Prefabs/{name}_{mf.name}_hull.asset"); mc.convex = true;
                }
            }
            string prefabPath = $"{Gen}/Prefabs/{name}.prefab";
            var prefab = PrefabUtility.SaveAsPrefabAsset(go, prefabPath);
            Object.DestroyImmediate(go);
            return prefab;
        }

        static Texture2D BakeTint(string src, string dst, Color tint, float gain, bool alpha, float desatOverride = -1f)
        {
            if (File.Exists(dst)) return Load(dst, plantAlpha: alpha);
            var srcTex = Load(src, linear: false, readable: true);
            if (srcTex == null) return null;
            var lin = tint.linear;
            float desat = desatOverride >= 0f ? desatOverride : (alpha ? 0.78f : 0.48f);
            var px = srcTex.GetPixels();
            for (int i = 0; i < px.Length; i++)
            {
                var c = px[i].linear;
                float y = 0.2126f * c.r + 0.7152f * c.g + 0.0722f * c.b;
                if (alpha)
                {
                    // Lift dark rooibos leaves/twigs into powdery silver-blue-green Drumheller sagebrush reflectance.
                    float lifted = Mathf.Lerp(0.18f, 0.58f, Mathf.Pow(Mathf.Clamp01(y * 12f), 0.55f));
                    c = new Color(lifted, lifted, lifted, c.a);
                }
                else
                {
                    c = Color.Lerp(c, new Color(y, y, y, c.a), desat);
                }
                c.r = Mathf.Clamp01(c.r * lin.r * gain); c.g = Mathf.Clamp01(c.g * lin.g * gain); c.b = Mathf.Clamp01(c.b * lin.b * gain);
                var g = c.gamma; g.a = px[i].a; px[i] = g;
            }
            var outTex = new Texture2D(srcTex.width, srcTex.height, TextureFormat.RGBA32, false);
            outTex.SetPixels(px); outTex.Apply();
            Directory.CreateDirectory(Path.GetDirectoryName(dst));
            File.WriteAllBytes(dst, outTex.EncodeToPNG());
            Object.DestroyImmediate(outTex);
            AssetDatabase.ImportAsset(dst);
            return Load(dst, plantAlpha: alpha);
        }

        /// <summary>
        /// Small point set for convex cooking: the support vertex of the source mesh in ~90 directions. Its hull stays
        /// under PhysX's 256-polygon limit, so no runtime warnings and fast cooking.
        /// </summary>
        static Mesh HullProxy(Mesh src, string path)
        {
            var v = src.vertices;
            var pts = new List<Vector3>();
            const int n = 90;
            float golden = Mathf.PI * (3f - Mathf.Sqrt(5f));
            for (int i = 0; i < n; i++)
            {
                float y = 1f - 2f * (i + 0.5f) / n, r = Mathf.Sqrt(1f - y * y), th = golden * i;
                var d = new Vector3(Mathf.Cos(th) * r, y, Mathf.Sin(th) * r);
                int best = 0; float bd = float.MinValue;
                for (int k = 0; k < v.Length; k++) { float dot = Vector3.Dot(v[k], d); if (dot > bd) { bd = dot; best = k; } }
                if (!pts.Contains(v[best])) pts.Add(v[best]);
            }
            var m = AssetDatabase.LoadAssetAtPath<Mesh>(path);
            bool create = m == null;
            if (create) m = new Mesh();
            m.Clear();
            m.name = Path.GetFileNameWithoutExtension(path);
            m.SetVertices(pts);
            var tris = new List<int>();
            for (int i = 0; i < pts.Count; i++) { tris.Add(i); tris.Add((i + 1) % pts.Count); tris.Add((i + 2) % pts.Count); }
            m.SetTriangles(tris, 0);
            m.RecalculateBounds();
            if (create) AssetDatabase.CreateAsset(m, path); else EditorUtility.SetDirty(m);
            return m;
        }

        // ---------------------------------------------------------------- sky

        static Material SkyProcedural()
        {
            var m = MatAsset("SkyProcedural", "Skybox/Procedural");
            m.SetFloat("_SunSize", 0.035f);
            m.SetFloat("_SunSizeConvergence", 6f);
            m.SetFloat("_AtmosphereThickness", 1.05f);
            m.SetColor("_SkyTint", Hex("#828A94"));
            m.SetColor("_GroundColor", Hex("#A49B87"));
            m.SetFloat("_Exposure", 1.70f);
            EditorUtility.SetDirty(m); return m;
        }

        static Material SkyHdri(string name, float exposure = 1.0f, string texSuffix = "")
        {
            string texPath = $"{Art}/HDRI/{name}{texSuffix}.hdr";
            var imp = AssetImporter.GetAtPath(texPath) as TextureImporter;
            if (imp != null && (imp.mipmapEnabled || imp.wrapModeV != TextureWrapMode.Clamp || imp.anisoLevel != 0))
            {
                // Disable mipmaps + clamp V on panoramic HDRIs to eliminate the vertical 1 px wrap seam line.
                imp.mipmapEnabled = false;
                imp.wrapModeU = TextureWrapMode.Repeat;
                imp.wrapModeV = TextureWrapMode.Clamp;
                imp.anisoLevel = 0;
                imp.SaveAndReimport();
            }
            var tex = AssetDatabase.LoadAssetAtPath<Texture>(texPath);
            var m = MatAsset("Sky_" + name, "Skybox/Panoramic");
            m.SetTexture("_MainTex", tex);
            m.SetFloat("_Exposure", exposure);
            m.SetFloat("_Mapping", 1f); // Latitude Longitude Layout
            m.SetFloat("_ImageType", 0f); // 360 Degrees
            EditorUtility.SetDirty(m); return m;
        }

        static void Ensure(string p)
        {
            if (AssetDatabase.IsValidFolder(p)) return;
            AssetDatabase.CreateFolder(Path.GetDirectoryName(p).Replace('\\', '/'), Path.GetFileName(p));
        }
    }
}
