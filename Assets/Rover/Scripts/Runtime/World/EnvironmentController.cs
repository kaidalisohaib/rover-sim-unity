using System;
using System.Globalization;
using Ros2UnitySensors.Core;
using Rover.Scenario;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace Rover.World
{
    /// <summary>
    /// Lighting and weather: real sun position for the scenario date/time at the datum (NOAA solar position
    /// algorithm), presets (midday, golden_hour, night, overcast, wet), sky, fog/haze, post-processing and wetness
    /// (darker, glossier ground and lower friction).
    /// </summary>
    public class EnvironmentController : MonoBehaviour
    {
        public Light Sun;
        public Volume PostVolume;
        public float SunElevationDeg { get; private set; }
        public float SunAzimuthDeg { get; private set; }
        public string Preset { get; private set; } = "midday";
        public float Wetness { get; private set; }

        Light[] _roverLights;
        readonly System.Collections.Generic.List<TerrainLayer> _wetLayers = new System.Collections.Generic.List<TerrainLayer>();
        Material _sky;
        const float HdriSunBearingDeg = 125f;

        void Awake()
        {
            if (Sun == null)
            {
                foreach (var l in FindObjectsByType<Light>(FindObjectsSortMode.None)) if (l.type == LightType.Directional) { Sun = l; break; }
                if (Sun == null)
                {
                    var go = new GameObject("Sun");
                    Sun = go.AddComponent<Light>();
                    Sun.type = LightType.Directional;
                }
            }
            Sun.shadows = LightShadows.Soft;
            RenderSettings.sun = Sun;
            if (PostVolume == null) PostVolume = CreateVolume();
        }

        Volume CreateVolume()
        {
            var go = new GameObject("PostProcess");
            go.transform.SetParent(transform, false);
            var v = go.AddComponent<Volume>();
            v.isGlobal = true;
            var p = ScriptableObject.CreateInstance<VolumeProfile>();
            var tm = p.Add<Tonemapping>(true); tm.mode.Override(TonemappingMode.ACES);
            var ca = p.Add<ColorAdjustments>(true); ca.postExposure.Override(-0.14f); ca.saturation.Override(-1f); ca.contrast.Override(22f);
            var bl = p.Add<Bloom>(true); bl.intensity.Override(0.08f); bl.threshold.Override(1.30f);
            p.Add<WhiteBalance>(true).temperature.Override(0f);
            v.sharedProfile = p;
            return v;
        }

        public void Apply(EnvironmentSpec e)
        {
            Preset = string.IsNullOrEmpty(e.Preset) ? "midday" : e.Preset;
            string time = e.Time;
            if (string.IsNullOrEmpty(time))
                time = Preset == "golden_hour" ? "20:15" : Preset == "night" ? "23:00" : Preset == "overcast" ? "13:00" : "12:30";
            float haze = e.Haze >= 0 ? e.Haze : Preset == "overcast" ? 0.5f : Preset == "golden_hour" ? 0.25f : 0.22f;
            Wetness = e.Wetness >= 0 ? e.Wetness : Preset == "wet" ? 0.8f : 0f;

            DateTime local;
            if (!DateTime.TryParseExact($"{e.Date} {time}", "yyyy-MM-dd HH:mm", CultureInfo.InvariantCulture, DateTimeStyles.None, out local))
                local = new DateTime(2027, 8, 7, 12, 30, 0);
            var utc = local.AddHours(-e.UtcOffsetH);
            double lat = GeoReference.HasDatum ? GeoReference.DatumLat : 51.47, lon = GeoReference.HasDatum ? GeoReference.DatumLon : -112.75;
            SolarPosition(utc, lat, lon, out double el, out double az);
            SunElevationDeg = (float)el; SunAzimuthDeg = (float)az;

            // Light direction: from the sun towards the ground. Unity: +Z north, +X east; bearing az clockwise from north.
            Sun.transform.rotation = Quaternion.Euler((float)el, (float)az + 180f, 0f);

            var wa = WorldAssets.Instance;
            // The low-sun panorama is bright near the horizon; dimmed so the sky above the hills keeps its blue at
            // the exposure the terrain needs (the ambient is scaled back up below, so the terrain does not darken).
            const float GoldenSkyExposure = 0.7f;
            bool overcast = Preset == "overcast" || Preset == "wet";
            float dayFactor = Mathf.Clamp01((float)(el + 4) / 12f);
            Sun.enabled = el > -6;
            Sun.useColorTemperature = true;
            // A high sun is ~5800 K, but cameras white-balance it to neutral (6500 K renders white here); low sun stays warm.
            Sun.colorTemperature = Mathf.Lerp(2100f, 6500f, Mathf.Clamp01((float)el / 45f));
            Sun.intensity = (overcast ? 0.15f : Preset == "golden_hour" ? 1.8f : 1.58f) * dayFactor;
            Sun.shadowStrength = overcast ? 0.35f : 0.94f;

            // Bright cerulean Alberta partly-cloudy PureSky HDRI (sunlit cumulus/cirrus clouds, clean horizon).
            Material srcSky = null;
            if (wa != null && Preset == "midday" && wa.HdriSkies != null && wa.HdriSkies.Length > 3 && wa.HdriSkies[3] != null)
                srcSky = wa.HdriSkies[3]; // partly cloudy: CIRC photos almost always show cumulus/cirrus
            else if (wa != null && overcast && wa.HdriSkies != null && wa.HdriSkies.Length > 2 && wa.HdriSkies[2] != null)
                srcSky = wa.HdriSkies[2]; // overcast sky with a clean horizon
            else if (wa != null && Preset == "golden_hour" && wa.HdriSkies != null && wa.HdriSkies.Length > 1 && wa.HdriSkies[1] != null)
                srcSky = wa.HdriSkies[1]; // low sun with broken cloud
            else if (wa != null && wa.ProceduralSky != null)
                srcSky = wa.ProceduralSky;

            if (srcSky != null)
            {
                if (_sky != null) Destroy(_sky);
                var sky = _sky = new Material(srcSky);
                // Turn the panorama so its sun sits under the directional light. The panoramic skybox samples bearing
                // (view bearing + _Rotation), and every bundled HDRI has its sun at bearing ~125 deg (u ~0.6) unrotated.
                if (sky.HasProperty("_Rotation"))
                    sky.SetFloat("_Rotation", Mathf.Repeat(HdriSunBearingDeg - (float)az, 360f));
                // Panoramic tint 0.5 = neutral. Site photos show a pale cyan-blue sky (L* 75-80, a* -2..-8, b* -12..-21);
                // less green than neutral keeps it off cyan (a* -1..-5 on the renders, photos -3..-8).
                if (sky.HasProperty("_Tint") && Preset == "midday")
                    sky.SetColor("_Tint", new Color(0.485f, 0.47f, 0.53f));
                if (sky.HasProperty("_AtmosphereThickness"))
                    sky.SetFloat("_AtmosphereThickness", overcast ? 1.6f : Preset == "golden_hour" ? 1.15f : 1.05f);
                if (sky.HasProperty("_Exposure"))
                    sky.SetFloat("_Exposure", Preset == "night" ? 0.05f : overcast ? 0.90f : srcSky == wa.ProceduralSky ? 1.68f
                        : Preset == "golden_hour" ? GoldenSkyExposure : 1.85f);
                if (overcast && sky.HasProperty("_SkyTint")) sky.SetColor("_SkyTint", new Color(0.62f, 0.64f, 0.66f));
                RenderSettings.skybox = sky;
            }
            RenderSettings.ambientMode = AmbientMode.Skybox;
            RenderSettings.ambientIntensity = Preset == "night" ? 0.15f : overcast ? 0.95f : Preset == "golden_hour" ? 0.75f : 0.38f;
            RenderSettings.reflectionIntensity = Preset == "night" ? 0.1f : 0.82f;
            DynamicGI.UpdateEnvironment();
            AddGroundBounce((float)el, overcast);
            if (Preset == "golden_hour") WarmAmbient(new Color(1.15f, 0.97f, 0.85f) * (1.8f / GoldenSkyExposure));
            ApplyCloudShadows(Preset == "midday");
            if (PostVolume != null && PostVolume.sharedProfile.TryGet<Bloom>(out var bloom))
            {
                // A low sun in frame veils the lens: wider, stronger bloom at golden hour.
                bloom.intensity.Override(Preset == "golden_hour" ? 0.35f : 0.08f);
                bloom.threshold.Override(Preset == "golden_hour" ? 1.0f : 1.30f);
                bloom.scatter.Override(Preset == "golden_hour" ? 0.85f : 0.7f);
            }
            RefreshReflections();

            // Subtle warm-blue atmospheric haze lifting distant hill shadow blacks without bleaching foreground clay.
            RenderSettings.fog = haze > 0.01f;
            RenderSettings.fogMode = FogMode.ExponentialSquared;
            RenderSettings.fogDensity = Mathf.Lerp(0.0010f, 0.0036f, haze);
            Color hazeCol = Preset == "night" ? new Color(0.02f, 0.02f, 0.03f)
                : Preset == "golden_hour" ? new Color(0.85f, 0.70f, 0.55f)
                : overcast ? new Color(0.68f, 0.70f, 0.72f) : new Color(0.68f, 0.76f, 0.85f);
            RenderSettings.fogColor = hazeCol;

            if (PostVolume != null && PostVolume.sharedProfile.TryGet<ColorAdjustments>(out var ca))
                // A camera facing a low sun exposes for the shadowed terrain, not the sky.
                ca.postExposure.Override(Preset == "night" ? 0.6f : Preset == "golden_hour" ? 0.75f : -0.14f);
            // Phone and webcam auto white balance only partly corrects a low sun, so evening frames stay warm.
            if (PostVolume != null && PostVolume.sharedProfile.TryGet<WhiteBalance>(out var wbal))
                wbal.temperature.Override(Preset == "golden_hour" ? 3f : 0f);

            var wb = FindAnyObjectByType<WorldBuilder>();
            if (wb != null) wb.ApplyShaderEnvironment(Sun.transform.forward, Wetness, hazeCol);

            ApplyWetness(Wetness);
            SetRoverLights(Preset == "night" || el < -2);
        }

        /// <summary>
        /// The sky-only panoramas have a dim blue lower hemisphere, so anything facing down or sideways (shrub
        /// interiors, pebble flanks, the rover's underside) got almost no fill. On site that light comes from the
        /// sunlit clay, so add it to the ambient probe as a warm light from below.
        /// </summary>
        void AddGroundBounce(float sunElDeg, bool overcast)
        {
            var sh = RenderSettings.ambientProbe;
            float sunIrr = Sun.enabled ? Sun.intensity * Mathf.Max(0f, Mathf.Sin(sunElDeg * Mathf.Deg2Rad)) : 0f;
            Color sunCol = Sun.useColorTemperature ? Mathf.CorrelatedColorTemperatureToRGB(Sun.colorTemperature) * Sun.color : Sun.color;
            // Mean apron albedo (clay and pale silt skins), linear. A sunlit ground hemisphere sends back about
            // albedo x sun irradiance to a surface facing down, so shaded rover and plant sides keep a warm fill.
            var clay = new Color(0.47f, 0.45f, 0.40f);
            float k = 0.80f * sunIrr + (overcast ? 0.20f : 0.05f);
            sh.AddDirectionalLight(Vector3.down, clay * sunCol, k);
            RenderSettings.ambientMode = AmbientMode.Custom;
            RenderSettings.ambientProbe = sh;
        }

        /// <summary>Low-sun skylight reaching shaded faces is warmed by the lit ground and the horizon glow, so
        /// shadows read neutral-warm rather than blue (site golden-hour photos).</summary>
        static void WarmAmbient(Color tint)
        {
            var sh = RenderSettings.ambientProbe;
            for (int c = 0; c < 3; c++)
            for (int k = 0; k < 9; k++) sh[c, k] *= tint[c];
            RenderSettings.ambientMode = AmbientMode.Custom;
            RenderSettings.ambientProbe = sh;
        }

        Texture2D _cloudCookie;

        /// <summary>
        /// Cumulus shadows for the partly cloudy sky: a tileable cookie on the sun (about 30% cover, 1.2 km tile,
        /// edges soft over 30-60 m), so the apron and hills carry large drifting-cloud shadow patches like the site
        /// photos. Fixed in the world, so a scenario renders the same every run.
        /// </summary>
        void ApplyCloudShadows(bool on)
        {
            var ld = Sun.GetComponent<UniversalAdditionalLightData>();
            if (ld == null) ld = Sun.gameObject.AddComponent<UniversalAdditionalLightData>();
            if (!on) { Sun.cookie = null; return; }
            if (_cloudCookie == null) _cloudCookie = MakeCloudCookie(512, 20271);
            Sun.cookie = _cloudCookie;
            ld.lightCookieSize = new Vector2(1200f, 1200f);
            ld.lightCookieOffset = new Vector2(0.37f, 0.61f);
        }

        static Texture2D MakeCloudCookie(int n, int seed)
        {
            // Periodic value-noise fbm (lattices wrap with the tile), so the cookie repeats without seams.
            float Lattice(int x, int y, int period, int oct)
            {
                x = ((x % period) + period) % period; y = ((y % period) + period) % period;
                uint h = (uint)(x * 1597334673) ^ (uint)(y * 3812015801) ^ (uint)(oct * 2654435761) ^ (uint)seed;
                h = (h ^ (h >> 15)) * 2246822519u; h ^= h >> 13;
                return (h & 0xFFFFFF) / 16777216f;
            }
            float Noise(float u, float v, int period, int oct)
            {
                float x = u * period, y = v * period;
                int x0 = Mathf.FloorToInt(x), y0 = Mathf.FloorToInt(y);
                float fx = x - x0, fy = y - y0;
                fx = fx * fx * (3f - 2f * fx); fy = fy * fy * (3f - 2f * fy);
                float a = Lattice(x0, y0, period, oct), b = Lattice(x0 + 1, y0, period, oct);
                float c = Lattice(x0, y0 + 1, period, oct), d = Lattice(x0 + 1, y0 + 1, period, oct);
                return Mathf.Lerp(Mathf.Lerp(a, b, fx), Mathf.Lerp(c, d, fx), fy);
            }
            var v = new float[n * n];
            for (int y = 0; y < n; y++)
            for (int x = 0; x < n; x++)
            {
                float u = (x + 0.5f) / n, w = (y + 0.5f) / n;
                // Cells of ~150 m (period 8 over 1.2 km) with smaller lobes and ragged edges.
                v[y * n + x] = Noise(u, w, 8, 0) * 0.55f + Noise(u, w, 16, 1) * 0.27f + Noise(u, w, 32, 2) * 0.12f + Noise(u, w, 64, 3) * 0.06f;
            }
            var sorted = (float[])v.Clone();
            System.Array.Sort(sorted);
            float t = sorted[(int)(sorted.Length * 0.70f)];          // ~30% of the ground under cloud
            var px = new Color32[n * n];
            for (int i = 0; i < px.Length; i++)
            {
                float k = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(t - 0.035f, t + 0.035f, v[i]));
                byte g = (byte)Mathf.RoundToInt((1f - 0.9f * k) * 255f);  // thick cumulus: ~10% of the direct sun gets through
                px[i] = new Color32(g, g, g, g);
            }
            var tex = new Texture2D(n, n, TextureFormat.RGBA32, true, true) { name = "CloudShadowCookie", wrapMode = TextureWrapMode.Repeat, filterMode = FilterMode.Trilinear };
            tex.SetPixels32(px);
            tex.Apply(true, false);
            return tex;
        }

        ReflectionProbe _probe;

        /// <summary>
        /// The scene is built at runtime with no baked lighting, so the default reflection cubemap would stay black and
        /// every metal would render dark. A realtime probe covering the whole site captures the sky and terrain once
        /// per environment change.
        /// </summary>
        void RefreshReflections()
        {
            if (_probe == null)
            {
                var go = new GameObject("SiteReflectionProbe");
                go.transform.SetParent(transform, false);
                _probe = go.AddComponent<ReflectionProbe>();
                _probe.mode = ReflectionProbeMode.Realtime;
                _probe.refreshMode = ReflectionProbeRefreshMode.ViaScripting;
                _probe.timeSlicingMode = ReflectionProbeTimeSlicingMode.NoTimeSlicing;
                _probe.resolution = 128;
                _probe.hdr = true;
                _probe.size = new Vector3(5000f, 2000f, 5000f);
                _probe.cullingMask = 1 << 0; // terrain and boulders; no rover, grass or scatter
                _probe.clearFlags = ReflectionProbeClearFlags.Skybox;
                _probe.importance = 0;
            }
            var t = Terrain.activeTerrain;
            var c = t != null ? t.transform.position + t.terrainData.size * 0.5f : Vector3.zero;
            var cam = Camera.main;
            var p = cam != null ? cam.transform.position : c;
            var world = FindAnyObjectByType<WorldBuilder>();
            float gy = world != null ? world.GroundHeight(p.x, p.z)
                : t != null ? t.SampleHeight(p) + t.transform.position.y : p.y;
            _probe.transform.position = new Vector3(p.x, gy + 1.5f, p.z);
            _probe.intensity = RenderSettings.reflectionIntensity;
            _probe.RenderProbe();
        }

        void ApplyWetness(float w)
        {
            var wa = WorldAssets.Instance;
            var builder = FindAnyObjectByType<WorldBuilder>();
            if (builder == null) return;
            if (builder.Terrain != null)
            {
                // Derive from the unmodified base layers every time (Apply can run repeatedly), and never touch the assets.
                foreach (var old in _wetLayers) if (old != null) Destroy(old);
                _wetLayers.Clear();
                var baseLayers = builder.BaseLayers ?? builder.Terrain.terrainData.terrainLayers;
                if (w <= 0.01f) { builder.Terrain.terrainData.terrainLayers = baseLayers; }
                var layers = (TerrainLayer[])baseLayers.Clone();
                for (int i = 0; i < layers.Length; i++)
                {
                    if (layers[i] == null) continue;
                    var src = layers[i];
                    var l = new TerrainLayer
                    {
                        diffuseTexture = src.diffuseTexture, normalMapTexture = src.normalMapTexture, maskMapTexture = src.maskMapTexture,
                        tileSize = src.tileSize, tileOffset = src.tileOffset, normalScale = src.normalScale, metallic = 0,
                        diffuseRemapMin = src.diffuseRemapMin, maskMapRemapMin = src.maskMapRemapMin,
                    };
                    float dark = Mathf.Lerp(1f, 0.6f, w);
                    var d = src.diffuseRemapMax; l.diffuseRemapMax = new Vector4(d.x * dark, d.y * dark, d.z * dark, d.w);
                    var m = src.maskMapRemapMax; l.maskMapRemapMax = new Vector4(m.x, m.y, m.z, Mathf.Lerp(m.w, 1.6f, w));
                    l.smoothness = Mathf.Lerp(src.smoothness, 0.6f, w);
                    layers[i] = l;
                    _wetLayers.Add(l);
                }
                if (w > 0.01f) builder.Terrain.terrainData.terrainLayers = layers;
                var tc = builder.Terrain.GetComponent<TerrainCollider>();
                tc.sharedMaterial = w > 0.3f && wa != null ? wa.WetClay : builder.SurfaceMaterial;
            }
            else if (builder.Ground != null)
            {
                var r = builder.Ground.GetComponent<Renderer>();
                if (r != null && wa != null && wa.FlatGround != null)
                {
                    var c = wa.FlatGround.GetColor("_BaseColor");
                    r.sharedMaterial.SetColor("_BaseColor", c * Mathf.Lerp(1f, 0.65f, w));
                    r.sharedMaterial.SetFloat("_Smoothness", Mathf.Lerp(wa.FlatGround.GetFloat("_Smoothness"), 0.55f, w));
                }
                var col = builder.Ground.GetComponent<Collider>();
                col.sharedMaterial = w > 0.3f && wa != null ? wa.WetClay : builder.SurfaceMaterial;
            }
        }

        void SetRoverLights(bool on)
        {
            var rover = FindAnyObjectByType<Vehicle.RoverModel>();
            if (rover == null) return;
            if (_roverLights == null)
            {
                _roverLights = new Light[2];
                for (int i = 0; i < 2; i++)
                {
                    var go = new GameObject(i == 0 ? "headlight_l" : "headlight_r");
                    go.transform.SetParent(rover.BaseLink != null ? rover.BaseLink : rover.transform, false);
                    // FLU (0.45, +-0.2, 0.05) -> Unity link-local (-y, z, x)
                    go.transform.localPosition = Core.Frames.FluToUnity(new Vector3(0.45f, i == 0 ? 0.2f : -0.2f, 0.05f));
                    go.transform.localRotation = Quaternion.Euler(12f, 0, 0);
                    var l = go.AddComponent<Light>();
                    l.type = LightType.Spot; l.spotAngle = 70f; l.range = 18f; l.intensity = 6f;
                    l.color = new Color(1f, 0.96f, 0.9f); l.shadows = LightShadows.Soft;
                    _roverLights[i] = l;
                }
            }
            foreach (var l in _roverLights) if (l != null) l.enabled = on;
        }

        /// <summary>NOAA solar position (elevation incl. refraction, azimuth clockwise from true north), degrees.</summary>
        public static void SolarPosition(DateTime utc, double latDeg, double lonDeg, out double elevation, out double azimuth)
        {
            double jd = utc.ToOADate() + 2415018.5;
            double jc = (jd - 2451545.0) / 36525.0;
            double geomMeanLong = (280.46646 + jc * (36000.76983 + jc * 0.0003032)) % 360.0;
            double geomMeanAnom = 357.52911 + jc * (35999.05029 - 0.0001537 * jc);
            double ecc = 0.016708634 - jc * (0.000042037 + 0.0000001267 * jc);
            double ma = geomMeanAnom * Mathf.Deg2Rad;
            double eqCtr = Math.Sin(ma) * (1.914602 - jc * (0.004817 + 0.000014 * jc)) + Math.Sin(2 * ma) * (0.019993 - 0.000101 * jc) + Math.Sin(3 * ma) * 0.000289;
            double trueLong = geomMeanLong + eqCtr;
            double appLong = trueLong - 0.00569 - 0.00478 * Math.Sin((125.04 - 1934.136 * jc) * Mathf.Deg2Rad);
            double meanObliq = 23 + (26 + (21.448 - jc * (46.815 + jc * (0.00059 - jc * 0.001813))) / 60) / 60;
            double obliqCorr = meanObliq + 0.00256 * Math.Cos((125.04 - 1934.136 * jc) * Mathf.Deg2Rad);
            double decl = Math.Asin(Math.Sin(obliqCorr * Mathf.Deg2Rad) * Math.Sin(appLong * Mathf.Deg2Rad));
            double y = Math.Tan(obliqCorr * Mathf.Deg2Rad / 2); y *= y;
            double l0 = geomMeanLong * Mathf.Deg2Rad;
            double eqTime = 4 * Mathf.Rad2Deg * (y * Math.Sin(2 * l0) - 2 * ecc * Math.Sin(ma) + 4 * ecc * y * Math.Sin(ma) * Math.Cos(2 * l0)
                - 0.5 * y * y * Math.Sin(4 * l0) - 1.25 * ecc * ecc * Math.Sin(2 * ma));
            double minutes = utc.TimeOfDay.TotalMinutes;
            double trueSolarTime = (minutes + eqTime + 4 * lonDeg) % 1440.0;
            if (trueSolarTime < 0) trueSolarTime += 1440;
            double hourAngle = trueSolarTime / 4 < 0 ? trueSolarTime / 4 + 180 : trueSolarTime / 4 - 180;
            double lat = latDeg * Mathf.Deg2Rad, ha = hourAngle * Mathf.Deg2Rad;
            double cosZen = Math.Sin(lat) * Math.Sin(decl) + Math.Cos(lat) * Math.Cos(decl) * Math.Cos(ha);
            cosZen = Math.Max(-1, Math.Min(1, cosZen));
            double zen = Math.Acos(cosZen);
            double el = 90 - zen * Mathf.Rad2Deg;
            double refr;
            if (el > 85) refr = 0;
            else if (el > 5) { double te = Math.Tan(el * Mathf.Deg2Rad); refr = 58.1 / te - 0.07 / (te * te * te) + 0.000086 / Math.Pow(te, 5); }
            else if (el > -0.575) refr = 1735 + el * (-518.2 + el * (103.4 + el * (-12.79 + el * 0.711)));
            else refr = -20.772 / Math.Tan(el * Mathf.Deg2Rad);
            elevation = el + refr / 3600.0;
            double azDen = Math.Cos(lat) * Math.Sin(zen);
            double az;
            if (Math.Abs(azDen) < 1e-9) az = lat > 0 ? 180 : 0;
            else
            {
                double c = (Math.Sin(lat) * Math.Cos(zen) - Math.Sin(decl)) / azDen;
                c = Math.Max(-1, Math.Min(1, c));
                az = Math.Acos(c) * Mathf.Rad2Deg;
                az = hourAngle > 0 ? (az + 180) % 360 : (540 - az) % 360;
            }
            azimuth = az;
        }
    }
}
