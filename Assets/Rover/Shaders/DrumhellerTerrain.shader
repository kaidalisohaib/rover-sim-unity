Shader "Rover/DrumhellerTerrain"
{
    Properties
    {
        [HideInInspector] _Control("Control (RGBA)", 2D) = "red" {}
        [HideInInspector] _Splat0("Layer 0 (R)", 2D) = "grey" {}
        [HideInInspector] _Splat1("Layer 1 (G)", 2D) = "grey" {}
        [HideInInspector] _Splat2("Layer 2 (B)", 2D) = "grey" {}
        [HideInInspector] _Splat3("Layer 3 (A)", 2D) = "grey" {}
        [HideInInspector] _Normal0("Normal 0 (R)", 2D) = "bump" {}
        [HideInInspector] _Normal1("Normal 1 (G)", 2D) = "bump" {}
        [HideInInspector] _Normal2("Normal 2 (B)", 2D) = "bump" {}
        [HideInInspector] _Normal3("Normal 3 (A)", 2D) = "bump" {}
        [HideInInspector] _Mask0("Mask 0 (R)", 2D) = "grey" {}
        [HideInInspector] _Mask1("Mask 1 (G)", 2D) = "grey" {}
        [HideInInspector] _Mask2("Mask 2 (B)", 2D) = "grey" {}
        [HideInInspector] _Mask3("Mask 3 (A)", 2D) = "grey" {}
        [HideInInspector] _MainTex("BaseMap (RGB)", 2D) = "grey" {}
        [HideInInspector] _BaseColor("Main Color", Color) = (1,1,1,1)
        [HideInInspector] _TerrainHolesTexture("Holes Map (RGB)", 2D) = "white" {}

        // Drumheller badlands textures & baked macro maps (set by WorldAssetsBuilder & WorldBuilder)
        _ClayTex("Clay Albedo", 2D) = "grey" {}
        _ClayNorm("Clay Normal", 2D) = "bump" {}
        _RockTex("Rock Albedo", 2D) = "grey" {}
        _RockNorm("Rock Normal", 2D) = "bump" {}
        _GrassTex("Grass Albedo", 2D) = "grey" {}
        _GrassNorm("Grass Normal", 2D) = "bump" {}
        _MacroMap("Macro Map (R=FarShadow, G=CavityAO, B=GrassMask, A=TrackCrust)", 2D) = "white" {}
        _FlowMap("Flow Map (RG=downslope dir, B=log flow acc, A=slope)", 2D) = "black" {}
        _TrackMap("Track Map (R=rut)", 2D) = "black" {}
        _RillMap("Rill Map (RG=relief slope, B=relief, A=log water flux)", 2D) = "grey" {}
        _FlowParams("Flow Params (x=OriginX, y=OriginZ, z=InvSize, w=enabled)", Vector) = (-512, -512, 0.0009765625, 0)
        _StrataLUT("Strata colour strip (by elevation)", 2D) = "grey" {}
        _ClastTex("Apron clasts (RGB colour, A height)", 2D) = "grey" {}
        _StrataParams("Strata Params (x=1/span m, y=gain, z=offset)", Vector) = (0.0208333, 1.3, 0.37, 0)
        _TerrainParams("Terrain Params (x=OriginX, y=OriginZ, z=InvSize, w=CenterH)", Vector) = (-250, -250, 0.002, 0)
        _Wetness("Wetness", Range(0, 1)) = 0
        [HideInInspector] _TerrainLite("Lite terrain shading", Float) = 0
        _HazeColor("Aerial Haze Color", Color) = (0.72, 0.79, 0.87, 1)
        _FarShadowStart("Far Shadow Blend Start (m)", Float) = 150
        _FarShadowEnd("Far Shadow Blend End (m)", Float) = 215
    }

    SubShader
    {
        Tags
        {
            "Queue" = "Geometry-100"
            "RenderType" = "Opaque"
            "RenderPipeline" = "UniversalPipeline"
            "UniversalMaterialType" = "Lit"
            "IgnoreProjector" = "False"
            "TerrainCompatible" = "True"
        }

        // ======================================================================
        // ForwardLit: single-pass Drumheller badlands surface + URP 17 PBR lighting
        // (live 4-cascade main light shadows, soft shadows, SSAO, Forward+ cluster lights)
        // ======================================================================
        Pass
        {
            Name "ForwardLit"
            Tags { "LightMode" = "UniversalForward" }

            HLSLPROGRAM
            #pragma target 3.5
            #pragma vertex Vert
            #pragma fragment Frag

            // -------------------------------------
            // Universal Pipeline keywords (mirrors URP 17.6 TerrainLit.shader ForwardLit)
            #pragma multi_compile _ _MAIN_LIGHT_SHADOWS _MAIN_LIGHT_SHADOWS_CASCADE _MAIN_LIGHT_SHADOWS_SCREEN
            #pragma multi_compile _ _ADDITIONAL_LIGHTS_VERTEX _ADDITIONAL_LIGHTS
            #pragma multi_compile _ _CLUSTER_LIGHT_LOOP
            #pragma multi_compile_fragment _ _ADDITIONAL_LIGHT_SHADOWS
            #pragma multi_compile_fragment _ _SHADOWS_SOFT _SHADOWS_SOFT_LOW _SHADOWS_SOFT_MEDIUM _SHADOWS_SOFT_HIGH
            #pragma multi_compile_fragment _ _LIGHT_COOKIES
            #pragma multi_compile_fragment _ _SCREEN_SPACE_OCCLUSION
            #include_with_pragmas "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Fog.hlsl"

            // -------------------------------------
            // GPU instanced terrain patches
            #pragma multi_compile_instancing
            #pragma instancing_options assumeuniformscaling nomatrices nolightprobe nolightmap

            #include "Packages/com.unity.render-pipelines.universal/Shaders/Terrain/TerrainLitInput.hlsl"
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Lighting.hlsl"

            TEXTURE2D(_ClayTex);    SAMPLER(sampler_ClayTex);
            TEXTURE2D(_ClayNorm);   SAMPLER(sampler_ClayNorm);
            TEXTURE2D(_RockTex);    SAMPLER(sampler_RockTex);
            TEXTURE2D(_RockNorm);   SAMPLER(sampler_RockNorm);
            TEXTURE2D(_GrassTex);   SAMPLER(sampler_GrassTex);
            TEXTURE2D(_MacroMap);   SAMPLER(sampler_MacroMap);
            TEXTURE2D(_FlowMap);    SAMPLER(sampler_FlowMap);
            TEXTURE2D(_TrackMap);   SAMPLER(sampler_TrackMap);
            float4 _TrackParams;   // xy origin, z 1/size (m), w enabled
            TEXTURE2D(_RillMap);    SAMPLER(sampler_RillMap);
            float4 _RillParams;    // xy origin, z 1/size (m), w enabled
            TEXTURE2D(_StrataLUT);  SAMPLER(sampler_StrataLUT);
            TEXTURE2D(_ClastTex);   SAMPLER(sampler_ClastTex);

            // Near-field clasts (tools/make_near_ground.py): A is stone height around 0.5 = local ground. The layer is
            // buried in silt to 'bury'; what stands above it is the stone, CLAST_M metres per unit of alpha.
            #define CLAST_M 0.055
            #define CLAST_TILE 1.4
            static const float2x2 CLAST_ROT = float2x2(0.921, -0.391, 0.391, 0.921);
            float ClastH(float2 uv, float bury, float k, float2 gx, float2 gy)
            {
                return max(SAMPLE_TEXTURE2D_GRAD(_ClastTex, sampler_ClastTex, uv, gx, gy).a - bury, 0.0) * k;
            }
            float4 _FlowParams;
            SamplerState linear_clamp_sampler;
            float4 _StrataParams;

            float4 _TerrainParams; // x=originX, y=originZ, z=1/sizeM, w=centerH
            half _Wetness;
            half _TerrainLite;
            half4 _HazeColor;
            float _FarShadowStart;
            float _FarShadowEnd;

            struct Attributes
            {
                float4 positionOS : POSITION;
                float3 normalOS   : NORMAL;
                float2 texcoord   : TEXCOORD0;
                UNITY_VERTEX_INPUT_INSTANCE_ID
            };

            struct Varyings
            {
                float4 clipPos     : SV_POSITION;
                float3 positionWS  : TEXCOORD0;
                half3  normalWS    : TEXCOORD1;
                float2 uvTerrain   : TEXCOORD2;
                half   fogFactor   : TEXCOORD3;
                half3  vertexSH    : TEXCOORD4;
                #if defined(_ADDITIONAL_LIGHTS_VERTEX)
                    half3 vertexLight : TEXCOORD5;
                #endif
                #if defined(REQUIRES_VERTEX_SHADOW_COORD_INTERPOLATOR)
                    float4 shadowCoord : TEXCOORD6;
                #endif
                UNITY_VERTEX_OUTPUT_STEREO
            };

            // ------------------------------------------------------------------
            // Hash / value noise (aperiodic, no textures)
            // ------------------------------------------------------------------
            float Hash21(float2 p)
            {
                p = frac(p * float2(123.34, 456.21));
                p += dot(p, p + 45.32);
                return frac(p.x * p.y);
            }

            // Integer lattice hash. The float hash above is chaotic, so when the compiler folds i + 1 differently
            // from the neighbouring cell's floor(p), one lattice corner gets two values and the noise steps along
            // cell edges (visible as straight seams and polygons on the ground and in the strata).
            float HashLattice(int2 i)
            {
                uint2 q = asuint(i) * uint2(1597334673u, 3812015801u);
                uint n = (q.x ^ q.y) * 1597334673u;
                return (float)(n >> 8) * (1.0 / 16777216.0);
            }

            float Noise2D(float2 p)
            {
                float2 fl = floor(p);
                int2 i = (int2)fl;
                float2 f = p - fl;
                f = f * f * (3.0 - 2.0 * f);
                float a = HashLattice(i);
                float b = HashLattice(i + int2(1, 0));
                float c = HashLattice(i + int2(0, 1));
                float d = HashLattice(i + int2(1, 1));
                return lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
            }

            float Fbm2(float2 p)
            {
                float v = 0.0;
                v += 0.55 * Noise2D(p);
                v += 0.30 * Noise2D(p * 2.13 + float2(17.1, 31.7));
                v += 0.15 * Noise2D(p * 4.31 + float2(5.3, 11.9));
                return v;
            }

            // Rain flutes on a wall face: ridged value noise across the face (u, ~0.7 m spacing; knife-edge crests between
            // rounded troughs) stretched ~7:1 down it (v = height), meandering. Returns the profile (0 trough .. 1 crest)
            // and its slope across the face per metre.
            float2 FluteRidge(float u, float v)
            {
                const float fu = 1.4;
                float2 p = float2(u * fu + (Noise2D(float2(u * 0.25, v * 0.12)) - 0.5) * 2.2, v * 0.2);
                const float e = 0.05;
                float n0 = Noise2D(p), n1 = Noise2D(p + float2(e, 0.0));
                float r0 = 1.0 - abs(2.0 * n0 - 1.0), r1 = 1.0 - abs(2.0 * n1 - 1.0);
                return float2(r0, (r1 - r0) * (fu / e));
            }

            // Bump a world normal by a scalar height field via screen-space derivatives (Mikkelsen surface gradient).
            half3 PerturbNormalByHeight(float3 posWS, half3 n, float h)
            {
                float3 sx = ddx(posWS);
                float3 sy = ddy(posWS);
                float3 r1 = cross(sy, (float3)n);
                float3 r2 = cross((float3)n, sx);
                float det = dot(sx, r1);
                float dhx = ddx(h);
                float dhy = ddy(h);
                float3 surfGrad = (det >= 0.0 ? 1.0 : -1.0) * (dhx * r1 + dhy * r2);
                return (half3)normalize(abs(det) * (float3)n - surfGrad);
            }

            // Anti-aliased round grit/rubble speckles (fade out once a cell drops below ~2 px).
            // One scale of sunk gravel: a stone in some cells of a jittered grid (rotated, elongated, mixed lithology),
            // a dark contact ring around it and a dome normal. Fades to its average tint once a cell is under ~3 px.
            // sunOff: horizontal shift (cell units per unit stone height) from a ground point toward the sun; a stone
            // whose outline covers the shifted point shades it, so every stone casts a short sun shadow (in 'shadow').
            half Gravel(float2 xz, float cellsPerM, float density, float seed, float pxM, float2 sunOff,
                        inout half3 col, inout half2 nrm, inout half shadow)
            {
                float2 cp = xz * cellsPerM + seed;
                float2 id = floor(cp);
                float2 d2 = frac(cp) - 0.5 - (float2(Hash21(id + 3.1), Hash21(id + 7.9)) - 0.5) * 0.4;
                float ang = Hash21(id + 5.3) * 6.2832;
                float sn = sin(ang), cs = cos(ang);
                float2 rd = float2(cs * d2.x + sn * d2.y, (-sn * d2.x + cs * d2.y) * lerp(1.0, 1.7, Hash21(id + 9.1)));
                float r = lerp(0.13, 0.29, Hash21(id + 11.3));
                float d = length(rd);
                float aa = saturate(1.6 - pxM * cellsPerM * 4.0);
                float present = step(1.0 - density, Hash21(id + 0.37 + seed));
                float body = smoothstep(r, r - 0.035, d) * present;
                float rim = saturate(smoothstep(r + 0.09, r, d) * present - body);
                // Stones sit proud of the silt by about 0.6 of their radius.
                float2 d2s = d2 + sunOff * (0.6 * r);
                float2 rds = float2(cs * d2s.x + sn * d2s.y, (-sn * d2s.x + cs * d2s.y) * lerp(1.0, 1.7, Hash21(id + 9.1)));
                float cast = smoothstep(r, r - 0.05, length(rds)) * present * (1.0 - body);
                float c = Hash21(id + 19.7);
                half3 pc = c < 0.12 ? half3(0.40h, 0.39h, 0.36h)      // pale sandstone
                         : c < 0.34 ? half3(0.22h, 0.20h, 0.17h)      // mudstone clods
                         : c < 0.70 ? half3(0.075h, 0.07h, 0.065h)    // dark shale / coal
                         : c < 0.93 ? half3(0.21h, 0.125h, 0.082h)    // ironstone (brick-brown, not orange)
                         :            half3(0.50h, 0.48h, 0.44h);     // bleached chert
                pc *= (half)lerp(0.8, 1.15, Hash21(id + 23.1));
                const half3 avgPc = half3(0.20h, 0.18h, 0.15h);
                half far = (half)(density * 0.16 * (1.0 - aa));
                col = lerp(col, avgPc, far);
                col = lerp(col, pc, (half)(body * aa));
                col *= 1.0h - (half)(rim * aa) * 0.38h;
                nrm += (half2)(d2 / max(r, 1e-3) * body * aa * 0.85);
                shadow *= 1.0h - (half)(cast * aa);
                return (half)(body * aa);
            }

            // Desiccation cracks: distance to the nearest Voronoi edge (cells ~1/cellsPerM). Returns crack darkness 0..1
            // and adds a slight upward curl of the plate edges to the normal.
            half Cracks(float2 xz, float cellsPerM, half widthM, float pxM, inout half2 nrm)
            {
                float2 cp = xz * cellsPerM;
                float2 id = floor(cp), f = frac(cp);
                float2 mr = 0; float2 mg = 0; float md = 8.0;
                for (int j = -1; j <= 1; j++)
                for (int i = -1; i <= 1; i++)
                {
                    float2 g = float2(i, j);
                    float2 o = float2(Hash21(id + g + 1.7), Hash21(id + g + 8.3)) * 0.8 + 0.1;
                    float2 r = g + o - f;
                    float d = dot(r, r);
                    if (d < md) { md = d; mr = r; mg = g; }
                }
                md = 8.0;
                for (int j2 = -2; j2 <= 2; j2++)
                for (int i2 = -2; i2 <= 2; i2++)
                {
                    float2 g = mg + float2(i2, j2);
                    float2 o = float2(Hash21(id + g + 1.7), Hash21(id + g + 8.3)) * 0.8 + 0.1;
                    float2 r = g + o - f;
                    if (dot(mr - r, mr - r) > 0.00001)
                        md = min(md, dot(0.5 * (mr + r), normalize(r - mr)));
                }
                float edgeM = md / cellsPerM;                       // metres to the crack centre line
                float px = max(pxM, 1e-4);
                half crack = (half)(1.0 - smoothstep(widthM * 0.5 - px, widthM * 0.5 + px, edgeM));
                half curl = (half)(1.0 - smoothstep(0.0, 0.025, edgeM));
                nrm += (half2)(-mr / max(length(mr), 1e-3)) * curl * 0.35h;
                return crack;
            }

            half RubbleSpeckle(float2 xz, float cellsPerM, float density, out half rust)
            {
                float2 cp = xz * cellsPerM;
                float2 id = floor(cp);
                float h = Hash21(id + 0.37);
                float2 jit = float2(Hash21(id + 3.1), Hash21(id + 7.9)) - 0.5;
                float d = length(frac(cp) - 0.5 - jit * 0.35);
                float r = lerp(0.16, 0.30, Hash21(id + 11.3));
                float aa = saturate(1.0 - fwidth(cp.x + cp.y) * 1.6);
                rust = (half)step(0.62, Hash21(id + 19.7));
                return (half)(smoothstep(r, r - 0.07, d) * step(1.0 - density, h) * aa);
            }

            Varyings Vert(Attributes IN)
            {
                Varyings OUT = (Varyings)0;
                UNITY_SETUP_INSTANCE_ID(IN);
                UNITY_INITIALIZE_VERTEX_OUTPUT_STEREO(OUT);

                TerrainInstancing(IN.positionOS, IN.normalOS, IN.texcoord);

                #ifdef UNITY_INSTANCING_ENABLED
                    // Compute exact heightmap normal via central differences on _TerrainHeightmapTexture.
                    // Avoids _TerrainNormalmapTexture, which is zeroed in standalone builds when
                    // Hidden/TerrainEngine/GenerateNormalmap is stripped on scenes with runtime-created Terrain.
                    int2 tc = int2(round(IN.positionOS.xz / max(float2(1e-5, 1e-5), _TerrainHeightmapScale.xz)));
                    int maxC = int(round(1.0 / max(1e-6, _TerrainHeightmapRecipSize.z)));
                    float hL = UnpackHeightmap(_TerrainHeightmapTexture.Load(int3(max(0, tc.x - 1), tc.y, 0))) * _TerrainHeightmapScale.y;
                    float hR = UnpackHeightmap(_TerrainHeightmapTexture.Load(int3(min(maxC, tc.x + 1), tc.y, 0))) * _TerrainHeightmapScale.y;
                    float hD = UnpackHeightmap(_TerrainHeightmapTexture.Load(int3(tc.x, max(0, tc.y - 1), 0))) * _TerrainHeightmapScale.y;
                    float hU = UnpackHeightmap(_TerrainHeightmapTexture.Load(int3(tc.x, min(maxC, tc.y + 1), 0))) * _TerrainHeightmapScale.y;
                    IN.normalOS = normalize(float3(
                        (hL - hR) / max(1e-5, 2.0 * _TerrainHeightmapScale.x),
                        1.0,
                        (hD - hU) / max(1e-5, 2.0 * _TerrainHeightmapScale.z)));
                #endif

                VertexPositionInputs posInputs = GetVertexPositionInputs(IN.positionOS.xyz);
                OUT.positionWS = posInputs.positionWS;
                OUT.clipPos = posInputs.positionCS;
                OUT.normalWS = (half3)TransformObjectToWorldNormal(IN.normalOS);
                OUT.uvTerrain = IN.texcoord;
                OUT.fogFactor = ComputeFogFactor(posInputs.positionCS.z);
                OUT.vertexSH = SampleSHVertex(OUT.normalWS);
                #if defined(_ADDITIONAL_LIGHTS_VERTEX)
                    OUT.vertexLight = VertexLighting(posInputs.positionWS, OUT.normalWS);
                #endif
                #if defined(REQUIRES_VERTEX_SHADOW_COORD_INTERPOLATOR)
                    OUT.shadowCoord = GetShadowCoord(posInputs);
                #endif
                return OUT;
            }

            // Low-cost surface used by Low/Medium quality and every 480p sensor camera. It retains the authored
            // clay/rock/grass textures and broad vegetation/AO mask, but avoids per-pixel relief reconstruction,
            // multi-octave procedural noise, clast tracing and rill/strata normal work.
            half4 FragLite(Varyings IN)
            {
                float3 posWS = IN.positionWS;
                half3 geomN = normalize(IN.normalWS);
                float2 terrainUV = saturate((posWS.xz - _TerrainParams.xy) * _TerrainParams.z);
                half4 macro = SAMPLE_TEXTURE2D(_MacroMap, sampler_MacroMap, terrainUV);
                half upDot = saturate(geomN.y);
                half slope = smoothstep(0.975h, 0.80h, upDot);
                half grassCover = saturate(macro.b * 3.0h) * (1.0h - slope * 0.85h);

                half3 clay = SAMPLE_TEXTURE2D(_ClayTex, sampler_ClayTex, posWS.xz * 0.26).rgb;
                half3 rock = SAMPLE_TEXTURE2D(_RockTex, sampler_RockTex, posWS.xz * 0.12).rgb;
                half3 grass = SAMPLE_TEXTURE2D(_GrassTex, sampler_GrassTex, posWS.xz * 0.18).rgb;
                half3 albedo = lerp(clay, rock, slope * 0.8h);
                albedo = lerp(albedo, grass, grassCover * 0.7h);
                albedo *= lerp(0.92h, 1.04h, macro.r) * lerp(0.80h, 1.0h, macro.g);
                albedo *= lerp(1.0h, 0.52h, _Wetness);

                SurfaceData surfaceData = (SurfaceData)0;
                surfaceData.albedo = albedo;
                surfaceData.metallic = 0.0h;
                surfaceData.specular = 0.0h;
                surfaceData.smoothness = lerp(0.06h, 0.28h, _Wetness);
                surfaceData.normalTS = half3(0.0h, 0.0h, 1.0h);
                surfaceData.occlusion = lerp(0.82h, 1.0h, macro.g);
                surfaceData.alpha = 1.0h;

                InputData inputData = (InputData)0;
                inputData.positionWS = posWS;
                inputData.positionCS = IN.clipPos;
                inputData.normalWS = geomN;
                inputData.viewDirectionWS = GetWorldSpaceNormalizeViewDir(posWS);
                #if defined(REQUIRES_VERTEX_SHADOW_COORD_INTERPOLATOR)
                    inputData.shadowCoord = IN.shadowCoord;
                #elif defined(MAIN_LIGHT_CALCULATE_SHADOWS)
                    inputData.shadowCoord = TransformWorldToShadowCoord(posWS + (float3)geomN * 0.03);
                #else
                    inputData.shadowCoord = float4(0, 0, 0, 0);
                #endif
                inputData.fogCoord = InitializeInputDataFog(float4(posWS, 1.0), IN.fogFactor);
                #if defined(_ADDITIONAL_LIGHTS_VERTEX)
                    inputData.vertexLighting = IN.vertexLight;
                #endif
                inputData.bakedGI = SampleSHPixel(IN.vertexSH, geomN);
                inputData.normalizedScreenSpaceUV = GetNormalizedScreenSpaceUV(IN.clipPos);
                inputData.shadowMask = half4(1.0h, 1.0h, 1.0h, 1.0h);
                half4 color = UniversalFragmentPBR(inputData, surfaceData);
                float camDist = distance(_WorldSpaceCameraPos, posWS);
                color.rgb = lerp(color.rgb, _HazeColor.rgb, (half)(smoothstep(120.0, 540.0, camDist) * 0.26));
                color.rgb = MixFog(color.rgb, inputData.fogCoord);
                return color;
            }

            half4 Frag(Varyings IN) : SV_Target
            {
                if (_TerrainLite > 0.5h) return FragLite(IN);
                float3 posWS = IN.positionWS;
                float2 terrainUV = saturate((posWS.xz - _TerrainParams.xy) * _TerrainParams.z);
                float camDist = length(_WorldSpaceCameraPos - posWS);
                float pxM = max(fwidth(posWS.x), fwidth(posWS.z)); // metres per pixel, taken outside any branch
                float2 dPdx = ddx(posWS.xz), dPdy = ddy(posWS.xz);

                // Per-pixel normal from the bilinear heightmap (1 texel central differences). Vertex normals are
                // interpolated across large LOD triangles and show up as flat, differently lit facets.
                half3 geomN = normalize(IN.normalWS);
                half3 meanN = geomN;    // slope normal over ~5 m (the rill walls' common frame), for interreflection
                #ifdef UNITY_INSTANCING_ENABLED
                {
                    float2 rs = _TerrainHeightmapRecipSize.xy;
                    float2 hu = IN.uvTerrain * (1.0 - rs) + 0.5 * rs;
                    // 1.5-texel differences on the raw 1 m grid: the lidar DEM is noisier in some survey blocks than
                    // others (a visible line where two blocks meet with 1-texel normals). The upsampled 0.5/0.25 m grids
                    // are smooth apart from the baked rills and flutes, which a wide baseline would cancel: 1 texel.
                    float k = clamp(1.5 * _TerrainHeightmapScale.x, 1.0, 1.5);
                    // Wider with distance: sub-pixel rill walls otherwise alias into high-contrast stripes.
                    k *= lerp(1.0, 3.0, smoothstep(40.0, 250.0, camDist));
                    float hL = UnpackHeightmap(_TerrainHeightmapTexture.SampleLevel(linear_clamp_sampler, hu - float2(rs.x * k, 0), 0));
                    float hR = UnpackHeightmap(_TerrainHeightmapTexture.SampleLevel(linear_clamp_sampler, hu + float2(rs.x * k, 0), 0));
                    float hD = UnpackHeightmap(_TerrainHeightmapTexture.SampleLevel(linear_clamp_sampler, hu - float2(0, rs.y * k), 0));
                    float hU = UnpackHeightmap(_TerrainHeightmapTexture.SampleLevel(linear_clamp_sampler, hu + float2(0, rs.y * k), 0));
                    float sy = _TerrainHeightmapScale.y;
                    geomN = (half3)normalize(float3((hL - hR) * sy / (2.0 * k * _TerrainHeightmapScale.x), 1.0,
                                                    (hD - hU) * sy / (2.0 * k * _TerrainHeightmapScale.z)));
                    // Height of the true surface, not of the LOD triangle: elevation-indexed strata otherwise step
                    // sideways across patch edges where neighbouring patches use different LODs.
                    float hC = UnpackHeightmap(_TerrainHeightmapTexture.SampleLevel(linear_clamp_sampler, hu, 0));
                    float km = 2.5 / _TerrainHeightmapScale.x;
                    float mL = UnpackHeightmap(_TerrainHeightmapTexture.SampleLevel(linear_clamp_sampler, hu - float2(rs.x * km, 0), 0));
                    float mR = UnpackHeightmap(_TerrainHeightmapTexture.SampleLevel(linear_clamp_sampler, hu + float2(rs.x * km, 0), 0));
                    float mD = UnpackHeightmap(_TerrainHeightmapTexture.SampleLevel(linear_clamp_sampler, hu - float2(0, rs.y * km), 0));
                    float mU = UnpackHeightmap(_TerrainHeightmapTexture.SampleLevel(linear_clamp_sampler, hu + float2(0, rs.y * km), 0));
                    meanN = (half3)normalize(float3((mL - mR) * sy / (2.0 * km * _TerrainHeightmapScale.x), 1.0,
                                                    (mD - mU) * sy / (2.0 * km * _TerrainHeightmapScale.z)));
                    posWS.y = TransformObjectToWorld(float3(0.0, 0.0, 0.0)).y + hC * sy;
                }
                #endif

                half4 macro = SAMPLE_TEXTURE2D(_MacroMap, sampler_MacroMap, terrainUV);
                half farShadow = macro.r;     // Heightmap ray-marched far sun shadow (1 = lit)
                half cavityAO  = macro.g;     // Multi-scale hydraulic gully/crevice AO
                half grassMask = macro.b;     // Vegetated prairie belt & mesa-top mask (0 inside spawn yard)
                half trackCrust = macro.a;    // 0.5 = neutral, < 0.45 compacted tire track, > 0.55 pale alkali crust

                // Slope metrics
                half upDot = saturate(geomN.y);
                half slopeFactor = smoothstep(0.975h, 0.80h, upDot);                         // ~13..37 deg cliff blend
                half talusFactor = smoothstep(0.995h, 0.94h, upDot) * (1.0h - slopeFactor * 0.7h); // ~6..20 deg aprons/fans
                float relH = posWS.y - _TerrainParams.w;
                half tallHill = smoothstep(3.0h, 6.5h, (half)relH);
                half moundBlend = smoothstep(1.4h, 5.0h, (half)relH);
                float nearFade = saturate(1.0 - smoothstep(40.0, 110.0, camDist));
                float fineFade = saturate(1.0 - smoothstep(55.0, 190.0, camDist));

                // ------------------------------------------------------------------
                // 1. SUNLIT DUSTY WARM GREY-TAN BENTONITE CLAY APRON
                // ------------------------------------------------------------------
                half gravShadow = 1.0h;     // short sun shadows of the gravel stones, applied to the main light
                float2 uvClayA = posWS.xz * 0.26;
                float2 uvClayB = float2(posWS.x * 0.092 - posWS.z * 0.068, posWS.x * 0.068 + posWS.z * 0.092);
                half stochBlend = (half)Noise2D(posWS.xz * 0.085 + float2(3.7, 9.2));
                half3 clayA = SAMPLE_TEXTURE2D(_ClayTex, sampler_ClayTex, uvClayA).rgb;
                half3 clayB = SAMPLE_TEXTURE2D(_ClayTex, sampler_ClayTex, uvClayB).rgb;
                half3 clayTex = lerp(clayA, clayB, stochBlend * 0.55h);
                half clayLuma = max(0.08h, dot(clayTex, half3(0.299h, 0.587h, 0.114h)));
                // The baked clay texture carries a dried-mud crack net; kept faint, the yard is mostly loose scuffed silt.
                half clayDetail = clamp(lerp(1.0h, clayLuma / 0.36h, 0.65h), 0.74h, 1.26h);

                // Calibrated linear albedo -> ~#B2AA9C..#BCB4A6 on screen under crisp midday Drumheller sun
                // Site photos of the apron: near-neutral grey (a* ~0, b* ~3) with pale dried-mud patches and darker
                // lag, luminance spread ~2x what a single tint gives.
                half3 baseBentonite = half3(0.412h, 0.372h, 0.296h);   // b* ~7; sunlit bare apron in the site photos: median L* 58-73, p90 73-79
                half3 paleAlkali    = half3(0.512h, 0.468h, 0.380h);   // dried silt skins, ~1.25x the clay (larger steps read as cloud shadows under overcast)
                half3 dampSilt      = half3(0.150h, 0.146h, 0.134h);

                float crustNoise = Fbm2(posWS.xz * 0.065 + float2(11.3, 4.1));
                float crustFine  = Noise2D(posWS.xz * 0.42 + float2(2.2, 8.8));
                // Domain-warped so patch edges are lobed and ragged like drying fronts, not round noise blobs.
                float2 alkWarp = float2(Noise2D(posWS.xz * 0.19 + float2(5.0, 1.0)), Noise2D(posWS.xz * 0.19 + float2(2.0, 8.0))) - 0.5;
                float alkNoise = Fbm2(posWS.xz * 0.11 + alkWarp * 1.4 + float2(11.3, 4.1));
                // Grainy edge: 0.3-1 m noise breaks the drying front into flecks and fingers.
                float alkEdge = Noise2D(posWS.xz * 1.3 + float2(7.0, 3.0)) * 0.6 + Noise2D(posWS.xz * 3.7) * 0.4;
                half alkali = smoothstep(0.50h, 0.60h, (half)(alkNoise * 0.70 + crustFine * 0.12 + alkEdge * 0.18) + (trackCrust - 0.5h) * 0.25h);
                // Darker silt washes collect in low, concave spots (cavity AO) and along meandering wash lanes. Kept
                // weak and sharp-edged: broad soft dark blobs read as cloud shadows, worst under an overcast sky.
                half siltWash = max(smoothstep(0.30h, 0.24h, (half)crustNoise), saturate((0.62h - cavityAO) * 4.0h) * 0.5h);
                half3 clayCol = baseBentonite * clayDetail;
                clayCol = lerp(clayCol, paleAlkali * lerp(1.0h, clayDetail, 0.6h), alkali * 0.9h);
                // Metre-scale blotches of darker gravel lag between the crust patches. Crust and lag edges are crisp
                // (drying fronts, gravel sheets): soft multi-metre ramps read as cloud shadows.
                half lag = (half)smoothstep(0.58, 0.72, Noise2D(posWS.xz * 0.21 + float2(13.0, 29.0)) * 0.7 + Noise2D(posWS.xz * 0.9 + 4.0) * 0.3);
                clayCol *= lerp(1.0h, 0.80h, lag * (1.0h - alkali * 0.7h));
                clayCol = lerp(clayCol, dampSilt * clayDetail, siltWash * 0.18h);
                float fineGrit = Noise2D(posWS.xz * 3.2);
                clayCol *= (0.92h + 0.16h * (half)fineGrit);

                // Sparse crisp near-field grit speckles (sub-pebble chips that meshes don't cover)
                half rustA;
                half gritA = RubbleSpeckle(posWS.xz, 7.0, 0.10, rustA) * (half)nearFade;
                half3 chipCol = lerp(half3(0.16h, 0.150h, 0.135h), half3(0.20h, 0.150h, 0.110h), rustA);
                clayCol = lerp(clayCol, chipCol, gritA * 0.55h);

                // Compacted rover tire tracks: darker, smoother, flattened micro-relief
                half trackDark = smoothstep(0.45h, 0.15h, trackCrust) * (1.0h - slopeFactor);
                // Baked vehicle and rover ruts: compacted, darker, gravel pressed in, 4 cm of relief at the rut walls.
                half rut = 0;
                half2 rutN = 0;
                float2 tuv = (posWS.xz - _TrackParams.xy) * _TrackParams.z;
                if (_TrackParams.w > 0.5 && camDist < 150.0 && all(tuv > 0.0) && all(tuv < 1.0))
                {
                    float e = _TrackParams.z * 0.125;
                    float4 t0 = SAMPLE_TEXTURE2D_LOD(_TrackMap, sampler_TrackMap, tuv, 0);
                    float r0 = t0.r;
                    float rx = SAMPLE_TEXTURE2D_LOD(_TrackMap, sampler_TrackMap, tuv + float2(e, 0), 0).r;
                    float rz = SAMPLE_TEXTURE2D_LOD(_TrackMap, sampler_TrackMap, tuv + float2(0, e), 0).r;
                    rut = (half)r0 * (1.0h - slopeFactor);
                    rutN = (half2)(float2(rx - r0, rz - r0) * (0.10 / 0.125)) * (half)saturate(1.0 - camDist / 60.0);
                }
                trackDark = max(trackDark, rut);
                // Tread print: chevron lugs every 12.5 cm (4 per 0.5 m phase cycle), each lug wall a thin shadow
                // line with a lit lip, cracked mud between, fading out beyond 15 m.
                half lugShade = 1.0h;
                if (rut > 0.05h && camDist < 20.0)
                {
                    float4 tt = SAMPLE_TEXTURE2D_LOD(_TrackMap, sampler_TrackMap, tuv, 0);
                    float phase = atan2(tt.a * 2.0 - 1.0, tt.b * 2.0 - 1.0) / 6.2831853;
                    float across = tt.g * 2.0 - 1.0;
                    float lug = frac(phase * 4.0 + abs(across) * 0.45);
                    float aa = saturate(pxM / 0.125 * 4.0);
                    half wall = (half)(smoothstep(0.80, 0.92, lug) * (1.0 - smoothstep(0.92, 1.0, lug)));
                    half lip = (half)(1.0 - smoothstep(0.0, 0.10, lug));
                    half inner = (half)smoothstep(0.75, 0.55, abs(across));   // lugs across the tread, plain shoulders
                    half f = (half)saturate(rut * 2.5h) * inner * (half)(1.0 - aa) * (half)saturate(1.2 - camDist / 20.0);
                    lugShade = 1.0h - wall * 0.50h * f + lip * 0.15h * f;
                }

                // Ruts are compacted and smoothed (site tracks read clearly darker than the loose silt beside them).
                clayCol *= lerp(1.0h, 0.86h, trackDark) * lerp(1.0h, 0.86h, rut) * lugShade;

                half3 clayN1 = UnpackNormalScale(SAMPLE_TEXTURE2D(_ClayNorm, sampler_ClayNorm, uvClayA), 0.95h);
                half3 clayN2 = UnpackNormalScale(SAMPLE_TEXTURE2D(_ClayNorm, sampler_ClayNorm, uvClayB), 0.50h);
                half microStrength = lerp(1.0h, 0.45h, trackDark);
                half3 flatNormalTS = normalize(half3((clayN1.xy + clayN2.xy * 0.45h) * microStrength, 1.0h));

                // Multi-scale gravel lag on the clay (3-7 cm stones, 1-3 cm gravel, 5-10 mm grit), patchy like
                // rain-washed lag; sparser in tyre tracks, absent under turf and on cliffs.
                half gravPatch = (half)saturate(Noise2D(posWS.xz * 0.35 + float2(13.0, 7.0)) * 0.7 + Noise2D(posWS.xz * 1.7) * 0.3);
                // Lag patches are gravel sheets: their darkening comes mostly from denser stones, not a flat tint.
                half gravDen = saturate(gravPatch * 0.75h + lag * (1.0h - alkali) * 0.55h) * (1.0h - trackDark * 0.85h);
                half2 gravN = 0;
                // Toward the sun per unit height (tan of the zenith angle); Gravel scales it by stone height.
                float3 sunL = _MainLightPosition.xyz;
                float2 sunOff = sunL.xz / max(sunL.y, 0.15);
                // Macro mottling at 3-10 m (+-8% albedo), so the apron is not one carpet tone.
                clayCol *= (half)lerp(0.92, 1.08, Noise2D(posWS.xz * 0.16 + float2(4.0, 1.0)) * 0.65 + Noise2D(posWS.xz * 0.45 + float2(9.0, 3.0)) * 0.35);
                // Each scale only where its cells are still resolved (beyond, Gravel's average tint is enough).
                // Weight of the parallax clast layer below (near field); the small procedural chips give way to it.
                half clastW = (half)saturate((22.0 - camDist) / 7.0) * (1.0h - slopeFactor) * (1.0h - trackDark * 0.6h);
                half chipKeep = 1.0h - clastW * 0.85h;
                if (camDist < 45.0) Gravel(posWS.xz, 9.0, (0.12 * gravDen + 0.03) * (1.0h - clastW * 0.7h), 0.0, pxM, sunOff, clayCol, gravN, gravShadow);
                else clayCol = lerp(clayCol, half3(0.20h, 0.18h, 0.15h), (0.10h * gravDen + 0.02h) * 0.16h);
                if (camDist < 16.0) Gravel(posWS.xz, 24.0, (0.50 * gravDen + 0.10) * chipKeep, 17.0, pxM, sunOff, clayCol, gravN, gravShadow);
                else clayCol = lerp(clayCol, half3(0.20h, 0.18h, 0.15h), (0.42h * gravDen + 0.06h) * 0.16h);
                if (camDist < 7.0) Gravel(posWS.xz, 62.0, (0.55 * gravDen + 0.15) * chipKeep, 41.0, pxM, sunOff, clayCol, gravN, gravShadow);
                else clayCol = lerp(clayCol, half3(0.20h, 0.18h, 0.15h), (0.55h * gravDen + 0.15h) * 0.16h);
                // Near-field clasts with real depth: the clast layer is ray-marched (parallax) and each stone shades the
                // silt behind it from the sun. Burial varies over the yard, so most places show a few stone tops and the
                // lag patches many.
                if (clastW > 0.01h)
                {
                    float2 uv0 = mul(CLAST_ROT, posWS.xz) / CLAST_TILE;
                    float2 gx = mul(CLAST_ROT, dPdx) / CLAST_TILE, gy = mul(CLAST_ROT, dPdy) / CLAST_TILE;
                    float bury = lerp(0.72, 0.55, saturate(gravPatch * 1.3 - 0.15 + (Noise2D(posWS.xz * 0.9 + 31.0) - 0.5) * 0.35));
                    float3 V = normalize(_WorldSpaceCameraPos - posWS);
                    // Flattened at grazing view angles, where a height field ray-march turns stones into spikes.
                    float hk = CLAST_M * smoothstep(0.12, 0.45, V.y);
                    float hMax = (1.0 - bury) * hk;
                    // Eye ray from the top of the layer down to the silt plane (the rasterised surface).
                    float2 span = mul(CLAST_ROT, V.xz) * (hMax / max(V.y, 0.2)) / CLAST_TILE;
                    int steps = (int)lerp(8.0, 28.0, saturate(1.0 - camDist / 22.0));
                    float dt = 1.0 / steps, t = 0.0, hPrev = 0.0, rayPrev = hMax;
                    float2 uvHit = uv0;
                    float hHit = 0.0;
                    [loop] for (int k = 0; k <= steps; k++)
                    {
                        float2 uv = uv0 + span * (1.0 - t);
                        float hh = ClastH(uv, bury, hk, gx, gy);
                        float ray = hMax * (1.0 - t);
                        if (hh >= ray)
                        {
                            // Secant step between the last two samples.
                            float a0 = rayPrev - hPrev, a1 = hh - ray;
                            float f = a0 / max(a0 + a1, 1e-6);
                            float tH = t - dt * (1.0 - f);
                            uvHit = uv0 + span * (1.0 - tH);
                            hHit = hMax * (1.0 - tH);
                            break;
                        }
                        hPrev = hh; rayPrev = ray; t += dt;
                    }
                    half4 cs = SAMPLE_TEXTURE2D_GRAD(_ClastTex, sampler_ClastTex, uvHit, gx, gy);
                    half stone = (half)smoothstep(bury + 0.02, bury + 0.08, cs.a);
                    // Damp contact ring where the silt meets a buried stone's shoulder.
                    half ring = (half)(smoothstep(bury - 0.05, bury, cs.a) * (1.0 - stone));
                    clayCol = lerp(clayCol, cs.rgb, stone * clastW);
                    clayCol *= 1.0h - ring * 0.22h * clastW;
                    // Normal from the height at the hit point (metres per metre, rotated back to world x/z).
                    float e = 1.5 / 2048.0;
                    float hx = ClastH(uvHit + float2(e, 0), bury, hk, gx, gy), hz = ClastH(uvHit + float2(0, e), bury, hk, gx, gy);
                    float hc = ClastH(uvHit, bury, hk, gx, gy);
                    float2 gRot = float2(hx - hc, hz - hc) / (e * CLAST_TILE);
                    float2 gW = mul(transpose(CLAST_ROT), gRot);
                    gW *= 1.0 / max(1.0, length(gW) / 1.4);
                    gravN = lerp(gravN, gravN * 0.4h, stone * clastW) - (half2)gW * clastW;
                    // Sun shadow: march from the hit point toward the sun until the ray clears the layer.
                    float3 Ls = _MainLightPosition.xyz;
                    float ly = max(Ls.y, 0.12);
                    float sLen = max(hMax - hHit, 0.0) / ly;
                    float2 sStep = mul(CLAST_ROT, Ls.xz) * sLen / CLAST_TILE / 8.0;
                    float occ = 0.0;
                    [unroll] for (int j = 1; j <= 8; j++)
                    {
                        float rayH = hHit + ly * sLen * j / 8.0;
                        occ = max(occ, ClastH(uvHit + sStep * j, bury, hk, gx, gy) - rayH);
                    }
                    gravShadow *= 1.0h - (half)saturate(occ / 0.0015) * clastW;
                }
                // Crust plates with desiccation cracks in the fine silt (low, damp-then-dried spots), ~30% of the apron.
                half crackMask = (half)smoothstep(0.52, 0.68, Noise2D(posWS.xz * 0.12 + float2(21.0, 17.0)) * 0.75 + (1.0 - crustNoise) * 0.25) * (1.0h - trackDark);
                if (camDist < 25.0 && crackMask > 0.01h)
                {
                    half2 crN = 0;
                    half cr = Cracks(posWS.xz, 4.5, 0.005h, pxM, crN) * 0.75h + Cracks(posWS.xz, 13.0, 0.0025h, pxM, crN) * 0.35h;
                    half fadeC = crackMask * (half)saturate(1.0 - camDist / 25.0);
                    clayCol *= 1.0h - saturate(cr) * 0.30h * fadeC;
                    clayCol *= 1.0h + 0.06h * fadeC; // plates are a paler crust
                    gravN += crN * fadeC;
                }
                flatNormalTS = normalize(half3(flatNormalTS.xy + gravN + rutN, flatNormalTS.z));

                // ------------------------------------------------------------------
                // 2. TALUS / SCREE FANS & SPOIL MOUNDS (low hills, hill toes)
                // ------------------------------------------------------------------
                half3 talusCol = half3(0.335h, 0.305h, 0.255h);
                half rustB;
                half rubbleA = RubbleSpeckle(posWS.xz + float2(31.7, 17.3), 4.2, 0.34, rustB) * (half)nearFade;
                half3 rubbleCol = lerp(half3(0.135h, 0.125h, 0.112h), half3(0.215h, 0.150h, 0.100h), rustB);
                // Ironstone-stained spoil patches on mounds
                half spoilIron = smoothstep(0.58h, 0.80h, (half)Noise2D(posWS.xz * 0.21 + float2(41.0, 7.0)));
                half3 moundCol = lerp(clayCol * 0.96h, talusCol * clayDetail, 0.55h);
                moundCol = lerp(moundCol, half3(0.255h, 0.200h, 0.150h), spoilIron * 0.45h);
                moundCol = lerp(moundCol, rubbleCol, rubbleA * 0.75h);
                // Coal and ironstone lag on the hill toes: the soft beds wash away and leave sheets of dark chips
                // (site photos: L* 28-40, brown-black with rusty patches), in lobes 10-30 m across with sharp edges.
                half lagSheet;
                {
                    float2 lw = float2(Noise2D(posWS.xz * 0.08 + 3.0), Noise2D(posWS.xz * 0.08 + 11.0)) - 0.5;
                    lagSheet = smoothstep(0.50h, 0.58h, (half)(Noise2D(posWS.xz * 0.04 + lw * 0.6 + float2(23.0, 5.0)) * 0.75
                                                              + Noise2D(posWS.xz * 0.35 + 8.0) * 0.25));
                    half3 lagCol = lerp(half3(0.115h, 0.102h, 0.088h), half3(0.175h, 0.112h, 0.074h),
                                        smoothstep(0.50h, 0.85h, (half)Noise2D(posWS.xz * 0.22 + 17.0)));
                    lagCol *= (half)(0.78 + 0.44 * Noise2D(posWS.xz * 5.0)) * lerp(1.0h, 1.6h, alkali * 0.5h);
                    moundCol = lerp(moundCol, lagCol, lagSheet * 0.85h);
                }

                // ------------------------------------------------------------------
                // 3. HORSESHOE CANYON BADLANDS CLIFFS (triplanar rock micro-detail + strata + vertical rills)
                // ------------------------------------------------------------------
                float3 triW = pow(abs((float3)geomN), 4.0);
                triW /= max(0.0001, triW.x + triW.y + triW.z);
                float rockScale = 0.12;
                half3 rockX = SAMPLE_TEXTURE2D(_RockTex, sampler_RockTex, posWS.zy * rockScale).rgb;
                half3 rockY = SAMPLE_TEXTURE2D(_RockTex, sampler_RockTex, posWS.xz * rockScale).rgb;
                half3 rockZ = SAMPLE_TEXTURE2D(_RockTex, sampler_RockTex, posWS.xy * rockScale).rgb;
                half3 rockTex = rockX * (half)triW.x + rockY * (half)triW.y + rockZ * (half)triW.z;
                half rockLuma = max(0.15h, dot(rockTex, half3(0.299h, 0.587h, 0.114h)));
                // The rock scan is a lichen-spotted boulder: its metre-scale white and dark blotches read as stretched
                // decals on mudstone, so only a trace of it is kept. The near-range grain is small noise on the wall
                // planes (11 cm and 4 cm), faded out once a pixel covers more than ~4 cm.
                half rockDetail = clamp(lerp(1.0h, rockLuma * 2.10h, 0.3h), 0.96h, 1.04h);
                {
                    float2 gp = float2(posWS.x * (float)triW.z + posWS.z * (float)triW.x + posWS.x * (float)triW.y, posWS.y + posWS.z * (float)triW.y);
                    float grainN = Noise2D(gp * 9.0 + 3.1) * 0.6 + Noise2D(gp * 23.0 + 7.7) * 0.4;
                    rockDetail *= (half)lerp(1.0, 0.91 + 0.18 * grainN, saturate(1.0 - pxM / 0.04));
                }

                // Rills from the baked runoff erosion (tools/make_rill_map.py): relief in metres, its slope and the
                // water flux at 0.25 m, so rills branch and merge where water gathers instead of repeating.
                float2 ruv = (posWS.xz - _RillParams.xy) * _RillParams.z;
                float rillOn = _RillParams.w * (all(ruv > 0.002) && all(ruv < 0.998) ? 1.0 : 0.0);
                float4 rillS = SAMPLE_TEXTURE2D(_RillMap, sampler_RillMap, ruv);
                float relief = (rillS.b - 0.5) * rillOn;          // m, negative in rill floors
                float2 rillGrad = (rillS.rg * 2.0 - 1.0) * rillOn; // m per m, east / north
                half waterFlux = (half)(rillS.a * rillOn);
                float rill = saturate(1.0 + relief * 4.0);        // 0 in floors 0.25 m deep .. 1 on open slope
                half rillMask = (half)rillOn;

                // Strata: a colour strip indexed by elevation (measured Horseshoe Canyon palette), warped by a gentle
                // regional dip and small lateral pinch-outs so bands follow the hills without stretching on slopes.
                float dipWarp = (Fbm2(posWS.xz * 0.010 + float2(9.1, 2.7)) - 0.5) * 3.0
                              + (Noise2D(posWS.xz * 0.06) - 0.5) * 1.1
                              + (Noise2D(posWS.xz * 0.22 + 5.0) - 0.5) * 0.25
                              + relief;
                // Beds pinch and swell sideways: a 20-60 m patch field that shifts the column by up to 0.9 m with a
                // steep transition, so along a wall a band thins, thickens or steps instead of keeping one thickness.
                dipWarp += smoothstep(0.35, 0.75, Noise2D(posWS.xz * 0.03 + float2(17.0, 41.0))) * 0.9;
                float strataV = (posWS.y + dipWarp) * _StrataParams.x + _StrataParams.z;
                half4 strataS = SAMPLE_TEXTURE2D(_StrataLUT, sampler_StrataLUT, float2(strataV, 0.5));
                half3 strataCol = strataS.rgb;
                // Bed hardness (strip alpha): sandstone and ironstone stand out as steeper ledges, the mudstone,
                // bentonite and coal between them weather back to gentler slopes; the foot of a hard bed is undercut.
                half bedHard = strataS.a;
                half bedHardAbove = SAMPLE_TEXTURE2D(_StrataLUT, sampler_StrataLUT, float2(strataV + 0.35 * _StrataParams.x, 0.5)).a;
                half undercut = saturate(bedHardAbove - bedHard);
                // Downslope wash: furrows carry mud from the beds above (sampled 0.8-2 m up the column), lighter and
                // less contrasty, so colour streaks run across the strata.
                half3 washSrc = SAMPLE_TEXTURE2D(_StrataLUT, sampler_StrataLUT,
                                    float2(strataV + lerp(0.8, 2.0, Noise2D(posWS.xz * 0.5 + 2.0)) * _StrataParams.x, 0.5)).rgb;
                half washW = (half)saturate((0.45 - rill) * 2.5 + (waterFlux - 0.35h) * 0.8h) * rillMask * 0.35h;
                strataCol = lerp(strataCol, lerp(washSrc, half3(0.62h, 0.60h, 0.56h), 0.25h), washW);
                // Weathered faces are dusted with the same clay, so bed contrast is softer than the fresh colours.
                strataCol = lerp(strataCol, half3(0.235h, 0.225h, 0.205h), 0.2h);
                // Wall photos: L* p50 44-63, a* about -1.5, b* -1..3 (one sunlit butte 10): grey, barely warm.
                half3 cliffCol = strataCol * (half)_StrataParams.y * half3(0.985h, 1.0h, 0.985h);
                cliffCol *= (0.94h + 0.12h * (half)Noise2D(posWS.xz * 0.7 + posWS.y * 0.3));

                // Pale talus/mud wash streaks flowing DOWN the furrows across the strata
                half furrow = (half)(1.0 - rill);
                half3 washCol = half3(0.295h, 0.278h, 0.240h);
                cliffCol = lerp(cliffCol, washCol, furrow * furrow * 0.38h * rillMask);
                // Rock micro-detail + furrow cavity darkening
                // Kept mild, and milder with distance: furrow albedo, occlusion and the furrow normals all darken the
                // same troughs, and together they crushed far rills into black/white stripes (real faces: shade L* 25+).
                half rillAO = lerp(lerp(0.80h, 0.90h, (half)(1.0 - nearFade)), 1.02h, (half)rill);
                // Sharp interfluve crests catch more light and stay drier than the furrows.
                cliffCol *= rockDetail * lerp(1.0h, rillAO, rillMask) * (1.0h + (half)saturate(relief * 3.0) * 0.18h)
                          * (1.0h - undercut * 0.20h);

                // Vertical weathering streaks at 0.4-3 m across (mud and salt washed down between the rills): wall photos
                // show 4.5-7 L* of column-to-column variation, the bands alone gave 1-2.5. Projected on the two vertical
                // planes like the flutes; the fine octave fades out once a pixel covers it.
                {
                    float sFine = 1.0 - smoothstep(60.0, 160.0, camDist);
                    float sx = Noise2D(float2(posWS.z * 0.75, posWS.y * 0.06)) * 0.6 + Noise2D(float2(posWS.z * 2.4 + 3.0, posWS.y * 0.16)) * 0.4 * sFine;
                    float sz = Noise2D(float2(posWS.x * 0.75 + 31.0, posWS.y * 0.06)) * 0.6 + Noise2D(float2(posWS.x * 2.4 + 9.0, posWS.y * 0.16)) * 0.4 * sFine;
                    float streak = (sx * triW.x + sz * triW.z) / max(triW.x + triW.z, 1e-3) / (0.6 + 0.4 * sFine);
                    cliffCol *= (half)lerp(1.0, lerp(0.82, 1.08, smoothstep(0.2, 0.8, streak)), saturate(1.0 - triW.y));
                }

                // Low mounds / hill toes stay weathered rubble-strewn spoil (no strata, no shale)
                cliffCol = lerp(moundCol * lerp(1.0h, rillAO, rillMask * 0.5h), cliffCol, moundBlend);

                // Cliff normal: triplanar rock normal + derivative-bumped rill fluting (distance faded)
                half3 rnX = UnpackNormalScale(SAMPLE_TEXTURE2D(_RockNorm, sampler_RockNorm, posWS.zy * rockScale), 0.95h);
                half3 rnZ = UnpackNormalScale(SAMPLE_TEXTURE2D(_RockNorm, sampler_RockNorm, posWS.xy * rockScale), 0.95h);
                half3 cliffN = normalize(half3(
                    geomN.x + (rnZ.x * (half)triW.z) * 0.35h,
                    geomN.y + (rnX.y * (half)triW.x + rnZ.y * (half)triW.z) * 0.25h,
                    geomN.z + (rnX.x * (half)triW.x) * 0.35h));
                cliffN = normalize(cliffN - half3((half)rillGrad.x, 0.0h, (half)rillGrad.y));
                half ledgeM = lerp(0.92h, 1.20h, bedHard);
                cliffN = normalize(half3(cliffN.x * ledgeM, cliffN.y, cliffN.z * ledgeM));
                // Close-range rain flutes on the steep faces (sub-metre, below what the rill map resolves): projected on
                // the two vertical planes like the rock texture, so they run straight down a wall without swimming.
                float fluteFade = (1.0 - smoothstep(30.0, 60.0, camDist)) * saturate((float)slopeFactor * 1.6 - 0.3);
                if (fluteFade > 0.001)
                {
                    float2 fx = FluteRidge(posWS.z, posWS.y);           // faces looking along x: flutes vary along z
                    float2 fz = FluteRidge(posWS.x + 57.0, posWS.y);    // faces looking along z: flutes vary along x
                    float wx = triW.x, wz = triW.z, ws = max(wx + wz, 1e-3);
                    float ridge = (fx.x * wx + fz.x * wz) / ws;
                    const float amp = 0.15;                            // flute relief, m
                    cliffN = normalize(cliffN - (half3)(float3(fz.y * wz, 0.0, fx.y * wx) * amp * fluteFade / ws));
                    cliffCol *= (half)lerp(1.0, lerp(0.72, 1.05, ridge), fluteFade);
                }

                // ------------------------------------------------------------------
                // 4. SUN-CURED AUGUST PRAIRIE TURF (belts, hill toes, mesa tops)
                // ------------------------------------------------------------------
                half3 grassTex = SAMPLE_TEXTURE2D(_GrassTex, sampler_GrassTex, posWS.xz * 0.18).rgb;
                half gLuma = max(0.12h, dot(grassTex, half3(0.299h, 0.587h, 0.114h)));
                half goldPatch = (half)Noise2D(posWS.xz * 0.09 + float2(23.0, 5.0));
                // Cured thatch and litter between the grass clumps (straw, sRGB ~#958B6C..#AA9D7C).
                half3 prairieCol = lerp(half3(0.300h, 0.262h, 0.150h), half3(0.400h, 0.340h, 0.200h), goldPatch)
                                 * clamp(gLuma * 2.0h, 0.75h, 1.20h);
                // Pockets of still-green short grass in the thatch (olive, sRGB ~#7A7F55).
                half greenPatch = (half)smoothstep(0.55, 0.85, Noise2D(posWS.xz * 0.05 + float2(7.0, 31.0)) * 0.7 + Noise2D(posWS.xz * 0.4 + float2(3.0, 2.0)) * 0.3);
                prairieCol = lerp(prairieCol, half3(0.195h, 0.215h, 0.095h) * clamp(gLuma * 2.0h, 0.75h, 1.20h), greenPatch * 0.7h);
                // Patchy cover with bare clay showing through
                half coverNoise = (half)(Noise2D(posWS.xz * 0.11 + float2(1.7, 9.4)) * 0.62 + crustNoise * 0.38);
                half grassCover = saturate(grassMask * 3.0h - (1.0h - coverNoise) * 0.30h) * (1.0h - slopeFactor * 0.85h * (1.0h - saturate(grassMask * 1.5h)));

                // ------------------------------------------------------------------
                // 5. COMBINE
                // ------------------------------------------------------------------
                half3 albedo = lerp(clayCol, moundCol, talusFactor * lerp(0.55h, 0.9h, lagSheet));
                albedo = lerp(albedo, cliffCol, slopeFactor);
                albedo = lerp(albedo, prairieCol, grassCover * 0.92h);

                half macroAO = lerp(0.64h, 1.04h, cavityAO);
                // Weak on the flat apron: the blurred cavity AO there made 10-20 m soft dark smudges that read as stains
                // (and stayed under overcast); on slopes it still darkens gullies.
                albedo *= lerp(1.0h, macroAO, 0.15h + 0.65h * slopeFactor);
                albedo *= lerp(1.0h, 0.52h, _Wetness);

                // World-space normal blend (flat clay micro-normal on the yard -> fluted cliff normal on hills)
                half3 tangentWS = normalize(cross(half3(0.0h, 0.0h, 1.0h), geomN) + half3(0.0001h, 0.0h, 0.0h));
                half3 bitangentWS = cross(geomN, tangentWS);
                half3 flatNWS = normalize(tangentWS * flatNormalTS.x + bitangentWS * flatNormalTS.y + geomN * flatNormalTS.z);
                half3 normalWS = normalize(lerp(flatNWS, cliffN, slopeFactor));
                // Fans and shallow rills below the walls (the cliff normal already carries the rill relief).
                normalWS = normalize(normalWS - half3((half)rillGrad.x, 0.0h, (half)rillGrad.y) * (1.0h - slopeFactor));

                // ------------------------------------------------------------------
                // 6. URP PBR LIGHTING: live cascaded shadows + far heightmap shadows on DIRECT sun only
                // ------------------------------------------------------------------
                // Far away a pixel spans metres of face along the view ray, so its shading is that of the mean
                // normal over the footprint, not of the steepest rill wall (which turns from the sun and goes black).
                normalWS = normalize(lerp(normalWS, meanN, (half)smoothstep(50.0, 320.0, camDist) * 0.55h));
                InputData inputData = (InputData)0;
                // Lighting uses the rasterised (LOD mesh) position: the shadow map holds the mesh depth, so the
                // true-surface height used for the strata would self-shadow wherever the mesh sits above it.
                float3 litPosWS = IN.positionWS;
                inputData.positionWS = litPosWS;
                inputData.positionCS = IN.clipPos;
                inputData.normalWS = normalWS;
                inputData.viewDirectionWS = GetWorldSpaceNormalizeViewDir(litPosWS);
                #if defined(REQUIRES_VERTEX_SHADOW_COORD_INTERPOLATOR)
                    inputData.shadowCoord = IN.shadowCoord;
                #elif defined(MAIN_LIGHT_CALCULATE_SHADOWS)
                    // Receiver normal offset growing with distance: the far cascades are ~0.2 m per texel and the
                    // terrain otherwise shadows itself in broad patches bounded by the cascade arcs.
                    inputData.shadowCoord = TransformWorldToShadowCoord(litPosWS + (float3)geomN * (0.03 + 0.006 * camDist));
                #else
                    inputData.shadowCoord = float4(0, 0, 0, 0);
                #endif
                inputData.fogCoord = InitializeInputDataFog(float4(litPosWS, 1.0), IN.fogFactor);
                #if defined(_ADDITIONAL_LIGHTS_VERTEX)
                    inputData.vertexLighting = IN.vertexLight;
                #else
                    inputData.vertexLighting = half3(0.0h, 0.0h, 0.0h);
                #endif
                inputData.bakedGI = SampleSHPixel(IN.vertexSH, normalWS);
                inputData.normalizedScreenSpaceUV = GetNormalizedScreenSpaceUV(IN.clipPos);
                inputData.shadowMask = half4(1.0h, 1.0h, 1.0h, 1.0h);

                SurfaceData surfaceData = (SurfaceData)0;
                surfaceData.albedo = albedo;
                surfaceData.metallic = 0.0h;
                surfaceData.specular = half3(0.0h, 0.0h, 0.0h);
                surfaceData.smoothness = (lerp(0.06h, 0.50h, _Wetness) + trackDark * 0.06h) * (1.0h - grassCover * 0.5h);
                surfaceData.occlusion = saturate(macroAO * lerp(1.0h, rillAO, rillMask * 0.3h));
                surfaceData.alpha = 1.0h;

                BRDFData brdfData;
                InitializeBRDFData(surfaceData, brdfData);
                BRDFData brdfDataClearCoat = CreateClearCoatBRDFData(surfaceData, brdfData);
                half4 shadowMask = CalculateShadowMask(inputData);
                AmbientOcclusionFactor aoFactor = CreateAmbientOcclusionFactor(inputData, surfaceData);

                Light mainLight = GetMainLight(inputData, shadowMask, aoFactor);
                // Far badlands shadows take over where the live 220 m cascades fade out.
                half farW = (half)smoothstep(_FarShadowStart, _FarShadowEnd, camDist);
                mainLight.shadowAttenuation *= lerp(1.0h, farShadow, farW);
                // The gravel's own short sun shadows (direct light only, so they vanish in shade and under overcast).
                mainLight.shadowAttenuation *= lerp(1.0h, gravShadow, 0.85h * (1.0h - slopeFactor) * (1.0h - grassCover));
                // Interreflection on dissected slopes: a rill wall turned from the sun still faces the sunlit wall
                // opposite (pale bentonite), so badland shade is mid-grey, not near-black. The opposite wall is this
                // normal mirrored about the ~5 m slope normal; its share of the view grows as the wall tilts away.
                {
                    half3 nOpp = normalize(2.0h * dot(normalWS, meanN) * meanN - normalWS);
                    // Not this pixel's shadow: a rill floor in the wall's shadow still sees the sunlit wall.
                    half eOpp = saturate(dot(nOpp, (half3)mainLight.direction)) * lerp(1.0h, farShadow, 0.5h);
                    half view = saturate(1.0h - dot(normalWS, meanN)) * 2.4h + 0.15h * slopeFactor;
                    inputData.bakedGI += mainLight.color * eOpp * view * albedo * (1.0h - grassCover);
                    // Rough dry clay is flatter than Lambert (back-scatter, light trapped between grains and rill
                    // walls): wrapped sun term, cast shadows untouched. Adjacent rill walls in the site photos differ by
                    // ~10 L*, Lambert alone gave ~40.
                    half ndl = dot(normalWS, (half3)mainLight.direction);
                    const half wrapW = 0.45h;
                    half wrapExtra = saturate((ndl + wrapW) / (1.0h + wrapW)) - saturate(ndl);
                    inputData.bakedGI += mainLight.color * max(wrapExtra, 0.0h) * 0.75h * (half)mainLight.shadowAttenuation
                                       * (1.0h - grassCover * 0.5h);
                }
                MixRealtimeAndBakedGI(mainLight, inputData.normalWS, inputData.bakedGI);

                LightingData lightingData = CreateLightingData(inputData, surfaceData);
                lightingData.giColor = GlobalIllumination(brdfData, brdfDataClearCoat, surfaceData.clearCoatMask,
                                                          inputData.bakedGI, aoFactor.indirectAmbientOcclusion, inputData.positionWS,
                                                          inputData.normalWS, inputData.viewDirectionWS, inputData.normalizedScreenSpaceUV);
                lightingData.mainLightColor = LightingPhysicallyBased(brdfData, brdfDataClearCoat, mainLight,
                                                                      inputData.normalWS, inputData.viewDirectionWS,
                                                                      surfaceData.clearCoatMask, false);

                #if defined(_ADDITIONAL_LIGHTS)
                    uint pixelLightCount = GetAdditionalLightsCount();
                    #if USE_CLUSTER_LIGHT_LOOP
                    [loop] for (uint dirIndex = 0; dirIndex < min(URP_FP_DIRECTIONAL_LIGHTS_COUNT, MAX_VISIBLE_LIGHTS); dirIndex++)
                    {
                        Light dirLight = GetAdditionalLight(dirIndex, inputData, shadowMask, aoFactor);
                        lightingData.additionalLightsColor += LightingPhysicallyBased(brdfData, brdfDataClearCoat, dirLight,
                                                                                      inputData.normalWS, inputData.viewDirectionWS,
                                                                                      surfaceData.clearCoatMask, false);
                    }
                    #endif
                    LIGHT_LOOP_BEGIN(pixelLightCount)
                        Light light = GetAdditionalLight(lightIndex, inputData, shadowMask, aoFactor);
                        lightingData.additionalLightsColor += LightingPhysicallyBased(brdfData, brdfDataClearCoat, light,
                                                                                      inputData.normalWS, inputData.viewDirectionWS,
                                                                                      surfaceData.clearCoatMask, false);
                    LIGHT_LOOP_END
                #endif

                #if defined(_ADDITIONAL_LIGHTS_VERTEX)
                    lightingData.vertexLightingColor += inputData.vertexLighting * brdfData.diffuse;
                #endif

                half4 color = CalculateFinalColor(lightingData, surfaceData.alpha);

                // Subtle Alberta cerulean aerial perspective on distant ridges (120..540 m)
                half aerial = (half)(smoothstep(120.0, 540.0, camDist) * 0.26);
                color.rgb = lerp(color.rgb, _HazeColor.rgb, aerial);

                color.rgb = MixFog(color.rgb, inputData.fogCoord);
                return color;
            }
            ENDHLSL
        }

        // ======================================================================
        // ShadowCaster (URP 17.6 TerrainLit: ShadowPassVertex / ShadowPassFragment)
        // ======================================================================
        Pass
        {
            Name "ShadowCaster"
            Tags { "LightMode" = "ShadowCaster" }
            ZWrite On
            ZTest LEqual
            ColorMask 0

            HLSLPROGRAM
            #pragma target 3.5
            #pragma vertex ShadowPassVertex
            #pragma fragment ShadowPassFragment
            #pragma multi_compile_instancing
            #pragma instancing_options assumeuniformscaling nomatrices nolightprobe nolightmap
            // Differentiates directional vs punctual normal-bias formulas (rover headlight spot shadows at night)
            #pragma multi_compile_vertex _ _CASTING_PUNCTUAL_LIGHT_SHADOW
            #include "Packages/com.unity.render-pipelines.universal/Shaders/Terrain/TerrainLitInput.hlsl"
            #include "Packages/com.unity.render-pipelines.universal/Shaders/Terrain/TerrainLitPasses.hlsl"
            ENDHLSL
        }

        // ======================================================================
        // DepthOnly (URP 17.6 TerrainLit: DepthOnlyVertex / DepthOnlyFragment)
        // ======================================================================
        Pass
        {
            Name "DepthOnly"
            Tags { "LightMode" = "DepthOnly" }
            ZWrite On
            ColorMask R

            HLSLPROGRAM
            #pragma target 3.5
            #pragma vertex DepthOnlyVertex
            #pragma fragment DepthOnlyFragment
            #pragma multi_compile_instancing
            #pragma instancing_options assumeuniformscaling nomatrices nolightprobe nolightmap
            #include "Packages/com.unity.render-pipelines.universal/Shaders/Terrain/TerrainLitInput.hlsl"
            #include "Packages/com.unity.render-pipelines.universal/Shaders/Terrain/TerrainLitPasses.hlsl"
            ENDHLSL
        }

        // ======================================================================
        // DepthNormals for SSAO (_CameraNormalsTexture).
        // DepthNormalOnlyVertex/Fragment live in TerrainLitDepthNormalsPass.hlsl, NOT TerrainLitPasses.hlsl:
        // that missing include was the 'Did not find shader kernel DepthNormalOnlyFragment' error.
        // We write the crisp per-pixel heightmap normal (instanced terrain) rather than the TerrainLayer splat
        // normals, so SSAO matches the geometry the ForwardLit pass shades.
        // ======================================================================
        Pass
        {
            Name "DepthNormals"
            Tags { "LightMode" = "DepthNormals" }
            ZWrite On

            HLSLPROGRAM
            #pragma target 3.5
            #pragma vertex DepthNormalsVert
            #pragma fragment DepthNormalsFrag
            #pragma multi_compile_fragment _ _GBUFFER_NORMALS_OCT
            #include_with_pragmas "Packages/com.unity.render-pipelines.universal/ShaderLibrary/RenderingLayers.hlsl"
            #pragma multi_compile_instancing
            #pragma instancing_options assumeuniformscaling nomatrices nolightprobe nolightmap

            #include "Packages/com.unity.render-pipelines.universal/Shaders/Terrain/TerrainLitInput.hlsl"

            SamplerState linear_clamp_sampler;

            struct DNAttributes
            {
                float4 positionOS : POSITION;
                float3 normalOS   : NORMAL;
                float2 texcoord   : TEXCOORD0;
                UNITY_VERTEX_INPUT_INSTANCE_ID
            };

            struct DNVaryings
            {
                float4 clipPos   : SV_POSITION;
                half3  normalWS  : TEXCOORD0;
                float2 uvTerrain : TEXCOORD1;
                UNITY_VERTEX_OUTPUT_STEREO
            };

            DNVaryings DepthNormalsVert(DNAttributes IN)
            {
                DNVaryings OUT = (DNVaryings)0;
                UNITY_SETUP_INSTANCE_ID(IN);
                UNITY_INITIALIZE_VERTEX_OUTPUT_STEREO(OUT);
                TerrainInstancing(IN.positionOS, IN.normalOS, IN.texcoord);
                #ifdef UNITY_INSTANCING_ENABLED
                    int2 tc = int2(round(IN.positionOS.xz / max(float2(1e-5, 1e-5), _TerrainHeightmapScale.xz)));
                    int maxC = int(round(1.0 / max(1e-6, _TerrainHeightmapRecipSize.z)));
                    float hL = UnpackHeightmap(_TerrainHeightmapTexture.Load(int3(max(0, tc.x - 1), tc.y, 0))) * _TerrainHeightmapScale.y;
                    float hR = UnpackHeightmap(_TerrainHeightmapTexture.Load(int3(min(maxC, tc.x + 1), tc.y, 0))) * _TerrainHeightmapScale.y;
                    float hD = UnpackHeightmap(_TerrainHeightmapTexture.Load(int3(tc.x, max(0, tc.y - 1), 0))) * _TerrainHeightmapScale.y;
                    float hU = UnpackHeightmap(_TerrainHeightmapTexture.Load(int3(tc.x, min(maxC, tc.y + 1), 0))) * _TerrainHeightmapScale.y;
                    IN.normalOS = normalize(float3(
                        (hL - hR) / max(1e-5, 2.0 * _TerrainHeightmapScale.x),
                        1.0,
                        (hD - hU) / max(1e-5, 2.0 * _TerrainHeightmapScale.z)));
                #endif
                VertexPositionInputs posInputs = GetVertexPositionInputs(IN.positionOS.xyz);
                OUT.clipPos = posInputs.positionCS;
                OUT.normalWS = (half3)TransformObjectToWorldNormal(IN.normalOS);
                OUT.uvTerrain = IN.texcoord;
                return OUT;
            }

            void DepthNormalsFrag(
                DNVaryings IN
                , out half4 outNormalWS : SV_Target0
            #ifdef _WRITE_RENDERING_LAYERS
                , out uint outRenderingLayers : SV_Target1
            #endif
                )
            {
                // Same per-pixel heightmap normal as ForwardLit, so SSAO does not see the flat LOD facets.
                half3 normalWS = normalize(IN.normalWS);
                #ifdef UNITY_INSTANCING_ENABLED
                {
                    float2 rs = _TerrainHeightmapRecipSize.xy;
                    float2 hu = IN.uvTerrain * (1.0 - rs) + 0.5 * rs;
                    float hL = UnpackHeightmap(_TerrainHeightmapTexture.SampleLevel(linear_clamp_sampler, hu - float2(rs.x, 0), 0));
                    float hR = UnpackHeightmap(_TerrainHeightmapTexture.SampleLevel(linear_clamp_sampler, hu + float2(rs.x, 0), 0));
                    float hD = UnpackHeightmap(_TerrainHeightmapTexture.SampleLevel(linear_clamp_sampler, hu - float2(0, rs.y), 0));
                    float hU = UnpackHeightmap(_TerrainHeightmapTexture.SampleLevel(linear_clamp_sampler, hu + float2(0, rs.y), 0));
                    float sy = _TerrainHeightmapScale.y;
                    normalWS = (half3)normalize(float3((hL - hR) * sy / (2.0 * _TerrainHeightmapScale.x), 1.0,
                                                       (hD - hU) * sy / (2.0 * _TerrainHeightmapScale.z)));
                }
                #endif

                #if defined(_GBUFFER_NORMALS_OCT)
                    float2 octNormalWS = PackNormalOctQuadEncode((float3)normalWS);
                    float2 remappedOctNormalWS = saturate(octNormalWS * 0.5 + 0.5);
                    half3 packedNormalWS = (half3)PackFloat2To888(remappedOctNormalWS);
                    outNormalWS = half4(packedNormalWS, 0.0h);
                #else
                    outNormalWS = half4(NormalizeNormalPerPixel(normalWS), 0.0h);
                #endif

                #ifdef _WRITE_RENDERING_LAYERS
                    outRenderingLayers = EncodeMeshRenderingLayer();
                #endif
            }
            ENDHLSL
        }
    }
    Fallback "Universal Render Pipeline/Terrain/Lit"
}
