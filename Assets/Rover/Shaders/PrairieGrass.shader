// Instanced prairie grass clumps (terrain detail meshes). Blends a green and a sun-cured albedo by world-space
// patches so August belts read as straw-gold grass with greener pockets, adds a little wind sway, soft
// up-biased normals and back-lit translucency. Alpha is in the green albedo map.
Shader "Rover/PrairieGrass"
{
    Properties
    {
        _BaseMap ("Green albedo", 2D) = "white" {}
        _DryMap ("Cured albedo", 2D) = "white" {}
        _Cutoff ("Alpha cutoff", Range(0, 1)) = 0.45
        _DryAmount ("Cured fraction", Range(0, 1)) = 0.75
        _PatchScale ("Patch scale (1/m)", Float) = 0.045
        _GreenTint ("Green tint (linear multiplier)", Color) = (0.67, 0.81, 0.45, 1)
        _DryTint ("Cured tint (linear multiplier)", Color) = (1.22, 1.45, 1.32, 1)
        _Saturation ("Saturation", Range(0, 1.5)) = 0.78
        _Translucency ("Translucency", Range(0, 1)) = 0.35
        _WindStrength ("Wind sway (m at 1 m height)", Float) = 0.05
        _RootDarken ("Root darkening", Range(0, 1)) = 0.25
    }

    SubShader
    {
        Tags { "RenderType" = "TransparentCutout" "Queue" = "AlphaTest" "RenderPipeline" = "UniversalPipeline" }
        Cull Off

        HLSLINCLUDE
        #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

        CBUFFER_START(UnityPerMaterial)
            float4 _BaseMap_ST;
            half _Cutoff;
            half _DryAmount;
            float _PatchScale;
            half4 _GreenTint;
            half _Saturation;
            half4 _DryTint;
            half _Translucency;
            float _WindStrength;
            half _RootDarken;
        CBUFFER_END

        TEXTURE2D(_BaseMap);  SAMPLER(sampler_BaseMap);
        TEXTURE2D(_DryMap);

        float GrassHash(float2 p)
        {
            p = frac(p * float2(123.34, 456.21));
            p += dot(p, p + 45.32);
            return frac(p.x * p.y);
        }

        // Integer lattice hash: the float hash is chaotic, so a corner shared by two cells could get two values
        // and the patch colour stepped along straight cell edges.
        float GrassLatticeHash(int2 i)
        {
            uint2 q = asuint(i) * uint2(1597334673u, 3812015801u);
            uint n = (q.x ^ q.y) * 1597334673u;
            return (float)(n >> 8) * (1.0 / 16777216.0);
        }

        float GrassNoise(float2 p)
        {
            float2 fl = floor(p);
            int2 i = (int2)fl;
            float2 f = p - fl;
            f = f * f * (3.0 - 2.0 * f);
            return lerp(lerp(GrassLatticeHash(i), GrassLatticeHash(i + int2(1, 0)), f.x),
                        lerp(GrassLatticeHash(i + int2(0, 1)), GrassLatticeHash(i + int2(1, 1)), f.x), f.y);
        }

        // Sway grows with height above the clump origin; phase varies per clump so the field never moves in lockstep.
        float3 WindOffset(float3 posWS, float3 originWS)
        {
            float hgt = max(0.0, posWS.y - originWS.y);
            float ph = _Time.y * 1.7 + dot(originWS.xz, float2(0.21, 0.17)) + GrassHash(originWS.xz) * 6.28;
            float gust = 0.6 + 0.4 * sin(_Time.y * 0.37 + originWS.x * 0.02);
            float s = (sin(ph) * 0.7 + sin(ph * 2.3 + 1.1) * 0.3) * gust * _WindStrength * hgt * hgt;
            return float3(s, 0.0, s * 0.6);
        }

        half SampleAlpha(float2 uv)
        {
            return SAMPLE_TEXTURE2D(_BaseMap, sampler_BaseMap, uv).a;
        }
        ENDHLSL

        Pass
        {
            Name "ForwardLit"
            Tags { "LightMode" = "UniversalForward" }

            HLSLPROGRAM
            #pragma target 3.5
            #pragma vertex Vert
            #pragma fragment Frag
            #pragma multi_compile _ _MAIN_LIGHT_SHADOWS _MAIN_LIGHT_SHADOWS_CASCADE _MAIN_LIGHT_SHADOWS_SCREEN
            #pragma multi_compile_fragment _ _SHADOWS_SOFT _SHADOWS_SOFT_LOW _SHADOWS_SOFT_MEDIUM _SHADOWS_SOFT_HIGH
            #pragma multi_compile_fragment _ _LIGHT_COOKIES
            #pragma multi_compile_fragment _ _SCREEN_SPACE_OCCLUSION
            #pragma multi_compile_fog
            #pragma multi_compile_instancing

            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Lighting.hlsl"

            struct Attributes
            {
                float4 positionOS : POSITION;
                float3 normalOS   : NORMAL;
                float2 uv         : TEXCOORD0;
                UNITY_VERTEX_INPUT_INSTANCE_ID
            };

            struct Varyings
            {
                float4 positionCS : SV_POSITION;
                float2 uv         : TEXCOORD0;
                float3 positionWS : TEXCOORD1;
                half3  normalWS   : TEXCOORD2;
                float4 originWS   : TEXCOORD3; // xyz clump origin, w height above origin
                half   fogFactor  : TEXCOORD4;
                UNITY_VERTEX_INPUT_INSTANCE_ID
            };

            Varyings Vert(Attributes IN)
            {
                Varyings OUT = (Varyings)0;
                UNITY_SETUP_INSTANCE_ID(IN);
                UNITY_TRANSFER_INSTANCE_ID(IN, OUT);
                float3 origin = TransformObjectToWorld(float3(0, 0, 0));
                float3 posWS = TransformObjectToWorld(IN.positionOS.xyz);
                posWS += WindOffset(posWS, origin);
                OUT.positionWS = posWS;
                OUT.positionCS = TransformWorldToHClip(posWS);
                OUT.uv = TRANSFORM_TEX(IN.uv, _BaseMap);
                // Soft, up-biased normals: a clump of thin blades scatters light more like a volume than like cards.
                half3 n = (half3)TransformObjectToWorldNormal(IN.normalOS);
                OUT.normalWS = normalize(lerp(n, half3(0, 1, 0), 0.55h));
                OUT.originWS = float4(origin, posWS.y - origin.y);
                OUT.fogFactor = ComputeFogFactor(OUT.positionCS.z);
                return OUT;
            }

            half4 Frag(Varyings IN, bool front : SV_IsFrontFace) : SV_Target
            {
                UNITY_SETUP_INSTANCE_ID(IN);
                half alpha = SampleAlpha(IN.uv);
                clip(alpha - _Cutoff);

                half3 green = SAMPLE_TEXTURE2D(_BaseMap, sampler_BaseMap, IN.uv).rgb;
                half3 dry = SAMPLE_TEXTURE2D(_DryMap, sampler_BaseMap, IN.uv).rgb;
                // Cured vs green: large soft patches plus a per-clump jitter.
                float patch = GrassNoise(IN.originWS.xz * _PatchScale) * 0.65 + GrassNoise(IN.originWS.xz * _PatchScale * 3.7 + 17.0) * 0.35;
                float clumpJit = GrassHash(floor(IN.originWS.xz * 4.0));
                // Mid-July mixed-grass: new green blades at the base, cured tips and seed heads above, and clumps that
                // range from still-green to fully golden next to each other.
                half tip = (half)saturate(IN.originWS.w / 0.45);
                half dryW = (half)saturate((patch - (1.0 - _DryAmount)) * 3.0 + 0.5 + (clumpJit - 0.5) * 0.9 + (tip - 0.45h) * 0.7h);
                half3 albedo = lerp(green * _GreenTint.rgb, dry * _DryTint.rgb, dryW);
                float clumpJit2 = GrassHash(floor(IN.originWS.xz * 4.0) + 7.3);
                albedo *= (half)lerp(0.82, 1.16, clumpJit2);
                // Species and condition differ clump to clump: some green clumps are glaucous blue-green (wheatgrass),
                // and about one in five is last year's grey straw.
                half glauc = (half)saturate(GrassHash(floor(IN.originWS.xz * 4.0) + 21.7) * 2.0 - 1.0) * (1.0h - dryW);
                albedo *= lerp(half3(1.0h, 1.0h, 1.0h), half3(0.95h, 1.0h, 1.06h), glauc);
                half deadClump = (half)smoothstep(0.78, 0.84, GrassHash(floor(IN.originWS.xz * 4.0) + 13.1));
                albedo = lerp(albedo, (half3)dot(albedo, half3(0.30h, 0.59h, 0.11h)) * half3(1.12h, 1.0h, 0.80h), deadClump * 0.8h);
                // Field grass is dusty and less chromatic than the tuft paintings (site photos: b* ~24, not ~30).
                albedo = lerp((half3)dot(albedo, half3(0.30h, 0.59h, 0.11h)), albedo, _Saturation);
                // Blade bases sit in their own shade.
                half root = (half)saturate(IN.originWS.w / 0.25);
                albedo *= lerp(1.0h - _RootDarken, 1.0h, root);

                // Thin blades: light both faces (the sun side fully, the far side through the blade), so no face of a
                // clump goes black.
                half3 n = normalize(lerp(normalize(IN.normalWS), half3(0, 1, 0), 0.35h));

                float4 shadowCoord = TransformWorldToShadowCoord(IN.positionWS);
                Light mainLight = GetMainLight(shadowCoord, IN.positionWS, half4(1, 1, 1, 1)); // shadow fade + cloud cookie
                half shadow = mainLight.shadowAttenuation;
                half nl = dot(n, mainLight.direction);
                half ndl = max(saturate(nl * 0.6h + 0.4h), saturate(-nl * 0.6h + 0.4h) * 0.8h);
                half3 viewDir = GetWorldSpaceNormalizeViewDir(IN.positionWS);
                half back = pow(saturate(dot(-viewDir, mainLight.direction)), 4.0h) * _Translucency;
                half3 direct = albedo * mainLight.color * shadow * (ndl + back * 1.5h);

                half3 ambient = SampleSH(n) * albedo;
                #if defined(_SCREEN_SPACE_OCCLUSION)
                    AmbientOcclusionFactor ao = GetScreenSpaceAmbientOcclusion(GetNormalizedScreenSpaceUV(IN.positionCS));
                    ambient *= ao.indirectAmbientOcclusion;
                    direct *= ao.directAmbientOcclusion;
                #endif
                half3 col = direct + ambient * lerp(0.7h, 1.0h, root);
                col = MixFog(col, IN.fogFactor);
                return half4(col, 1.0h);
            }
            ENDHLSL
        }

        Pass
        {
            Name "ShadowCaster"
            Tags { "LightMode" = "ShadowCaster" }
            ZWrite On
            ZTest LEqual
            ColorMask 0

            HLSLPROGRAM
            #pragma target 3.5
            #pragma vertex ShadowVert
            #pragma fragment AlphaFrag
            #pragma multi_compile_instancing
            #pragma multi_compile_vertex _ _CASTING_PUNCTUAL_LIGHT_SHADOW

            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Lighting.hlsl"
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Shadows.hlsl"

            float3 _LightDirection;
            float3 _LightPosition;

            struct Attributes { float4 positionOS : POSITION; float3 normalOS : NORMAL; float2 uv : TEXCOORD0; UNITY_VERTEX_INPUT_INSTANCE_ID };
            struct Varyings { float4 positionCS : SV_POSITION; float2 uv : TEXCOORD0; };

            Varyings ShadowVert(Attributes IN)
            {
                Varyings OUT;
                UNITY_SETUP_INSTANCE_ID(IN);
                float3 origin = TransformObjectToWorld(float3(0, 0, 0));
                float3 posWS = TransformObjectToWorld(IN.positionOS.xyz);
                posWS += WindOffset(posWS, origin);
                float3 nWS = TransformObjectToWorldNormal(IN.normalOS);
                #if _CASTING_PUNCTUAL_LIGHT_SHADOW
                    float3 lightDir = normalize(_LightPosition - posWS);
                #else
                    float3 lightDir = _LightDirection;
                #endif
                float4 cs = TransformWorldToHClip(ApplyShadowBias(posWS, nWS, lightDir));
                #if UNITY_REVERSED_Z
                    cs.z = min(cs.z, UNITY_NEAR_CLIP_VALUE);
                #else
                    cs.z = max(cs.z, UNITY_NEAR_CLIP_VALUE);
                #endif
                OUT.positionCS = cs;
                OUT.uv = TRANSFORM_TEX(IN.uv, _BaseMap);
                return OUT;
            }

            half4 AlphaFrag(Varyings IN) : SV_Target
            {
                clip(SampleAlpha(IN.uv) - _Cutoff);
                return 0;
            }
            ENDHLSL
        }

        Pass
        {
            Name "DepthOnly"
            Tags { "LightMode" = "DepthOnly" }
            ZWrite On
            ColorMask R

            HLSLPROGRAM
            #pragma target 3.5
            #pragma vertex DepthVert
            #pragma fragment DepthFrag
            #pragma multi_compile_instancing

            struct Attributes { float4 positionOS : POSITION; float2 uv : TEXCOORD0; UNITY_VERTEX_INPUT_INSTANCE_ID };
            struct Varyings { float4 positionCS : SV_POSITION; float2 uv : TEXCOORD0; };

            Varyings DepthVert(Attributes IN)
            {
                Varyings OUT;
                UNITY_SETUP_INSTANCE_ID(IN);
                float3 origin = TransformObjectToWorld(float3(0, 0, 0));
                float3 posWS = TransformObjectToWorld(IN.positionOS.xyz);
                posWS += WindOffset(posWS, origin);
                OUT.positionCS = TransformWorldToHClip(posWS);
                OUT.uv = TRANSFORM_TEX(IN.uv, _BaseMap);
                return OUT;
            }

            half4 DepthFrag(Varyings IN) : SV_Target
            {
                clip(SampleAlpha(IN.uv) - _Cutoff);
                return IN.positionCS.z;
            }
            ENDHLSL
        }

        Pass
        {
            Name "DepthNormals"
            Tags { "LightMode" = "DepthNormals" }
            ZWrite On

            HLSLPROGRAM
            #pragma target 3.5
            #pragma vertex DNVert
            #pragma fragment DNFrag
            #pragma multi_compile_instancing

            struct Attributes { float4 positionOS : POSITION; float3 normalOS : NORMAL; float2 uv : TEXCOORD0; UNITY_VERTEX_INPUT_INSTANCE_ID };
            struct Varyings { float4 positionCS : SV_POSITION; float2 uv : TEXCOORD0; half3 normalWS : TEXCOORD1; };

            Varyings DNVert(Attributes IN)
            {
                Varyings OUT;
                UNITY_SETUP_INSTANCE_ID(IN);
                float3 origin = TransformObjectToWorld(float3(0, 0, 0));
                float3 posWS = TransformObjectToWorld(IN.positionOS.xyz);
                posWS += WindOffset(posWS, origin);
                OUT.positionCS = TransformWorldToHClip(posWS);
                OUT.uv = TRANSFORM_TEX(IN.uv, _BaseMap);
                OUT.normalWS = normalize(lerp((half3)TransformObjectToWorldNormal(IN.normalOS), half3(0, 1, 0), 0.55h));
                return OUT;
            }

            half4 DNFrag(Varyings IN) : SV_Target
            {
                clip(SampleAlpha(IN.uv) - _Cutoff);
                return half4(NormalizeNormalPerPixel(normalize(IN.normalWS)), 0.0h);
            }
            ENDHLSL
        }
    }
}
