using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace Rover.Sim
{
    /// <summary>
    /// Camera character for the simulated sensors, applied on the GPU before readback so the ROS images and the
    /// review renders match: sensor grain, lens vignetting, a little lateral chromatic aberration and the sensor's
    /// own exposure and colour response. Each sensor type gets a global volume on its own layer, and only that
    /// sensor's cameras include the layer in their volume mask (the viewer camera never sees them).
    /// No geometric lens distortion here: camera_info publishes zero distortion and ArUco pose estimation relies
    /// on it.
    /// </summary>
    public static class SensorCameraFx
    {
        public const int WebcamLayer = 29;
        public const int D455Layer = 30;

        static Volume _webcam, _d455;

        public enum Kind { Webcam, D455 }

        /// <summary>Points a sensor camera at its volume layer (plus the scene's Default-layer volume).</summary>
        public static void Attach(Camera cam, Kind kind)
        {
            if (cam == null) return;
            Ensure();
            var uac = cam.GetUniversalAdditionalCameraData();
            if (uac == null) return;
            uac.renderPostProcessing = true;
            uac.volumeLayerMask = (1 << 0) | (1 << (kind == Kind.Webcam ? WebcamLayer : D455Layer));
            cam.allowHDR = true;
        }

        static void Ensure()
        {
            if (_webcam == null)
                // C920-class webcam: punchy tone curve, auto white balance that leaves a warm cast outdoors.
                _webcam = Create("SensorFx_webcam", WebcamLayer, grain: 0.24f, grainResponse: 0.75f, vignette: 0.30f,
                                 aberration: 0.14f, exposure: 0.50f, contrast: 18f, saturation: 2f, temperature: 7f, tint: 3f);
            if (_d455 == null)
                // The D455 colour imager (1 MP global shutter, small pixels) is visibly noisy even in daylight.
                // Its default ISP leaves a slight green bias and a hard highlight clip (exposed so the sky clips only in
                // cloud tops, not across the whole sky).
                _d455 = Create("SensorFx_d455", D455Layer, grain: 0.42f, grainResponse: 0.62f, vignette: 0.20f,
                               aberration: 0.06f, exposure: 0.15f, contrast: 14f, saturation: -10f, temperature: -2f, tint: -5f);
        }

        static Volume Create(string name, int layer, float grain, float grainResponse, float vignette, float aberration,
                             float exposure, float contrast, float saturation, float temperature, float tint)
        {
            var go = new GameObject(name) { layer = layer };
            Object.DontDestroyOnLoad(go);
            var v = go.AddComponent<Volume>();
            v.isGlobal = true;
            v.priority = 10f;
            var p = ScriptableObject.CreateInstance<VolumeProfile>();
            var fg = p.Add<FilmGrain>(true);
            fg.type.Override(FilmGrainLookup.Medium3);
            fg.intensity.Override(grain);
            fg.response.Override(grainResponse);
            var vg = p.Add<Vignette>(true);
            vg.intensity.Override(vignette);
            vg.smoothness.Override(0.45f);
            var ca = p.Add<ChromaticAberration>(true);
            ca.intensity.Override(aberration);
            // Small sensors expose for the ground, so a bright sky clips; slightly lower saturation than the eye.
            var adj = p.Add<ColorAdjustments>(true);
            adj.postExposure.Override(exposure);
            adj.contrast.Override(contrast);
            adj.saturation.Override(saturation);
            var wb = p.Add<WhiteBalance>(true);
            wb.temperature.Override(temperature);
            wb.tint.Override(tint);
            v.sharedProfile = p;
            return v;
        }
    }
}
