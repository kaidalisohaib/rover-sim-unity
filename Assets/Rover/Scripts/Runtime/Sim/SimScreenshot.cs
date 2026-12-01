using System.IO;
using UnityEngine;

namespace Rover.Sim
{
    /// <summary>Renders the main camera (or a given camera) to a PNG. For docs, visual reviews and tests.</summary>
    public static class SimScreenshot
    {
        public static void Capture(string path, int width = 1280, int height = 720, Camera cam = null)
        {
            cam ??= Camera.main;
            if (cam == null || SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null) return;
            var rt = RenderTexture.GetTemporary(width, height, 24, RenderTextureFormat.ARGB32);
            var prev = cam.targetTexture;
            var active = RenderTexture.active;
            var tex = new Texture2D(width, height, TextureFormat.RGB24, false);
            try
            {
                cam.targetTexture = rt;
                cam.Render();
                RenderTexture.active = rt;
                tex.ReadPixels(new Rect(0, 0, width, height), 0, 0);
                tex.Apply();
                string dir = Path.GetDirectoryName(path);
                if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
                File.WriteAllBytes(path, tex.EncodeToPNG());
            }
            finally
            {
                RenderTexture.active = active;
                cam.targetTexture = prev;
                RenderTexture.ReleaseTemporary(rt);
                if (Application.isPlaying) Object.Destroy(tex);
                else Object.DestroyImmediate(tex);
            }
        }

        /// <summary>Place the main camera relative to the rover (FLU offset, metres) looking at a point ahead, then capture.</summary>
        public static void CaptureFromRover(string path, Vector3 offsetFlu, Vector3 lookFlu)
        {
            var rover = Object.FindAnyObjectByType<Vehicle.RoverModel>();
            var cam = Camera.main;
            if (rover == null || cam == null) return;
            var vc = cam.GetComponent<UI.ViewerCamera>();
            if (vc != null) vc.enabled = false;
            var b = rover.BaseLink != null ? rover.BaseLink : rover.transform;
            // Yaw-only frame so captures are level.
            var yaw = Quaternion.Euler(0, b.eulerAngles.y, 0);
            cam.transform.position = b.position + yaw * Core.Frames.FluToUnity(offsetFlu);
            cam.transform.LookAt(b.position + yaw * Core.Frames.FluToUnity(lookFlu));
            int mask = cam.cullingMask;
            cam.cullingMask &= ~Scenario.PropFactory.DebugMask;
            Capture(path, 1280, 720, cam);
            cam.cullingMask = mask;
            if (vc != null) vc.enabled = true;
        }
    }
}
