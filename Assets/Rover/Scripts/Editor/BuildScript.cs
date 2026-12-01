using System;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEngine;

namespace Rover.EditorTools
{
    /// <summary>
    /// Player builds. Menu: Rover > Build > ... ; command line:
    ///   Unity -batchmode -quit -projectPath . -executeMethod Rover.EditorTools.BuildScript.BuildLinux [-buildOutput Builds/Linux]
    /// Also BuildMac, BuildWindows (used by the GameCI workflow, .github/workflows/build.yml).
    /// </summary>
    public static class BuildScript
    {
        const string Scene = SimSceneBuilder.ScenePath;

        [MenuItem("Rover/Build/Linux Player")]
        public static void BuildLinux()
        {
            // Prefer Vulkan on Linux (3.2x faster on Intel Mesa / AMD RADV / NVIDIA) with OpenGLCore fallback.
            PlayerSettings.SetUseDefaultGraphicsAPIs(BuildTarget.StandaloneLinux64, false);
            PlayerSettings.SetGraphicsAPIs(BuildTarget.StandaloneLinux64, new[]
            {
                UnityEngine.Rendering.GraphicsDeviceType.Vulkan,
                UnityEngine.Rendering.GraphicsDeviceType.OpenGLCore,
            });
            Build(BuildTarget.StandaloneLinux64, "Builds/Linux", "RoverSim.x86_64");
        }
        [MenuItem("Rover/Build/macOS Player")] public static void BuildMac() => Build(BuildTarget.StandaloneOSX, "Builds/macOS", "RoverSim.app");
        [MenuItem("Rover/Build/Windows Player")] public static void BuildWindows() => Build(BuildTarget.StandaloneWindows64, "Builds/Windows", "RoverSim.exe");

        static string Arg(string flag)
        {
            var a = Environment.GetCommandLineArgs();
            int i = Array.IndexOf(a, flag);
            return i >= 0 && i + 1 < a.Length ? a[i + 1] : null;
        }

        static void Build(BuildTarget target, string defaultDir, string exe)
        {
            string dir = Arg("-buildOutput") ?? defaultDir;
            Directory.CreateDirectory(dir);
            var opts = new BuildPlayerOptions
            {
                scenes = new[] { Scene },
                locationPathName = Path.Combine(dir, exe),
                target = target,
                options = BuildOptions.None,
            };
            PlayerSettings.productName = "RoverSim";
            PlayerSettings.companyName = "McGill Robotics";
            PlayerSettings.runInBackground = true;
            PlayerSettings.fullScreenMode = FullScreenMode.Windowed;
            PlayerSettings.defaultScreenWidth = 1600;
            PlayerSettings.defaultScreenHeight = 900;
            PlayerSettings.resizableWindow = true;
            var report = BuildPipeline.BuildPlayer(opts);
            var s = report.summary;
            Debug.Log($"[BuildScript] {target}: {s.result}, {s.totalSize / 1e6:F0} MB, {s.totalTime.TotalSeconds:F0} s, errors {s.totalErrors} -> {opts.locationPathName}");
            if (Application.isBatchMode) EditorApplication.Exit(s.result == BuildResult.Succeeded ? 0 : 1);
        }
    }
}
