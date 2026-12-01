using Rover.Drive;
using Rover.Scenario;
using Rover.Sim;
using Rover.UI;
using Rover.Vehicle;
using Rover.World;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering.Universal;

namespace Rover.EditorTools
{
    /// <summary>Creates Assets/Rover/Scenes/Sim.unity: bootstrap, world, sun, viewer camera, HUD and the rover.</summary>
    public static class SimSceneBuilder
    {
        public const string ScenePath = "Assets/Rover/Scenes/Sim.unity";
        public const string RoverPrefabPath = "Assets/Rover/Prefabs/Rover.prefab";

        [MenuItem("Rover/Build Sim Scene")]
        public static void Build()
        {
            EnsureLayer(9, PropFactory.DebugLayerName);
            EnsureLayer(10, "Scatter");
            AddRoverComponentsToPrefab();

            if (!AssetDatabase.IsValidFolder("Assets/Rover/Scenes")) AssetDatabase.CreateFolder("Assets/Rover", "Scenes");
            var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            var sim = new GameObject("Sim");
            sim.AddComponent<SimBootstrap>();
            var sm = sim.AddComponent<ScenarioManager>();
            sim.AddComponent<Referee>();
            var env = sim.AddComponent<EnvironmentController>();
            sim.AddComponent<SimHud>();

            var world = new GameObject("World").AddComponent<WorldBuilder>();
            sm.World = world;

            var sun = new GameObject("Sun").AddComponent<Light>();
            sun.type = LightType.Directional; sun.shadows = LightShadows.Soft; sun.intensity = 1.6f;
            sun.transform.rotation = Quaternion.Euler(50, 200, 0);
            env.Sun = sun;

            var camGo = new GameObject("ViewerCamera");
            camGo.tag = "MainCamera";
            var cam = camGo.AddComponent<Camera>();
            cam.fieldOfView = 60; cam.nearClipPlane = 0.05f; cam.farClipPlane = 2000;
            var cullDists = new float[32];
            cullDists[10] = 75f; // Cull small foreground pebbles/grass/sagebrush chunks cleanly past 75 m
            cam.layerCullDistances = cullDists;
            camGo.AddComponent<AudioListener>();
            var urp = camGo.AddComponent<UniversalAdditionalCameraData>();
            urp.renderPostProcessing = true;
            urp.antialiasing = AntialiasingMode.SubpixelMorphologicalAntiAliasing;
            camGo.AddComponent<ViewerCamera>();
            camGo.transform.position = new Vector3(0, 2.5f, -5f);

            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(RoverPrefabPath);
            if (prefab != null)
            {
                var rover = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
                rover.transform.position = new Vector3(0, ScenarioManager.BaseLinkHeight + 0.05f, 0);
                sm.Rover = rover.GetComponent<RoverModel>();
                sim.GetComponent<Referee>().Rover = sm.Rover;
            }
            else Debug.LogError("[SimSceneBuilder] Rover prefab missing. Run Rover > Build Rover Prefab From URDF first.");

            EditorSceneManager.SaveScene(scene, ScenePath);
            var scenes = EditorBuildSettings.scenes;
            bool present = false;
            foreach (var s in scenes) if (s.path == ScenePath) present = true;
            if (!present || scenes.Length == 0 || scenes[0].path != ScenePath)
                EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(ScenePath, true) };
            Debug.Log("[SimSceneBuilder] saved " + ScenePath);
        }

        public static void AddRoverComponentsToPrefab()
        {
            var root = PrefabUtility.LoadPrefabContents(RoverPrefabPath);
            try
            {
                if (root.GetComponent<RoverDriveController>() == null) root.AddComponent<RoverDriveController>();
                if (root.GetComponent<RoverStatePublisher>() == null) root.AddComponent<RoverStatePublisher>();
                if (root.GetComponent<RoverSensorRig>() == null) root.AddComponent<RoverSensorRig>();
                if (root.GetComponent<ArmController>() == null) root.AddComponent<ArmController>();
                PrefabUtility.SaveAsPrefabAsset(root, RoverPrefabPath);
            }
            finally { PrefabUtility.UnloadPrefabContents(root); }
        }

        static void EnsureLayer(int index, string name)
        {
            var tm = new SerializedObject(AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/TagManager.asset")[0]);
            var layers = tm.FindProperty("layers");
            var p = layers.GetArrayElementAtIndex(index);
            if (p.stringValue != name)
            {
                if (!string.IsNullOrEmpty(p.stringValue)) Debug.LogWarning($"[SimSceneBuilder] replacing layer {index} '{p.stringValue}' with '{name}'");
                p.stringValue = name;
                tm.ApplyModifiedProperties();
            }
        }
    }
}
