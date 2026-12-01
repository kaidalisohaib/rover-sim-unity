using System.IO;
using Rover.Core;
using UnityEditor;
using UnityEngine;

namespace Rover.EditorTools
{
    /// <summary>
    /// Rover > Sim Settings: edit the settings file (ROS address, topic names, scenario, sensors, physics) without
    /// entering Play mode. It is the same file the panel's SAVE buttons write and that built players read
    /// (SimConfig.DefaultPath). Changes apply at the next Play.
    /// </summary>
    public class SimSettingsWindow : EditorWindow
    {
        class Holder : ScriptableObject { public SimConfig Config = new SimConfig(); }

        Holder _holder;
        SerializedObject _so;
        Vector2 _scroll;
        bool _dirty;

        [MenuItem("Rover/Sim Settings")]
        public static void Open() => GetWindow<SimSettingsWindow>("Sim Settings").Show();

        void OnEnable() => Reload();

        void Reload()
        {
            if (_holder == null) _holder = CreateInstance<Holder>();
            _holder.hideFlags = HideFlags.DontSave;
            _holder.Config = SimConfig.FromFile(SimConfig.DefaultPath);
            _so = new SerializedObject(_holder);
            _dirty = false;
        }

        void OnDisable()
        {
            if (_holder != null) DestroyImmediate(_holder);
        }

        void OnGUI()
        {
            if (_so == null || _holder == null) Reload();
            EditorGUILayout.HelpBox(
                "Settings file used by Play mode and by built players:\n" + SimConfig.DefaultPath +
                "\nCommand-line flags (-ros-ip, -scenario, ...) still override it. Changes apply at the next Play.",
                MessageType.Info);
            using (new EditorGUILayout.HorizontalScope())
            {
                EditorGUILayout.LabelField(File.Exists(SimConfig.DefaultPath) ? "File exists" : "No file yet (defaults shown)", EditorStyles.miniLabel);
                if (GUILayout.Button("Reveal", GUILayout.Width(70)))
                {
                    Directory.CreateDirectory(Path.GetDirectoryName(SimConfig.DefaultPath));
                    EditorUtility.RevealInFinder(SimConfig.DefaultPath);
                }
            }

            _so.Update();
            _scroll = EditorGUILayout.BeginScrollView(_scroll);
            EditorGUI.BeginChangeCheck();
            var it = _so.FindProperty("Config");
            var end = it.GetEndProperty();
            bool enter = true;
            while (it.NextVisible(enter) && !SerializedProperty.EqualContents(it, end))
            {
                enter = false;
                EditorGUILayout.PropertyField(it, true);
            }
            if (EditorGUI.EndChangeCheck()) _dirty = true;
            _so.ApplyModifiedPropertiesWithoutUndo();
            EditorGUILayout.EndScrollView();

            EditorGUILayout.Space();
            using (new EditorGUILayout.HorizontalScope())
            {
                using (new EditorGUI.DisabledScope(!_dirty))
                    if (GUILayout.Button(_dirty ? "Save *" : "Save", GUILayout.Height(26))) Save();
                if (GUILayout.Button("Revert", GUILayout.Height(26))) Reload();
                if (GUILayout.Button("Reset to defaults", GUILayout.Height(26)))
                {
                    _holder.Config = new SimConfig();
                    _so = new SerializedObject(_holder);
                    _dirty = true;
                }
            }
            if (EditorApplication.isPlaying)
                EditorGUILayout.HelpBox("Playing: saved changes apply at the next Play. The in-sim panel changes the running sim.", MessageType.None);
        }

        void Save()
        {
            _holder.Config.Save();
            if (!EditorApplication.isPlaying) SimConfig.ResetCache();
            _dirty = false;
            ShowNotification(new GUIContent("Saved"));
        }
    }
}
