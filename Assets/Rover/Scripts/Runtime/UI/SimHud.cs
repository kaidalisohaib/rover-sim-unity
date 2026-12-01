using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Newtonsoft.Json;
using Ros2UnitySensors.Core;
using Ros2UnitySensors.Sensors.Vision;
using Rover.Core;
using Rover.Drive;
using Rover.Scenario;
using Rover.Sim;
using Rover.Vehicle;
using Rover.World;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.UIElements;

namespace Rover.UI
{
    /// <summary>
    /// In-sim control panel (UI Toolkit, built in code). Top bar: ROS link, sim time, real-time factor, frame rate,
    /// pause/speed, reset, e-stop. Left: tabs for scenario/environment, drive, arm, sensors and view. Right: telemetry
    /// and live sensor camera thumbnails. Keys: H hide, F1 help, R reset, N next scenario, T steering, P pause, [ ] speed.
    /// </summary>
    public class SimHud : MonoBehaviour
    {
        /// <summary>True while the mouse is over a panel (the viewer camera ignores orbit/zoom then).</summary>
        public static bool PointerOverUi { get; private set; }
        /// <summary>True while a text field has focus (drive and camera keys are ignored then).</summary>
        public static bool KeyboardCaptured { get; private set; }

        bool _visible = true;
        public bool Visible
        {
            get => _visible;
            set { _visible = value; if (_root != null) { _root.style.display = value ? DisplayStyle.Flex : DisplayStyle.None; ApplyRightPanels(); } }
        }

        static readonly string[] EnvPresets = { "midday", "golden_hour", "overcast", "wet", "night" };
        static readonly string[] GnssModes = { "off", "standalone", "sbas", "rtk_float", "rtk_fixed" };
        static readonly string[] GnssHeadings = { "none", "dual_antenna", "course_over_ground" };
        static readonly string[] ArmNames = { "Waist", "Shoulder", "Elbow", "Wrist pitch", "Wrist roll", "Gripper" };
        static readonly string[] WheelNames = { "FL", "FR", "BL", "BR" };
        static readonly (string key, string what)[] Keys =
        {
            ("W / S", "drive forward / back (Shift = faster)"),
            ("A / D", "turn left / right"),
            ("Q / E", "strafe (4WS only)"),
            ("Space", "e-stop on / off"),
            ("Gamepad", "left stick drive, right stick turn"),
            ("T", "steering mode: skid (tank) / 4WS"),
            ("R / N", "reset scenario / next scenario"),
            ("P,  [  ]", "pause, slower / faster"),
            ("C / V", "camera mode / cycle rover cameras"),
            ("Right-drag, wheel", "orbit, zoom"),
            ("I J K L U O", "move the free camera"),
            ("H / F1", "hide panels / this help"),
        };

        RoverModel _rover; RoverDriveController _drive; RoverSensorRig _rig; Referee _ref; ScenarioManager _sm;
        EnvironmentController _env; ViewerCamera _cam; ArmController _arm; RoverStatePublisher _state; SensorOverlay _overlay;

        UIDocument _doc;
        VisualElement _root, _tabBody, _toast, _help, _telemetryBody, _camBody;
        Label _toastLabel;
        readonly List<Button> _tabButtons = new List<Button>();
        readonly Dictionary<string, Label> _v = new Dictionary<string, Label>();
        readonly List<Action> _refreshers = new List<Action>();
        string _tab = "SIM";
        float _toastUntil, _nextRefresh;

        // Frame rate / real-time factor, measured on the wall clock. Time.deltaTime is capped (maximumDeltaTime) so
        // camera rates stay exact, which makes 1/deltaTime overstate the frame rate whenever frames are slow.
        int _frames; double _fpsT0 = -1, _simT0; float _fps, _ms, _rtf = 1;
        public float Fps => _fps;
        public float RealTimeFactor => _rtf;

        // Live camera thumbnails.
        readonly List<(Image img, Func<Texture> tex, Action<bool> want, Func<bool> on, Label label, string name)> _thumbs =
            new List<(Image, Func<Texture>, Action<bool>, Func<bool>, Label, string)>();
        // Camera previews request live captures even when ROS is disconnected. Keep the camera panel collapsed
        // initially so merely opening the simulator does not render five sensor views for thumbnails nobody asked
        // to see. ROS publishing remains controlled by the sensor toggles and continues when connected.
        bool _camsOpen, _telemetryOpen = true;


        void Start()
        {
            _rover = FindAnyObjectByType<RoverModel>();
            _drive = FindAnyObjectByType<RoverDriveController>();
            _rig = FindAnyObjectByType<RoverSensorRig>();
            _ref = FindAnyObjectByType<Referee>();
            _sm = FindAnyObjectByType<ScenarioManager>();
            _env = FindAnyObjectByType<EnvironmentController>();
            _cam = FindAnyObjectByType<ViewerCamera>();
            _arm = FindAnyObjectByType<ArmController>();
            _state = FindAnyObjectByType<RoverStatePublisher>();
            if (Application.isBatchMode || SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null) return;
            _overlay = new GameObject("SensorOverlay").AddComponent<SensorOverlay>();
            BuildPanel();
            if (_sm != null) _sm.Loaded += OnScenarioLoaded;
            string shot = CommandLine.Get("-ui-shot");
            if (!string.IsNullOrEmpty(shot)) StartCoroutine(UiShot(shot));
        }

        /// <summary>-ui-shot &lt;png&gt; [-ui-shot-delay s] [-ui-tab SIM|DRIVE|ARM|SENSORS|VIEW|none] [-ui-help] [-quit-after-shot]:
        /// screenshot of the window with the panels (docs, checks).</summary>
        System.Collections.IEnumerator UiShot(string path)
        {
            float delay = 14f;
            if (float.TryParse(CommandLine.Get("-ui-shot-delay"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float d)) delay = d;
            yield return new WaitForSecondsRealtime(delay);
            // A comma list of tabs takes one shot per tab: name.png -> name_drive.png, ...
            var tabs = (CommandLine.Get("-ui-tab") ?? _tab).Split(',');
            foreach (var tab in tabs)
            {
                ShowTab(tab == "none" ? null : tab.ToUpperInvariant());
                if (_help != null) _help.style.display = tab == "help" || CommandLine.Has("-ui-help") ? DisplayStyle.Flex : DisplayStyle.None;
                string p = tabs.Length == 1 ? path : Path.Combine(Path.GetDirectoryName(path), Path.GetFileNameWithoutExtension(path) + "_" + tab.ToLowerInvariant() + ".png");
                yield return new WaitForSecondsRealtime(1.5f);
                yield return new WaitForEndOfFrame();
                ScreenCapture.CaptureScreenshot(p);
                Debug.Log("[Hud] ui screenshot -> " + p);
            }
            yield return new WaitForSecondsRealtime(1.5f);
            if (CommandLine.Has("-quit-after-shot")) Application.Quit();
        }

        void OnDestroy()
        {
            if (_sm != null) _sm.Loaded -= OnScenarioLoaded;
            PointerOverUi = KeyboardCaptured = false;
        }

        void OnScenarioLoaded()
        {
            if (_tab == "SIM" || _tab == "SENSORS" || _tab == "TEST") ShowTab(_tab);
        }

        // ------------------------------------------------------------------ panel setup

        void BuildPanel()
        {
            // Work on a copy: changing the loaded asset in Editor Play mode would write into the project.
            var asset = Resources.Load<PanelSettings>("RoverUI/RoverPanel");
            var ps = asset != null ? Instantiate(asset) : ScriptableObject.CreateInstance<PanelSettings>();
            ps.name = "RoverHudPanel";
            ps.themeStyleSheet = Resources.Load<ThemeStyleSheet>("RoverUI/RoverTheme");
            ps.scaleMode = PanelScaleMode.ScaleWithScreenSize;
            ps.referenceResolution = new Vector2Int(1920, 1080);
            ps.screenMatchMode = PanelScreenMatchMode.MatchWidthOrHeight;
            ps.match = 1f;
            ps.sortingOrder = 10;
            _doc = gameObject.AddComponent<UIDocument>();
            _doc.panelSettings = ps;

            var root = _doc.rootVisualElement;
            var uss = Resources.Load<StyleSheet>("RoverUI/RoverUi");
            if (uss != null) root.styleSheets.Add(uss);
            root.pickingMode = PickingMode.Ignore;

            _root = new VisualElement { name = "hud", pickingMode = PickingMode.Ignore };
            _root.AddToClassList("hud-root");
            root.Add(_root);

            _root.Add(BuildTopBar());
            _root.Add(BuildLeft());
            _root.Add(BuildRight());

            _toast = new VisualElement { pickingMode = PickingMode.Ignore };
            _toast.AddToClassList("toast");
            _toastLabel = new Label();
            _toast.Add(_toastLabel);
            _toast.style.display = DisplayStyle.None;
            _root.Add(_toast);

            _help = BuildHelp();
            _help.style.display = DisplayStyle.None;
            _root.Add(_help);

            var hint = new Label("F1 keys   H hide panels") { pickingMode = PickingMode.Ignore };
            hint.AddToClassList("hint");
            _root.Add(hint);

            // Do not keep keyboard focus on buttons/toggles/sliders after a click: Space (e-stop) and the arrow keys
            // would otherwise also press or move them.
            root.RegisterCallback<PointerUpEvent>(_ => root.schedule.Execute(BlurNonText), TrickleDown.TrickleDown);
            // Keyboard navigation (arrows, WASD on some layouts, Space, Enter) must never reach sliders, toggles,
            // buttons or dropdowns: those keys drive the rover. Text fields still get their keys.
            root.RegisterCallback<NavigationMoveEvent>(BlockNav, TrickleDown.TrickleDown);
            root.RegisterCallback<NavigationSubmitEvent>(BlockNav, TrickleDown.TrickleDown);
            root.RegisterCallback<NavigationCancelEvent>(BlockNav, TrickleDown.TrickleDown);
            root.RegisterCallback<KeyDownEvent>(e =>
            {
                var t = e.target as VisualElement;
                if (t != null && IsText(t))
                {
                    // Enter / Escape / Tab finish typing and hand the keyboard back to driving.
                    if (e.keyCode == KeyCode.Return || e.keyCode == KeyCode.KeypadEnter || e.keyCode == KeyCode.Escape || e.keyCode == KeyCode.Tab)
                        root.schedule.Execute(() => t.Blur());
                    return;
                }
                if (t != null && InDropdownMenu(t)) return;
                e.StopPropagation();
            }, TrickleDown.TrickleDown);
            Visible = _visible;
            ShowTab(_tab);
        }

        void BlurNonText()
        {
            var f = _doc?.rootVisualElement?.panel?.focusController?.focusedElement as VisualElement;
            if (f != null && !IsText(f)) f.Blur();
        }

        void BlockNav(EventBase e)
        {
            var t = e.target as VisualElement;
            if (t != null && (IsText(t) || InDropdownMenu(t))) return;
            e.StopPropagation();
        }

        static bool InDropdownMenu(VisualElement v)
        {
            for (var p = v; p != null; p = p.parent)
                if (p.ClassListContains("unity-base-dropdown")) return true;
            return false;
        }

        static bool IsText(VisualElement f) =>
            f is TextField || f is IntegerField || f.GetFirstAncestorOfType<TextField>() != null || f.GetFirstAncestorOfType<IntegerField>() != null;

        // ------------------------------------------------------------------ helpers

        static Label L(string text, string cls = null)
        {
            var l = new Label(text);
            if (cls != null) foreach (var c in cls.Split(' ')) l.AddToClassList(c);
            return l;
        }

        static VisualElement Row(params VisualElement[] kids)
        {
            var r = new VisualElement(); r.AddToClassList("row");
            foreach (var k in kids) r.Add(k);
            return r;
        }

        static Button Btn(string text, Action a, string cls = "btn")
        {
            var b = new Button(a) { text = text };
            foreach (var c in cls.Split(' ')) b.AddToClassList(c);
            return b;
        }

        VisualElement KV(string key, string id)
        {
            var r = new VisualElement(); r.AddToClassList("kv");
            r.Add(L(key, "k"));
            var v = L("-", "v"); r.Add(v);
            _v[id] = v;
            return r;
        }

        void Set(string id, string text, string cls = null)
        {
            if (!_v.TryGetValue(id, out var l)) return;
            l.text = text;
            l.EnableInClassList("good", cls == "good");
            l.EnableInClassList("warn", cls == "warn");
            l.EnableInClassList("bad", cls == "bad");
        }

        void Flash(string s)
        {
            if (_toast == null) return;
            _toastLabel.text = s;
            _toast.style.display = DisplayStyle.Flex;
            _toastUntil = Time.unscaledTime + 2.5f;
        }

        static VisualElement Stat(string key, out Label val, float width = 0)
        {
            var s = new VisualElement(); s.AddToClassList("stat");
            s.Add(L(key, "stat-key"));
            val = L("-", "stat-val"); s.Add(val);
            if (width > 0) s.style.minWidth = width;
            return s;
        }

        static VisualElement VSep() { var v = new VisualElement(); v.AddToClassList("vsep"); return v; }

        // ------------------------------------------------------------------ top bar

        Label _rosVal, _timeVal, _rtfVal, _fpsVal, _scnVal, _speedVal;
        VisualElement _rosDot;
        Button _pauseBtn, _estopBtn;

        VisualElement BuildTopBar()
        {
            var bar = new VisualElement(); bar.AddToClassList("panel"); bar.AddToClassList("topbar");

            var ros = new VisualElement(); ros.AddToClassList("row");
            _rosDot = new VisualElement(); _rosDot.AddToClassList("dot");
            ros.Add(_rosDot);
            ros.Add(Stat("ROS", out _rosVal, 150));
            bar.Add(ros);
            bar.Add(VSep());
            bar.Add(Stat("SIM TIME", out _timeVal, 70));
            bar.Add(Stat("REAL-TIME", out _rtfVal, 64));
            bar.Add(Stat("FPS", out _fpsVal, 84));
            bar.Add(VSep());
            bar.Add(Stat("SCENARIO", out _scnVal, 170));
            bar.Add(VSep());
            _pauseBtn = Btn("PAUSE", TogglePause);
            bar.Add(_pauseBtn);
            bar.Add(Btn("-", () => SetTimeScale(Time.timeScale / 2f)));
            _speedVal = L("x1", "stat-val"); _speedVal.style.minWidth = 40; _speedVal.style.unityTextAlign = TextAnchor.MiddleCenter;
            bar.Add(_speedVal);
            bar.Add(Btn("+", () => SetTimeScale(Time.timeScale * 2f)));
            bar.Add(Btn("RESET", ResetScenario));
            bar.Add(Btn("?", () => ToggleHelp()));
            bar.Add(VSep());
            _estopBtn = Btn("E-STOP", () => { if (_drive != null) { _drive.SetEstop(!_drive.Estopped); Flash(_drive.Estopped ? "E-STOP on" : "E-STOP off"); } }, "btn btn-estop");
            bar.Add(_estopBtn);
            return bar;
        }

        static SimControl Ctl => SimControl.Instance;

        void TogglePause()
        {
            if (Ctl != null) Ctl.SetPaused(!Ctl.Paused); else Time.timeScale = Time.timeScale > 0 ? 0 : 1;
            Flash(Time.timeScale > 0 ? "running" : "paused");
        }

        void SetTimeScale(float s)
        {
            if (Time.timeScale == 0) s = Mathf.Max(0.125f, s);
            if (Ctl != null) Ctl.SetTimeScale(s); else Time.timeScale = Mathf.Clamp(s, 0.125f, 8f);
            Flash($"time x{Time.timeScale:0.###}");
        }

        void ResetScenario()
        {
            if (_sm == null) return;
            if (Ctl != null) Ctl.ResetScenario(); else _sm.Load(_sm.CurrentName, _sm.Seed, _sm.Seed);
            Flash("scenario reset");
        }

        void ToggleHelp()
        {
            if (_help == null) return;
            _help.style.display = _help.resolvedStyle.display == DisplayStyle.None ? DisplayStyle.Flex : DisplayStyle.None;
        }

        // ------------------------------------------------------------------ left: tabs

        static readonly string[] Tabs = { "SIM", "DRIVE", "ARM", "SENSORS", "TEST", "ROS", "VIEW" };

        VisualElement BuildLeft()
        {
            var col = new VisualElement(); col.AddToClassList("left-col");
            col.style.top = 70;
            var tabs = new VisualElement(); tabs.AddToClassList("tabs");
            foreach (var t in Tabs)
            {
                string name = t;
                var b = Btn(t, () => ShowTab(_tab == name && _tabBody.style.display != DisplayStyle.None ? null : name), "tab");
                _tabButtons.Add(b);
                tabs.Add(b);
            }
            col.Add(tabs);
            _tabBody = new ScrollView(ScrollViewMode.Vertical) { horizontalScrollerVisibility = ScrollerVisibility.Hidden };
            _tabBody.AddToClassList("panel");
            _tabBody.AddToClassList("tab-body");
            col.Add(_tabBody);
            return col;
        }

        void ShowTab(string name)
        {
            for (int i = 0; i < Tabs.Length; i++) _tabButtons[i].EnableInClassList("selected", Tabs[i] == name);
            _refreshers.Clear();
            var keep = _v.Where(kv => !kv.Key.StartsWith("t.")).ToList();
            _v.Clear(); foreach (var kv in keep) _v[kv.Key] = kv.Value;
            _tabBody.Clear();
            if (name == null) { _tabBody.style.display = DisplayStyle.None; return; }
            _tab = name;
            _tabBody.style.display = DisplayStyle.Flex;
            switch (name)
            {
                case "SIM": BuildSimTab(_tabBody); break;
                case "DRIVE": BuildDriveTab(_tabBody); break;
                case "ARM": BuildArmTab(_tabBody); break;
                case "SENSORS": BuildSensorsTab(_tabBody); break;
                case "VIEW": BuildViewTab(_tabBody); break;
                case "TEST": BuildTestTab(_tabBody); break;
                case "ROS": BuildRosTab(_tabBody); break;
                default: _tabBody.style.display = DisplayStyle.None; break;
            }
            Refresh();
        }

        // ---- SIM
        void BuildSimTab(VisualElement p)
        {
            p.Add(L("SCENARIO", "section"));
            var names = ScenarioManager.Available().OrderBy(x => x).ToList();
            string cur = _sm != null ? _sm.CurrentName : null;
            var dd = new DropdownField("Scenario", names, Mathf.Max(0, names.IndexOf(cur)));
            p.Add(dd);
            var seed = new IntegerField("Seed") { value = _sm != null ? _sm.Seed : 0 };
            p.Add(seed);
            p.Add(Row(
                Btn("LOAD", () => { if (_sm != null && dd.value != null) { _sm.Load(dd.value, seed.value, seed.value); Flash("loaded " + dd.value); } }),
                Btn("RESET", ResetScenario),
                Btn("NEXT", NextScenario)));
            var desc = L(_sm?.Current?.Description ?? "", "note");
            p.Add(desc);
            // Only follow the scenario when it changes outside this field (NEXT, /sim/reset, ROS load). The old
            // check compared dd.value to CurrentName every 0.2 s, so picking another entry was undone before the
            // LOAD button could use it: the list looked like it ignored clicks.
            string shownScenario = _sm != null ? _sm.CurrentName : null;
            _refreshers.Add(() =>
            {
                if (_sm == null) return;
                if (_sm.CurrentName != shownScenario)
                {
                    shownScenario = _sm.CurrentName;
                    if (shownScenario != null && names.Contains(shownScenario)) dd.SetValueWithoutNotify(shownScenario);
                }
                desc.text = _sm.Current?.Description ?? "";
            });

            p.Add(L("ENVIRONMENT", "section"));
            var envDd = new DropdownField("Light / weather", EnvPresets.ToList(), Mathf.Max(0, Array.IndexOf(EnvPresets, _env != null ? _env.Preset : "midday")));
            envDd.RegisterValueChangedCallback(e => { if (Ctl != null && Ctl.SetEnvironment(e.newValue)) Flash("environment: " + e.newValue); });
            p.Add(envDd);
            p.Add(L("Changes light, sky and ground wetness. Reset or reload restores the scenario's own setting.", "note"));
            _refreshers.Add(() => { if (_env != null && envDd.value != _env.Preset && Array.IndexOf(EnvPresets, _env.Preset) >= 0) envDd.SetValueWithoutNotify(_env.Preset); });

            p.Add(L("GRAPHICS", "section"));
            var qualities = new List<string> { "low", "medium", "high" };
            var qn = qualities.Select(x => char.ToUpperInvariant(x[0]) + x.Substring(1)).ToList();
            var quality = SimBootstrap.NormalizeQuality(SimConfig.Current.Quality);
            var qDd = new DropdownField("Render quality", qn, qualities.IndexOf(quality));
            qDd.RegisterValueChangedCallback(e =>
            {
                int i = qn.IndexOf(e.newValue);
                if (i >= 0) { SimConfig.Current.Quality = qualities[i]; SimBootstrap.ApplyQuality(qualities[i]); Flash("render quality: " + e.newValue); }
            });
            p.Add(qDd);
            p.Add(L("Controls terrain detail, grass range and shadow distance. Medium is tuned for real-time simulation.", "note"));
            var caps = new List<string> { "60", "90", "120", "144", "uncapped" };
            string curCap = SimConfig.Current.MaxFps <= 0 ? "uncapped" : SimConfig.Current.MaxFps.ToString();
            if (!caps.Contains(curCap)) caps.Insert(0, curCap);
            var capDd = new DropdownField("Frame cap", caps, caps.IndexOf(curCap));
            capDd.RegisterValueChangedCallback(e =>
            {
                SimConfig.Current.MaxFps = int.TryParse(e.newValue, out int f) ? f : 0;
                SimBootstrap.ApplyFrameCap();
                Flash("frame cap: " + e.newValue);
            });
            p.Add(capDd);
            var vsync = new Toggle("V-sync") { value = QualitySettings.vSyncCount > 0 };
            vsync.RegisterValueChangedCallback(e => QualitySettings.vSyncCount = e.newValue ? 1 : 0);
            p.Add(vsync);
            var exact = new Toggle("Exact cam rates") { value = SimConfig.Current.Cameras.ExactRates };
            exact.RegisterValueChangedCallback(e =>
            {
                SimConfig.Current.Cameras.ExactRates = e.newValue;
                SimBootstrap.ApplyFrameBudget();
                Flash(e.newValue ? "exact camera rates: the sim slows down if frames are slow" : "real time first: cameras may publish less often");
            });
            p.Add(exact);
            p.Add(KV("Real time down to", "t.rtmin"));
            p.Add(L("On: camera topics keep their exact rate in sim time, and the sim runs slower than the clock if the frame rate drops below the value above. Off: the sim keeps the clock and cameras skip frames instead.", "note"));
            _refreshers.Add(() => Set("t.rtmin", SimConfig.Current.Cameras.ExactRates ? $"{SimBootstrap.RealTimeMinFps:0} fps" : "any frame rate"));

            p.Add(L("STARTUP SETTINGS", "section"));
            p.Add(L("Save writes the current scenario, seed, steering mode, GNSS mode, quality, frame cap and camera timing to the settings file, used on the next launch. Command-line flags still win.", "note"));
            p.Add(Row(Btn("SAVE AS DEFAULTS", SaveDefaults), Btn("FORGET SAVED", () =>
            {
                try { if (File.Exists(SimConfig.DefaultPath)) File.Delete(SimConfig.DefaultPath); Flash("saved settings removed"); }
                catch (Exception ex) { Flash("could not remove: " + ex.Message); }
            })));
            var path = L(SimConfig.DefaultPath, "note"); path.style.fontSize = 10;
            p.Add(path);
            p.Add(KV("Loaded from", "t.cfgfrom"));
            Set("t.cfgfrom", SimConfig.LoadedFrom == SimConfig.DefaultPath ? "saved file" : SimConfig.LoadedFrom);
        }

        void NextScenario()
        {
            if (_sm == null) return;
            var all = ScenarioManager.Available().OrderBy(x => x).ToList();
            if (all.Count == 0) return;
            int i = (all.IndexOf(_sm.CurrentName) + 1) % all.Count;
            _sm.Load(all[i], _sm.Seed);
            Flash("scenario: " + all[i]);
        }

        void SaveDefaults()
        {
            // Merge into the file (not SimConfig.Current, which also holds this run's command-line flags).
            var cfg = SimConfig.FromFile(SimConfig.DefaultPath);
            cfg.Quality = SimConfig.Current.Quality;
            cfg.Cameras.ExactRates = SimConfig.Current.Cameras.ExactRates;
            cfg.Cameras.D455RateHz = SimConfig.Current.Cameras.D455RateHz;
            cfg.Cameras.WebcamsEnabled = SimConfig.Current.Cameras.WebcamsEnabled;
            cfg.Cameras.WebcamCount = SimConfig.Current.Cameras.WebcamCount;
            cfg.Cameras.WebcamRateHz = SimConfig.Current.Cameras.WebcamRateHz;
            cfg.Cameras.MaxCapturesPerFrame = SimConfig.Current.Cameras.MaxCapturesPerFrame;
            cfg.MaxFps = SimConfig.Current.MaxFps;
            if (_sm != null && _sm.CurrentName != null) { cfg.Scenario = _sm.CurrentName; cfg.Seed = _sm.Seed; }
            if (_drive != null) cfg.Rover.SteeringMode = _drive.Mode == DriveKinematics.Mode.Skid ? "skid" : "4ws";
            if (Ctl != null) { cfg.Gnss.Mode = Ctl.Gnss.Mode; cfg.Gnss.Heading = Ctl.Gnss.Heading; }
            try
            {
                cfg.Save();
                Flash("saved: " + SimConfig.DefaultPath);
            }
            catch (Exception ex) { Flash("save failed: " + ex.Message); }
        }

        // ---- DRIVE
        void BuildDriveTab(VisualElement p)
        {
            if (_drive == null) { p.Add(L("No drive controller in the scene.", "note")); return; }
            p.Add(L("STEERING", "section"));
            var skid = Btn("SKID (TANK)", () => { _drive.SetMode("skid"); Flash("steering: skid"); });
            var ws = Btn("4-WHEEL STEER", () => { _drive.SetMode("4ws"); Flash("steering: 4WS"); });
            skid.AddToClassList("grow"); ws.AddToClassList("grow");
            p.Add(Row(skid, ws));
            var modeNote = L("", "note");
            p.Add(modeNote);
            _refreshers.Add(() =>
            {
                bool isSkid = _drive.Mode == DriveKinematics.Mode.Skid;
                skid.EnableInClassList("selected", isSkid); ws.EnableInClassList("selected", !isSkid);
                modeNote.text = isSkid
                    ? "Wheels stay straight and the rover turns by driving the left and right sides at different speeds, like the team's CIRC 2026 tank drive."
                    : "The four steering motors point the wheels: A/D steer, Q/E crab sideways, A/D alone turns on the spot.";
            });

            p.Add(L("MANUAL DRIVE (KEYBOARD / GAMEPAD)", "section"));
            var man = new Toggle("Enabled") { value = _drive.ManualEnabled };
            man.RegisterValueChangedCallback(e => _drive.ManualEnabled = e.newValue);
            p.Add(man);
            p.Add(SliderRow("Speed (m/s)", 0.1f, 2.0f, () => _drive.ManualSpeed, v => _drive.ManualSpeed = v, v => $"{v:0.00} m/s"));
            p.Add(SliderRow("Turn rate (rad/s)", 0.1f, 2.0f, () => _drive.ManualTurn, v => _drive.ManualTurn = v, v => $"{v:0.00} rad/s"));
            p.Add(L("Holding a key overrides ROS commands, like a person grabbing the controller.", "note"));

            p.Add(L("COMMAND", "section"));
            p.Add(KV("Active source", "t.src"));
            p.Add(KV("vx / vy / wz", "t.cmd"));
            p.Add(KV("Priority", "t.prio"));
            Set("t.prio", "e-stop > manual > wheel_cmd > esc > cmd_vel");

            p.Add(L("WHEELS", "section"));
            var head = new VisualElement(); head.AddToClassList("row");
            head.Add(L("", "cell-name grid-head"));
            head.Add(L("rad/s", "cell grid-head")); head.Add(L("steer deg", "cell grid-head")); head.Add(L("torque Nm", "cell grid-head"));
            p.Add(head);
            for (int i = 0; i < 4; i++)
            {
                var r = new VisualElement(); r.AddToClassList("row");
                r.Add(L(WheelNames[i], "cell-name"));
                var a = L("-", "cell"); var b = L("-", "cell"); var c = L("-", "cell");
                r.Add(a); r.Add(b); r.Add(c);
                _v["t.w" + i] = a; _v["t.s" + i] = b; _v["t.e" + i] = c;
                p.Add(r);
            }
        }

        VisualElement SliderRow(string label, float lo, float hi, Func<float> get, Action<float> set, Func<float, string> fmt)
        {
            var row = new VisualElement(); row.AddToClassList("slider-row");
            var s = new Slider(label, lo, hi) { value = Mathf.Clamp(get(), lo, hi) };
            var val = L(fmt(s.value), "slider-val");
            s.RegisterValueChangedCallback(e => { set(e.newValue); val.text = fmt(e.newValue); });
            row.Add(s); row.Add(val);
            _refreshers.Add(() => { float g = get(); if (Mathf.Abs(g - s.value) > 1e-4f) { s.SetValueWithoutNotify(Mathf.Clamp(g, lo, hi)); val.text = fmt(g); } });
            return row;
        }

        // ---- ARM
        void BuildArmTab(VisualElement p)
        {
            if (_arm == null) { p.Add(L("No arm in the scene.", "note")); return; }
            p.Add(L("JOINT TARGETS", "section"));
            p.Add(L("Sliders set the same position targets as /arm/joint_cmd (joints move at up to 1 rad/s). Commands from ROS move the sliders too.", "note"));
            for (int i = 0; i < 6; i++)
            {
                int j = i;
                var lim = _arm.Limits(j);
                var row = new VisualElement(); row.AddToClassList("slider-row");
                bool grip = j == 5;
                float lo = grip ? 0 : lim.x * Mathf.Rad2Deg, hi = grip ? 100 : lim.y * Mathf.Rad2Deg;
                var s = new Slider(ArmNames[j], lo, hi);
                float Get() => grip ? (float)_arm.Target(j) * 100f : (float)(_arm.Target(j) * Mathf.Rad2Deg);
                s.SetValueWithoutNotify(Mathf.Clamp(Get(), lo, hi));
                var val = L("", "slider-val");
                s.RegisterValueChangedCallback(e => _arm.SetTarget(j, grip ? e.newValue / 100.0 : e.newValue * Mathf.Deg2Rad));
                row.Add(s); row.Add(val);
                p.Add(row);
                _refreshers.Add(() =>
                {
                    float g = Get();
                    if (Mathf.Abs(g - s.value) > 0.05f) s.SetValueWithoutNotify(Mathf.Clamp(g, lo, hi));
                    float now = grip ? (float)_arm.Position(j) * 100f : (float)(_arm.Position(j) * Mathf.Rad2Deg);
                    val.text = grip ? $"{now:0}% / {g:0}%" : $"{now:0.0} / {g:0.0} deg";
                });
            }
            p.Add(L("Readout: measured / target.", "note"));
            p.Add(Row(
                Btn("STOW", () => { for (int i = 0; i < 6; i++) _arm.SetTarget(i, ArmController.StowPose[i]); Flash("arm: stow"); }),
                Btn("ZERO", () => { for (int i = 0; i < 5; i++) _arm.SetTarget(i, 0); Flash("arm: zero"); }),
                Btn("OPEN", () => _arm.SetTarget(5, 0)),
                Btn("CLOSE", () => _arm.SetTarget(5, 1))));
            if (_cam != null)
            {
                var armCam = _cam.SensorCams.FirstOrDefault(c => c != null && c.name.StartsWith("webcam_1"));
                if (armCam != null) p.Add(Btn("LOOK THROUGH ARM CAMERA", () => _cam.ViewSensor(armCam)));
            }
        }

        // ---- SENSORS
        void BuildSensorsTab(VisualElement p)
        {
            p.Add(L("Switch sensors for this session. Off means no ROS messages and no rendering for that sensor.", "note"));
            p.Add(L("POSITION / MOTION", "section"));
            var tp = SimConfig.Current.Topics;
            if (_rig != null && _rig.Imu != null) p.Add(SensorToggle("IMU", tp.Imu + "  " + _rig.Imu.PublishRate.ToString("0") + " Hz", () => _rig.Imu.Enabled, v => _rig.Imu.Enabled = v));
            if (_rig != null && _rig.Gnss != null && Ctl != null)
            {
                var g = Ctl.Gnss;
                var mode = new DropdownField("GNSS", GnssModes.ToList(), Mathf.Max(0, Array.IndexOf(GnssModes, g.Mode)));
                mode.RegisterValueChangedCallback(e => { if (Ctl.SetGnss(e.newValue, null)) Flash("GNSS: " + e.newValue); });
                p.Add(mode);
                var head = new DropdownField("GNSS heading", GnssHeadings.ToList(), Mathf.Max(0, Array.IndexOf(GnssHeadings, g.Heading)));
                head.RegisterValueChangedCallback(e => { if (Ctl.SetGnss(null, e.newValue)) Flash("GNSS heading: " + e.newValue); });
                p.Add(head);
                _refreshers.Add(() =>
                {
                    if (mode.value != Ctl.Gnss.Mode) mode.SetValueWithoutNotify(Ctl.Gnss.Mode);
                    if (head.value != Ctl.Gnss.Heading) head.SetValueWithoutNotify(Ctl.Gnss.Heading);
                });
                p.Add(L($"{tp.GpsFix}, {tp.GpsVel}, {tp.GpsLegacy}. dual_antenna also publishes {tp.GpsHeading}.", "note"));
            }
            if (_state != null)
            {
                p.Add(SensorToggle("Wheel odometry", tp.WheelOdom + " + odom TF", () => _state.OdomEnabled, v => _state.OdomEnabled = v));
                p.Add(SensorToggle("Joint states", tp.JointStates, () => _state.JointStatesEnabled, v => _state.JointStatesEnabled = v));
            }

            p.Add(L("CAMERAS", "section"));
            if (SimConfig.Current.PhysicsOnly) p.Add(L("Cameras are off (physics-only mode).", "note"));
            if (_rig != null && _rig.D455 != null)
            {
                var d = _rig.D455;
                p.Add(SensorToggle("RealSense D455", $"{tp.D455Namespace}/*  {d.PublishRate:0} Hz", () => d.Enabled, v => d.Enabled = v));
                p.Add(SensorToggle("  point cloud", "depth/color/points", () => d.PublishPointCloud, v => d.PublishPointCloud = v));
            }
            if (_rig != null)
                foreach (var w in _rig.Webcams)
                {
                    var ww = w;
                    p.Add(SensorToggle(WebcamTitle(ww), $"{ww.TopicName}/compressed  {ww.PublishRate:0} Hz", () => ww.Enabled, v => ww.Enabled = v));
                }
        }

        static string WebcamTitle(CompressedWebcamSensor w)
        {
            string n = w.name;
            if (n.StartsWith("webcam_0")) return "Webcam 0 (front)";
            if (n.StartsWith("webcam_1")) return "Webcam 1 (arm)";
            if (n.StartsWith("webcam_2")) return "Webcam 2 (rear)";
            return n;
        }

        VisualElement SensorToggle(string label, string detail, Func<bool> get, Action<bool> set)
        {
            var t = new Toggle(label) { value = get() };
            t.RegisterValueChangedCallback(e => set(e.newValue));
            t.tooltip = detail;
            var box = new VisualElement();
            box.Add(t);
            var d = L(detail, "note"); d.style.marginLeft = 108; d.style.marginTop = -2;
            box.Add(d);
            _refreshers.Add(() => { if (t.value != get()) t.SetValueWithoutNotify(get()); });
            return box;
        }

        // ---- VIEW
        void BuildViewTab(VisualElement p)
        {
            if (_cam != null)
            {
                p.Add(L("VIEWER CAMERA", "section"));
                var modes = new[] { ViewerCamera.Mode.Chase, ViewerCamera.Mode.Orbit, ViewerCamera.Mode.Free, ViewerCamera.Mode.Top };
                var row = new VisualElement(); row.AddToClassList("row-wrap");
                var btns = new List<Button>();
                foreach (var m in modes)
                {
                    var mm = m;
                    var b = Btn(m.ToString().ToUpperInvariant(), () => _cam.SetMode(mm));
                    btns.Add(b); row.Add(b);
                }
                p.Add(row);
                p.Add(L("ROVER CAMERAS", "section"));
                var row2 = new VisualElement(); row2.AddToClassList("row-wrap");
                var sensorBtns = new List<(Button, Camera)>();
                foreach (var c in _cam.SensorCams)
                {
                    var cc = c;
                    var b = Btn(PrettyCam(c.name), () => _cam.ViewSensor(cc));
                    sensorBtns.Add((b, c)); row2.Add(b);
                }
                p.Add(row2);
                _refreshers.Add(() =>
                {
                    for (int i = 0; i < modes.Length; i++) btns[i].EnableInClassList("selected", _cam.CurrentMode == modes[i]);
                    foreach (var (b, c) in sensorBtns) b.EnableInClassList("selected", _cam.CurrentMode == ViewerCamera.Mode.Sensor && _cam.ModeName.EndsWith(c.name));
                });
            }
            if (_overlay != null)
            {
                p.Add(L("OVERLAYS", "section"));
                foreach (var l in SensorOverlay.All)
                {
                    var ll = l;
                    var row = new VisualElement(); row.AddToClassList("row");
                    var sw = new VisualElement(); sw.AddToClassList("swatch");
                    var c = l == SensorOverlay.Layer.Frames ? new Color(0.85f, 0.85f, 0.85f) : SensorOverlay.Colour(l);
                    sw.style.backgroundColor = new Color(c.r, c.g, c.b, 1f);
                    var tg = new Toggle(SensorOverlay.Label(l)) { value = _overlay.IsOn(l) };
                    tg.RegisterValueChangedCallback(e => _overlay.Set(ll, e.newValue));
                    row.Add(sw); row.Add(tg);
                    p.Add(row);
                }
                p.Add(Btn("CLEAR TRAILS", () => { _overlay.ClearTrails(); Flash("trails cleared"); }));
                var tp = SimConfig.Current.Topics;
                p.Add(L($"GNSS from {tp.GpsFix}, localization from {tp.LocalizationOdom}, plan from {tp.NavPlan}, goal from {tp.NavGoal} (ROS tab to change). Paths are recorded while hidden. The rover cameras never see overlays.", "note"));
            }

            p.Add(L("PANELS", "section"));
            var tel = new Toggle("Telemetry") { value = _telemetryOpen };
            tel.RegisterValueChangedCallback(e => { _telemetryOpen = e.newValue; ApplyRightPanels(); });
            p.Add(tel);
            var cams = new Toggle("Thumbnails") { value = _camsOpen };
            cams.RegisterValueChangedCallback(e => { _camsOpen = e.newValue; ApplyRightPanels(); });
            p.Add(cams);
            p.Add(L("Thumbnails render the rover cameras even without a ROS connection, which costs frame rate. Hide them on slow machines.", "note"));

            p.Add(L("KEYS", "section"));
            foreach (var (k, w) in Keys) p.Add(HelpRow(k, w));
        }

        // ---- TEST (fault injection, teleport, load)
        void BuildTestTab(VisualElement p)
        {
            if (Ctl == null) { p.Add(L("Sim control is not running.", "note")); return; }
            p.Add(L("Inject failures to test how your code copes. Everything here is also on /sim/command (ROS tab). Reset or loading a scenario clears all faults.", "note"));

            p.Add(L("SENSOR FAULTS", "section"));
            p.Add(KV("GNSS outage", "t.gout"));
            p.Add(Row(Btn("GNSS OUT 10 s", () => { Ctl.GnssOutage(10); Flash("GNSS outage 10 s"); }),
                      Btn("30 s", () => { Ctl.GnssOutage(30); Flash("GNSS outage 30 s"); }),
                      Btn("END", () => Ctl.GnssOutage(0))));
            p.Add(L("No /gps/fix, /gps/vel or roverGPSData messages during the outage, like losing the receiver.", "note"));

            p.Add(L("COMMAND LINK", "section"));
            p.Add(KV("Command dropout", "t.cdrop"));
            p.Add(Row(Btn("DROP 2 s", () => { Ctl.CommandDropout(2); Flash("commands dropped 2 s"); }),
                      Btn("5 s", () => { Ctl.CommandDropout(5); Flash("commands dropped 5 s"); }),
                      Btn("END", () => Ctl.CommandDropout(0))));
            p.Add(L("Drive and arm commands from ROS and CAN are ignored while it lasts (radio loss). The drive timeout then stops the rover.", "note"));

            p.Add(L("DRIVE MOTORS", "section"));
            var faults = new[] { "none", "stuck", "free", "weak" };
            for (int i = 0; i < 4; i++)
            {
                int w = i;
                var dd = new DropdownField(WheelNames[i] + " motor", faults.ToList(), 0);
                dd.RegisterValueChangedCallback(e => { if (Ctl.SetMotorFault(SimControl.WheelNames[w], e.newValue)) Flash($"{WheelNames[w]} motor: {e.newValue}"); });
                _refreshers.Add(() =>
                {
                    string cur = Ctl != null && _rover != null ? _rover.WheelFault[w].ToString().ToLowerInvariant() : "none";
                    if (dd.value != cur) dd.SetValueWithoutNotify(cur);
                });
                p.Add(dd);
            }
            p.Add(L("stuck: the wheel is locked.  free: no torque, it rolls freely.  weak: 30% torque.", "note"));

            p.Add(L("TERRAIN AND LOAD", "section"));
            p.Add(SliderRow("Tyre grip", 0.05f, 2f, () => _rover != null ? _rover.TireGrip : 1f, v => Ctl.SetGrip(v), v => $"{v:0.00} x"));
            p.Add(SliderRow("Payload", 0f, 50f, () => Ctl.PayloadKg, v => Ctl.SetPayload(v), v => $"{v:0.0} kg"));
            p.Add(L("Grip scales the friction of all four tyres (0.3 = wet clay, 1 = dry gravel). Payload adds mass on the deck.", "note"));

            p.Add(L("TELEPORT", "section"));
            var e = new FloatField("East (m)"); var n = new FloatField("North (m)"); var b = new FloatField("Bearing (deg)");
            void FillHere()
            {
                if (_rover == null) return;
                var t = _rover.BaseLink != null ? _rover.BaseLink : _rover.transform;
                e.value = Mathf.Round(t.position.x * 10) / 10f; n.value = Mathf.Round(t.position.z * 10) / 10f;
                b.value = Mathf.Round((float)Frames.TrueBearingDeg(t.TransformDirection(Frames.FluToUnity(Vector3.right))));
            }
            FillHere();
            p.Add(e); p.Add(n); p.Add(b);
            p.Add(Row(Btn("GO", () => { if (Ctl.Teleport(e.value, n.value, null, null, b.value)) Flash($"teleported to {e.value:0.0}, {n.value:0.0}"); }),
                      Btn("TO SPAWN", () => { Ctl.TeleportToSpawn(); Flash("back to spawn"); }),
                      Btn("HERE", FillHere)));
            p.Add(L("East / north in metres from the scenario datum (the telemetry E, N). The rover is dropped onto the ground there and odometry restarts.", "note"));

            p.Add(L("", "section"));
            p.Add(Btn("CLEAR ALL FAULTS", () => { Ctl.ClearFaults(); Flash("faults cleared"); }));

            _refreshers.Add(() =>
            {
                double g = Ctl.GnssOutageLeft, c = Ctl.CommandDropoutLeft;
                Set("t.gout", g > 0 ? $"{g:0.0} s left" : "none", g > 0 ? "bad" : null);
                Set("t.cdrop", c > 0 ? $"{c:0.0} s left" : "none", c > 0 ? "bad" : null);
            });
        }

        // ---- ROS (connection, topic names, command interface)
        void BuildRosTab(VisualElement p)
        {
            var cfg = SimConfig.Current;
            p.Add(L("CONNECTION", "section"));
            var ip = new TextField("Bridge IP") { value = cfg.Ros.Ip };
            var port = new IntegerField("Port") { value = cfg.Ros.Port };
            p.Add(ip); p.Add(port);
            p.Add(KV("Status", "t.ros"));
            p.Add(Row(Btn("CONNECT", () =>
            {
                cfg.Ros.Ip = ip.value.Trim(); cfg.Ros.Port = port.value;
                ROSConnection.GetOrCreateInstance().Connect(cfg.Ros.Ip, cfg.Ros.Port);
                Flash($"connecting to {cfg.Ros.Ip}:{cfg.Ros.Port}");
            }), Btn("DISCONNECT", () => { ROSConnection.GetOrCreateInstance().Disconnect(); Flash("disconnected"); })));
            p.Add(L("The ROS side is ros/sim up (Docker), which runs the TCP endpoint on port 10000.", "note"));
            _refreshers.Add(() => Set("t.ros", ROSConnection.IsConnected ? "connected" : "not connected", ROSConnection.IsConnected ? "good" : "warn"));

            p.Add(L("TOPIC NAMES", "section"));
            p.Add(L("Rename any topic to match your stack. Names apply on the next start: press SAVE, then restart the sim (or Play again in the Editor). The Editor menu Rover > Sim Settings edits the same file.", "note"));
            _topicDraft ??= JsonConvert.DeserializeObject<SimConfig.TopicSection>(JsonConvert.SerializeObject(SimConfig.FromFile(SimConfig.DefaultPath).Topics, SimConfig.JsonSettings), SimConfig.JsonSettings);
            var edited = _topicDraft;
            foreach (var f in typeof(SimConfig.TopicSection).GetFields())
            {
                if (f.FieldType != typeof(string)) continue;
                var fld = f;
                var tf = new TextField(Nicify(f.Name)) { value = (string)f.GetValue(edited) };
                tf.RegisterValueChangedCallback(ev => fld.SetValue(edited, ev.newValue.Trim()));
                p.Add(tf);
            }
            p.Add(Row(Btn("SAVE", () =>
            {
                try
                {
                    var onDisk = SimConfig.FromFile(SimConfig.DefaultPath);
                    onDisk.Topics = _topicDraft;
                    onDisk.Ros.Ip = ip.value.Trim(); onDisk.Ros.Port = port.value;
                    onDisk.Save();
                    Flash("saved, restart to apply the topic names");
                }
                catch (Exception ex) { Flash("could not save: " + ex.Message); }
            }), Btn("DEFAULTS", () => { _topicDraft = new SimConfig.TopicSection(); ShowTab("ROS"); Flash("defaults shown, SAVE to keep"); })));

            p.Add(L("SIM COMMANDS", "section"));
            var tp = cfg.Topics;
            p.Add(L($"Publish JSON (std_msgs/String) on {tp.Command}; the reply comes on {tp.CommandResult}, and {tp.Status} has the full state at 2 Hz. Example:", "note"));
            var ex1 = L($"ros2 topic pub --once {tp.Command} std_msgs/String \"data: '{{\\\"cmd\\\": \\\"fault\\\", \\\"type\\\": \\\"motor\\\", \\\"wheel\\\": \\\"fl\\\", \\\"mode\\\": \\\"stuck\\\"}}'\"", "note");
            ex1.selection.isSelectable = true;
            p.Add(ex1);
            p.Add(L("Commands: help, status, pause, resume, timescale, reset, load, environment, steering, estop, gnss, sensor, teleport, arm, arm_stow, fault (gnss_outage, command_dropout, motor, grip, payload, clear). See docs/INTERFACES.md.", "note"));
        }

        SimConfig.TopicSection _topicDraft;

        static string Nicify(string s)
        {
            var sb = new System.Text.StringBuilder();
            for (int i = 0; i < s.Length; i++)
            {
                if (i > 0 && char.IsUpper(s[i]) && !char.IsUpper(s[i - 1])) sb.Append(' ');
                sb.Append(s[i]);
            }
            return sb.ToString().Replace("Gps", "GPS").Replace("Imu", "IMU").Replace("Tf", "TF").Replace("Esc", "ESC");
        }

        static string PrettyCam(string n)
        {
            if (n.StartsWith("webcam_0")) return "FRONT WEBCAM";
            if (n.StartsWith("webcam_1")) return "ARM WEBCAM";
            if (n.StartsWith("webcam_2")) return "REAR WEBCAM";
            if (n.ToLowerInvariant().Contains("color") || n.ToLowerInvariant().Contains("d455")) return "D455 COLOUR";
            return n.ToUpperInvariant();
        }

        static VisualElement HelpRow(string k, string w)
        {
            var r = new VisualElement(); r.AddToClassList("help-row");
            r.Add(L(k, "help-key")); r.Add(L(w, "help-what"));
            return r;
        }

        VisualElement BuildHelp()
        {
            var h = new VisualElement(); h.AddToClassList("panel"); h.AddToClassList("help");
            var head = new VisualElement(); head.AddToClassList("panel-head");
            head.Add(L("KEYS", "panel-title"));
            head.Add(Btn("CLOSE", () => h.style.display = DisplayStyle.None, "btn mini-btn"));
            h.Add(head);
            foreach (var (k, w) in Keys) h.Add(HelpRow(k, w));
            h.Add(L("ROS inputs: /cmd_vel, /drive/wheel_cmd, /drive/steering_mode, /arm/joint_cmd, /sim/esc/rpm_cmd, /sim/estop, /sim/reset, /sim/referee/mark. Full list in docs/INTERFACES.md.", "note"));
            return h;
        }

        // ------------------------------------------------------------------ right: telemetry + cameras

        VisualElement _telPanel, _camPanel;

        VisualElement BuildRight()
        {
            var col = new VisualElement(); col.AddToClassList("right-col");
            col.style.top = 70;

            _telPanel = new VisualElement(); _telPanel.AddToClassList("panel");
            var th = new VisualElement(); th.AddToClassList("panel-head");
            th.Add(L("TELEMETRY", "panel-title"));
            _telBtn = Btn("HIDE", () => { _telemetryOpen = !_telemetryOpen; ApplyRightPanels(); }, "btn mini-btn");
            th.Add(_telBtn);
            _telPanel.Add(th);
            _telemetryBody = new VisualElement();
            _telemetryBody.Add(KV("Lat / Lon", "lat"));
            _telemetryBody.Add(KV("Altitude", "alt"));
            _telemetryBody.Add(KV("East / North (m)", "en"));
            _telemetryBody.Add(KV("Bearing", "brg"));
            _telemetryBody.Add(KV("Speed", "spd"));
            _telemetryBody.Add(KV("Pitch (nose up) / roll", "att"));
            _telemetryBody.Add(KV("Drive", "drv"));
            _telemetryBody.Add(KV("GNSS", "gnss"));
            _telemetryBody.Add(KV("Wheel odometry x, y, yaw", "odo"));
            _telemetryBody.Add(KV("Referee", "ref"));
            _telemetryBody.Add(KV("Distance / turn", "refodo"));
            var last = L("", "note"); _v["last"] = last;
            _telemetryBody.Add(last);
            _telPanel.Add(_telemetryBody);
            col.Add(_telPanel);

            _camPanel = new VisualElement(); _camPanel.AddToClassList("panel"); _camPanel.style.marginTop = 6;
            var ch = new VisualElement(); ch.AddToClassList("panel-head");
            ch.Add(L("ROVER CAMERAS", "panel-title"));
            _camBtn = Btn("HIDE", () => { _camsOpen = !_camsOpen; ApplyRightPanels(); }, "btn mini-btn");
            ch.Add(_camBtn);
            _camPanel.Add(ch);
            _camBody = new VisualElement(); _camBody.AddToClassList("cam-grid");
            BuildThumbs();
            _camPanel.Add(_camBody);
            col.Add(_camPanel);
            ApplyRightPanels();
            return col;
        }

        void BuildThumbs()
        {
            _thumbs.Clear();
            _camBody.Clear();
            if (_rig == null || SimConfig.Current.PhysicsOnly) { _camBody.Add(L("No cameras (physics-only mode).", "note")); return; }
            foreach (var w in _rig.Webcams)
            {
                var ww = w;
                AddThumb(PrettyCam(w.name), () => ww.PreviewTexture, v => ww.PreviewRequested = v, () => ww.Enabled, ww.SensorCamera);
            }
            if (_rig.D455 != null)
            {
                var d = _rig.D455;
                AddThumb("D455 COLOUR", () => d.ColorTexture, v => d.PreviewRequested = v, () => d.Enabled, d.ColorCamera);
            }
        }

        void AddThumb(string name, Func<Texture> tex, Action<bool> want, Func<bool> on, Camera cam)
        {
            var box = new VisualElement(); box.AddToClassList("cam");
            var img = new Image { scaleMode = ScaleMode.ScaleToFit };
            img.AddToClassList("cam-img");
            img.tooltip = "click: look through this camera";
            img.RegisterCallback<ClickEvent>(_ => { if (_cam != null && cam != null) _cam.ViewSensor(cam); });
            var lab = L(name, "cam-label");
            box.Add(img); box.Add(lab);
            _camBody.Add(box);
            _thumbs.Add((img, tex, want, on, lab, name));
        }

        Button _telBtn, _camBtn;

        /// <summary>HIDE folds a panel down to its title bar (SHOW brings it back); the title bar never disappears.</summary>
        void ApplyRightPanels()
        {
            if (_telemetryBody != null) _telemetryBody.style.display = _telemetryOpen ? DisplayStyle.Flex : DisplayStyle.None;
            if (_camBody != null) _camBody.style.display = _camsOpen ? DisplayStyle.Flex : DisplayStyle.None;
            if (_telBtn != null) _telBtn.text = _telemetryOpen ? "HIDE" : "SHOW";
            if (_camBtn != null) _camBtn.text = _camsOpen ? "HIDE" : "SHOW";
            bool want = _camsOpen && _visible;
            foreach (var t in _thumbs) t.want(want);
        }

        // ------------------------------------------------------------------ per frame

        void Update()
        {
            MeasureFrameRate();
            UpdateInputCapture();
            HandleKeys();
            if (_root == null) return;
            if (_toast != null && _toast.style.display == DisplayStyle.Flex && Time.unscaledTime > _toastUntil) _toast.style.display = DisplayStyle.None;
            if (_camsOpen && _visible) foreach (var t in _thumbs) t.img.MarkDirtyRepaint();
            if (Time.unscaledTime >= _nextRefresh && _visible)
            {
                _nextRefresh = Time.unscaledTime + 0.2f;
                Refresh();
            }
        }

        void MeasureFrameRate()
        {
            double now = Time.realtimeSinceStartupAsDouble;
            if (_fpsT0 < 0) { _fpsT0 = now; _simT0 = SimTime.Seconds; _frames = 0; return; }
            _frames++;
            double el = now - _fpsT0;
            if (el < 0.5) return;
            _fps = (float)(_frames / el);
            _ms = (float)(el * 1000.0 / _frames);
            _rtf = (float)((SimTime.Seconds - _simT0) / el);
            _fpsT0 = now; _simT0 = SimTime.Seconds; _frames = 0;
        }

        void UpdateInputCapture()
        {
            PointerOverUi = false; KeyboardCaptured = false;
            if (_root == null || !_visible || _doc == null || _doc.rootVisualElement?.panel == null) return;
            var panel = _doc.rootVisualElement.panel;
            var f = panel.focusController?.focusedElement as VisualElement;
            // Only text fields keep the keyboard. Anything else that grabbed focus on a click (slider, toggle,
            // button, a closed dropdown) lets go at once so the drive keys keep driving.
            if (f != null && !IsText(f) && !InDropdownMenu(f)) { f.Blur(); f = null; }
            KeyboardCaptured = f != null && IsText(f);
            var mouse = Mouse.current;
            if (mouse == null) return;
            var sp = mouse.position.ReadValue();
            sp.y = Screen.height - sp.y;
            var picked = panel.Pick(RuntimePanelUtils.ScreenToPanel(panel, sp));
            PointerOverUi = picked != null && picked != _root && picked != _doc.rootVisualElement;
            // Clicking into the 3D view ends typing in a text field.
            if (KeyboardCaptured && !PointerOverUi && (mouse.leftButton.wasPressedThisFrame || mouse.rightButton.wasPressedThisFrame))
            {
                f.Blur();
                KeyboardCaptured = false;
            }
        }

        void HandleKeys()
        {
            var kb = Keyboard.current;
            if (kb == null || KeyboardCaptured) return;
            if (kb.hKey.wasPressedThisFrame) Visible = !Visible;
            if (kb.f1Key.wasPressedThisFrame) ToggleHelp();
            if (kb.escapeKey.wasPressedThisFrame && _help != null) _help.style.display = DisplayStyle.None;
            if (kb.rKey.wasPressedThisFrame) ResetScenario();
            if (kb.nKey.wasPressedThisFrame) NextScenario();
            if (kb.tKey.wasPressedThisFrame && _drive != null)
            {
                _drive.SetMode(_drive.Mode == DriveKinematics.Mode.Skid ? "4ws" : "skid");
                Flash("steering: " + (_drive.Mode == DriveKinematics.Mode.Skid ? "skid (tank)" : "4-wheel steer"));
            }
            if (kb.pKey.wasPressedThisFrame) TogglePause();
            if (kb.rightBracketKey.wasPressedThisFrame) SetTimeScale(Time.timeScale * 2f);
            if (kb.leftBracketKey.wasPressedThisFrame) SetTimeScale(Time.timeScale / 2f);
        }

        void Refresh()
        {
            if (_root == null) return;
            var cfg = SimConfig.Current;
            bool conn = ROSConnection.IsConnected;
            _rosDot.EnableInClassList("on", conn);
            _rosVal.text = (conn ? "" : "waiting  ") + $"{cfg.Ros.Ip}:{cfg.Ros.Port}";
            _timeVal.text = $"{SimTime.Seconds:0.0} s";
            _rtfVal.text = Time.timeScale == 0 ? "paused" : $"{_rtf:0.00}x";
            _rtfVal.EnableInClassList("warn", Time.timeScale > 0 && _rtf < 0.9f * Time.timeScale);
            _fpsVal.text = $"{_fps:0}  ({_ms:0} ms)";
            _fpsVal.EnableInClassList("warn", _fps < 30);
            _scnVal.text = _sm?.CurrentName ?? "-";
            _speedVal.text = Time.timeScale == 0 ? "x0" : $"x{Time.timeScale:0.###}";
            _pauseBtn.text = Time.timeScale == 0 ? "RUN" : "PAUSE";
            if (_drive != null) _estopBtn.EnableInClassList("active", _drive.Estopped);
            if (_drive != null) _estopBtn.text = _drive.Estopped ? "E-STOPPED" : "E-STOP";

            if (_telemetryOpen) RefreshTelemetry();
            RefreshTab();
            foreach (var r in _refreshers) r();
            if (_camsOpen) foreach (var t in _thumbs)
            {
                bool on = t.on();
                var tex = on ? t.tex() : null;
                if (t.img.image != tex) t.img.image = tex;
                t.label.text = on ? t.name : t.name + " (off)";
            }
        }

        void RefreshTelemetry()
        {
            if (_rover != null)
            {
                var b = _rover.BaseLink != null ? _rover.BaseLink : _rover.transform;
                GeoReference.UnityToGeodetic(b.position, out double lat, out double lon, out double alt);
                var fwd = b.TransformDirection(Frames.FluToUnity(Vector3.right));
                var left = b.TransformDirection(Frames.FluToUnity(Vector3.up));
                double brg = Frames.TrueBearingDeg(fwd);
                var v = _rover.Root != null ? _rover.Root.linearVelocity : Vector3.zero;
                Set("lat", $"{lat:0.000000}, {lon:0.000000}");
                Set("alt", $"{alt:0.0} m");
                Set("en", $"{b.position.x:0.00}, {b.position.z:0.00}");
                Set("brg", $"{brg:0.0} deg");
                Set("spd", $"{new Vector2(v.x, v.z).magnitude:0.00} m/s");
                Set("att", $"{Mathf.Asin(Mathf.Clamp(fwd.y, -1, 1)) * Mathf.Rad2Deg:0.0} / {Mathf.Asin(Mathf.Clamp(left.y, -1, 1)) * Mathf.Rad2Deg:0.0} deg");
            }
            if (_drive != null)
            {
                string mode = (_drive.Mode == DriveKinematics.Mode.Skid ? "skid" : "4WS") + (_drive.ExternalController ? " (ROS controller)" : "");
                if (_drive.Estopped) Set("drv", "E-STOP  " + mode, "bad");
                else Set("drv", $"{_drive.ActiveSource}  {mode}", _drive.ActiveSource == RoverDriveController.Source.None ? null : "good");
            }
            if (_rig != null && _rig.Gnss != null)
                Set("gnss", _rig.Gnss.enabled ? $"{_rig.Gnss.Mode} / {_rig.Gnss.HeadingSource}" : "off", _rig.Gnss.enabled ? null : "warn");
            if (_state != null)
            {
                var o = _state.OdomPose;
                Set("odo", _state.OdomEnabled ? $"{o.x:0.00}, {o.y:0.00}, {o.z * Mathf.Rad2Deg:0} deg" : "off");
            }
            if (_ref != null)
            {
                Set("ref", _ref.ActiveCmd ?? "idle", _ref.ActiveCmd != null ? "warn" : null);
                Set("refodo", $"{_ref.Odometer:0.00} m / {_ref.YawChangeDeg:0.0} deg");
                if (_ref.LastResultJson != null && _v.TryGetValue("last", out var last))
                {
                    string verdict = _ref.LastPass == true ? "PASS  " : _ref.LastPass == false ? "FAIL  " : "";
                    string txt = _ref.LastResultJson.Length > 200 ? _ref.LastResultJson.Substring(0, 200) + "..." : _ref.LastResultJson;
                    last.text = "last result: " + verdict + txt;
                    last.EnableInClassList("good", _ref.LastPass == true);
                    last.EnableInClassList("bad", _ref.LastPass == false);
                }
            }
        }

        void RefreshTab()
        {
            if (_tab == "DRIVE" && _drive != null && _rover != null && _v.ContainsKey("t.src"))
            {
                Set("t.src", _drive.Estopped ? "E-STOP" : _drive.ActiveSource.ToString(), _drive.Estopped ? "bad" : null);
                var tw = _drive.CommandTwist;
                Set("t.cmd", $"{tw.x:0.00} / {tw.y:0.00} / {tw.z:0.00}");
                for (int i = 0; i < 4; i++)
                {
                    Set("t.w" + i, $"{_rover.WheelVelocity(i):0.00}");
                    Set("t.s" + i, $"{_rover.SteerAngle(i) * Mathf.Rad2Deg:0.0}");
                    Set("t.e" + i, $"{_rover.WheelEffort(i):0.0}");
                }
            }
        }
    }
}
