using System.Collections.Generic;
using Rover.Vehicle;
using UnityEngine;
using UnityEngine.InputSystem;

namespace Rover.UI
{
    /// <summary>
    /// The human's camera (never published). Modes:
    ///   Chase  behind the rover; drag (left or right mouse) to look around it, the view swings back behind the
    ///          rover a few seconds after you let go while it drives. Wheel = distance.
    ///   Orbit  drag to orbit around the rover, the view stays where you leave it. Wheel = distance.
    ///   Free   right-drag to look, I/J/K/L/U/O to fly (Shift = fast), middle-drag to pan, wheel = forward/back.
    ///   Top    north-up map view over the rover, wheel = height (3 to 600 m), drag to pan away, Home re-centres.
    ///   Sensor through one of the rover's cameras (V cycles), with that camera's field of view.
    /// Home resets the current view. Dragging that starts over a UI panel is ignored.
    /// </summary>
    [RequireComponent(typeof(Camera))]
    public class ViewerCamera : MonoBehaviour
    {
        public enum Mode { Chase, Orbit, Free, Top, Sensor }
        public Mode CurrentMode = Mode.Chase;
        public float Distance = 4.5f;
        public float OrbitYaw = 200f, OrbitPitch = 18f;
        public float FreeSpeed = 6f;
        public float TopHeight = 25f;
        /// <summary>Degrees per pixel of mouse drag.</summary>
        public float DragSensitivity = 0.25f;

        const float MinDist = 1.2f, MaxDist = 80f, MinTop = 3f, MaxTop = 600f;

        Camera _cam; RoverModel _rover; Transform _target;
        readonly List<Camera> _sensorCams = new List<Camera>();
        int _sensorIdx;
        float _defaultFov;
        Vector3 _smoothPos;
        // Smoothed state (what is rendered) chases the targets set by input.
        float _yaw, _pitch, _dist, _top;
        float _chaseYawOffset, _lastDragTime = -10f;
        Vector2 _topPan, _topPanSmooth;
        bool _dragging;
        Mode _lastMode;
        int _groundMask = ~0;

        public string ModeName => CurrentMode == Mode.Sensor && _sensorIdx < _sensorCams.Count ? "sensor " + _sensorCams[_sensorIdx].name : CurrentMode.ToString();

        void Start()
        {
            _cam = GetComponent<Camera>();
            if (_cam != null)
            {
                var dists = new float[32];
                dists[10] = 75f; // Cull small Layer 10 scatter chunks past 75 m
                _cam.layerCullDistances = dists;
            }
            _defaultFov = _cam.fieldOfView;
            _cam.nearClipPlane = 0.05f; _cam.farClipPlane = 3000f;
            _rover = FindAnyObjectByType<RoverModel>();
            _target = _rover != null ? (_rover.BaseLink != null ? _rover.BaseLink : _rover.transform) : null;
            if (_target != null) _smoothPos = _target.position;
            if (_rover != null) _groundMask = ~((1 << 10) | (1 << _rover.gameObject.layer) | (1 << RoverModel.ArmLayer));
            _yaw = OrbitYaw; _pitch = OrbitPitch; _dist = Distance; _top = TopHeight;
            _lastMode = CurrentMode;
        }

        public IReadOnlyList<Camera> SensorCams { get { if (_sensorCams.Count == 0) CollectSensorCams(); return _sensorCams; } }

        public void SetMode(Mode m)
        {
            if (m == CurrentMode) return;
            CurrentMode = m;
            OnModeChanged();
        }

        /// <summary>Look through sensor camera i (index into SensorCams).</summary>
        public void ViewSensor(int i)
        {
            if (_sensorCams.Count == 0) CollectSensorCams();
            if (i < 0 || i >= _sensorCams.Count) return;
            _sensorIdx = i; CurrentMode = Mode.Sensor; _lastMode = Mode.Sensor;
        }

        public void ViewSensor(Camera c)
        {
            if (_sensorCams.Count == 0) CollectSensorCams();
            ViewSensor(_sensorCams.IndexOf(c));
        }

        /// <summary>Back to the default framing for the current mode.</summary>
        public void ResetView()
        {
            _chaseYawOffset = 0; OrbitPitch = 18f; Distance = 4.5f; _topPan = Vector2.zero; TopHeight = 25f;
            if (_target != null) OrbitYaw = HeadingDeg();
        }

        void OnModeChanged()
        {
            if (_cam != null) _cam.fieldOfView = _defaultFov;
            // Start the new mode from where the camera is now, so switching never jumps the view around.
            if (_target != null && (CurrentMode == Mode.Orbit || CurrentMode == Mode.Chase))
            {
                var off = transform.position - _smoothPos;
                if (off.sqrMagnitude > 0.01f)
                {
                    float y = Mathf.Atan2(-off.x, -off.z) * Mathf.Rad2Deg;
                    float p = Mathf.Asin(Mathf.Clamp(off.y / off.magnitude, -1, 1)) * Mathf.Rad2Deg;
                    OrbitPitch = Mathf.Clamp(p, -5f, 85f);
                    if (CurrentMode == Mode.Orbit) OrbitYaw = y;
                    else _chaseYawOffset = Mathf.DeltaAngle(HeadingDeg(), y);
                    _yaw = y; _pitch = OrbitPitch;
                }
            }
            if (CurrentMode == Mode.Top) _topPan = _topPanSmooth = Vector2.zero;
            if (CurrentMode == Mode.Free) { var e = transform.rotation.eulerAngles; OrbitYaw = e.y; OrbitPitch = e.x > 180 ? e.x - 360 : e.x; }
            _lastMode = CurrentMode;
        }

        float HeadingDeg()
        {
            var f = _target.forward; f.y = 0;
            return f.sqrMagnitude < 1e-6f ? 0 : Mathf.Atan2(f.x, f.z) * Mathf.Rad2Deg;
        }

        void CollectSensorCams()
        {
            _sensorCams.Clear();
            if (_rover == null) return;
            foreach (var c in _rover.GetComponentsInChildren<Camera>(true))
                if (c != _cam && !c.name.ToLowerInvariant().Contains("depth")) _sensorCams.Add(c);
        }

        void Update()
        {
            if (CurrentMode != _lastMode) OnModeChanged();
            var kb = Keyboard.current; var mouse = Mouse.current;
            if (kb != null && SimHud.KeyboardCaptured) kb = null;
            if (kb != null && kb.cKey.wasPressedThisFrame)
                SetMode(CurrentMode == Mode.Chase ? Mode.Orbit : CurrentMode == Mode.Orbit ? Mode.Free : CurrentMode == Mode.Free ? Mode.Top : Mode.Chase);
            if (kb != null && kb.vKey.wasPressedThisFrame)
            {
                CollectSensorCams();
                if (_sensorCams.Count > 0)
                {
                    _sensorIdx = CurrentMode == Mode.Sensor ? (_sensorIdx + 1) % (_sensorCams.Count + 1) : 0;
                    if (_sensorIdx == _sensorCams.Count) SetMode(Mode.Chase);
                    else { CurrentMode = Mode.Sensor; _lastMode = Mode.Sensor; }
                }
            }
            if (kb != null && kb.homeKey.wasPressedThisFrame) ResetView();
            if (mouse == null) return;

            // A drag belongs to the scene only if it started outside the panels; it keeps going over them.
            bool anyDown = mouse.leftButton.wasPressedThisFrame || mouse.rightButton.wasPressedThisFrame || mouse.middleButton.wasPressedThisFrame;
            if (anyDown) _dragging = !SimHud.PointerOverUi;
            bool held = mouse.leftButton.isPressed || mouse.rightButton.isPressed || mouse.middleButton.isPressed;
            if (!held) _dragging = false;

            if (!SimHud.PointerOverUi)
            {
                float scroll = mouse.scroll.ReadValue().y;
                if (Mathf.Abs(scroll) > 0.01f)
                {
                    float f = scroll > 0 ? 0.88f : 1f / 0.88f;
                    if (CurrentMode == Mode.Top) TopHeight = Mathf.Clamp(TopHeight * f, MinTop, MaxTop);
                    else if (CurrentMode == Mode.Free) transform.position += transform.forward * (scroll > 0 ? 1 : -1) * Mathf.Max(1f, FreeSpeed * 0.3f);
                    else Distance = Mathf.Clamp(Distance * f, MinDist, MaxDist);
                }
            }
            if (!_dragging) return;

            var d = mouse.delta.ReadValue();
            bool rotate = mouse.rightButton.isPressed || (mouse.leftButton.isPressed && CurrentMode != Mode.Free);
            switch (CurrentMode)
            {
                case Mode.Chase:
                    if (rotate)
                    {
                        _chaseYawOffset += d.x * DragSensitivity;
                        OrbitPitch = Mathf.Clamp(OrbitPitch - d.y * DragSensitivity, -5f, 85f);
                        _lastDragTime = Time.unscaledTime;
                    }
                    break;
                case Mode.Orbit:
                    if (rotate)
                    {
                        OrbitYaw += d.x * DragSensitivity;
                        OrbitPitch = Mathf.Clamp(OrbitPitch - d.y * DragSensitivity, -5f, 85f);
                    }
                    break;
                case Mode.Free:
                    if (mouse.rightButton.isPressed)
                    {
                        OrbitYaw += d.x * DragSensitivity;
                        OrbitPitch = Mathf.Clamp(OrbitPitch - d.y * DragSensitivity, -89f, 89f);
                    }
                    if (mouse.middleButton.isPressed)
                    {
                        float k = 0.01f * Mathf.Max(1f, FreeSpeed * 0.5f);
                        transform.position += (-transform.right * d.x - transform.up * d.y) * k;
                    }
                    break;
                case Mode.Top:
                {
                    // Pan in metres, scaled so the ground follows the cursor.
                    float mPerPx = 2f * TopHeight * Mathf.Tan(_cam.fieldOfView * 0.5f * Mathf.Deg2Rad) / Mathf.Max(1, Screen.height);
                    _topPan -= d * mPerPx;
                    break;
                }
            }
        }

        void LateUpdate()
        {
            // A minimised or not-yet-mapped window reports 1x1; URP then fails on every frame (zero-size
            // downsampled targets). Skip the viewer render until the window has a real size.
            bool sized = Screen.width >= 16 && Screen.height >= 16;
            if (_cam.enabled != sized) _cam.enabled = sized;
            if (_target == null) return;
            float dt = Time.unscaledDeltaTime;
            _smoothPos = Vector3.Lerp(_smoothPos, _target.position, 1f - Mathf.Exp(-12f * dt));
            float k = 1f - Mathf.Exp(-14f * dt);
            switch (CurrentMode)
            {
                case Mode.Chase:
                {
                    // Swing back behind the rover a while after the last drag, only while it is driving.
                    var v = _rover != null && _rover.Root != null ? _rover.Root.linearVelocity : Vector3.zero;
                    if (Time.unscaledTime - _lastDragTime > 2.5f && new Vector2(v.x, v.z).magnitude > 0.15f)
                        _chaseYawOffset = Mathf.LerpAngle(_chaseYawOffset, 0f, 1f - Mathf.Exp(-1.5f * dt));
                    Place(HeadingDeg() + _chaseYawOffset, k);
                    break;
                }
                case Mode.Orbit:
                    Place(OrbitYaw, k);
                    break;
                case Mode.Top:
                {
                    _top = Mathf.Lerp(_top, TopHeight, k);
                    _topPanSmooth = Vector2.Lerp(_topPanSmooth, _topPan, k);
                    transform.position = _smoothPos + new Vector3(_topPanSmooth.x, _top, _topPanSmooth.y);
                    transform.rotation = Quaternion.Euler(90, 0, 0); // north up
                    _cam.nearClipPlane = Mathf.Clamp(_top * 0.02f, 0.05f, 2f);
                    break;
                }
                case Mode.Free:
                {
                    transform.rotation = Quaternion.Euler(OrbitPitch, OrbitYaw, 0);
                    var kb = SimHud.KeyboardCaptured ? null : Keyboard.current;
                    if (kb == null) break;
                    var mv = Vector3.zero;
                    if (kb.iKey.isPressed) mv += Vector3.forward;
                    if (kb.kKey.isPressed) mv += Vector3.back;
                    if (kb.jKey.isPressed) mv += Vector3.left;
                    if (kb.lKey.isPressed) mv += Vector3.right;
                    if (kb.oKey.isPressed) mv += Vector3.up;
                    if (kb.uKey.isPressed) mv += Vector3.down;
                    float sp = FreeSpeed * (kb.leftShiftKey.isPressed ? 4f : 1f);
                    transform.position += transform.rotation * mv * sp * dt;
                    break;
                }
                case Mode.Sensor:
                    if (_sensorIdx < _sensorCams.Count && _sensorCams[_sensorIdx] != null)
                    {
                        var sc = _sensorCams[_sensorIdx];
                        transform.SetPositionAndRotation(sc.transform.position, sc.transform.rotation);
                        _cam.fieldOfView = sc.fieldOfView;
                    }
                    break;
            }
            if (CurrentMode != Mode.Top) _cam.nearClipPlane = 0.05f;
        }

        void Place(float yawTarget, float k)
        {
            _yaw = Mathf.LerpAngle(_yaw, yawTarget, k);
            _pitch = Mathf.Lerp(_pitch, OrbitPitch, k);
            _dist = Mathf.Lerp(_dist, Distance, k);
            var look = _smoothPos + Vector3.up * 0.35f;
            var rot = Quaternion.Euler(_pitch, _yaw, 0);
            var pos = look + rot * new Vector3(0, 0, -_dist);
            // Do not go under the ground.
            if (Physics.Raycast(pos + Vector3.up * 50f, Vector3.down, out var hit, 100f, _groundMask, QueryTriggerInteraction.Ignore) && pos.y < hit.point.y + 0.3f)
                pos.y = hit.point.y + 0.3f;
            transform.position = pos;
            transform.rotation = Quaternion.LookRotation(look - pos);
        }
    }
}
