using FishNet.Object;
using UnityEngine;
using UnityEngine.InputSystem;

namespace Aiming
{
    /// <summary>
    /// Mouse-look camera for the local player. The <see cref="NetworkAimRotator"/>s in the same prefab
    /// turn toward <see cref="AimPoint"/>, the spot under the crosshair.
    ///
    /// By default the view is held in world space, so turning the vehicle doesn't swing it. Set
    /// Relative To (the vehicle) to make the view turn with the vehicle instead, like sitting in it,
    /// either always or only while the right mouse button is held.
    ///
    /// Put it on a camera inside the player's prefab. It switches itself on only for the owner and
    /// detaches from the prefab. Distance 0 gives a first-person view. The view key (F5) swaps to a
    /// second view, e.g. third person. Escape frees the cursor, clicking locks it again.
    /// </summary>
    [DefaultExecutionOrder(1000)] // Before NetworkAimRotator (1100).
    [RequireComponent(typeof(Camera))]
    public class AimCamera : MonoBehaviour
    {
        [Tooltip("What the camera orbits. Usually the turret or head.")]
        [SerializeField] private Transform _follow;
        [Tooltip("Degrees of turn per pixel of mouse movement.")]
        [SerializeField] private float _sensitivity = 0.1f;
        [SerializeField] private float _minPitch = -25f;
        [SerializeField] private float _maxPitch = 50f;
        [SerializeField] private float _height = 1.6f;
        [Tooltip("How far behind. 0 = first person.")]
        [SerializeField, Min(0f)] private float _distance = 7f;
        [Header("Second view")]
        [Tooltip("Swaps between the view above and this one, e.g. first and third person.")]
        [SerializeField] private Key _toggleViewKey = Key.F5;
        [SerializeField, Min(0f)] private float _otherDistance = 9f;
        [SerializeField] private float _otherHeight = 2.5f;
        [Space]
        [Tooltip("Turn with this, usually the vehicle's smoothed graphical object. Empty = world: the view ignores the vehicle's rotation.")]
        [SerializeField] private Transform _relativeTo;
        [Tooltip("With Relative To set: turn with the vehicle only while the right mouse button is held. Off = always turn with it.")]
        [SerializeField] private bool _relativeWhileRightMouse = true;
        [Tooltip("With Relative To set: also tilt with the vehicle on slopes and bumps, not just turn with it.")]
        [SerializeField] private bool _inheritTilt;
        [Tooltip("With Relative To set: while the right mouse button is held, hold the view on the direction it is pointing, like a stabilised gun sight, while the vehicle turns and rocks under it. It still only turns and pitches relative to the vehicle, and the mouse still moves it.")]
        [SerializeField] private bool _stabilizeWhileRightMouse = true;
        [Tooltip("How quickly the view swings onto a look target (higher = snappier).")]
        [SerializeField, Min(0.1f)] private float _lookTargetSharpness = 10f;
        [Tooltip("Cap how fast the mouse turns the view at the Yaw Speed and Pitch Speed of the turrets that follow it (the slowest one), so the view never gets ahead and the turret never has to chase it. Mouse movement beyond the cap is dropped.")]
        [SerializeField] private bool _limitToAimSpeed = true;

        /// <summary>World point under the crosshair (or far along the view if nothing is hit). Only valid while <see cref="IsActive"/>.</summary>
        public Vector3 AimPoint { get; private set; }
        /// <summary>True when this is the local player's camera and it is in use.</summary>
        public bool IsActive => _active;
        /// <summary>True while the current view is first person (distance 0).</summary>
        public bool IsFirstPerson => _distance <= 0f;

        private NetworkObject _owner;
        private Camera _camera;
        private AudioListener _listener;
        private bool _active;
        private float _yaw, _pitch;
        private bool _relative;
        private Quaternion _lastView;
        private bool _hasLastView;
        private Vector3? _lookTarget;
        private readonly RaycastHit[] _hits = new RaycastHit[16];
        private float _maxYawSpeed, _maxPitchSpeed; // Degrees per second; 0 = no cap.

        /// <summary>
        /// Swing the view onto a world point and hold it there (mouse look is paused). Pass null to hand
        /// the view back to the mouse; it carries on from wherever it is. Call before this runs each frame.
        /// </summary>
        public void SetLookTarget(Vector3? point) => _lookTarget = point;

        private void Awake()
        {
            _camera = GetComponent<Camera>();
            _listener = GetComponent<AudioListener>();
            _owner = GetComponentInParent<NetworkObject>();
            FindAimSpeeds();
            SetActive(false); // Off until we know this is ours.
        }

        /// <summary>
        /// The slowest yaw and pitch speeds among the rotators that follow this camera. Read while we
        /// are still inside the prefab, before detaching. A rotator with no camera set finds the one in
        /// its NetworkObject, which is us, but only in its own Awake: so take an unset one as ours too.
        /// </summary>
        private void FindAimSpeeds()
        {
            _maxYawSpeed = _maxPitchSpeed = 0f;
            if (_owner == null)
                return;
            foreach (NetworkAimRotator rotator in _owner.GetComponentsInChildren<NetworkAimRotator>(true))
            {
                if (rotator.AimCamera != null && rotator.AimCamera != this)
                    continue;
                _maxYawSpeed = Slowest(_maxYawSpeed, rotator.YawSpeed);
                _maxPitchSpeed = Slowest(_maxPitchSpeed, rotator.PitchSpeed);
            }
        }

        // 0 means instant, so it never wins.
        private static float Slowest(float a, float b) => a <= 0f ? b : b <= 0f ? a : Mathf.Min(a, b);

        private void LateUpdate()
        {
            // We detach from the player, so clean up when it's gone.
            if (_owner == null || _follow == null)
            {
                Destroy(gameObject);
                return;
            }

            bool isMine = _owner.IsSpawned && _owner.IsOwner;
            if (isMine != _active)
                SetActive(isMine);
            if (!_active)
                return;

            bool relative = WantsRelative();
            if (relative != _relative)
                SwitchFrame(relative);
            if (WantsStabilize())
                HoldDirection();
            HandleInput();
            if (_lookTarget.HasValue)
                TurnToLookTarget(_lookTarget.Value);
            Place();
            AimPoint = FindAimPoint();
        }

        private void OnDestroy()
        {
            if (_active)
                SetActive(false);
        }

        private void SetActive(bool active)
        {
            _active = active;
            _camera.enabled = active;
            if (_listener != null)
                _listener.enabled = active;
            Cursor.lockState = active ? CursorLockMode.Locked : CursorLockMode.None;

            if (active)
            {
                transform.SetParent(null, true); // Nothing in the player can move us now (we place ourselves).
                _relative = WantsRelative();
                _hasLastView = false;
                _yaw = _relative ? 0f : (_relativeTo != null ? _relativeTo : _follow).eulerAngles.y; // Start facing the vehicle's front.
                _pitch = _distance > 0f ? 10f : 0f;
            }
        }

        private void HandleInput()
        {
            Mouse mouse = Mouse.current;
            if (Keyboard.current != null && Keyboard.current.escapeKey.wasPressedThisFrame)
                Cursor.lockState = CursorLockMode.None;
            else if (mouse != null && mouse.leftButton.wasPressedThisFrame)
                Cursor.lockState = CursorLockMode.Locked;

            if (Keyboard.current != null && Keyboard.current[_toggleViewKey].wasPressedThisFrame)
            {
                (_distance, _otherDistance) = (_otherDistance, _distance);
                (_height, _otherHeight) = (_otherHeight, _height);
            }

            if (mouse == null || Cursor.lockState != CursorLockMode.Locked || _lookTarget.HasValue)
                return;

            Vector2 delta = mouse.delta.ReadValue() * _sensitivity;
            if (_limitToAimSpeed)
            {
                // The rotators turn on unscaled time too.
                float dt = Time.unscaledDeltaTime;
                if (_maxYawSpeed > 0f)
                    delta.x = Mathf.Clamp(delta.x, -_maxYawSpeed * dt, _maxYawSpeed * dt);
                if (_maxPitchSpeed > 0f)
                    delta.y = Mathf.Clamp(delta.y, -_maxPitchSpeed * dt, _maxPitchSpeed * dt);
            }
            _yaw += delta.x;
            _pitch = Mathf.Clamp(_pitch - delta.y, _minPitch, _maxPitch);
        }

        private bool WantsRelative()
        {
            if (_relativeTo == null)
                return false;
            if (!_relativeWhileRightMouse)
                return true;
            return Mouse.current != null && Mouse.current.rightButton.isPressed;
        }

        private bool WantsStabilize() =>
            _stabilizeWhileRightMouse && _relative && _hasLastView && !_lookTarget.HasValue
            && Mouse.current != null && Mouse.current.rightButton.isPressed;

        /// <summary>
        /// Turns and pitches the view, relative to the vehicle, so it points where it pointed last frame.
        /// The vehicle can turn and rock under it; the view only ever uses its own two axes, so it rolls
        /// with the vehicle like a sight mounted on it rather than breaking free of it.
        /// </summary>
        private void HoldDirection()
        {
            Vector3 dir = Quaternion.Inverse(Frame()) * (_lastView * Vector3.forward);
            _yaw = Mathf.Atan2(dir.x, dir.z) * Mathf.Rad2Deg;
            _pitch = Mathf.Clamp(-Mathf.Atan2(dir.y, new Vector2(dir.x, dir.z).magnitude) * Mathf.Rad2Deg, _minPitch, _maxPitch);
        }

        /// <summary>Changes the space the angles are measured in without moving the view.</summary>
        private void SwitchFrame(bool relative)
        {
            Quaternion view = Frame() * Quaternion.Euler(_pitch, _yaw, 0f);
            _relative = relative;
            Vector3 angles = (Quaternion.Inverse(Frame()) * view).eulerAngles;
            _yaw = angles.y;
            _pitch = Mathf.Clamp(Mathf.DeltaAngle(0f, angles.x), _minPitch, _maxPitch);
        }

        /// <summary>The space mouse look happens in: the world, or the vehicle (its turning, plus its tilt if inherited).</summary>
        private Quaternion Frame()
        {
            if (!_relative)
                return Quaternion.identity;
            if (_inheritTilt)
                return _relativeTo.rotation;
            Vector3 forward = Vector3.ProjectOnPlane(_relativeTo.forward, Vector3.up);
            return forward.sqrMagnitude > 1e-6f ? Quaternion.LookRotation(forward, Vector3.up) : Quaternion.identity;
        }

        private Vector3 Origin(Quaternion frame) => _follow.position + frame * Vector3.up * _height;

        private void TurnToLookTarget(Vector3 point)
        {
            // Angles (in the look space) that put the point under the crosshair, as seen from the orbit center.
            Quaternion frame = Frame();
            Vector3 dir = Quaternion.Inverse(frame) * (point - Origin(frame));
            float yaw = Mathf.Atan2(dir.x, dir.z) * Mathf.Rad2Deg;
            float pitch = Mathf.Clamp(-Mathf.Atan2(dir.y, new Vector2(dir.x, dir.z).magnitude) * Mathf.Rad2Deg, _minPitch, _maxPitch);

            // Ease toward them, the same speed whatever the frame rate.
            float t = 1f - Mathf.Exp(-_lookTargetSharpness * Time.unscaledDeltaTime);
            _yaw = Mathf.LerpAngle(_yaw, yaw, t);
            _pitch = Mathf.LerpAngle(_pitch, pitch, t);
        }

        private void Place()
        {
            Quaternion frame = Frame();
            Quaternion rotation = frame * Quaternion.Euler(_pitch, _yaw, 0f);
            _lastView = rotation;
            _hasLastView = true;
            Vector3 origin = Origin(frame);
            Vector3 back = rotation * Vector3.back;

            // Pull in if something is between the follow point and the camera (ignoring ourselves).
            float distance = _distance;
            if (_distance > 0f)
            {
                int count = Physics.SphereCastNonAlloc(origin, 0.25f, back, _hits, _distance, ~0, QueryTriggerInteraction.Ignore);
                for (int i = 0; i < count; i++)
                {
                    RaycastHit hit = _hits[i];
                    if (hit.distance > 0f && !IsOurs(hit.collider))
                        distance = Mathf.Min(distance, hit.distance);
                }
            }

            transform.SetPositionAndRotation(origin + back * distance, rotation);
        }

        private Vector3 FindAimPoint()
        {
            // Closest hit under the crosshair, ignoring ourselves and anything between the camera and the follow point.
            Ray ray = new(transform.position, transform.forward);
            float minDistance = Vector3.Dot(_follow.position - ray.origin, ray.direction) + 1f;
            float best = float.MaxValue;
            Vector3 point = ray.GetPoint(1000f);
            int count = Physics.RaycastNonAlloc(ray, _hits, 1000f, ~0, QueryTriggerInteraction.Ignore);
            for (int i = 0; i < count; i++)
            {
                RaycastHit hit = _hits[i];
                if (hit.distance < minDistance || hit.distance >= best || IsOurs(hit.collider))
                    continue;
                best = hit.distance;
                point = hit.point;
            }
            return point;
        }

        private bool IsOurs(Collider collider) => collider.transform.IsChildOf(_owner.transform);

        private void OnGUI()
        {
            if (!_active)
                return;

            // Simple crosshair at the screen center.
            Vector2 c = new(Screen.width * 0.5f, Screen.height * 0.5f);
            GUI.DrawTexture(new Rect(c.x - 8f, c.y - 1f, 16f, 2f), Texture2D.whiteTexture);
            GUI.DrawTexture(new Rect(c.x - 1f, c.y - 8f, 2f, 16f), Texture2D.whiteTexture);
        }
    }
}
