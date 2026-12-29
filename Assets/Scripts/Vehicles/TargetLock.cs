using Aiming;
using FishNet.Object;
using UnityEngine;
using UnityEngine.InputSystem;

namespace Targeting
{
    /// <summary>
    /// Hold a key to lock onto the visible <see cref="TargetMarker"/> nearest the crosshair. While held,
    /// the camera swings onto the target and follows it, and the <see cref="NetworkAimRotator"/> tracks it
    /// at its normal turn speed. Releasing the key, or losing sight of the target for a moment, drops the
    /// lock and hands the view back to the mouse.
    ///
    /// Put it in the player's prefab. Works only for the owner; the turret's movement is networked as usual.
    /// </summary>
    [DefaultExecutionOrder(990)] // Before AimCamera (1000) and NetworkAimRotator (1100), so both follow the target this frame.
    public class TargetLock : MonoBehaviour
    {
        [SerializeField] private NetworkAimRotator _rotator;
        [Tooltip("Empty = the AimCamera inside this NetworkObject.")]
        [SerializeField] private AimCamera _aimCamera;
        [Tooltip("Not Space: that's the brake, and locking on shouldn't stop the tank.")]
        [SerializeField] private Key _key = Key.Q;
        [SerializeField] private float _maxDistance = 1000f;
        [Tooltip("How far from the crosshair (degrees) a target can be and still be picked.")]
        [SerializeField, Range(1f, 90f)] private float _lockAngle = 15f;
        [Tooltip("Drop the lock after the target has been out of sight this many seconds.")]
        [SerializeField] private float _loseAfter = 1f;

        /// <summary>The target we're locked onto, or null.</summary>
        public TargetMarker Current { get; private set; }

        private NetworkObject _owner;
        private Transform _camera;
        private bool _aiming;
        private float _unseen;
        private readonly RaycastHit[] _hits = new RaycastHit[16];

        private void Awake()
        {
            _owner = GetComponentInParent<NetworkObject>();
            Transform root = _owner != null ? _owner.transform : transform;
            if (_rotator == null)
                _rotator = root.GetComponentInChildren<NetworkAimRotator>(true);
            // Find the camera now, while it's still inside the prefab (it detaches once it becomes active).
            if (_aimCamera == null)
                _aimCamera = root.GetComponentInChildren<AimCamera>(true);
            if (_aimCamera != null)
                _camera = _aimCamera.transform;
        }

        private void OnDisable() => Release();

        private void LateUpdate()
        {
            bool held = _owner != null && _owner.IsOwner && _rotator != null && _aimCamera != null && _aimCamera.IsActive
                && Keyboard.current != null && Keyboard.current[_key].isPressed;
            if (!held)
            {
                Release();
                return;
            }

            if (Current == null)
            {
                Current = FindTarget();
                if (Current == null)
                    return;
                Current.IsLockedOn = true;
                _unseen = 0f;
            }

            if (!StillValid(Current))
            {
                Release();
                return;
            }

            Vector3 point = Current.Center;
            _rotator.SetAimPoint(point);
            _aimCamera.SetLookTarget(point);
            _aiming = true;
        }

        /// <summary>The visible target closest to the crosshair, within the lock angle and range.</summary>
        private TargetMarker FindTarget()
        {
            Vector3 from = _camera.position, forward = _camera.forward;
            TargetMarker best = null;
            float bestAngle = _lockAngle;
            foreach (TargetMarker target in TargetMarker.All)
            {
                if (target.IsLocalPlayer || target.transform.IsChildOf(_owner.transform))
                    continue;
                Vector3 to = target.Center - from;
                if (to.magnitude > _maxDistance)
                    continue;
                float angle = Vector3.Angle(forward, to);
                if (angle > bestAngle || !target.IsVisibleFrom(from, _hits))
                    continue;
                best = target;
                bestAngle = angle;
            }
            return best;
        }

        private bool StillValid(TargetMarker target)
        {
            // Unity's == also catches destroyed objects.
            if (target == null || !target.isActiveAndEnabled)
                return false;
            if (Vector3.Distance(_camera.position, target.Center) > _maxDistance)
                return false;
            _unseen = target.IsVisibleFrom(_camera.position, _hits) ? 0f : _unseen + Time.deltaTime;
            return _unseen <= _loseAfter;
        }

        private void Release()
        {
            if (Current != null)
                Current.IsLockedOn = false;
            Current = null;
            // Only hand aiming back to the camera if we took it, so we don't clear someone else's aim point.
            if (_aiming)
            {
                if (_rotator != null)
                    _rotator.SetAimPoint(null);
                if (_aimCamera != null)
                    _aimCamera.SetLookTarget(null);
            }
            _aiming = false;
        }
    }
}
