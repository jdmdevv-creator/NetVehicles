using UnityEngine;

namespace TankPrediction
{
    /// <summary>
    /// Chase camera for a predicted tank.
    ///
    /// This must follow the NetworkObject's GRAPHICAL object, not the rigidbody root. The
    /// root snaps whenever a reconcile corrects it; the graphical object is the one FishNet
    /// smooths between ticks. Following the root is the single most common cause of "my
    /// prediction is jittery" reports when the physics itself is fine.
    /// </summary>
    [DefaultExecutionOrder(1000)]
    public class TankFollowCamera : MonoBehaviour
    {
        [Tooltip("Graphical object of the tank to follow. Assign the same transform used as the NetworkObject's Graphical Object.")]
        [SerializeField]
        private Transform _target;
        [Tooltip("Offset from the target in the target's local space.")]
        [SerializeField]
        private Vector3 _localOffset = new(0f, 4.5f, -10f);
        [Tooltip("Point the camera looks at, offset from the target in local space.")]
        [SerializeField]
        private Vector3 _lookAtOffset = new(0f, 1.75f, 0f);
        [Tooltip("Position follow rate. Higher is tighter.")]
        [SerializeField]
        private float _positionSmoothing = 9f;
        [Tooltip("Rotation follow rate. Higher is tighter.")]
        [SerializeField]
        private float _rotationSmoothing = 12f;
        [Tooltip("True to keep the camera level with the world instead of rolling with the hull.")]
        [SerializeField]
        private bool _stabilizeRoll = true;

        /// <summary>
        /// Sets the transform to follow.
        /// </summary>
        public void SetTarget(Transform target)
        {
            _target = target;
            SnapToTarget();
        }

        /// <summary>
        /// Jumps straight to the target pose, skipping smoothing. Call after a spawn or teleport.
        /// </summary>
        public void SnapToTarget()
        {
            if (_target == null)
                return;

            GetDesiredPose(out Vector3 position, out Quaternion rotation);
            transform.SetPositionAndRotation(position, rotation);
        }

        private void LateUpdate()
        {
            if (_target == null)
                return;

            GetDesiredPose(out Vector3 desiredPosition, out Quaternion desiredRotation);

            /* Exponential smoothing rather than a fixed lerp factor, so the camera feel does
             * not change with frame rate. */
            float dt = Time.deltaTime;
            float positionT = 1f - Mathf.Exp(-_positionSmoothing * dt);
            float rotationT = 1f - Mathf.Exp(-_rotationSmoothing * dt);

            transform.SetPositionAndRotation(
                Vector3.Lerp(transform.position, desiredPosition, positionT),
                Quaternion.Slerp(transform.rotation, desiredRotation, rotationT));
        }

        private void GetDesiredPose(out Vector3 position, out Quaternion rotation)
        {
            // Yaw-only basis keeps the camera from pitching and rolling with the hull over rough terrain.
            Quaternion basis = _stabilizeRoll
                ? Quaternion.Euler(0f, _target.eulerAngles.y, 0f)
                : _target.rotation;

            position = _target.position + basis * _localOffset;

            Vector3 lookTarget = _target.position + basis * _lookAtOffset;
            Vector3 toTarget = lookTarget - position;

            rotation = toTarget.sqrMagnitude > 1e-6f
                ? Quaternion.LookRotation(toTarget, Vector3.up)
                : transform.rotation;
        }
    }
}
