using FishNet.Connection;
using FishNet.Object;
using FishNet.Transporting;
using FishNet.Utility.Template;
using UnityEngine;
using UnityEngine.Serialization;

namespace Aiming
{
    /// <summary>
    /// Turns an object toward an aim point, networked smoothly. Use it for turrets, heads,
    /// searchlights, gun mounts: anything that should "look where I'm looking".
    ///
    /// - Owned objects aim where their <see cref="AimCamera"/> looks (set in the Inspector, or found in the same NetworkObject).
    /// - Objects with no owner (AI) aim at whatever the server passes to <see cref="SetAimPoint"/>.
    /// - Everyone else sees the result through an <see cref="AngleSnapshotBuffer"/>, so it stays smooth on bad connections.
    ///
    /// The aim is sent as a world direction, not as angles relative to the base. Each client works out
    /// the turret angles against the base it is showing, so a turret holding its aim stays put while
    /// the vehicle turns, even though the vehicle and the turret arrive with different delays.
    ///
    /// Put it on (or under) a NetworkObject. The yaw pivot turns around its local Y axis; the optional
    /// pitch pivot, a child of the yaw pivot, tilts around its local X axis. In the rest pose both face
    /// along their local Z. Several rotators on one object work independently.
    /// </summary>
    [DefaultExecutionOrder(1100)] // After AimCamera (1000) and after the network smoother.
    public class NetworkAimRotator : TickNetworkBehaviour
    {
        /// <summary>While the aim doesn't change, still send this often so late or lost packets get corrected.</summary>
        private const float HeartbeatSeconds = 0.5f;
        /// <summary>Smaller changes than this (degrees) count as "not moving".</summary>
        private const float ChangeThreshold = 0.01f;

        [SerializeField] private Transform _yawPivot;
        [Tooltip("Optional. Must be a child of the yaw pivot.")]
        [SerializeField] private Transform _pitchPivot;
        [Tooltip("Left/right speed in degrees per second. 0 = turn instantly.")]
        [FormerlySerializedAs("_turnSpeed")]
        [SerializeField, Min(0f)] private float _yawSpeed;
        [Tooltip("Up/down speed in degrees per second. 0 = turn instantly.")]
        [SerializeField, Min(0f)] private float _pitchSpeed;
        [Tooltip("How far it can turn either side of its rest direction. 180 = all the way round.")]
        [SerializeField, Range(0f, 180f)] private float _yawLimit = 180f;
        [SerializeField] private float _minPitch = -10f;
        [SerializeField] private float _maxPitch = 30f;
        [Tooltip("Send the aim every N ticks while it's moving.")]
        [SerializeField, Min(1)] private int _sendIntervalTicks = 2;
        [Tooltip("The owner aims where this camera looks. Empty = the AimCamera inside this NetworkObject.")]
        [SerializeField] private AimCamera _aimCamera;

        /// <summary>Latest aim the server has, as world yaw/pitch in degrees (pitch up is positive). Use when the server resolves shots.</summary>
        public float ServerAimYaw { get; private set; }
        public float ServerAimPitch { get; private set; }
        public Vector3 ServerAimDirection => WorldDirection(ServerAimYaw, ServerAimPitch);
        /// <summary>Where it currently points.</summary>
        public Vector3 Forward => Tip.forward;
        /// <summary>The world point the controller is turning toward (camera aim or <see cref="SetAimPoint"/>), or null. Only set on the controller.</summary>
        public Vector3? AimTarget { get; private set; }
        /// <summary>The pivot at the end of the chain (the barrel, if there is one).</summary>
        public Transform Tip => _pitchPivot != null ? _pitchPivot : _yawPivot;
        /// <summary>Left/right turn speed, degrees per second. 0 = instant.</summary>
        public float YawSpeed => _yawSpeed;
        /// <summary>Up/down turn speed, degrees per second. 0 = instant (or no pitch pivot).</summary>
        public float PitchSpeed => _pitchPivot != null ? _pitchSpeed : 0f;
        /// <summary>The camera whose aim this follows when owned.</summary>
        public AimCamera AimCamera => _aimCamera;

        private bool FullCircle => _yawLimit >= 180f;

        private Quaternion _yawRest, _pitchRest;
        private float _yaw, _pitch;           // Local angles, relative to the rest pose.
        private Vector3? _aimPoint;
        private readonly AngleSnapshotBuffer _buffer = new();

        // What we last sent, so we can stay quiet while the aim isn't changing.
        private bool _hasSent;
        private Vector2 _lastSent;
        private uint _lastSendTick, _idleTick;
        private int _unchangedSends;
        private bool _hasServerAim;

        /// <summary>Aim at a world point. Overrides the camera; pass null to go back to it. Call on whoever controls the object (the server for AI).</summary>
        public void SetAimPoint(Vector3? point) => _aimPoint = point;

        private void Awake()
        {
            if (_yawPivot == null)
            {
                Debug.LogError($"{nameof(NetworkAimRotator)} on '{name}' has no Yaw Pivot set.", this);
                enabled = false;
                return;
            }
            _yawRest = _yawPivot.localRotation;
            if (_pitchPivot != null)
                _pitchRest = _pitchPivot.localRotation;

            // Find the camera now, while it's still inside the prefab (it detaches once it becomes active).
            if (_aimCamera == null)
            {
                NetworkObject root = GetComponentInParent<NetworkObject>();
                _aimCamera = (root != null ? root.transform : transform).GetComponentInChildren<AimCamera>(true);
            }
        }

        protected override void OnValidate()
        {
            base.OnValidate();
            if (_yawPivot == null)
                Debug.LogWarning($"{nameof(NetworkAimRotator)} on '{name}' needs a Yaw Pivot.", this);
            else if (_pitchPivot != null && !_pitchPivot.IsChildOf(_yawPivot))
                Debug.LogWarning($"{nameof(NetworkAimRotator)} on '{name}': the Pitch Pivot should be a child of the Yaw Pivot.", this);
            _maxPitch = Mathf.Max(_maxPitch, _minPitch);
        }

        public override void OnStartNetwork() => SetTickCallbacks(TickCallback.Tick);

        public override void OnStopNetwork()
        {
            base.OnStopNetwork();
            ResetNetworkState(); // Pooled objects come back clean.
        }

        // Whoever controls it changed: old snapshots and send history belong to the previous controller.
        public override void OnOwnershipServer(NetworkConnection prevOwner)
        {
            base.OnOwnershipServer(prevOwner);
            ResetNetworkState();
        }

        public override void OnOwnershipClient(NetworkConnection prevOwner)
        {
            base.OnOwnershipClient(prevOwner);
            ResetNetworkState();
        }

        private void ResetNetworkState()
        {
            _buffer.Clear();
            _aimPoint = null;
            _hasSent = false;
            _unchangedSends = 0;
            _lastSendTick = _idleTick = 0;
            _hasServerAim = false;
        }

        // Network time runs in real time, so everything here uses unscaled time.
        private void LateUpdate()
        {
            if (!IsSpawned)
                return;

            if (IsController)
            {
                Vector3? target = _aimPoint ?? (IsOwner && _aimCamera != null && _aimCamera.IsActive ? _aimCamera.AimPoint : null);
                AimTarget = target;
                if (target.HasValue)
                {
                    float dt = Time.unscaledDeltaTime;
                    TurnToward(target.Value - Tip.position, MaxStep(_yawSpeed, dt), MaxStep(_pitchSpeed, dt));
                }
                else
                {
                    Apply();
                }
                return;
            }

            // Everyone else: point along the received world direction, solved against the base as it is
            // shown right now. Instant, because the owner already applied any turn-speed limit.
            if (IsServerOnlyStarted)
            {
                // Dedicated server: nobody watches, so skip the smoothing and use the latest aim (kept for shot checks).
                if (_hasServerAim)
                    TurnToward(ServerAimDirection, float.MaxValue, float.MaxValue);
            }
            else if (_buffer.TrySample(Time.unscaledTimeAsDouble, Time.unscaledDeltaTime, out Vector2 aim))
            {
                TurnToward(WorldDirection(aim.x, aim.y), float.MaxValue, float.MaxValue);
            }
            else
            {
                Apply();
            }
        }

        private static float MaxStep(float speed, float dt) => speed > 0f ? speed * dt : float.MaxValue;

        /// <summary>World direction from world yaw/pitch in degrees (pitch up is positive).</summary>
        private static Vector3 WorldDirection(float yaw, float pitch) => Quaternion.Euler(-pitch, yaw, 0f) * Vector3.forward;

        /// <summary>World yaw/pitch of where the gun actually points now.</summary>
        private Vector2 CurrentWorldAim()
        {
            Vector3 f = Forward;
            return new Vector2(Mathf.Atan2(f.x, f.z) * Mathf.Rad2Deg, Mathf.Asin(Mathf.Clamp(f.y, -1f, 1f)) * Mathf.Rad2Deg);
        }

        private void Apply()
        {
            _yawPivot.localRotation = _yawRest * Quaternion.Euler(0f, _yaw, 0f);
            if (_pitchPivot != null)
                _pitchPivot.localRotation = _pitchRest * Quaternion.Euler(-_pitch, 0f, 0f);
        }

        /// <summary>Wraps to -180..180 and applies the yaw limit.</summary>
        private float ClampYaw(float yaw) => Mathf.Clamp(Mathf.DeltaAngle(0f, yaw), -_yawLimit, _yawLimit);

        #region Controller.
        /// <summary>Turns toward a world direction, at most the given degrees on each axis.</summary>
        private void TurnToward(Vector3 dir, float maxYawStep, float maxPitchStep)
        {
            // Work in the parent's space every frame, so moving or turning the base never pulls the aim off.
            Vector3 local = Quaternion.Inverse(_yawPivot.parent.rotation * _yawRest) * dir;
            float targetYaw = ClampYaw(Mathf.Atan2(local.x, local.z) * Mathf.Rad2Deg);
            _yaw = FullCircle
                ? Mathf.MoveTowardsAngle(_yaw, targetYaw, maxYawStep)
                : Mathf.MoveTowards(_yaw, targetYaw, maxYawStep); // Limited: don't take the short way through the blocked side.
            _yawPivot.localRotation = _yawRest * Quaternion.Euler(0f, _yaw, 0f);

            if (_pitchPivot != null)
            {
                Vector3 p = Quaternion.Inverse(_pitchPivot.parent.rotation * _pitchRest) * dir;
                float targetPitch = Mathf.Clamp(Mathf.Atan2(p.y, new Vector2(p.x, p.z).magnitude) * Mathf.Rad2Deg, _minPitch, _maxPitch);
                _pitch = Mathf.MoveTowards(_pitch, targetPitch, maxPitchStep);
                _pitchPivot.localRotation = _pitchRest * Quaternion.Euler(-_pitch, 0f, 0f);
            }
        }

        protected override void TimeManager_OnTick()
        {
            uint tick = TimeManager.LocalTick;
            if (!IsController || tick % (uint)_sendIntervalTicks != 0)
                return;

            Vector2 angles = CurrentWorldAim(); // World aim: stays the same while only the vehicle turns.
            bool changed = !_hasSent
                || Mathf.Abs(Mathf.DeltaAngle(angles.x, _lastSent.x)) > ChangeThreshold
                || Mathf.Abs(angles.y - _lastSent.y) > ChangeThreshold;
            _unchangedSends = changed ? 0 : _unchangedSends + 1;
            bool heartbeatDue = TimeManager.TicksToTime(tick - _lastSendTick) >= HeartbeatSeconds;

            // Once it has stopped, send the resting angles twice (so others see it stop instead of
            // carrying on), then go quiet apart from the heartbeat.
            if (!changed && _unchangedSends > 1 && !heartbeatDue)
            {
                _idleTick = tick;
                return;
            }

            // Starting to move after being quiet: first say it was still at rest one send ago,
            // otherwise others would blend from the old heartbeat and start the move too early.
            if (changed && _idleTick > _lastSendTick)
                Send(_idleTick, _lastSent);
            Send(tick, angles);
        }

        private void Send(uint tick, Vector2 angles)
        {
            _hasSent = true;
            _lastSent = angles;
            _lastSendTick = tick;

            if (IsServerStarted)
                ServerApply(tick, angles.x, angles.y); // Host, or server-driven AI.
            else
                SendAim(tick, angles.x, angles.y);
        }
        #endregion

        #region Network.
        [ServerRpc]
        private void SendAim(uint tick, float yaw, float pitch, Channel channel = Channel.Unreliable) => ServerApply(tick, yaw, pitch);

        private void ServerApply(uint tick, float yaw, float pitch)
        {
            yaw = Mathf.DeltaAngle(0f, yaw);
            pitch = Mathf.Clamp(pitch, -89f, 89f);
            ServerAimYaw = yaw;
            ServerAimPitch = pitch;
            _hasServerAim = true;
            AddSnapshot(tick, yaw, pitch); // Host watching a client.
            ReceiveAim(tick, yaw, pitch);
        }

        [ObserversRpc(ExcludeOwner = true, ExcludeServer = true, BufferLast = true)]
        private void ReceiveAim(uint tick, float yaw, float pitch, Channel channel = Channel.Unreliable) => AddSnapshot(tick, yaw, pitch);

        private void AddSnapshot(uint tick, float yaw, float pitch)
        {
            if (IsController || IsServerOnlyStarted)
                return;
            _buffer.SendInterval = (float)TimeManager.TickDelta * _sendIntervalTicks;
            _buffer.Add(TimeManager.TicksToTime(tick), new Vector2(yaw, pitch), Time.unscaledTimeAsDouble);
        }
        #endregion
    }
}
