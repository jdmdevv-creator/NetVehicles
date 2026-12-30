using FishNet.Object;
using FishNet.Object.Prediction;
using FishNet.Serializing;
using FishNet.Utility.Template;
using UnityEngine;
using UnityEngine.Serialization;

namespace TankPrediction
{
    /// <summary>
    /// Shared base for predicted vehicles (FishNet prediction v2): the hull rigidbody, tick wiring,
    /// holding the last input past received data, and the server's reconcile rate. Subclasses own
    /// their input/reconcile data and [Replicate]/[Reconcile] (FishNet generates those per class).
    /// </summary>
    [RequireComponent(typeof(Rigidbody))]
    public abstract class PredictedVehicle : TickNetworkBehaviour
    {
        [Header("Network")]
        [Tooltip("How many ticks to keep reusing the last known input when prediction runs past received data. Prevents spectators from stalling between packets.")]
        [SerializeField] private byte _maxExtrapolationTicks = 8;
        [Tooltip("Send hull rotation at full float precision instead of FishNet's compressed 32-bit quaternion. Costs 12 extra bytes per reconcile and removes visible rotational jitter. Leave on for vehicles.")]
        [SerializeField] private bool _highPrecisionRotation = true;
        [Tooltip("Server sends a reconcile every Nth tick instead of every tick. This is the main lever for replay cost and bandwidth: 2 roughly halves both. Above 3 the owner starts predicting noticeably far ahead of corrections.")]
        [SerializeField, Range(1, 8)] private byte _serverReconcileInterval = 1;
        [Tooltip("Fastest Unity may push the hull collider out of the ground or a wall, meters/second. Unity's default of 10 turns any overlap into a launch.")]
        [SerializeField, Min(0.1f), FormerlySerializedAs("_maxHullDepenetrationSpeed")] protected float _maxDepenetrationSpeed = 2f;

        /// <summary>Every hull force goes through this, so it reconciles.</summary>
        protected readonly PredictionRigidbody _prb = new();

        private uint _extrapolatedTicks;

        public Rigidbody Body => _prb.Rigidbody;

        /// <summary>True while this machine re-runs past ticks to catch up after a correction.</summary>
        public bool IsReplaying => Prediction != null && Prediction.IsReconciling;

        /// <summary>The tick being simulated: the replayed one during a replay, else the local tick.</summary>
        public uint SimulationTick => IsReplaying ? Prediction.ClientReplayTick : TimeManager != null ? TimeManager.LocalTick : 0u;

        private FishNet.Managing.Predicting.PredictionManager Prediction => NetworkObject != null ? NetworkObject.PredictionManager : null;

        /// <summary>The body's Use Gravity setting, read at Awake. Unity's own gravity is then turned off and <see cref="AddGravity"/> applies it instead.</summary>
        protected bool _useGravity;

        /// <summary>Sum of every force queued on the hull this tick, newtons, world space. Applied by <see cref="SimulateForces"/>.</summary>
        public Vector3 PendingForce { get; private set; }

        /// <summary>Sum of every torque queued on the hull this tick about its centre of mass, world space. Applied by <see cref="SimulateForces"/>.</summary>
        public Vector3 PendingTorque { get; private set; }

        /// <summary>Extra downward acceleration on top of Physics.gravity, m/s^2.</summary>
        protected virtual float ExtraGravity => 0f;

        /// <summary>Downward acceleration on the hull, m/s^2, including any extra the vehicle adds.</summary>
        public float GravityAcceleration => (_useGravity ? -Physics.gravity.y : 0f) + ExtraGravity;

        /// <summary>Queues a force through the centre of mass this tick, in any <see cref="ForceMode"/>, as Rigidbody.AddForce takes it.</summary>
        public void AddPendingForce(Vector3 force, ForceMode mode = ForceMode.Force) => PendingForce += ToForce(force, mode);

        /// <summary>Queues a force at a world point this tick: the force, plus the torque it makes about the centre of mass.</summary>
        public void AddPendingForceAtPosition(Vector3 force, Vector3 point, ForceMode mode = ForceMode.Force)
        {
            force = ToForce(force, mode);
            PendingForce += force;
            PendingTorque += Vector3.Cross(point - _prb.Rigidbody.worldCenterOfMass, force);
        }

        /// <summary>Queues a world-space torque this tick, in any <see cref="ForceMode"/>, as Rigidbody.AddTorque takes it.</summary>
        public void AddPendingTorque(Vector3 torque, ForceMode mode = ForceMode.Force) => PendingTorque += ToTorque(torque, mode);

        // The pending sums are plain force and torque, applied over one tick. Each mode is converted to the
        // force that gives the same change over that tick, so the sums stay true for whoever reads them.
        private Vector3 ToForce(Vector3 value, ForceMode mode) => mode switch
        {
            ForceMode.Acceleration => value * _prb.Rigidbody.mass,
            ForceMode.Impulse => value / TickDelta,
            ForceMode.VelocityChange => value * (_prb.Rigidbody.mass / TickDelta),
            _ => value,
        };

        private Vector3 ToTorque(Vector3 value, ForceMode mode) => mode switch
        {
            ForceMode.Acceleration => ApplyInertia(value),
            ForceMode.Impulse => value / TickDelta,
            ForceMode.VelocityChange => ApplyInertia(value) / TickDelta,
            _ => value,
        };

        /// <summary>The world-space torque that gives this angular acceleration, rad/s^2.</summary>
        private Vector3 ApplyInertia(Vector3 angularAcceleration)
        {
            Rigidbody rb = _prb.Rigidbody;
            Quaternion frame = rb.rotation * rb.inertiaTensorRotation;
            return frame * Vector3.Scale(rb.inertiaTensor, Quaternion.Inverse(frame) * angularAcceleration);
        }

        /// <summary>Length of the tick being simulated, seconds: the network tick, or the step a tool drives offline.</summary>
        protected float TickDelta => _offlineTickDelta > 0f ? _offlineTickDelta : (float)TimeManager.TickDelta;

        private float _offlineTickDelta;
        private bool _setUp;

        /// <summary>Input state for a tick a tool drives offline: ticked and created, never a replay.</summary>
        protected const ReplicateState OfflineState = ReplicateState.Ticked | ReplicateState.Created;

        /// <summary>
        /// For editor tools that drive a copy of the vehicle without the network (the Vehicle Tuner's test
        /// drive): runs the set-up Awake would, once. Does nothing if Awake already ran.
        /// </summary>
        public void PrepareOffline()
        {
            if (!_setUp)
                Awake();
        }

        /// <summary>Sets the tick length for an offline step. Call before simulating one.</summary>
        protected void BeginOfflineStep(float dt) => _offlineTickDelta = dt;

        /// <summary>Drops everything queued this tick.</summary>
        public void ClearPendingForces()
        {
            PendingForce = Vector3.zero;
            PendingTorque = Vector3.zero;
        }

        /// <summary>Queues this tick's gravity: Physics.gravity if Use Gravity was on, plus <see cref="ExtraGravity"/>.</summary>
        public void AddGravity()
        {
            if (_useGravity)
                AddPendingForce(Physics.gravity, ForceMode.Acceleration);
            if (ExtraGravity > 0f)
                AddPendingForce(Vector3.down * ExtraGravity, ForceMode.Acceleration);
        }

        /// <summary>Applies the queued force and torque, clears them, and steps the body. Once per tick, at the end of the replicate.</summary>
        protected void SimulateForces()
        {
            if (PendingForce != Vector3.zero)
                _prb.AddForce(PendingForce, ForceMode.Force);
            if (PendingTorque != Vector3.zero)
                _prb.AddTorque(PendingTorque, ForceMode.Force);
            ClearPendingForces();
            _prb.Simulate();
        }

        protected virtual void Awake()
        {
            _setUp = true;
            Rigidbody rb = GetComponent<Rigidbody>();

            // Gravity goes through AddGravity, so the pending force is everything the hull feels.
            _useGravity = rb.useGravity;
            rb.useGravity = false;

            // FishNet's smoother owns the visuals; Unity interpolation on top would wobble.
            rb.interpolation = RigidbodyInterpolation.None;
            rb.maxDepenetrationVelocity = _maxDepenetrationSpeed;

            // Packed rotation is quantized to ~0.16 degrees, re-applied every reconcile: visible jitter on clients.
            _prb.Initialize(rb, _highPrecisionRotation ? AutoPackType.Unpacked : AutoPackType.Packed);
        }

        public override void OnStartNetwork()
        {
            SetTickCallbacks(TickCallback.Tick | TickCallback.PostTick | TickCallback.LateUpdate);
        }

        protected override void TimeManager_OnPostTick() => CreateReconcile();

        /// <summary>True when the server should skip sending this tick's reconcile.</summary>
        protected bool SkipServerReconcile()
        {
            // Fewer sends means fewer client replays and less bandwidth. Clients still build their own every tick.
            return IsServerStarted && _serverReconcileInterval > 1 && TimeManager.LocalTick % _serverReconcileInterval != 0;
        }

        /// <summary>For ticks with no input yet: the last known input for a few ticks, then <paramref name="outOfInput"/>.</summary>
        protected T ResolveInput<T>(T d, ReplicateState state, ref T lastCreatedInput, T outOfInput = default) where T : struct
        {
            if (state.ContainsCreated())
            {
                lastCreatedInput = d;
                _extrapolatedTicks = 0;
                return d;
            }

            _extrapolatedTicks++;
            return _extrapolatedTicks > _maxExtrapolationTicks ? outOfInput : lastCreatedInput;
        }

        /// <summary>An input axis made safe on the server: -1 to 1, NaN as 0.</summary>
        protected static float Axis(float value) => float.IsNaN(value) ? 0f : Mathf.Clamp(value, -1f, 1f);
    }
}
