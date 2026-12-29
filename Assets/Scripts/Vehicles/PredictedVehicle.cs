using FishNet.Object;
using FishNet.Object.Prediction;
using FishNet.Serializing;
using FishNet.Utility.Template;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.Serialization;

namespace TankPrediction
{
    /// <summary>
    /// What every client-side predicted vehicle does the same way, on FishNet prediction v2:
    /// the hull rigidbody and its setup, the tick wiring, holding the last input when running
    /// ahead of received data, and how often the server sends its state.
    ///
    /// Subclasses own their input and reconcile data and the [Replicate] and [Reconcile]
    /// methods (FishNet generates code for those per concrete class), and how they move.
    /// </summary>
    [RequireComponent(typeof(Rigidbody))]
    public abstract class PredictedVehicle : TickNetworkBehaviour
    {
        #region Serialized.
        [Header("Network")]
        [Tooltip("How many ticks to keep reusing the last known input when prediction runs past received data. Prevents spectators from stalling between packets.")]
        [SerializeField]
        private byte _maxExtrapolationTicks = 8;
        [Tooltip("Send hull rotation at full float precision instead of FishNet's compressed 32-bit quaternion. Costs 12 extra bytes per reconcile and removes visible rotational jitter. Leave on for vehicles.")]
        [SerializeField]
        private bool _highPrecisionRotation = true;
        [Tooltip("Server sends a reconcile every Nth tick instead of every tick. This is the main lever for replay cost and bandwidth: 2 roughly halves both. Above 3 the owner starts predicting noticeably far ahead of corrections.")]
        [Range(1, 8)]
        [SerializeField]
        private byte _serverReconcileInterval = 1;
        [Tooltip("Fastest Unity may push the hull collider out of the ground or a wall, meters/second. Unity's default of 10 turns any overlap into a launch.")]
        [SerializeField]
        [Min(0.1f)]
        [FormerlySerializedAs("_maxHullDepenetrationSpeed")]
        protected float _maxDepenetrationSpeed = 2f;
        #endregion

        /// <summary>
        /// Hull rigidbody wrapper. Every force goes through this so reconciliation stays authoritative.
        /// </summary>
        protected readonly PredictionRigidbody _prb = new();

        private uint _extrapolatedTicks;
        private IVehicleForces[] _addOns = new IVehicleForces[0];

        /// <summary>The hull rigidbody.</summary>
        public Rigidbody Body => _prb.Rigidbody;

        /// <summary>True while this machine re-runs past ticks to catch up after a correction.</summary>
        public bool IsReplaying => Prediction != null && Prediction.IsReconciling;

        /// <summary>
        /// The tick being simulated right now: the replayed tick during a replay, the local tick
        /// otherwise. Lets an add-on remember per tick what it can't work out again exactly later.
        /// </summary>
        public uint SimulationTick => IsReplaying ? Prediction.ClientReplayTick : TimeManager != null ? TimeManager.LocalTick : 0u;

        private FishNet.Managing.Predicting.PredictionManager Prediction => NetworkObject != null ? NetworkObject.PredictionManager : null;

        /// <summary>Downward acceleration the hull is under, m/s^2: gravity, plus any extra the vehicle adds.</summary>
        public virtual float GravityAcceleration => _prb.Rigidbody != null && _prb.Rigidbody.useGravity ? -Physics.gravity.y : 0f;

        /// <summary>Pushes the hull at a world point this tick. For <see cref="IVehicleForces"/> add-ons.</summary>
        public virtual void AddHullForce(Vector3 force, Vector3 point) => _prb.AddForceAtPosition(force, point, ForceMode.Force);

        /// <summary>Turns the hull this tick, world-space torque. For <see cref="IVehicleForces"/> add-ons.</summary>
        public virtual void AddHullTorque(Vector3 torque) => _prb.AddTorque(torque, ForceMode.Force);

        protected virtual void Awake()
        {
            Rigidbody rb = GetComponent<Rigidbody>();
            _addOns = GetComponents<IVehicleForces>();

            /* FishNet's prediction smoother owns the visual transform. Leaving Unity's own
             * rigidbody interpolation on would apply a second, conflicting offset and show
             * up as low frequency wobble that is very easy to misdiagnose as a physics bug. */
            rb.interpolation = RigidbodyInterpolation.None;
            rb.maxDepenetrationVelocity = _maxDepenetrationSpeed;

            /* FishNet's default AutoPackType.Packed compresses the hull quaternion to 32 bits
             * (smallest-three, 10 bits per axis), quantizing rotation to roughly 0.16 degrees.
             * That error is re-applied on EVERY reconcile, so even a perfectly predicted
             * client is nudged to a slightly different rotation each tick -- visible as
             * continuous rotational micro-jitter. The host never serializes its own state,
             * which is why this only ever shows up on clients. Position is already sent as
             * full floats, which is why the artifact is purely rotational. */
            _prb.Initialize(rb, _highPrecisionRotation ? AutoPackType.Unpacked : AutoPackType.Packed);
        }

        public override void OnStartNetwork()
        {
            // Tick drives the simulation, PostTick builds the reconcile, LateUpdate handles visuals.
            SetTickCallbacks(TickCallback.Tick | TickCallback.PostTick | TickCallback.LateUpdate);
        }

        protected override void TimeManager_OnPostTick() => CreateReconcile();

        /// <summary>
        /// True when the server should skip sending this tick's reconcile.
        /// </summary>
        protected bool SkipServerReconcile()
        {
            /* Built by both server and client every tick. The client uses its own copy as a
             * fallback when a server state is dropped, which is what stops a lost packet
             * from showing up as a visible hitch.
             *
             * Skipping sends on the server is the single biggest lever on replay cost. Every
             * reconcile the client receives forces it to replay every tick since that state.
             * Halving the send rate halves that work and the bandwidth with it. The client
             * keeps building its own state every tick regardless -- that part is nearly free
             * and preserves the dropped-packet fallback. */
            return IsServerStarted && _serverReconcileInterval > 1 && TimeManager.LocalTick % _serverReconcileInterval != 0;
        }

        /// <summary>
        /// Lets every <see cref="IVehicleForces"/> add-on on this vehicle push the hull. Call once per
        /// simulated tick, before the queued forces are flushed.
        /// </summary>
        protected void ApplyAddOnForces(in VehicleControls controls, float dt)
        {
            for (int i = 0; i < _addOns.Length; i++)
                _addOns[i].ApplyForces(this, controls, dt);
        }

        /// <summary>
        /// WASD or the arrow keys: x is right minus left, y is forward minus back, each -1, 0 or 1.
        /// </summary>
        protected static Vector2 ReadMoveKeys(Keyboard kb)
        {
            Vector2 move = Vector2.zero;
            if (kb.wKey.isPressed || kb.upArrowKey.isPressed)
                move.y += 1f;
            if (kb.sKey.isPressed || kb.downArrowKey.isPressed)
                move.y -= 1f;
            if (kb.dKey.isPressed || kb.rightArrowKey.isPressed)
                move.x += 1f;
            if (kb.aKey.isPressed || kb.leftArrowKey.isPressed)
                move.x -= 1f;
            return move;
        }

        /// <summary>
        /// Supplies input for ticks that FishNet had no data for: the last known input for a
        /// few ticks, then <paramref name="outOfInput"/>.
        /// </summary>
        protected T ResolveInput<T>(T d, ReplicateState state, ref T lastCreatedInput, T outOfInput = default) where T : struct
        {
            if (state.ContainsCreated())
            {
                lastCreatedInput = d;
                _extrapolatedTicks = 0;
                return d;
            }

            /* This tick is running ahead of known input: either a spectator between packets
             * or the owner predicting past the server. Holding the last input keeps the vehicle
             * moving smoothly instead of stuttering to a halt every time a packet is late.
             * It is capped so a genuinely disconnected controller comes to rest rather than
             * carrying on by itself. */
            _extrapolatedTicks++;
            return _extrapolatedTicks > _maxExtrapolationTicks ? outOfInput : lastCreatedInput;
        }
    }
}
