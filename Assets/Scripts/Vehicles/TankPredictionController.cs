using FishNet.Managing.Timing;
using FishNet.Object;
using FishNet.Object.Prediction;
using FishNet.Serializing;
using FishNet.Transporting;
using FishNet.Utility.Template;
using UnityEngine;
using UnityEngine.InputSystem;

namespace TankPrediction
{
    /// <summary>
    /// Client-side predicted tracked vehicle built on FishNet prediction v2.
    ///
    /// The hull is a single Rigidbody. All ground interaction comes from
    /// <see cref="DeterministicWheel"/> ray/sphere casts resolved fresh every tick, so a
    /// replayed tick reproduces the original tick exactly. The only simulation state that
    /// survives between ticks is the rigidbody itself plus two track speeds -- and all of it
    /// is reconciled, which is what keeps the owner from fighting the server and keeps
    /// spectators from drifting.
    /// </summary>
    [RequireComponent(typeof(Rigidbody))]
    public class TankPredictionController : TickNetworkBehaviour
    {
        #region Types.
        public struct TankInputData : IReplicateData
        {
            /// <summary>
            /// Forward/reverse, -1 to 1.
            /// </summary>
            public float Throttle;
            /// <summary>
            /// Differential steering, -1 to 1. Applied even at zero throttle for neutral pivots.
            /// </summary>
            public float Steer;
            /// <summary>
            /// True to lock the tracks.
            /// </summary>
            public bool Brake;

            private uint _tick;

            public void Dispose() { }
            public uint GetTick() => _tick;
            public void SetTick(uint value) => _tick = value;
        }

        public struct TankReconcileData : IReconcileData
        {
            public PredictionRigidbody Hull;
            public float LeftTrackSpeed;
            public float RightTrackSpeed;

            private uint _tick;

            public TankReconcileData(PredictionRigidbody hull, float leftTrackSpeed, float rightTrackSpeed)
            {
                Hull = hull;
                LeftTrackSpeed = leftTrackSpeed;
                RightTrackSpeed = rightTrackSpeed;

                _tick = 0;
            }

            // PredictionRigidbody is pooled by FishNet; nothing to release here.
            public void Dispose() { }
            public uint GetTick() => _tick;
            public void SetTick(uint value) => _tick = value;
        }

        #endregion

        #region Serialized.
        [Header("Wheels")]
        [Tooltip("All road wheels. These must be children of this rigidbody, not of the graphical object.")]
        [SerializeField]
        private DeterministicWheel[] _wheels = new DeterministicWheel[0];
        [Tooltip("Layers the wheels treat as drivable ground.")]
        [SerializeField]
        private LayerMask _groundMask = ~0;

        [Header("Hull")]
        [Tooltip("Center of mass offset in local space. Pull this down and slightly back so the tank resists tipping.")]
        [SerializeField]
        private Vector3 _centerOfMassOffset = new(0f, -0.5f, 0f);
        [Tooltip("Extra downward acceleration beyond gravity, in m/s^2. Keeps the tank planted over crests without making it feel heavy.")]
        [SerializeField]
        private float _extraGravity = 6f;
        [Tooltip("Angular damping applied while fully airborne, to stop uncontrolled tumbling.")]
        [SerializeField]
        private float _airborneAngularDamping = 1.5f;

        [Header("Ground Safety")]
        [Tooltip("Penetration depth, in meters, that must be exceeded before the hull is lifted out directly. Below this the bump stop handles it. Set to 0 to disable the hard lift entirely.")]
        [SerializeField]
        private float _depenetrationThreshold = 0.08f;
        [Tooltip("Maximum hard lift applied per tick, in meters. Keeps recovery from looking like a teleport.")]
        [SerializeField]
        private float _maxDepenetrationPerTick = 0.25f;
        [Tooltip("True to auto-derive every wheel's spring and damper from hull mass on start. Strongly recommended -- under-strength springs are the usual reason a tank sinks.")]
        [SerializeField]
        private bool _autoCalibrateSuspension = true;
        [Tooltip("Resting suspension compression when calibrating. 0.35 leaves most of the travel available for bumps.")]
        [Range(0.1f, 0.8f)]
        [SerializeField]
        private float _targetRestCompression = 0.35f;
        [Tooltip("Damping ratio when calibrating. 1 is critically damped; lower is bouncier.")]
        [Range(0.2f, 1.5f)]
        [SerializeField]
        private float _suspensionDampingRatio = 0.7f;

        [Header("Drive")]
        [Tooltip("Maximum track surface speed, meters/second.")]
        [SerializeField]
        private float _maxSpeed = 12f;
        [Tooltip("Maximum reverse track speed as a fraction of max speed.")]
        [Range(0.1f, 1f)]
        [SerializeField]
        private float _reverseSpeedFactor = 0.5f;
        [Tooltip("Flip steering while reversing, like a car: right swings the back of the tank to the right. Off is true tank steering, where right always turns the nose right. Pivoting on the spot is the same either way.")]
        [SerializeField]
        private bool _carStyleReverseSteering = true;
        [Tooltip("How fast track speed spools up, meters/second^2. Lower feels heavier.")]
        [SerializeField]
        private float _trackAcceleration = 14f;
        [Tooltip("How fast track speed spools down when braking or reversing direction, meters/second^2.")]
        [SerializeField]
        private float _trackDeceleration = 26f;
        [Tooltip("How fast track speed spools down when you just let go of the throttle, meters/second^2. Keep it below what the tracks can grip (roughly Friction Coefficient x gravity) so they roll with the ground instead of skidding, which is what lets you steer while slowing down.")]
        [SerializeField]
        private float _coastDeceleration = 6f;
        [Tooltip("How far track speed may run ahead of the hull's own speed, meters/second. Stops tracks winding up to full speed while the tank is held back (steep climb, wall) and then flinging it forward when they bite. Lower is gentler at crests; too low softens acceleration.")]
        [SerializeField]
        [Min(0.1f)]
        private float _maxTrackSlip = 1.5f;
        [Tooltip("Track speed applied for a full-lock neutral pivot, meters/second.")]
        [SerializeField]
        private float _pivotSpeed = 5f;

        [Header("Traction")]
        [Tooltip("Peak force one track can put down per wheel, Newtons. Models engine and track limits, before grip is considered.")]
        [SerializeField]
        private float _maxTrackForcePerWheel = 30000f;
        [Tooltip("Coulomb friction coefficient. Total grip per wheel is this times the suspension normal force.")]
        [SerializeField]
        private float _frictionCoefficient = 1.3f;
        [Tooltip("How aggressively a wheel drives its contact patch to the track speed. 1 corrects fully in one tick; lower reduces ringing.")]
        [Range(0.05f, 1f)]
        [SerializeField]
        private float _tractionResponse = 0.9f;
        [Tooltip("Sideways grip in a powerslide (fast and turning), as a fraction of forward grip. Lower drifts more. Reached at Drift Full Speed with full steering; otherwise grip is Traction Grip.")]
        [SerializeField]
        [Range(0.05f, 1f)]
        private float _lateralGrip = 0.75f;
        [Tooltip("Sideways grip whenever the tank is not powersliding (driving straight, slow, pivoting, on hills), as a fraction of forward grip.")]
        [SerializeField]
        [Range(0.05f, 1.5f)]
        private float _lateralGripSlow = 0.75f;
        [Tooltip("Forward speed, m/s, below which turning never powerslides. Drift eases in above it.")]
        [SerializeField]
        [Min(0f)]
        private float _driftStartSpeed = 4f;
        [Tooltip("Forward speed, m/s, at and above which a full turn is a full powerslide.")]
        [SerializeField]
        [Min(0.1f)]
        private float _driftFullSpeed = 9f;
        [Tooltip("Grip while a track patch is sliding, as a fraction of its grip while holding. Real friction drops once something slides, so below 1 a slide carries on once it starts: that is what lets the tank drift. 1 = no difference.")]
        [SerializeField]
        [Range(0.1f, 1f)]
        private float _slidingGrip = 0.6f;
        [Tooltip("Slip speed, m/s, at which a patch counts as fully sliding and has only Sliding Grip. It eases in from half this speed so grip doesn't snap.")]
        [SerializeField]
        [Min(0.1f)]
        private float _slideSpeed = 2f;
        [Tooltip("Largest drift angle, degrees between where the hull points and where it is going, a turn at speed builds to before steering is held back to what grip can follow. Without a limit a full turn at speed slides wider and faster forever.")]
        [SerializeField]
        [Range(0f, 60f)]
        private float _maxDriftAngle = 15f;
        [Tooltip("How quickly the drift angle is caught, per second. Higher snaps to Max Drift Angle; lower lets it overshoot and swing.")]
        [SerializeField]
        [Min(0f)]
        private float _driftCatchRate = 2f;
        [Tooltip("Friction solver passes per tick. Each pass lets wheels that still have grip pick up load that sliding wheels cannot carry. 6-10 is plenty.")]
        [SerializeField]
        [Range(1, 20)]
        private int _frictionIterations = 8;
        [Tooltip("Extra damping while a wheel is past full compression, as a multiple of its normal damping. Rubber bump stops soak up a hit rather than returning it, which is what stops a hard bump throwing the tank into the air.")]
        [SerializeField]
        [Min(1f)]
        private float _bumpStopDamping = 4f;
        [Tooltip("Fastest a wheel may push its corner of the hull away from the ground, meters/second. Every wheel force (spring, bump stop, recovery, anti-roll) is capped so it can stop the hull sinking but never throw it off the surface faster than this, however deep the wheel reads. This is what keeps a wheel caught in a wall, an edge or a bad cast from launching the tank.")]
        [SerializeField]
        [Min(0.1f)]
        private float _maxWheelPushSpeed = 0.5f;
        [Tooltip("Fastest Unity may push the hull collider out of the ground or a wall, meters/second. Unity's default of 10 turns any overlap into a launch.")]
        [SerializeField]
        [Min(0.1f)]
        private float _maxHullDepenetrationSpeed = 2f;

        [Tooltip("Anti-roll bar stiffness between paired left/right wheels, Newtons per unit of compression difference. 0 disables.")]
        [SerializeField]
        private float _antiRollStiffness = 12000f;
        [Tooltip("Push back on dynamic objects the wheels rest on, so the tank can sink a raft or shove debris instead of standing on it weightlessly. Only affects non-kinematic rigidbodies.")]
        [SerializeField]
        private bool _applyReactionForces = true;

        /// <summary>
        /// How much faster, metres/second, a wheel's load may push a movable body down than the
        /// wheel itself is moving: enough for a crate on the ground to carry the weight on it, not
        /// enough to ram a loose one through the ground. See GroundReaction.
        /// </summary>
        private const float GroundLoadAllowance = 2f;

        [Header("Smoothing")]
        [Tooltip("Visual suspension smoothing rate. Higher tracks the simulation more tightly, lower looks softer.")]
        [SerializeField]
        private float _visualSmoothing = 18f;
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
        #endregion

        #region Public.
        /// <summary>
        /// Surface speed of the left track, meters/second.
        /// </summary>
        public float LeftTrackSpeed => _leftTrackSpeed;
        /// <summary>
        /// Surface speed of the right track, meters/second.
        /// </summary>
        public float RightTrackSpeed => _rightTrackSpeed;
        /// <summary>
        /// Number of wheels currently touching ground.
        /// </summary>
        public int GroundedWheelCount => _groundedWheelCount;
        #endregion

        #region Private.
        /// <summary>
        /// Hull rigidbody wrapper. Every force goes through this so reconciliation stays authoritative.
        /// </summary>
        private PredictionRigidbody _prb = new();
        /// <summary>
        /// Ground contacts from the most recent simulated tick. Rebuilt from scratch each tick.
        /// </summary>
        private WheelContact[] _contacts;
        /// <summary>
        /// Suspension normal force per wheel, used to size the friction circle.
        /// </summary>
        private float[] _normalForces;
        /// <summary>Push, in Newtons along the wheel's suspension axis, each wheel may still add this tick before it would throw the hull off the ground.</summary>
        private float[] _pushHeadroom;
        /// <summary>
        /// Index pairs of opposing wheels for anti-roll. -1 when a wheel has no partner.
        /// </summary>
        private int[] _antiRollPartners;
        /// <summary>
        /// Per-wheel friction solver scratch. Rebuilt every tick, never reconciled.
        /// </summary>
        private FrictionRow[] _frictionRows;
        /// <summary>
        /// Every non-friction force queued on the hull this tick, and its torque about the centre of mass.
        /// The friction solver needs these to know what the wheels have to resist.
        /// </summary>
        private Vector3 _queuedForce;
        private Vector3 _queuedTorque;

        private int _groundedWheelCount;
        /// <summary>
        /// Distance between the left and right tracks, meters. Turns a track speed difference into the turn rate it asks for.
        /// </summary>
        private float _trackGauge = 3f;
        private float _deepestPenetration;
        private float _leftTrackSpeed;
        private float _rightTrackSpeed;


        /// <summary>
        /// Last input flagged as Created, reused while running ahead of known data.
        /// </summary>
        private TankInputData _lastCreatedInput;
        private uint _extrapolatedTicks;
        #endregion

        private void Awake()
        {
            Rigidbody rb = GetComponent<Rigidbody>();

            /* FishNet's prediction smoother owns the visual transform. Leaving Unity's own
             * rigidbody interpolation on would apply a second, conflicting offset and show
             * up as low frequency wobble that is very easy to misdiagnose as a physics bug. */
            rb.interpolation = RigidbodyInterpolation.None;
            rb.centerOfMass = _centerOfMassOffset;

            /* FishNet's default AutoPackType.Packed compresses the hull quaternion to 32 bits
             * (smallest-three, 10 bits per axis), quantizing rotation to roughly 0.16 degrees.
             * That error is re-applied on EVERY reconcile, so even a perfectly predicted
             * client is nudged to a slightly different rotation each tick -- visible as
             * continuous rotational micro-jitter. The host never serializes its own state,
             * which is why this only ever shows up on clients. Position is already sent as
             * full floats, which is why the artifact is purely rotational. */
            _prb.Initialize(rb, _highPrecisionRotation ? AutoPackType.Unpacked : AutoPackType.Packed);

            BuildWheelBodies(rb);

            _contacts = new WheelContact[_wheels.Length];
            _normalForces = new float[_wheels.Length];
            _pushHeadroom = new float[_wheels.Length];
            rb.maxDepenetrationVelocity = _maxHullDepenetrationSpeed;
            _frictionRows = new FrictionRow[_wheels.Length];

            // Wheels must never mistake the tank's own colliders for ground.
            for (int i = 0; i < _wheels.Length; i++)
            {
                if (_wheels[i] != null)
                    _wheels[i].SetIgnoredBody(rb);
            }

            BuildAntiRollPairs();
            MeasureTrackGauge();

            if (_autoCalibrateSuspension)
                CalibrateSuspension();
            else
                ValidateSuspensionCapacity();
        }

        public override void OnStartNetwork()
        {
            // Tick drives the simulation, PostTick builds the reconcile, LateUpdate handles visuals.
            SetTickCallbacks(TickCallback.Tick | TickCallback.PostTick | TickCallback.LateUpdate);
        }

        /// <summary>
        /// Catches authoring mistakes that are extremely hard to diagnose once running.
        /// </summary>
        protected override void OnValidate()
        {
            // NetworkBehaviour.OnValidate auto-adds the NetworkObject; skipping it would break that.
            base.OnValidate();

#if UNITY_EDITOR
            if (Application.isPlaying || _wheels == null)
                return;

            Transform graphical = TryGetComponent(out NetworkObject nob) ? nob.GetGraphicalObject() : null;
            int leftCount = 0;
            int rightCount = 0;

            for (int i = 0; i < _wheels.Length; i++)
            {
                DeterministicWheel wheel = _wheels[i];
                if (wheel == null)
                    continue;

                if (wheel.Side == TrackSide.Left)
                    leftCount++;
                else
                    rightCount++;

                /* A wheel parented under the graphical object casts from a transform that
                 * prediction smoothing moves every frame, feeding smoothing error back into
                 * the physics. The result is a tank that drives subtly wrong in a way that
                 * looks like a tuning problem, so it is worth catching at author time. */
                if (graphical != null && wheel.transform.IsChildOf(graphical))
                {
                    Debug.LogError(
                        $"[{name}] Wheel '{wheel.name}' is under the graphical object. Move it under the rigidbody root " +
                        $"and assign its mesh to the wheel's Visual field instead.", this);
                }
                else if (!wheel.transform.IsChildOf(transform))
                {
                    Debug.LogWarning($"[{name}] Wheel '{wheel.name}' is not a child of this tank; its casts will not follow the hull.", this);
                }
            }

            // Anti-roll pairs across sides, so a lopsided count leaves wheels unpaired.
            if (_antiRollStiffness > 0f && leftCount != rightCount)
                Debug.LogWarning($"[{name}] {leftCount} left wheels vs {rightCount} right; unmatched wheels get no anti-roll.", this);
#endif
        }

        #region Setup.
        /// <summary>
        /// Derives spring and damper for every wheel from hull mass, so the suspension can
        /// always hold the tank up regardless of how mass or wheel count were authored.
        /// </summary>
        [ContextMenu("Calibrate Suspension From Mass")]
        public void CalibrateSuspension()
        {
            Rigidbody rb = GetComponent<Rigidbody>();
            int validWheels = CountValidWheels();

            if (validWheels == 0)
            {
                Debug.LogWarning($"[{name}] No wheels assigned; suspension not calibrated.", this);
                return;
            }

            /* Sizing from mass rather than from hand-tuned constants removes the most common
             * failure: springs too weak to carry the hull, so the tank rests bottomed out with
             * no travel left and drops through the first bump it hits. */
            float gravity = Mathf.Abs(Physics.gravity.y) + _extraGravity;
            float massPerWheel = rb.mass / validWheels;

            for (int i = 0; i < _wheels.Length; i++)
            {
                if (_wheels[i] != null)
                    _wheels[i].Calibrate(massPerWheel, gravity, _targetRestCompression, _suspensionDampingRatio);
            }
        }

        /// <summary>
        /// Warns if hand-tuned springs cannot hold the hull up.
        /// </summary>
        private void ValidateSuspensionCapacity()
        {
            Rigidbody rb = GetComponent<Rigidbody>();
            int validWheels = CountValidWheels();
            if (validWheels == 0)
                return;

            float capacity = 0f;
            for (int i = 0; i < _wheels.Length; i++)
            {
                if (_wheels[i] != null)
                    capacity += _wheels[i].SpringStrength;
            }

            float required = rb.mass * (Mathf.Abs(Physics.gravity.y) + _extraGravity);

            // Compare against capacity at the target rest compression, not at full compression.
            if (capacity * _targetRestCompression < required)
            {
                float recommended = required / (validWheels * _targetRestCompression);
                Debug.LogWarning(
                    $"[{name}] Suspension is too weak for this hull and the tank will ride bottomed out. " +
                    $"Set each wheel's Spring Strength to about {recommended:F0}, or enable Auto Calibrate Suspension.", this);
            }
        }

        private int CountValidWheels()
        {
            int count = 0;
            for (int i = 0; i < _wheels.Length; i++)
            {
                if (_wheels[i] != null)
                    count++;
            }
            return count;
        }

        /// <summary>
        /// Measures the distance between the tracks from where the wheels sit.
        /// </summary>
        private void BuildWheelBodies(Rigidbody rb)
        {
            /* Adding colliders makes Unity recompute the inertia tensor, and they move with
             * the suspension every tick. Freeze it as authored so neither changes how the
             * vehicle turns or rolls. */
            Vector3 inertia = rb.inertiaTensor;
            Quaternion inertiaRotation = rb.inertiaTensorRotation;

            for (int i = 0; i < _wheels.Length; i++)
            {
                if (_wheels[i] != null)
                    _wheels[i].CreateBody(rb);
            }

            rb.inertiaTensor = inertia;
            rb.inertiaTensorRotation = inertiaRotation;
        }

        private void MeasureTrackGauge()
        {
            float left = 0f, right = 0f;
            int leftCount = 0, rightCount = 0;
            foreach (DeterministicWheel wheel in _wheels)
            {
                if (wheel == null)
                    continue;
                float x = transform.InverseTransformPoint(wheel.transform.position).x;
                if (wheel.Side == TrackSide.Left)
                {
                    left += x;
                    leftCount++;
                }
                else
                {
                    right += x;
                    rightCount++;
                }
            }

            if (leftCount > 0 && rightCount > 0)
                _trackGauge = Mathf.Max(0.1f, Mathf.Abs(right / rightCount - left / leftCount));
        }

        /// <summary>
        /// Pairs each right wheel with the left wheel on the same axle, so anti-roll acts across
        /// the hull rather than between unrelated wheels.
        /// </summary>
        private void BuildAntiRollPairs()
        {
            _antiRollPartners = new int[_wheels.Length];
            for (int i = 0; i < _antiRollPartners.Length; i++)
                _antiRollPartners[i] = -1;

            /* Pairing is by position along the hull, not by array order. Zipping the arrays
             * together looks simpler but fails silently the moment wheels are assigned out of
             * order or the sides have unequal counts -- you get an anti-roll bar connecting
             * the front-left to the rear-right and no error anywhere. Matching on local Z is
             * order-independent and deterministic, since it reads authored transforms that are
             * identical on every machine. */
            for (int i = 0; i < _wheels.Length; i++)
            {
                if (_wheels[i] == null || _wheels[i].Side != TrackSide.Right)
                    continue;

                float rightZ = transform.InverseTransformPoint(_wheels[i].transform.position).z;
                int bestIndex = -1;
                float bestDistance = float.MaxValue;

                for (int j = 0; j < _wheels.Length; j++)
                {
                    // Already claimed by a nearer right wheel.
                    if (_wheels[j] == null || _wheels[j].Side != TrackSide.Left || _antiRollPartners[j] != -1)
                        continue;

                    float distance = Mathf.Abs(transform.InverseTransformPoint(_wheels[j].transform.position).z - rightZ);
                    if (distance < bestDistance)
                    {
                        bestDistance = distance;
                        bestIndex = j;
                    }
                }

                if (bestIndex < 0)
                    continue;

                _antiRollPartners[i] = bestIndex;
                _antiRollPartners[bestIndex] = i;
            }
        }
        #endregion

        #region Tick loop.
        protected override void TimeManager_OnTick() => RunTank(BuildInput());

        protected override void TimeManager_OnPostTick() => CreateReconcile();

        /// <summary>
        /// Samples input for this tick. Only the controller builds real data.
        /// </summary>
        private TankInputData BuildInput()
        {
            // IsController covers both the owning client and a server-owned (AI) tank.
            Keyboard kb = Keyboard.current;
            if (!IsController || kb == null)
                return default;

            float throttle = 0f;
            if (kb.wKey.isPressed || kb.upArrowKey.isPressed)
                throttle += 1f;
            if (kb.sKey.isPressed || kb.downArrowKey.isPressed)
                throttle -= 1f;

            float steer = 0f;
            if (kb.dKey.isPressed || kb.rightArrowKey.isPressed)
                steer += 1f;
            if (kb.aKey.isPressed || kb.leftArrowKey.isPressed)
                steer -= 1f;

            return new TankInputData { Throttle = throttle, Steer = steer, Brake = kb.spaceKey.isPressed };
        }

        public override void CreateReconcile()
        {
            /* Built by both server and client every tick. The client uses its own copy as a
             * fallback when a server state is dropped, which is what stops a lost packet
             * from showing up as a visible hitch.
             *
             * Skipping sends on the server is the single biggest lever on replay cost. Every
             * reconcile the client receives forces it to replay every tick since that state,
             * re-running all the wheel casts each time. Halving the send rate halves that
             * work and the bandwidth with it. The client keeps building its own state every
             * tick regardless -- that part is nearly free and preserves the dropped-packet
             * fallback. */
            if (IsServerStarted && _serverReconcileInterval > 1 && TimeManager.LocalTick % _serverReconcileInterval != 0)
                return;

            ReconcileTank(new TankReconcileData(_prb, _leftTrackSpeed, _rightTrackSpeed));
        }

        [Replicate]
        private void RunTank(TankInputData d, ReplicateState state = ReplicateState.Invalid, Channel channel = Channel.Unreliable)
        {
            float dt = (float)TimeManager.TickDelta;

            d = ResolveInput(d, state);

            UpdateTrackSpeeds(d, dt);
            ApplyWheelForces(d, dt, state);
            ApplyHullForces();
            ApplyDepenetration();

            // Flush every queued force into the rigidbody for this tick.
            _prb.Simulate();
        }

        [Reconcile]
        private void ReconcileTank(TankReconcileData rd, Channel channel = Channel.Unreliable)
        {
            _leftTrackSpeed = rd.LeftTrackSpeed;
            _rightTrackSpeed = rd.RightTrackSpeed;
            _prb.Reconcile(rd.Hull);
        }

        /// <summary>
        /// Supplies input for ticks that FishNet had no data for.
        /// </summary>
        private TankInputData ResolveInput(TankInputData d, ReplicateState state)
        {
            if (state.ContainsCreated())
            {
                _lastCreatedInput = d;
                _extrapolatedTicks = 0;
                return d;
            }

            /* This tick is running ahead of known input: either a spectator between packets
             * or the owner predicting past the server. Holding the last input keeps the tank
             * rolling smoothly instead of stuttering to a halt every time a packet is late.
             * It is capped so a genuinely disconnected controller coasts down rather than
             * driving off on its own. */
            _extrapolatedTicks++;
            return _extrapolatedTicks > _maxExtrapolationTicks ? default : _lastCreatedInput;
        }
        #endregion

        #region Simulation.
        /// <summary>
        /// Converts throttle and steer into per-track surface speeds.
        /// </summary>
        private void UpdateTrackSpeeds(TankInputData d, float dt)
        {
            float targetLeft = 0f;
            float targetRight = 0f;

            if (!d.Brake)
            {
                float throttle = Mathf.Clamp(d.Throttle, -1f, 1f);
                float steer = Mathf.Clamp(d.Steer, -1f, 1f);
                if (_carStyleReverseSteering && throttle < -0.01f)
                    steer = -steer;

                float speedLimit = throttle >= 0f ? _maxSpeed : _maxSpeed * _reverseSpeedFactor;

                /* Differential steering: one track speeds up while the other slows. With no
                 * throttle the tracks counter-rotate, which is what produces a neutral pivot
                 * and is the whole reason a tank feels like a tank rather than a car.
                 *
                 * The turn rate comes from the speed difference between the tracks, so using
                 * the same difference whether moving or not makes turning on the move exactly
                 * as fast as pivoting. */
                float cruise = throttle * speedLimit;
                targetLeft = cruise + steer * _pivotSpeed;
                targetRight = cruise - steer * _pivotSpeed;

                /* At full speed the outer track would need to go faster than the limit. Slow
                 * both tracks by the excess rather than scaling them, which keeps the
                 * difference and so the turn rate, at the cost of a little forward speed. */
                float excess = Mathf.Max(Mathf.Abs(targetLeft), Mathf.Abs(targetRight)) - speedLimit;
                if (excess > 0f && Mathf.Abs(throttle) >= 0.01f)
                {
                    float shift = Mathf.Sign(throttle) * excess;
                    targetLeft -= shift;
                    targetRight -= shift;
                }
            }

            float accelRate = _trackAcceleration;

            /* Spool forward speed and steering separately rather than each track on its own.
             * Spooled per track, letting go of the throttle and steering at speed slows both
             * tracks at the same rate, so their difference -- the turn -- stays near zero until
             * the inner track reaches its target, and the tank seems to wait until it has
             * nearly stopped before it pivots. Split this way, the turn comes in straight away
             * while the tank coasts down. */
            float drive = (_leftTrackSpeed + _rightTrackSpeed) * 0.5f;
            float turn = (_leftTrackSpeed - _rightTrackSpeed) * 0.5f;
            float targetDrive = (targetLeft + targetRight) * 0.5f;
            float targetTurn = (targetLeft - targetRight) * 0.5f;

            /* Letting go of the throttle coasts rather than brakes. Spooling the tracks down
             * faster than the hull can slow makes every track skid at its braking limit with
             * the same force on both sides, which leaves nothing to steer with: the tank
             * ploughs straight on until it stops. Braking and reversing still bite hard. */
            bool coasting = !d.Brake && Mathf.Abs(d.Throttle) < 0.01f;
            float driveRate = Mathf.Abs(targetDrive) > Mathf.Abs(drive) ? accelRate
                : coasting ? _coastDeceleration : _trackDeceleration;
            float turnRate = Mathf.Abs(targetTurn) > Mathf.Abs(turn) ? accelRate : _trackDeceleration;
            drive = Mathf.MoveTowards(drive, targetDrive, driveRate * dt);
            turn = Mathf.MoveTowards(turn, targetTurn, turnRate * dt);

            /* The tracks are driven through the ground, so they cannot run far ahead of the hull.
             * Track speed here is not slowed by load, so a tank held back on a steep climb or
             * against a wall would otherwise spool its tracks to full speed while barely moving,
             * then dump all of it into the hull the moment they bite again -- cresting a slope
             * at walking pace and leaving at full speed. Capping how far drive leads the hull
             * keeps the push at full grip (any slip already gives that) without the stored
             * speed. Only the spinning-ahead direction is capped: braking still bites hard. */
            float hullForward = Vector3.Dot(_prb.Rigidbody.linearVelocity, transform.forward);
            if (drive > 0f)
                drive = Mathf.Min(drive, Mathf.Max(hullForward, 0f) + _maxTrackSlip);
            else if (drive < 0f)
                drive = Mathf.Max(drive, Mathf.Min(hullForward, 0f) - _maxTrackSlip);

            _leftTrackSpeed = drive + turn;
            _rightTrackSpeed = drive - turn;
        }

        /// <summary>
        /// Casts every wheel, then applies suspension, anti-roll and tire friction.
        /// </summary>
        private void ApplyWheelForces(TankInputData d, float dt, ReplicateState state)
        {
            Rigidbody rb = _prb.Rigidbody;

            /* Reaction forces are applied only outside a replay.
             *
             * The bodies we push are not part of our reconciliation -- FishNet rewinds this
             * tank, not the crate under its tracks. A reconcile replays several ticks in a
             * single frame, so pushing during a replay would apply the same shove three or
             * four times over and fling whatever we are standing on. Applying once, on the
             * tick's first genuine execution, keeps the impulse physically correct. */
            bool applyReactions = _applyReactionForces && !state.ContainsReplayed();

            /* Pass 1: query all wheels before touching the rigidbody. Every wheel must see
             * the same velocity snapshot, otherwise force application order would change the
             * result and reconciliation would no longer be deterministic. */
            _groundedWheelCount = 0;
            _deepestPenetration = 0f;

            for (int i = 0; i < _wheels.Length; i++)
            {
                DeterministicWheel wheel = _wheels[i];
                _normalForces[i] = 0f;
                _pushHeadroom[i] = 0f;

                if (wheel == null)
                {
                    _contacts[i] = default;
                    continue;
                }

                /* Give the cast enough headroom to cover the distance this wheel travels in
                 * one tick. Without this, ground that rises faster than suspension travel
                 * within a single tick is simply missed -- at 12 m/s on a 30 Hz tick that is
                 * 0.4 m of motion against 0.35 m of travel, so it happens constantly on
                 * anything but flat ground. */
                Vector3 anchorVelocity = rb.GetPointVelocity(wheel.transform.position);
                float closingSpeed = Mathf.Max(0f, -Vector3.Dot(anchorVelocity, wheel.transform.up));

                if (wheel.CastGround(_groundMask, closingSpeed * dt, out _contacts[i]))
                {
                    _groundedWheelCount++;
                    _deepestPenetration = Mathf.Max(_deepestPenetration, _contacts[i].Penetration * _contacts[i].Support);
                }

                // The wheel's solid body follows its hub, so it sits just clear of whatever the suspension is resting on.
                wheel.PlaceBody(_contacts[i]);
            }

            /* Start the record of what friction must resist with the forces Unity and
             * ApplyHullForces add this tick. Suspension and anti-roll are added as they queue. */
            _queuedForce = (rb.useGravity ? Physics.gravity * rb.mass : Vector3.zero) + Vector3.down * (_extraGravity * rb.mass);
            _queuedTorque = Vector3.zero;

            if (_groundedWheelCount == 0)
                return;

            float loadPerWheel = rb.mass / _groundedWheelCount;

            float invMass = 1f / rb.mass;
            Vector3 com = rb.worldCenterOfMass;
            Quaternion inertiaRotation = rb.rotation * rb.inertiaTensorRotation;
            Quaternion inverseInertiaRotation = Quaternion.Inverse(inertiaRotation);
            Vector3 inertia = rb.inertiaTensor;
            Vector3 invInertia = new(
                inertia.x > 0f ? 1f / inertia.x : 0f,
                inertia.y > 0f ? 1f / inertia.y : 0f,
                inertia.z > 0f ? 1f / inertia.z : 0f);

            // Pass 2: suspension. Spring pushes out of compression, damper opposes hub velocity.
            for (int i = 0; i < _wheels.Length; i++)
            {
                DeterministicWheel wheel = _wheels[i];
                if (wheel == null || !_contacts[i].Grounded)
                    continue;

                Vector3 up = wheel.transform.up;
                WheelContact contact = _contacts[i];

                // Includes bump stop stiffening once compression passes 1.
                float springForce = wheel.GetSpringForce(contact.Compression);

                /* Damping is taken from the rigidbody's velocity at the hub rather than from
                 * the change in compression between ticks. That keeps the wheel stateless --
                 * there is no previous-frame value to store, serialize or reconcile -- and it
                 * is also the more correct reading, since it accounts for the ground moving. */
                float suspensionVelocity = Vector3.Dot(rb.GetPointVelocity(contact.HubPosition), up);

                // Past full compression the wheel is on its bump stop, which absorbs far more than the damper.
                float damping = wheel.DamperStrength * (contact.Compression > 1f ? _bumpStopDamping : 1f);

                /* Suspension can push but never pull. Ground tilted far from the suspension axis, as
                 * when the tank is tipping onto its side, carries only part of it: the rest is the
                 * track side or hull on the ground, which the hull collider takes. */
                float normalForce = Mathf.Max(0f, springForce - suspensionVelocity * damping) * contact.Support;

                /* The spring only pushes along the suspension axis, but the ground pushes along its
                 * own normal, through the wheel's centre. On flat ground the two agree. Rolling into
                 * an edge they do not: the edge also pushes the wheel backwards, and the suspension
                 * arm, rigid in that direction, passes that to the hull. Without it a kerb could only
                 * ever lift the tank, never slow it, and all of the impact went into throwing it up. */
                float alongUp = Vector3.Dot(contact.Normal, up);
                Vector3 edgePush = alongUp < 0.999f ? contact.Normal / Mathf.Max(alongUp, 0.5f) - up : Vector3.zero;

                /* Penetration recovery. Spring force alone is a second-order response: it
                 * still lets the wheel keep moving down for several ticks before reversing,
                 * and each of those ticks digs deeper. Cancelling the inward velocity
                 * directly makes intrusion strictly non-worsening, which is what turns a
                 * sink-through into a bounce-out. Scaled by this wheel's mass share so the
                 * grounded wheels together remove exactly one full correction. */
                float recovery = contact.Penetration > 0f && suspensionVelocity < 0f
                    ? -suspensionVelocity * loadPerWheel * contact.Support / dt
                    : 0f;

                /* Cap the push as a contact would, not a spring. A spring's force grows with how
                 * deep the wheel reads, and a wheel can read anything: caught in a wall face, cast
                 * from inside an edge, or bottomed out on a landing. Uncapped, any of those is
                 * hundreds of kilonewtons on one corner and the tank goes into orbit. So whatever
                 * the spring asks for, this wheel may only push hard enough to stop its corner
                 * moving into the ground plus Max Wheel Push Speed away from it -- the impulse
                 * that changes the speed of the hull at this point, rotation included, by that
                 * much. The mass is shared between grounded wheels so they cannot each claim the
                 * whole hull. Ordinary support needs a small fraction of this, so the cap only
                 * ever bites on the spikes. */
                Vector3 groundVelocity = contact.Body != null ? contact.Body.GetPointVelocity(contact.Point) : Vector3.zero;
                float separating = Vector3.Dot(rb.GetPointVelocity(contact.HubPosition) - groundVelocity, contact.Normal);
                Vector3 arm = contact.HubPosition - com;
                Vector3 spin = inertiaRotation * Vector3.Scale(invInertia, inverseInertiaRotation * Vector3.Cross(arm, contact.Normal));
                float pointMass = 1f / (invMass + Vector3.Dot(Vector3.Cross(spin, arm), contact.Normal));
                float maxPush = Mathf.Min(pointMass, loadPerWheel) * Mathf.Max(0f, _maxWheelPushSpeed - separating) / dt;

                // Every Newton along the suspension axis lands this much along the ground normal.
                float perNewton = Mathf.Max(0.1f, Vector3.Dot(up + edgePush, contact.Normal));
                float recoveryAlongNormal = recovery * Mathf.Max(0f, alongUp);
                if (recoveryAlongNormal > maxPush)
                {
                    recovery *= maxPush / recoveryAlongNormal;
                    recoveryAlongNormal = maxPush;
                }
                normalForce = Mathf.Min(normalForce, (maxPush - recoveryAlongNormal) / perNewton);
                _normalForces[i] = normalForce;
                _pushHeadroom[i] = Mathf.Max(0f, (maxPush - recoveryAlongNormal) / perNewton - normalForce);

                QueueForceAtPosition(up * normalForce, contact.HubPosition);
                if (normalForce > 0f && edgePush != Vector3.zero)
                    QueueForceAtPosition(edgePush * normalForce, contact.HubPosition);

                // Equal and opposite: whatever holds us up gets pressed down by our weight.
                if (applyReactions)
                    GroundReaction.Push(contact.Body, contact.Point, up * -normalForce, rb.GetPointVelocity(contact.Point), dt, GroundLoadAllowance);

                if (recovery > 0f)
                    QueueForceAtPosition(up * recovery, contact.HubPosition);
            }

            // Pass 3: anti-roll. Transfers load across paired wheels to resist body roll.
            if (_antiRollStiffness > 0f)
                ApplyAntiRoll();

            // Pass 4: track friction at the contact patches, solved for all wheels together.
            SolveFriction(rb, d.Brake, dt, applyReactions);
        }

        /// <summary>
        /// Queues a force on the hull and records it for the friction solver.
        /// </summary>
        private void QueueForceAtPosition(Vector3 force, Vector3 point)
        {
            _prb.AddForceAtPosition(force, point, ForceMode.Force);
            _queuedForce += force;
            _queuedTorque += Vector3.Cross(point - _prb.Rigidbody.worldCenterOfMass, force);
        }

        /// <summary>
        /// Transfers suspension load between paired wheels to resist roll.
        /// </summary>
        private void ApplyAntiRoll()
        {
            for (int i = 0; i < _wheels.Length; i++)
            {
                int partner = _antiRollPartners[i];

                // Each pair is handled once, from the lower index.
                if (partner <= i)
                    continue;

                DeterministicWheel a = _wheels[i];
                DeterministicWheel b = _wheels[partner];
                if (a == null || b == null)
                    continue;

                WheelContact ca = _contacts[i];
                WheelContact cb = _contacts[partner];

                /* An anti-roll bar moves load from the less compressed wheel to the more compressed
                 * one: it pushes the hull up on the side that is sinking and lets it down on the
                 * side that is rising, which is what resists roll. It works through the ground,
                 * so it needs both wheels down, and it can move no more load than the lighter
                 * wheel has, or it would be pulling that wheel into the ground. */
                if (!ca.Grounded || !cb.Grounded)
                    continue;

                float transfer = (ca.Compression * ca.Support - cb.Compression * cb.Support) * _antiRollStiffness;
                if (Mathf.Abs(transfer) < 0.0001f)
                    continue;

                // Positive: load goes to a. The loaded wheel's push is capped like its spring, so the bar can never throw that corner up.
                int loaded = transfer > 0f ? i : partner;
                int unloaded = transfer > 0f ? partner : i;
                float amount = Mathf.Min(Mathf.Abs(transfer), _pushHeadroom[loaded], _normalForces[unloaded]);
                if (amount <= 0f)
                    continue;

                QueueForceAtPosition(_wheels[loaded].transform.up * amount, _contacts[loaded].HubPosition);
                QueueForceAtPosition(_wheels[unloaded].transform.up * -amount, _contacts[unloaded].HubPosition);
                // The tyres feel the moved load too: more grip on the loaded wheel, less on the other.
                _normalForces[loaded] += amount;
                _normalForces[unloaded] -= amount;
                _pushHeadroom[loaded] -= amount;
            }
        }

        /// <summary>
        /// One wheel's contact patch as the friction solver sees it.
        /// </summary>
        private struct FrictionRow
        {
            public bool Active;
            public WheelContact Contact;
            /// <summary>Where on the track this patch grips.</summary>
            public Vector3 Point;
            /// <summary>Ground normal at the patch.</summary>
            public Vector3 Normal;
            /// <summary>Contact point relative to the centre of mass.</summary>
            public Vector3 Arm;
            public Vector3 Forward;
            public Vector3 Right;
            /// <summary>Spin a unit impulse along each axis gives the hull: inverse inertia times (arm x axis).</summary>
            public Vector3 SpinForward;
            public Vector3 SpinRight;
            /// <summary>Effective mass of the hull at this point along each axis, rotation included.</summary>
            public float MassForward;
            public float MassRight;
            public float TargetSpeed;
            public float GripForward;
            public float GripRight;
            public float ImpulseForward;
            public float ImpulseRight;
            /// <summary>Velocity of the ground under the patch: zero on static ground, the body's own on a crate, a seesaw or another vehicle.</summary>
            public Vector3 GroundVelocity;
        }

        /// <summary>
        /// Solves drive, braking and grip for every grounded wheel together.
        /// </summary>
        private void SolveFriction(Rigidbody rb, bool braking, float dt, bool applyReactions)
        {
            /* Friction holds the whole hull, not each wheel on its own. In a pivot the end
             * wheels skid sideways at their grip limit and cannot hold the tank on a slope,
             * while the middle wheels barely slip and have grip to spare. Sizing every wheel
             * from a fixed share of the mass never lets the middle wheels take up what the end
             * wheels drop, which is why the tank used to slide downhill while pivoting.
             *
             * This is sequential impulses, the method PhysX uses for its own contacts. Predict
             * the hull's velocity at the end of the tick from every other force, then let each
             * wheel push on that prediction in turn, through the hull's real mass and inertia,
             * until each contact patch moves at track speed or runs out of grip. Wheels with
             * grip left hold the tank still, and sliding wheels stay capped by Coulomb friction,
             * so a slope too steep for the tracks still slides. The fixed wheel order and pass
             * count keep it deterministic for replays, and nothing carries over between ticks,
             * so there is nothing extra to reconcile. */
            float invMass = 1f / rb.mass;
            Vector3 com = rb.worldCenterOfMass;
            Quaternion inertiaRotation = rb.rotation * rb.inertiaTensorRotation;
            Quaternion inverseInertiaRotation = Quaternion.Inverse(inertiaRotation);
            Vector3 inertia = rb.inertiaTensor;
            Vector3 invInertia = new(
                inertia.x > 0f ? 1f / inertia.x : 0f,
                inertia.y > 0f ? 1f / inertia.y : 0f,
                inertia.z > 0f ? 1f / inertia.z : 0f);

            Vector3 ApplyInverseInertia(Vector3 v) => inertiaRotation * Vector3.Scale(invInertia, inverseInertiaRotation * v);

            /* Drift is a powerslide, and nothing else: only when the tank is going fast AND
             * turning do the tracks lose sideways grip and break loose. Driving straight at any
             * speed, crawling, pivoting, climbing or sitting on a hill, they have full traction.
             * Forward speed only, so sliding down a hill never counts as speed. The turn is read
             * from the track speed difference, which is already part of the reconciled state. */
            float forwardSpeed = Mathf.Abs(Vector3.Dot(rb.linearVelocity, transform.forward));
            float atSpeed = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(_driftStartSpeed, Mathf.Max(_driftStartSpeed + 0.01f, _driftFullSpeed), forwardSpeed));
            float turning = Mathf.Clamp01(Mathf.Abs(_leftTrackSpeed - _rightTrackSpeed) / Mathf.Max(0.01f, 2f * _pivotSpeed));
            float powerslide = atSpeed * turning;
            float lateralGrip = Mathf.Lerp(_lateralGripSlow, _lateralGrip, powerslide);

            /* A tank's turn rate is set by its tracks: the speed difference between them over the
             * gauge. Its path can only bend as fast as sideways grip allows, a = v * w. At speed the
             * steering can ask for more turn than grip follows -- at 11 m/s a 38 deg/s turn needs
             * 7.3 m/s^2 of sideways grip -- and then the hull keeps rotating at the full rate while
             * its path lags further behind every second: a slide that grows without end, with the
             * tracks driving it sideways faster and faster. Real steering gear has the same limit
             * built in: the faster the tank goes, the wider its turn.
             *
             * So at speed the track difference is held to the turn grip can sustain, plus a margin
             * while the slide is still small, so the tail still steps out. The margin closes as the
             * slide reaches Max Drift Angle, and goes negative past it, so a drift builds to that
             * angle and holds. Changes the reconciled track speeds from this tick's own state, so a
             * replay does the same. Pivots and slow turns are far below the limit. */
            float planarSpeed = Vector3.ProjectOnPlane(rb.linearVelocity, transform.up).magnitude;
            float trackTurn = (_leftTrackSpeed - _rightTrackSpeed) * 0.5f;
            if (_groundedWheelCount > 0 && Mathf.Abs(trackTurn) > 0.0001f)
            {
                float normalSum = 0f;
                for (int i = 0; i < _normalForces.Length; i++)
                    normalSum += _normalForces[i];
                float sidewaysAccel = _frictionCoefficient * normalSum * invMass * lateralGrip * Mathf.Lerp(1f, _slidingGrip, powerslide);
                float sustainable = sidewaysAccel / Mathf.Max(0.5f, planarSpeed);

                // How far the tail has already stepped out, toward the turn. Negative when sliding the other way.
                float forwardVelocity = Vector3.Dot(rb.linearVelocity, transform.forward);
                float sideVelocity = Vector3.Dot(rb.linearVelocity, transform.right);
                float slide = Mathf.Atan2(-sideVelocity * Mathf.Sign(trackTurn) * Mathf.Sign(forwardVelocity == 0f ? 1f : forwardVelocity), Mathf.Abs(forwardVelocity));
                float maxSlide = _maxDriftAngle * Mathf.Deg2Rad;
                float allowed = Mathf.Max(0f, sustainable + (maxSlide - slide) * _driftCatchRate);

                float maxTrackTurn = allowed * _trackGauge * 0.5f;
                if (Mathf.Abs(trackTurn) > maxTrackTurn)
                {
                    float drive = (_leftTrackSpeed + _rightTrackSpeed) * 0.5f;
                    trackTurn = Mathf.Sign(trackTurn) * maxTrackTurn;
                    _leftTrackSpeed = drive + trackTurn;
                    _rightTrackSpeed = drive - trackTurn;
                }
            }

            // The turn rate, radians/second, the track speed difference asks for. Left faster turns right.
            float commandedTurn = (_leftTrackSpeed - _rightTrackSpeed) / _trackGauge;

            // The velocity the hull would end this tick with if the tracks had no friction at all.
            Vector3 linear = rb.linearVelocity + _queuedForce * (invMass * dt);
            Vector3 angular = rb.angularVelocity + ApplyInverseInertia(_queuedTorque) * dt;

            // The most each wheel's stretch of track can push, whatever the grip.
            float driveLimit = _maxTrackForcePerWheel * dt;

            for (int i = 0; i < _wheels.Length; i++)
            {
                ref FrictionRow row = ref _frictionRows[i];
                row = default;

                DeterministicWheel wheel = _wheels[i];
                WheelContact contact = _contacts[i];
                if (wheel == null || !contact.Grounded || _normalForces[i] <= 0f)
                    continue;

                /* Build a contact-plane basis from the hull heading. Projecting onto the surface
                 * normal is what lets the tank climb slopes without the drive force trying to
                 * push it into or out of the ground. */
                Vector3 normal = contact.Normal;
                Vector3 forward = Vector3.ProjectOnPlane(transform.forward, normal);
                if (forward.sqrMagnitude < 1e-6f)
                {
                    // Hull is nose-on to the surface, e.g. against a near-vertical face. Fall back to the up axis.
                    forward = Vector3.ProjectOnPlane(transform.up, normal);
                    if (forward.sqrMagnitude < 1e-6f)
                        continue;
                }
                forward.Normalize();
                Vector3 right = Vector3.Cross(normal, forward);

                // Unpowered rollers carry load and resist sideslip but never drive.
                float targetSpeed = wheel.Powered && !braking
                    ? (wheel.Side == TrackSide.Left ? _leftTrackSpeed : _rightTrackSpeed)
                    : 0f;

                row.Active = true;
                row.Contact = contact;
                row.Point = contact.Point;
                row.GroundVelocity = GroundReaction.PointVelocity(contact.Body, contact.Point);
                row.Normal = normal;
                row.Arm = row.Point - com;
                row.Forward = forward;
                row.Right = right;
                row.SpinForward = ApplyInverseInertia(Vector3.Cross(row.Arm, row.Forward));
                row.SpinRight = ApplyInverseInertia(Vector3.Cross(row.Arm, row.Right));
                row.MassForward = 1f / (invMass + Vector3.Dot(Vector3.Cross(row.SpinForward, row.Arm), row.Forward));
                row.MassRight = 1f / (invMass + Vector3.Dot(Vector3.Cross(row.SpinRight, row.Arm), row.Right));
                row.TargetSpeed = targetSpeed;

                /* Static against kinetic friction: a patch already sliding has less grip than one
                 * holding. Read from how fast the patch was slipping against its track coming
                 * into the tick, so it needs no stored state, and eased in so grip doesn't snap
                 * at the threshold. Once a hard turn at speed breaks traction, the lower grip
                 * keeps it sliding until speed comes down: a drift. Only in a powerslide;
                 * anywhere else a sliding patch losing grip would let the tank slither down
                 * hills and lock slow pivots onto whichever patches happened to be holding. */
                Vector3 patchVelocity = rb.GetPointVelocity(row.Point) - row.GroundVelocity;
                Vector3 patchTurn = Vector3.Cross(normal * commandedTurn, row.Arm);
                float slip = new Vector2(Vector3.Dot(patchVelocity, row.Forward) - row.TargetSpeed, Vector3.Dot(patchVelocity - patchTurn, row.Right)).magnitude;
                float sliding = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(_slideSpeed * 0.5f, _slideSpeed, slip)) * powerslide;

                float grip = _frictionCoefficient * _normalForces[i] * dt * Mathf.Lerp(1f, _slidingGrip, sliding);
                row.GripForward = grip;
                row.GripRight = grip * lateralGrip;
            }


            for (int pass = 0; pass < _frictionIterations; pass++)
            {
                for (int i = 0; i < _frictionRows.Length; i++)
                {
                    ref FrictionRow row = ref _frictionRows[i];
                    if (!row.Active)
                        continue;

                    // Slip is against the ground under the track, which may be moving.
                    Vector3 pointVelocity = linear + Vector3.Cross(angular, row.Arm) - row.GroundVelocity;

                    /* Sideways slip is measured against the turn the tracks are asking for, about
                     * the hull's centre. A track touches the ground along its whole length and
                     * pivots about its middle, but the solver only sees five points per side:
                     * measured against no turn at all, sideways grip fought the pivot, whichever
                     * wheel happened to be holding became the pivot point, and on a slope the tank
                     * swung round a wheel 0.75 m off centre and walked downhill. Measured against
                     * the asked-for turn, a pivot costs no sideways grip, so every wheel holds the
                     * hull against the slope. Any turn the tracks are NOT asking for, such as
                     * landing unevenly after a jump with the tracks still running, is fought by the
                     * full sideways grip, like real tracks scrubbing against it. */
                    Vector3 yaw = row.Normal * commandedTurn;
                    float sideways = Vector3.Dot(pointVelocity - Vector3.Cross(yaw, row.Arm), row.Right);

                    // Total impulse that would bring this patch to track speed and stop it sliding sideways.
                    float forward = row.ImpulseForward + (row.TargetSpeed - Vector3.Dot(pointVelocity, row.Forward)) * row.MassForward * _tractionResponse;
                    float right = row.ImpulseRight - sideways * row.MassRight;

                    // The drivetrain and brakes can only push so hard, whatever the grip.
                    forward = Mathf.Clamp(forward, -driveLimit, driveLimit);

                    /* Friction ellipse. Grip is shared between driving and cornering and capped
                     * by the load on this wheel, so a light wheel cannot make force out of
                     * nothing. This is what makes the tank slide on steep ground and lose bite
                     * over crests instead of behaving like it is on rails.
                     *
                     * When a patch asks for more than it has, it does not shrink both forces
                     * evenly. A track rolls along its length with the ground and skids sideways,
                     * which is how a pivot works: the ends of the tracks scrub sideways while the
                     * belt keeps driving. So drive keeps its share and sideways grip gets what is
                     * left. Only drive beyond the grip itself spins the track, and then a
                     * spinning track has no sideways bite left. */
                    float fx = forward / row.GripForward;
                    float fy = right / row.GripRight;
                    if (fx * fx + fy * fy > 1f)
                    {
                        if (Mathf.Abs(fx) >= 1f)
                        {
                            forward = Mathf.Sign(forward) * row.GripForward;
                            right = 0f;
                        }
                        else
                        {
                            float sidewaysLimit = row.GripRight * Mathf.Sqrt(1f - fx * fx);
                            right = Mathf.Clamp(right, -sidewaysLimit, sidewaysLimit);
                        }
                    }

                    float deltaForward = forward - row.ImpulseForward;
                    float deltaRight = right - row.ImpulseRight;
                    row.ImpulseForward = forward;
                    row.ImpulseRight = right;

                    linear += (row.Forward * deltaForward + row.Right * deltaRight) * invMass;
                    angular += row.SpinForward * deltaForward + row.SpinRight * deltaRight;
                }
            }

            for (int i = 0; i < _frictionRows.Length; i++)
            {
                ref FrictionRow row = ref _frictionRows[i];
                if (!row.Active)
                    continue;

                Vector3 friction = (row.Forward * row.ImpulseForward + row.Right * row.ImpulseRight) / dt;
                _prb.AddForceAtPosition(friction, row.Point, ForceMode.Force);

                /* The track pushes back on the surface it grips, which is how a tank shoves a raft
                 * backwards as it drives onto it. But a belt can only drag what it touches up to
                 * the belt's own speed there: the hull's speed less the track speed. */
                if (applyReactions)
                    GroundReaction.Push(row.Contact.Body, row.Point, -friction, linear + Vector3.Cross(angular, row.Arm) - row.Forward * row.TargetSpeed, dt);
            }
        }

        /// <summary>
        /// Hull-level forces that are not tied to a specific wheel.
        /// </summary>
        private void ApplyHullForces()
        {
            Rigidbody rb = _prb.Rigidbody;

            // Extra gravity keeps the tank from floating over crests without inflating its mass.
            if (_extraGravity > 0f)
                _prb.AddForce(Vector3.down * (_extraGravity * rb.mass), ForceMode.Force);

            /* With no wheel on the ground there is nothing to generate a righting moment, so
             * a jump can turn into an unrecoverable tumble. Bleeding angular velocity while
             * airborne keeps landings readable without making the tank feel damped on ground. */
            if (_groundedWheelCount == 0 && _airborneAngularDamping > 0f)
                _prb.AddTorque(-rb.angularVelocity * (_airborneAngularDamping * rb.mass), ForceMode.Force);
        }

        /// <summary>
        /// Last-resort recovery when a wheel has ended up meaningfully below the ground surface.
        /// </summary>
        private void ApplyDepenetration()
        {
            if (_depenetrationThreshold <= 0f)
                return;

            float excess = _deepestPenetration - _depenetrationThreshold;
            if (excess <= 0f)
                return;

            /* Everything above this point is force-based and can only converge over several
             * ticks. That is the right behaviour for normal bumps, but it cannot rescue a
             * wheel that is already deep inside geometry -- a spawn overlapping the floor, a
             * collider moving into the tank, or a hard landing on a sharp edge. Lifting the
             * hull directly makes recovery unconditional.
             *
             * This is deterministic and safe to replay: the lift is derived purely from the
             * reconciled rigidbody pose and the static world, so a replayed tick computes the
             * same value. It is capped per tick so recovery reads as a shove, not a teleport. */
            _prb.Rigidbody.position += transform.up * Mathf.Min(excess, _maxDepenetrationPerTick);
        }
        #endregion

        /// <summary>
        /// Drives wheel meshes at frame rate from simulated state. Nothing here may write to a
        /// field the simulation reads, or a client's frame rate would change its physics.
        /// </summary>
        protected override void TimeManager_OnLateUpdate()
        {
            float dt = Time.deltaTime;

            for (int i = 0; i < _wheels.Length; i++)
            {
                DeterministicWheel wheel = _wheels[i];
                if (wheel == null)
                    continue;

                float trackSpeed = wheel.Side == TrackSide.Left ? _leftTrackSpeed : _rightTrackSpeed;
                wheel.UpdateVisual(_contacts[i].HubTravel, trackSpeed, dt, _visualSmoothing);
            }
        }
    }
}
