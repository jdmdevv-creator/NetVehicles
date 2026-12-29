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
    /// Client-side predicted wheeled vehicle (4x4, 8x8 and the like) built on FishNet prediction v2.
    ///
    /// The ground model is the same as <see cref="TankPredictionController"/>'s: one Rigidbody hull,
    /// stateless <see cref="DeterministicWheel"/> casts each tick, push-capped suspension and a
    /// sequential-impulse friction solver. What differs is how it drives and steers: the Steerable
    /// wheels turn about one shared turning point, and the engine and brakes push through every
    /// wheel the way differentials share torque. The only state that survives between ticks is the
    /// rigidbody, the drive speed and the steering angle, and all of it is reconciled.
    /// </summary>
    [RequireComponent(typeof(Rigidbody))]
    public class WheeledPredictionController : TickNetworkBehaviour
    {
        #region Types.
        public struct WheeledInputData : IReplicateData
        {
            /// <summary>
            /// Forward/reverse, -1 to 1.
            /// </summary>
            public float Throttle;
            /// <summary>
            /// Steering, -1 (left) to 1 (right).
            /// </summary>
            public float Steer;
            /// <summary>
            /// True to brake.
            /// </summary>
            public bool Brake;

            private uint _tick;

            public void Dispose() { }
            public uint GetTick() => _tick;
            public void SetTick(uint value) => _tick = value;
        }

        public struct WheeledReconcileData : IReconcileData
        {
            public PredictionRigidbody Hull;
            /// <summary>Speed the drivetrain is driving toward, meters/second.</summary>
            public float DriveSpeed;
            /// <summary>Steering angle of the front steered wheel, degrees.</summary>
            public float SteerAngle;

            private uint _tick;

            public WheeledReconcileData(PredictionRigidbody hull, float driveSpeed, float steerAngle)
            {
                Hull = hull;
                DriveSpeed = driveSpeed;
                SteerAngle = steerAngle;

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
        [Tooltip("All wheels. These must be children of this rigidbody, not of the graphical object. Tick Steerable on the ones that turn.")]
        [SerializeField]
        private DeterministicWheel[] _wheels = new DeterministicWheel[0];
        [Tooltip("Layers the wheels treat as drivable ground.")]
        [SerializeField]
        private LayerMask _groundMask = ~0;

        [Header("Hull")]
        [Tooltip("Center of mass offset in local space. Pull this down so the vehicle resists tipping.")]
        [SerializeField]
        private Vector3 _centerOfMassOffset = new(0f, -0.4f, 0f);
        [Tooltip("Extra downward acceleration beyond gravity, in m/s^2. Keeps the vehicle planted over crests without making it feel heavy.")]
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
        [Tooltip("True to auto-derive every wheel's spring and damper from hull mass on start. Strongly recommended -- under-strength springs are the usual reason a vehicle sinks.")]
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
        [Tooltip("Top speed, meters/second.")]
        [SerializeField]
        private float _maxSpeed = 22f;
        [Tooltip("Top reverse speed as a fraction of top speed.")]
        [Range(0.1f, 1f)]
        [SerializeField]
        private float _reverseSpeedFactor = 0.35f;
        [Tooltip("How fast the vehicle picks up speed on the flat, meters/second^2. Hills and grip can hold it to less.")]
        [SerializeField]
        private float _acceleration = 4f;
        [Tooltip("How fast the drive winds down when reversing direction, meters/second^2.")]
        [SerializeField]
        private float _deceleration = 14f;
        [Tooltip("Engine braking when you let go of the throttle, meters/second^2.")]
        [SerializeField]
        private float _coastDeceleration = 1.5f;
        [Tooltip("How far the drive speed may run ahead of the vehicle's own speed, meters/second. Stops it winding up while the vehicle is held back and then lurching forward when the wheels bite.")]
        [SerializeField]
        [Min(0.1f)]
        private float _maxWheelSlip = 1.5f;

        [Header("Steering")]
        [Tooltip("Steering lock of the front steered wheel at low speed, degrees. The other steered wheels follow from the geometry.")]
        [SerializeField]
        [Range(5f, 60f)]
        private float _maxSteerAngle = 35f;
        [Tooltip("How fast the steering turns, degrees/second at the front wheel.")]
        [SerializeField]
        [Min(1f)]
        private float _steerSpeed = 70f;
        [Tooltip("At speed, steering lock is held to the turn the tyres can hold, times this. Below 1 the vehicle corners without sliding and keeps its wheels down; above 1 a full turn at speed can slide or tip it. Like the speed-sensitive steering of a real road vehicle.")]
        [SerializeField]
        [Range(0.2f, 2f)]
        private float _steerLimitGrip = 0.6f;

        [Header("Traction")]
        [Tooltip("Most one wheel can push or brake with, Newtons: low gear and brake limits, before grip is considered. Climbing needs at least the vehicle's weight share times sin(slope) times (9.81 + Extra Gravity).")]
        [SerializeField]
        private float _maxDriveForcePerWheel = 30000f;
        [Tooltip("Coulomb friction coefficient. Total grip per wheel is this times the suspension normal force.")]
        [SerializeField]
        private float _frictionCoefficient = 1.1f;
        [Tooltip("How much of the gap to the drive speed the drivetrain closes each tick. 1 corrects fully in one tick; lower reduces ringing.")]
        [Range(0.05f, 1f)]
        [SerializeField]
        private float _tractionResponse = 0.9f;
        [Tooltip("Sideways grip of a tyre, as a fraction of its forward grip.")]
        [SerializeField]
        [Range(0.1f, 1.5f)]
        private float _tyreSideGrip = 1f;
        [Tooltip("Most of a tyre's grip the engine or brakes may use, 0 to 1. Below 1 a tyre that is driving or braking keeps some sideways grip, as anti-lock brakes and traction control do, so a hard stop in a turn does not spin the vehicle.")]
        [SerializeField]
        [Range(0.3f, 1f)]
        private float _absGrip = 0.8f;
        [Tooltip("Friction solver passes per tick. 6-10 is plenty.")]
        [SerializeField]
        [Range(1, 20)]
        private int _frictionIterations = 8;
        [Tooltip("Extra damping while a wheel is past full compression, as a multiple of its normal damping. Rubber bump stops soak up a hit rather than returning it.")]
        [SerializeField]
        [Min(1f)]
        private float _bumpStopDamping = 4f;
        [Tooltip("Fastest a wheel may push its corner of the hull away from the ground, meters/second. Every wheel force (spring, bump stop, recovery, anti-roll) is capped so it can stop the hull sinking but never throw it off the surface faster than this, however deep the wheel reads.")]
        [SerializeField]
        [Min(0.1f)]
        private float _maxWheelPushSpeed = 0.5f;
        [Tooltip("Fastest Unity may push the hull collider out of the ground or a wall, meters/second. Unity's default of 10 turns any overlap into a launch.")]
        [SerializeField]
        [Min(0.1f)]
        private float _maxHullDepenetrationSpeed = 2f;

        [Tooltip("Anti-roll bar stiffness between paired left/right wheels, Newtons per unit of compression difference. 0 disables.")]
        [SerializeField]
        private float _antiRollStiffness = 30000f;
        [Tooltip("Push back on dynamic objects the wheels rest on. Only affects non-kinematic rigidbodies.")]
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
        [Tooltip("Server sends a reconcile every Nth tick instead of every tick. This is the main lever for replay cost and bandwidth: 2 roughly halves both.")]
        [Range(1, 8)]
        [SerializeField]
        private byte _serverReconcileInterval = 1;
        #endregion

        #region Public.
        /// <summary>
        /// Speed the drivetrain is driving toward, meters/second.
        /// </summary>
        public float DriveSpeed => _driveSpeed;
        /// <summary>
        /// Steering angle of the front steered wheel, degrees, positive right.
        /// </summary>
        public float SteerAngle => _steerAngle;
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
        private float _deepestPenetration;
        /// <summary>Speed the drivetrain is driving toward, meters/second. Reconciled.</summary>
        private float _driveSpeed;
        /// <summary>Steering angle of the front steered wheel, degrees, positive right. Reconciled.</summary>
        private float _steerAngle;
        /// <summary>Each wheel's authored position across (x) and along (z) the hull, local space.</summary>
        private float[] _wheelX;
        private float[] _wheelZ;
        /// <summary>Where along the hull the fixed wheels hold the turning point, and how far ahead of it the front steered wheel is.</summary>
        private float _steerPivotZ;
        private float _steerWheelbase;

        /// <summary>
        /// Last input flagged as Created, reused while running ahead of known data.
        /// </summary>
        private WheeledInputData _lastCreatedInput;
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
            BuildSteeringGeometry();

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
        /// Gives every wheel its solid body, keeping the authored inertia.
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

        /// <summary>
        /// Records where every wheel sits and finds the line the fixed wheels turn about.
        /// </summary>
        private void BuildSteeringGeometry()
        {
            _wheelX = new float[_wheels.Length];
            _wheelZ = new float[_wheels.Length];

            /* A wheeled vehicle turns about a point level with its fixed (unsteered) axles:
             * those wheels cannot slide sideways, so the turning point has to lie on the line
             * through them. With several fixed axles, as on an 8x8, there is no single line and
             * the tyres scrub a little; the middle of them is where a real one turns. Read from
             * the authored transforms, so every machine gets the same numbers. */
            float fixedZ = 0f, frontZ = float.NegativeInfinity;
            int fixedCount = 0;
            for (int i = 0; i < _wheels.Length; i++)
            {
                if (_wheels[i] == null)
                    continue;
                Vector3 local = transform.InverseTransformPoint(_wheels[i].transform.position);
                _wheelX[i] = local.x;
                _wheelZ[i] = local.z;
                if (_wheels[i].Steerable)
                    frontZ = Mathf.Max(frontZ, local.z);
                else
                {
                    fixedZ += local.z;
                    fixedCount++;
                }
            }

            _steerPivotZ = fixedCount > 0 ? fixedZ / fixedCount : 0f;
            _steerWheelbase = float.IsNegativeInfinity(frontZ) ? 0f : frontZ - _steerPivotZ;
        }

        /// <summary>
        /// Turn curvature (1 / radius, positive turning right) the steering angle asks for.
        /// </summary>
        private float SteerCurvature()
        {
            if (_steerWheelbase <= 0.01f)
                return 0f;
            return Mathf.Tan(_steerAngle * Mathf.Deg2Rad) / _steerWheelbase;
        }

        /// <summary>
        /// The angle a wheel steers to, degrees, and how fast it rolls compared with the
        /// middle of the fixed axles, for one turning point shared by every wheel (Ackermann).
        /// </summary>
        private void WheelSteer(int index, float curvature, out float angle, out float speedFactor)
        {
            if (_wheelX == null || Mathf.Abs(curvature) < 1e-5f)
            {
                angle = 0f;
                speedFactor = 1f;
                return;
            }

            /* The turning point is 1/curvature to the side of the pivot line. A wheel rolls along
             * a circle round it: it has to point along that circle, and goes as fast as its
             * distance from the point. Steered wheels behind the pivot line come out pointing
             * the other way, which is the rear steer of a long truck. Fixed wheels away from the
             * line get no angle and scrub, as they do in life. */
            float across = 1f - curvature * _wheelX[index];
            float along = curvature * (_wheelZ[index] - _steerPivotZ);
            // A turning point inside the vehicle is past any real steering lock; keep the maths sane.
            across = Mathf.Max(across, 0.1f);
            angle = _wheels[index].Steerable ? Mathf.Atan2(along, across) * Mathf.Rad2Deg : 0f;
            speedFactor = Mathf.Sqrt(across * across + along * along);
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
        protected override void TimeManager_OnTick() => RunVehicle(BuildInput());

        protected override void TimeManager_OnPostTick() => CreateReconcile();

        /// <summary>
        /// Samples input for this tick. Only the controller builds real data.
        /// </summary>
        private WheeledInputData BuildInput()
        {
            // IsController covers both the owning client and a server-owned (AI) vehicle.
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

            return new WheeledInputData { Throttle = throttle, Steer = steer, Brake = kb.spaceKey.isPressed };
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

            ReconcileVehicle(new WheeledReconcileData(_prb, _driveSpeed, _steerAngle));
        }

        [Replicate]
        private void RunVehicle(WheeledInputData d, ReplicateState state = ReplicateState.Invalid, Channel channel = Channel.Unreliable)
        {
            float dt = (float)TimeManager.TickDelta;

            d = ResolveInput(d, state);

            UpdateDrive(d, dt);
            ApplyWheelForces(d, dt, state);
            ApplyHullForces();
            ApplyDepenetration();

            // Flush every queued force into the rigidbody for this tick.
            _prb.Simulate();
        }

        [Reconcile]
        private void ReconcileVehicle(WheeledReconcileData rd, Channel channel = Channel.Unreliable)
        {
            _driveSpeed = rd.DriveSpeed;
            _steerAngle = rd.SteerAngle;
            _prb.Reconcile(rd.Hull);
        }

        /// <summary>
        /// Supplies input for ticks that FishNet had no data for.
        /// </summary>
        private WheeledInputData ResolveInput(WheeledInputData d, ReplicateState state)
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
        /// Converts throttle into the speed the drivetrain drives toward, and steer into a steering angle.
        /// </summary>
        private void UpdateDrive(WheeledInputData d, float dt)
        {
            float target = 0f;
            if (!d.Brake)
            {
                float throttle = Mathf.Clamp(d.Throttle, -1f, 1f);
                target = throttle * (throttle >= 0f ? _maxSpeed : _maxSpeed * _reverseSpeedFactor);
            }

            /* Off the brake, a wheel rolls with the ground: its speed is the vehicle's, and the
             * engine only ever adds to or takes from that. Spooling it from where it was instead
             * leaves the wheels creeping up from zero after a stop on the brakes while the
             * vehicle is still rolling, so they skid the moment you steer. */
            float hullForward = Vector3.Dot(_prb.Rigidbody.linearVelocity, transform.forward);
            float drive = d.Brake ? _driveSpeed : hullForward;

            // Letting go of the throttle is engine braking, not the brakes.
            bool coasting = !d.Brake && Mathf.Abs(d.Throttle) < 0.01f;
            float rate = Mathf.Abs(target) > Mathf.Abs(drive) ? _acceleration
                : coasting ? _coastDeceleration : _deceleration;
            drive = Mathf.MoveTowards(drive, target, rate * dt);

            // The drive cannot run far ahead of the vehicle, or it stores speed while held back and lurches when the wheels bite.
            if (drive > 0f)
                drive = Mathf.Min(drive, Mathf.Max(hullForward, 0f) + _maxWheelSlip);
            else if (drive < 0f)
                drive = Mathf.Max(drive, Mathf.Min(hullForward, 0f) - _maxWheelSlip);

            _driveSpeed = drive;
            UpdateSteering(d, hullForward, dt);
        }

        /// <summary>
        /// Turns the front steered wheel toward the steering input, at a lock that narrows with speed.
        /// </summary>
        private void UpdateSteering(WheeledInputData d, float hullForward, float dt)
        {
            float limit = _maxSteerAngle;

            /* A turn at speed needs sideways grip of v^2 / radius. Full lock at 20 m/s asks for many
             * times what tyres have, and the vehicle either slides straight on or rolls over. So
             * the lock is held to the turn the tyres can hold, times Steer Limit Grip -- the way
             * a road vehicle's steering gets heavier and slower the faster it goes. Read from
             * this tick's reconciled state, so a replay makes the same choice. */
            float speed = Mathf.Abs(hullForward);
            if (_steerWheelbase > 0.01f && speed > 0.5f)
            {
                float gravity = Mathf.Abs(Physics.gravity.y) + _extraGravity;
                float sideways = _frictionCoefficient * gravity * _tyreSideGrip * _steerLimitGrip;
                float curvature = sideways / (speed * speed);
                limit = Mathf.Min(limit, Mathf.Atan(curvature * _steerWheelbase) * Mathf.Rad2Deg);
            }

            float target = Mathf.Clamp(d.Steer, -1f, 1f) * limit;
            _steerAngle = Mathf.MoveTowards(_steerAngle, target, _steerSpeed * dt);
        }

        /// <summary>
        /// Casts every wheel, then applies suspension, anti-roll and tire friction.
        /// </summary>
        private void ApplyWheelForces(WheeledInputData d, float dt, ReplicateState state)
        {
            Rigidbody rb = _prb.Rigidbody;

            /* Reaction forces are applied only outside a replay.
             *
             * The bodies we push are not part of our reconciliation -- FishNet rewinds this
             * vehicle, not the crate under its tracks. A reconcile replays several ticks in a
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

            // Pass 4: tyre friction at the contact patches, solved for all wheels together.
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
            /// <summary>Where on the tyre this patch grips.</summary>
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
            public float GripForward;
            public float GripRight;
            public float ImpulseForward;
            public float ImpulseRight;
            /// <summary>Velocity of the ground under the patch: zero on static ground, the body's own on a crate, a seesaw or another vehicle.</summary>
            public Vector3 GroundVelocity;
            /// <summary>This wheel's fixed share of the drivetrain's push or the brakes' hold this tick, as an impulse along Forward.</summary>
            public float Drive;
        }

        /// <summary>
        /// Solves drive, braking and grip for every grounded wheel together.
        /// </summary>
        private void SolveFriction(Rigidbody rb, bool braking, float dt, bool applyReactions)
        {
            /* Sequential impulses, the method PhysX uses for its own contacts. Predict the hull's
             * velocity at the end of the tick from every other force, give each wheel its share
             * of the drivetrain's push (ShareWheelDrive), then let each wheel hold its contact
             * patch against sliding sideways in turn, through the hull's real mass and inertia,
             * until it holds or runs out of grip. The fixed wheel order and pass count keep it
             * deterministic for replays, and nothing carries over between ticks, so there is
             * nothing extra to reconcile. */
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

            float curvature = SteerCurvature();

            // The velocity the hull would end this tick with if the tyres had no friction at all.
            Vector3 linear = rb.linearVelocity + _queuedForce * (invMass * dt);
            Vector3 angular = rb.angularVelocity + ApplyInverseInertia(_queuedTorque) * dt;

            // The most each wheel can push or brake, whatever the grip.
            float driveLimit = _maxDriveForcePerWheel * dt;

            for (int i = 0; i < _wheels.Length; i++)
            {
                ref FrictionRow row = ref _frictionRows[i];
                row = default;

                DeterministicWheel wheel = _wheels[i];
                WheelContact contact = _contacts[i];
                if (wheel == null || !contact.Grounded || _normalForces[i] <= 0f)
                    continue;

                /* Build a contact-plane basis from the direction this wheel points, steering
                 * included. Projecting onto the surface normal is what lets the vehicle climb
                 * slopes without the drive force pushing it into or out of the ground. */
                Vector3 normal = contact.Normal;
                WheelSteer(i, curvature, out float steerAngle, out _);
                Vector3 heading = steerAngle != 0f ? Quaternion.AngleAxis(steerAngle, wheel.transform.up) * transform.forward : transform.forward;
                Vector3 forward = Vector3.ProjectOnPlane(heading, normal);
                if (forward.sqrMagnitude < 1e-6f)
                {
                    // Hull is nose-on to the surface, e.g. against a near-vertical face. Fall back to the up axis.
                    forward = Vector3.ProjectOnPlane(transform.up, normal);
                    if (forward.sqrMagnitude < 1e-6f)
                        continue;
                }
                forward.Normalize();
                Vector3 right = Vector3.Cross(normal, forward);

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

                float grip = _frictionCoefficient * _normalForces[i] * dt;
                row.GripForward = grip;
                row.GripRight = grip * _tyreSideGrip;
            }

            ShareWheelDrive(braking, linear, rb.mass, driveLimit);

            for (int pass = 0; pass < _frictionIterations; pass++)
            {
                for (int i = 0; i < _frictionRows.Length; i++)
                {
                    ref FrictionRow row = ref _frictionRows[i];
                    if (!row.Active)
                        continue;

                    /* A steered wheel already points along the turn, so sideways slip is plain
                     * sideways motion. Fixed wheels away from the turning line scrub a little,
                     * as they do on a real multi-axle truck. */
                    // Slip is against the ground under the tyre, which may be moving.
                    Vector3 pointVelocity = linear + Vector3.Cross(angular, row.Arm) - row.GroundVelocity;
                    float sideways = Vector3.Dot(pointVelocity, row.Right);

                    // Drive is this wheel's fixed share for the tick; only sideways grip is solved.
                    float forward = Mathf.Clamp(row.Drive, -driveLimit, driveLimit);
                    float right = row.ImpulseRight - sideways * row.MassRight;

                    /* Friction ellipse: grip is shared between driving and cornering and capped by
                     * the load on this wheel. Drive keeps its share (it is already held under the
                     * grip by Abs Grip) and sideways grip gets what is left. */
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

                /* The tyre pushes back on the surface it grips, but can only drag it along as fast
                 * as the tread itself moves there: a driven tyre's tread runs back at the drive
                 * speed, a free one rolls with the ground, a braked one moves with the hull. */
                if (applyReactions)
                {
                    Vector3 hullPoint = linear + Vector3.Cross(angular, row.Arm);
                    float spin = braking ? 0f : _wheels[i].Powered ? _driveSpeed : Vector3.Dot(hullPoint - row.GroundVelocity, row.Forward);
                    GroundReaction.Push(row.Contact.Body, row.Point, -friction, hullPoint - row.Forward * spin, dt);
                }
            }
        }

        /// <summary>
        /// How much of the engine's push, or the brakes' hold, each grounded wheel carries this tick.
        /// </summary>
        private void ShareWheelDrive(bool braking, Vector3 predictedVelocity, float mass, float driveLimit)
        {
            /* Wheels are not geared together like tank tracks. Through open differentials the engine
             * pushes every driven wheel equally, whatever speed each one is turning at, so on a
             * slope transition the front wheels never fight the rears, and in a turn the outer
             * wheels never push the vehicle round harder than the inner ones. The vehicle as a
             * whole is driven toward the drive speed (UpdateTrackSpeeds has already limited how
             * fast that may change), the push that takes is split evenly, and a wheel without
             * the grip for its share hands the rest to the others, the way traction control
             * does. Brakes share by load instead, the way brake bias does. No wheel is asked
             * for more than Abs Grip of what it can hold, so a tyre that is driving or braking
             * keeps some sideways grip: anti-lock brakes and traction control, so a hard stop
             * in a turn does not spin the vehicle. Fixed order and passes: deterministic. */
            float target = braking ? 0f : _driveSpeed;
            float forwardVelocity = Vector3.Dot(predictedVelocity, transform.forward);
            float total = mass * (target - forwardVelocity) * _tractionResponse;

            int count = 0;
            float load = 0f;
            for (int i = 0; i < _frictionRows.Length; i++)
            {
                if (!_frictionRows[i].Active || !_wheels[i].Powered)
                    continue;
                count++;
                load += _frictionRows[i].GripForward;
            }
            if (count == 0 || load <= 0f)
                return;

            total = Mathf.Clamp(total, -driveLimit * count, driveLimit * count);

            /* Hand out shares, capping wheels that cannot take theirs and spreading what they drop
             * over the rest. Each round caps at least one more wheel or finishes. */
            float remaining = total;
            float openWeight = braking ? load : count;
            for (int i = 0; i < _frictionRows.Length; i++)
                _frictionRows[i].Drive = float.NaN;

            for (int round = 0; round < _frictionRows.Length && openWeight > 0f; round++)
            {
                bool capped = false;
                for (int i = 0; i < _frictionRows.Length; i++)
                {
                    ref FrictionRow row = ref _frictionRows[i];
                    if (!row.Active || !_wheels[i].Powered || !float.IsNaN(row.Drive))
                        continue;
                    float weight = braking ? row.GripForward : 1f;
                    float limit = Mathf.Min(driveLimit, row.GripForward * _absGrip);
                    float share = remaining * weight / openWeight;
                    if (Mathf.Abs(share) > limit)
                    {
                        row.Drive = Mathf.Sign(share) * limit;
                        remaining -= row.Drive;
                        openWeight -= weight;
                        capped = true;
                    }
                }
                if (!capped)
                    break;
            }

            for (int i = 0; i < _frictionRows.Length; i++)
            {
                ref FrictionRow row = ref _frictionRows[i];
                if (!row.Active)
                    continue;
                if (!_wheels[i].Powered)
                    row.Drive = 0f;
                else if (float.IsNaN(row.Drive))
                    row.Drive = openWeight > 0f ? remaining * (braking ? row.GripForward : 1f) / openWeight : 0f;
            }
        }

        /// <summary>
        /// Hull-level forces that are not tied to a specific wheel.
        /// </summary>
        private void ApplyHullForces()
        {
            Rigidbody rb = _prb.Rigidbody;

            // Extra gravity keeps the vehicle from floating over crests without inflating its mass.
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
            float curvature = SteerCurvature();

            for (int i = 0; i < _wheels.Length; i++)
            {
                DeterministicWheel wheel = _wheels[i];
                if (wheel == null)
                    continue;

                WheelSteer(i, curvature, out float steerAngle, out float speedFactor);
                wheel.UpdateVisual(_contacts[i].HubTravel, _driveSpeed * speedFactor, dt, _visualSmoothing, steerAngle);
            }
        }
    }
}
