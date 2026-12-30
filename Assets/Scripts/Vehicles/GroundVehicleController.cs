using FishNet.Object;
using FishNet.Object.Prediction;
using UnityEngine;

namespace TankPrediction
{
    /// <summary>
    /// Shared ground model for predicted vehicles on wheels or tracks: suspension, anti-roll,
    /// kerbs, ground safety and the friction solver's scaffolding. The ground comes from
    /// <see cref="DeterministicWheel"/> casts made fresh each tick, so replays match. Subclasses
    /// own their input/reconcile data, [Replicate]/[Reconcile], drive and grip.
    /// </summary>
    [RequireComponent(typeof(Rigidbody))]
    public abstract class GroundVehicleController : PredictedVehicle
    {
        [Header("Wheels")]
        [Tooltip("All wheels. These must be children of this rigidbody, not of the graphical object.")]
        [SerializeField] protected DeterministicWheel[] _wheels = new DeterministicWheel[0];
        [Tooltip("Layers the wheels treat as drivable ground.")]
        [SerializeField] private LayerMask _groundMask = ~0;
        [Tooltip("Visual suspension smoothing rate. Higher tracks the simulation more tightly, lower looks softer.")]
        [SerializeField] protected float _visualSmoothing = 18f;

        [Header("Hull")]
        [Tooltip("Center of mass offset in local space. Pull this down so the vehicle resists tipping.")]
        [SerializeField] private Vector3 _centerOfMassOffset = new(0f, -0.5f, 0f);
        [Tooltip("Extra downward acceleration beyond gravity, in m/s^2. Keeps the vehicle planted over crests without making it feel heavy.")]
        [SerializeField] protected float _extraGravity = 6f;
        [Tooltip("Angular damping applied while fully airborne, to stop uncontrolled tumbling.")]
        [SerializeField] private float _airborneAngularDamping = 1.5f;

        [Header("Ground Safety")]
        [Tooltip("Penetration depth, in meters, that must be exceeded before the hull is lifted out directly. Below this the bump stop handles it. Set to 0 to disable the hard lift entirely.")]
        [SerializeField] private float _depenetrationThreshold = 0.08f;
        [Tooltip("Maximum hard lift applied per tick, in meters. Keeps recovery from looking like a teleport.")]
        [SerializeField] private float _maxDepenetrationPerTick = 0.25f;
        [Tooltip("True to auto-derive every wheel's spring and damper from hull mass on start. Strongly recommended -- under-strength springs are the usual reason a vehicle sinks.")]
        [SerializeField] private bool _autoCalibrateSuspension = true;
        [Tooltip("Resting suspension compression when calibrating. 0.35 leaves most of the travel available for bumps.")]
        [SerializeField, Range(0.1f, 0.8f)] private float _targetRestCompression = 0.35f;
        [Tooltip("Damping ratio when calibrating. 1 is critically damped; lower is bouncier.")]
        [SerializeField, Range(0.2f, 1.5f)] private float _suspensionDampingRatio = 0.7f;

        [Header("Ground Contact")]
        [Tooltip("Coulomb friction coefficient. Total grip per wheel is this times the suspension normal force.")]
        [SerializeField] protected float _frictionCoefficient = 1.3f;
        [Tooltip("How much of the gap to the drive speed each contact patch closes each tick. 1 corrects fully in one tick; lower reduces ringing.")]
        [SerializeField, Range(0.05f, 1f)] protected float _tractionResponse = 0.9f;
        [Tooltip("Friction solver passes per tick. Each pass lets wheels that still have grip pick up load that sliding wheels cannot carry. 6-10 is plenty.")]
        [SerializeField, Range(1, 20)] protected int _frictionIterations = 8;
        [Tooltip("Extra damping while a wheel is past full compression, as a multiple of its normal damping. Rubber bump stops soak up a hit rather than returning it, which is what stops a hard bump throwing the vehicle into the air.")]
        [SerializeField, Min(1f)] private float _bumpStopDamping = 4f;
        [Tooltip("Fastest a wheel may push its corner of the hull away from the ground, meters/second. Every wheel force (spring, bump stop, recovery, anti-roll) is capped so it can stop the hull sinking but never throw it off the surface faster than this, however deep the wheel reads. This is what keeps a wheel caught in a wall, an edge or a bad cast from launching the vehicle.")]
        [SerializeField, Min(0.1f)] private float _maxWheelPushSpeed = 0.5f;
        [Tooltip("Anti-roll bar stiffness between paired left/right wheels, Newtons per unit of compression difference. 0 disables.")]
        [SerializeField] private float _antiRollStiffness = 12000f;
        [Tooltip("Push back on dynamic objects the wheels rest on, so the vehicle can sink a raft or shove debris instead of standing on it weightlessly. Only affects non-kinematic rigidbodies.")]
        [SerializeField] private bool _applyReactionForces = true;
        [Tooltip("How hard kerbs, steps and walls hold a tyre back, 0 to 1. 1 is a rigid edge that takes away all the speed into it its angle allows; lower lets the tyre push in and ride up more softly.")]
        [SerializeField, Range(0f, 1f)] private float _obstacleResistance = 0.2f;
        [Tooltip("Grip a turning wheel or track has against the edge of a kerb or step it is pressed into, times how hard it presses. Above 1 a driven wheel claws its way up the face; 0 means it can only climb by rolling onto it.")]
        [SerializeField, Min(0f)] private float _edgeClimbGrip = 2f;
        [Tooltip("Grip, as a multiple of normal, of a tyre on a corner steeper than its Max Climb Edge Angle, so a driven wheel already on a kerb's edge pulls itself up rather than spinning.")]
        [SerializeField, Min(1f)] private float _edgeGripMultiplier = 2f;

        // How much faster (m/s) a wheel's load may push a movable body down than the wheel moves. See GroundReaction.
        private const float GroundLoadAllowance = 2f;

        public int GroundedWheelCount => _groundedWheelCount;
        /// <summary>Share of suspension travel used at rest.</summary>
        public float TargetRestCompression => _targetRestCompression;
        public int WheelCount => _wheels.Length;
        /// <summary>A wheel slot (may be null).</summary>
        public DeterministicWheel GetWheel(int index) => _wheels[index];
        /// <summary>The wheel's ground contact from the last tick, for tools and debugging. Read-only.</summary>
        public WheelContact GetContact(int index) => _contacts != null && index < _contacts.Length ? _contacts[index] : default;
        protected override float ExtraGravity => _extraGravity;

        // Per-wheel state, rebuilt every tick (never reconciled).
        protected WheelContact[] _contacts;
        protected float[] _normalForces;
        protected FrictionRow[] _frictionRows;
        protected int _groundedWheelCount;
        private float[] _pushHeadroom;  // push each wheel may still add before it would throw the hull
        private Vector3[] _edgeForces;  // what the suspension already pushes sideways through an edge
        private int[] _antiRollPartners; // -1 when unpaired
        private float _deepestPenetration;

        // Last input set through SetInput.
        protected float _inputThrottle;
        protected float _inputSteer;
        protected bool _inputBrake;

        /// <summary>Per-kind defaults, from a subclass's Reset (NetworkBehaviours can't have constructors).</summary>
        protected void SetGroundDefaults(Vector3 centerOfMassOffset, float frictionCoefficient, float antiRollStiffness)
        {
            _centerOfMassOffset = centerOfMassOffset;
            _frictionCoefficient = frictionCoefficient;
            _antiRollStiffness = antiRollStiffness;
        }

        protected override void Awake()
        {
            base.Awake();
            Rigidbody rb = _prb.Rigidbody;
            rb.centerOfMass = _centerOfMassOffset;

            BuildWheelBodies(rb);

            _contacts = new WheelContact[_wheels.Length];
            _normalForces = new float[_wheels.Length];
            _pushHeadroom = new float[_wheels.Length];
            _edgeForces = new Vector3[_wheels.Length];
            _frictionRows = new FrictionRow[_wheels.Length];

            foreach (DeterministicWheel wheel in _wheels)
                if (wheel != null)
                    wheel.SetIgnoredBody(rb); // never mistake our own colliders for ground

            BuildAntiRollPairs();
            BuildDriveGeometry();

            if (_autoCalibrateSuspension)
                CalibrateSuspension();
            else
                ValidateSuspensionCapacity();
        }

        /// <summary>Reads whatever the subclass needs from the authored wheel layout, once, on Awake.</summary>
        protected abstract void BuildDriveGeometry();

        /// <summary>After every wheel has cast, before any force: move contacts if needed. True if any changed.</summary>
        protected virtual bool ShapeContacts() => false;

        protected override void OnValidate()
        {
            base.OnValidate(); // adds the NetworkObject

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

                // Under the graphical object, smoothing would move the wheel's casts every frame.
                if (graphical != null && wheel.transform.IsChildOf(graphical))
                {
                    Debug.LogError(
                        $"[{name}] Wheel '{wheel.name}' is under the graphical object. Move it under the rigidbody root " +
                        $"and assign its mesh to the wheel's Visual field instead.", this);
                }
                else if (!wheel.transform.IsChildOf(transform))
                {
                    Debug.LogWarning($"[{name}] Wheel '{wheel.name}' is not a child of this vehicle; its casts will not follow the hull.", this);
                }
            }

            if (_antiRollStiffness > 0f && leftCount != rightCount)
                Debug.LogWarning($"[{name}] {leftCount} left wheels vs {rightCount} right; unmatched wheels get no anti-roll.", this);
#endif
        }

        /// <summary>Sizes every wheel's spring and damper from hull mass, so the suspension always carries it.</summary>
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

            float gravity = Mathf.Abs(Physics.gravity.y) + _extraGravity;
            float massPerWheel = rb.mass / validWheels;

            for (int i = 0; i < _wheels.Length; i++)
            {
                if (_wheels[i] != null)
                    _wheels[i].Calibrate(massPerWheel, gravity, _targetRestCompression, _suspensionDampingRatio);
            }
        }

        /// <summary>Warns if hand-tuned springs cannot hold the hull up.</summary>
        private void ValidateSuspensionCapacity()
        {
            Rigidbody rb = GetComponent<Rigidbody>();
            int validWheels = CountValidWheels();
            if (validWheels == 0)
                return;

            float capacity = 0f;
            foreach (DeterministicWheel wheel in _wheels)
                if (wheel != null)
                    capacity += wheel.SpringStrength;

            float required = rb.mass * (Mathf.Abs(Physics.gravity.y) + _extraGravity);
            if (capacity * _targetRestCompression < required)
            {
                float recommended = required / (validWheels * _targetRestCompression);
                Debug.LogWarning(
                    $"[{name}] Suspension is too weak for this hull and the vehicle will ride bottomed out. " +
                    $"Set each wheel's Spring Strength to about {recommended:F0}, or enable Auto Calibrate Suspension.", this);
            }
        }

        private int CountValidWheels()
        {
            int count = 0;
            foreach (DeterministicWheel wheel in _wheels)
                if (wheel != null)
                    count++;
            return count;
        }

        /// <summary>Gives every wheel its solid body, keeping the authored inertia (the new colliders would change it).</summary>
        private void BuildWheelBodies(Rigidbody rb)
        {
            Vector3 inertia = rb.inertiaTensor;
            Quaternion inertiaRotation = rb.inertiaTensorRotation;
            foreach (DeterministicWheel wheel in _wheels)
                if (wheel != null)
                    wheel.CreateBody(rb);

            rb.inertiaTensor = inertia;
            rb.inertiaTensorRotation = inertiaRotation;
        }

        /// <summary>Pairs each right wheel with the nearest unclaimed left wheel along the hull, whatever the array order.</summary>
        private void BuildAntiRollPairs()
        {
            _antiRollPartners = new int[_wheels.Length];
            for (int i = 0; i < _antiRollPartners.Length; i++)
                _antiRollPartners[i] = -1;

            for (int i = 0; i < _wheels.Length; i++)
            {
                if (_wheels[i] == null || _wheels[i].Side != TrackSide.Right)
                    continue;

                float rightZ = transform.InverseTransformPoint(_wheels[i].transform.position).z;
                int bestIndex = -1;
                float bestDistance = float.MaxValue;

                for (int j = 0; j < _wheels.Length; j++)
                {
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

        /// <summary>
        /// Throttle 1 forward to -1 back, steer 1 right to -1 left, and brake. Used only on the
        /// machine that controls the vehicle (owner, or server when unowned); holds until set again.
        /// </summary>
        public void SetInput(float throttle, float steer, bool brake)
        {
            _inputThrottle = throttle;
            _inputSteer = steer;
            _inputBrake = brake;
        }

        /// <summary>Everything after the drive update: wheel and hull forces, depenetration, then the physics step's forces.</summary>
        protected void SimulateHull(bool brake, float dt, ReplicateState state)
        {
            ApplyWheelForces(brake, dt, state);
            ApplyHullForces();
            ApplyDepenetration();
            SimulateForces();
        }

        /// <summary>Casts every wheel, then applies suspension, anti-roll and friction.</summary>
        private void ApplyWheelForces(bool brake, float dt, ReplicateState state)
        {
            Rigidbody rb = _prb.Rigidbody;

            // Push what we stand on only outside replays: it isn't rewound, so a replay would shove it again.
            bool applyReactions = _applyReactionForces && !state.ContainsReplayed();

            // Pass 1: cast every wheel before any force, so all see the same velocities.
            for (int i = 0; i < _wheels.Length; i++)
            {
                DeterministicWheel wheel = _wheels[i];
                _normalForces[i] = 0f;
                _pushHeadroom[i] = 0f;
                _edgeForces[i] = Vector3.zero;

                if (wheel == null)
                {
                    _contacts[i] = default;
                    continue;
                }

                // Cast far enough to cover how far the wheel closes on the ground this tick.
                float closingSpeed = Mathf.Max(0f, -Vector3.Dot(rb.GetPointVelocity(wheel.transform.position), wheel.transform.up));
                wheel.CastGround(_groundMask, closingSpeed * dt, out _contacts[i]);
                wheel.PlaceBody(_contacts[i]);
            }

            // A tank's track may carry its wheels together.
            if (ShapeContacts())
                for (int i = 0; i < _wheels.Length; i++)
                    if (_wheels[i] != null)
                        _wheels[i].PlaceBody(_contacts[i]);

            _groundedWheelCount = 0;
            _deepestPenetration = 0f;
            for (int i = 0; i < _wheels.Length; i++)
            {
                if (_wheels[i] == null || !_contacts[i].Grounded)
                    continue;
                _groundedWheelCount++;
                _deepestPenetration = Mathf.Max(_deepestPenetration, _contacts[i].Penetration * _contacts[i].Support);
            }

            // What friction must resist: gravity now; suspension and the rest as they queue.
            AddGravity();

            if (_groundedWheelCount == 0)
                return;

            float loadPerWheel = rb.mass / _groundedWheelCount;
            HullMass hull = new(rb);

            // Pass 2: suspension. Spring pushes out of compression, damper opposes hub velocity.
            for (int i = 0; i < _wheels.Length; i++)
            {
                DeterministicWheel wheel = _wheels[i];
                if (wheel == null || !_contacts[i].Grounded)
                    continue;

                Vector3 up = wheel.transform.up;
                WheelContact contact = _contacts[i];

                float springForce = wheel.GetSpringForce(contact.Compression); // stiffens past full compression
                // Damping from the hub's velocity keeps the wheel stateless: nothing to reconcile.
                float suspensionVelocity = Vector3.Dot(rb.GetPointVelocity(contact.HubPosition), up);

                // Past full compression the wheel is on its bump stop, which absorbs far more than the damper.
                float damping = wheel.DamperStrength * (contact.Compression > 1f ? _bumpStopDamping : 1f);

                // Push, never pull; ground far off the suspension axis carries only its Support share.
                float normalForce = Mathf.Max(0f, springForce - suspensionVelocity * damping) * contact.Support;

                // The ground pushes along its normal: into an edge, part of that pushes the hull back, not up.
                float alongUp = Vector3.Dot(contact.Normal, up);
                Vector3 edgePush = alongUp < 0.999f ? contact.Normal / Mathf.Max(alongUp, 0.5f) - up : Vector3.zero;

                // Below the ground and sinking: cancel the inward speed (this wheel's share of the mass).
                float recovery = contact.Penetration > 0f && suspensionVelocity < 0f
                    ? -suspensionVelocity * loadPerWheel * contact.Support / dt
                    : 0f;

                /* Cap the push like a contact, not a spring: a wheel caught in a wall or an edge can read
                 * any depth. It may only stop its corner moving in and push it away at Max Wheel Push
                 * Speed, using its share of the hull's mass at that point. */
                Vector3 groundVelocity = contact.Body != null ? contact.Body.GetPointVelocity(contact.Point) : Vector3.zero;
                float separating = Vector3.Dot(rb.GetPointVelocity(contact.HubPosition) - groundVelocity, contact.Normal);
                float pointMass = hull.PointMass(contact.HubPosition - hull.CenterOfMass, contact.Normal);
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

                AddPendingForceAtPosition(up * normalForce, contact.HubPosition);
                if (normalForce > 0f && edgePush != Vector3.zero)
                {
                    _edgeForces[i] = edgePush * normalForce;
                    AddPendingForceAtPosition(_edgeForces[i], contact.HubPosition);
                }

                if (applyReactions)
                    GroundReaction.Push(contact.Body, contact.Point, up * -normalForce, rb.GetPointVelocity(contact.Point), dt, GroundLoadAllowance);

                if (recovery > 0f)
                    AddPendingForceAtPosition(up * recovery, contact.HubPosition);
            }

            ApplyObstacleResistance(rb, applyReactions, dt);
            if (_antiRollStiffness > 0f)
                ApplyAntiRoll();
            SolveFriction(rb, brake, dt, applyReactions);
        }

        /// <summary>The edge wheel i is running into, if any: a face it can't stand on, or a corner steeper than Max Climb Edge Angle.</summary>
        private bool TryGetObstacle(int i, out Vector3 normal, out Vector3 point, out Rigidbody body, out float depth)
        {
            normal = default;
            point = default;
            body = null;
            depth = 0f;

            DeterministicWheel wheel = _wheels[i];
            if (wheel == null)
                return false;

            WheelContact contact = _contacts[i];
            if (contact.Face)
            {
                normal = contact.FaceNormal;
                point = contact.FacePoint;
                body = contact.FaceBody;
                depth = contact.FaceDepth;
            }
            else if (contact.Grounded && !contact.TrackRun && Vector3.Angle(contact.Normal, wheel.transform.up) > wheel.MaxClimbEdgeAngle)
            {
                normal = contact.Normal;
                point = contact.Point;
                body = contact.Body;
            }
            else
            {
                return false;
            }

            // An edge pressing straight up the suspension is the suspension's job.
            return Vector3.ProjectOnPlane(normal, wheel.transform.up).sqrMagnitude > 0.0025f;
        }

        /// <summary>Stops tyres moving into kerbs, steps and walls, by as much as the edge's angle allows.</summary>
        private void ApplyObstacleResistance(Rigidbody rb, bool applyReactions, float dt)
        {
            int obstacles = 0;
            for (int i = 0; i < _wheels.Length; i++)
            {
                if (TryGetObstacle(i, out _, out _, out _, out _))
                    obstacles++;
            }
            if (obstacles == 0)
                return;

            HullMass hull = new(rb);
            for (int i = 0; i < _wheels.Length; i++)
            {
                if (!TryGetObstacle(i, out Vector3 normal, out Vector3 point, out Rigidbody body, out float depth))
                    continue;

                Vector3 up = _wheels[i].transform.up;
                Vector3 hub = _contacts[i].HubPosition;

                /* A rigid edge at angle a from the suspension takes away sin^2(a) of the speed into it,
                 * across the suspension only, shared between the tyres hitting something, and never
                 * pushes away. What the suspension already pushes through the edge counts toward it. */
                Vector3 across = Vector3.ProjectOnPlane(normal, up);
                float acrossLength = across.magnitude;
                Vector3 push = across / acrossLength;

                Vector3 velocity = rb.GetPointVelocity(hub) - GroundReaction.PointVelocity(body, point);
                float closing = -Vector3.Dot(Vector3.ProjectOnPlane(velocity, up), push);

                // Ease a tyre already overlapping the edge back out, or it creeps over a kerb.
                float recovery = Mathf.Min(depth * 0.1f / dt, 0.5f * _maxWheelPushSpeed);
                if (closing + recovery <= 0f)
                    continue;

                float mass = Mathf.Min(hull.PointMass(hub - hull.CenterOfMass, push), rb.mass / obstacles);
                float alreadyPushing = Mathf.Max(0f, Vector3.Dot(_edgeForces[i], push)) * dt;
                float rigidImpulse = mass * (closing + recovery) * acrossLength * acrossLength;
                float impulse = rigidImpulse * _obstacleResistance - alreadyPushing;
                if (impulse > 0f)
                {
                    Vector3 force = push * (impulse / dt);

                    // Along the rolling direction, only the wheel's own Resistance Ahead/Behind share.
                    Vector3 rolling = Vector3.ProjectOnPlane(_wheels[i].transform.forward, up).normalized;
                    float along = Vector3.Dot(force, rolling);
                    float share = along < 0f ? _wheels[i].ResistanceAhead : _wheels[i].ResistanceBehind;
                    force -= rolling * (along * (1f - share));
                    AddPendingForceAtPosition(force, hub);

                    if (applyReactions)
                        GroundReaction.Push(body, point, -force, rb.GetPointVelocity(point), dt);
                }

                if (_contacts[i].Face)
                    ApplyEdgeClimb(i, rb, applyReactions, dt, up, hub, point, body, push, velocity, Mathf.Max(rigidImpulse, alreadyPushing) / dt, mass);
            }
        }

        /// <summary>A turning wheel or track pressed into the face of a kerb or step claws its way up it.</summary>
        private void ApplyEdgeClimb(int i, Rigidbody rb, bool applyReactions, float dt, Vector3 up, Vector3 hub, Vector3 point, Rigidbody body,
            Vector3 push, Vector3 velocity, float pressing, float mass)
        {
            if (_edgeClimbGrip <= 0f || pressing <= 0f)
                return;

            // Tread turning into a face rubs the wheel up it, the harder the harder it's pressed.
            Vector3 forward = Vector3.ProjectOnPlane(_wheels[i].transform.forward, up).normalized;
            float facing = -Vector3.Dot(push, forward);
            float turning = Mathf.Clamp01(TreadSurfaceSpeed(i) * facing / 0.5f);
            if (turning <= 0f)
                return;

            float rising = Vector3.Dot(velocity, up);
            float maxLift = mass * Mathf.Max(0f, _maxWheelPushSpeed - rising) / dt;
            float lift = Mathf.Min(_edgeClimbGrip * pressing * turning, maxLift);
            if (lift <= 0f)
                return;

            Vector3 force = up * lift;
            AddPendingForceAtPosition(force, hub);
            if (applyReactions)
                GroundReaction.Push(body, point, -force, rb.GetPointVelocity(point), dt);
        }

        /// <summary>Wheel i's tread speed along its forward axis, m/s (0 for a free wheel).</summary>
        protected abstract float TreadSurfaceSpeed(int i);

        /// <summary>Edge Grip Multiplier on a corner steeper than Max Climb Edge Angle, else 1.</summary>
        protected float EdgeGripScale(int i)
        {
            WheelContact contact = _contacts[i];
            DeterministicWheel wheel = _wheels[i];
            if (wheel == null || !contact.Grounded || contact.TrackRun)
                return 1f;
            return Vector3.Angle(contact.Normal, wheel.transform.up) > wheel.MaxClimbEdgeAngle ? _edgeGripMultiplier : 1f;
        }

        /// <summary>Transfers suspension load between paired wheels to resist roll.</summary>
        private void ApplyAntiRoll()
        {
            for (int i = 0; i < _wheels.Length; i++)
            {
                int partner = _antiRollPartners[i];
                if (partner <= i) // each pair once
                    continue;

                DeterministicWheel a = _wheels[i];
                DeterministicWheel b = _wheels[partner];
                if (a == null || b == null)
                    continue;

                WheelContact ca = _contacts[i];
                WheelContact cb = _contacts[partner];

                // Moves load to the more compressed wheel, through the ground: both down, no more than the lighter has.
                if (!ca.Grounded || !cb.Grounded)
                    continue;

                float transfer = (ca.Compression * ca.Support - cb.Compression * cb.Support) * _antiRollStiffness;
                if (Mathf.Abs(transfer) < 0.0001f)
                    continue;

                int loaded = transfer > 0f ? i : partner;
                int unloaded = transfer > 0f ? partner : i;
                float amount = Mathf.Min(Mathf.Abs(transfer), _pushHeadroom[loaded], _normalForces[unloaded]);
                if (amount <= 0f)
                    continue;

                AddPendingForceAtPosition(_wheels[loaded].transform.up * amount, _contacts[loaded].HubPosition);
                AddPendingForceAtPosition(_wheels[unloaded].transform.up * -amount, _contacts[unloaded].HubPosition);
                _normalForces[loaded] += amount;
                _normalForces[unloaded] -= amount;
                _pushHeadroom[loaded] -= amount;
            }
        }

        /// <summary>One wheel's contact patch as the friction solver sees it.</summary>
        protected struct FrictionRow
        {
            public bool Active;
            public WheelContact Contact;
            /// <summary>Where on the wheel or track this patch grips.</summary>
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
            /// <summary>Tracks: the belt speed this patch is driven toward.</summary>
            public float TargetSpeed;
            public float GripForward;
            public float GripRight;
            public float ImpulseForward;
            public float ImpulseRight;
            /// <summary>Velocity of the ground under the patch: zero on static ground, the body's own on a crate, a seesaw or another vehicle.</summary>
            public Vector3 GroundVelocity;
            /// <summary>Wheels: this wheel's fixed share of the drivetrain's push or the brakes' hold this tick, as an impulse along Forward.</summary>
            public float Drive;
        }

        /// <summary>The hull's mass and inertia this tick, as the friction solver uses them.</summary>
        protected readonly struct HullMass
        {
            public readonly float InvMass;
            public readonly Vector3 CenterOfMass;
            private readonly Quaternion _inertiaRotation;
            private readonly Quaternion _inverseInertiaRotation;
            private readonly Vector3 _invInertia;

            public HullMass(Rigidbody rb)
            {
                InvMass = 1f / rb.mass;
                CenterOfMass = rb.worldCenterOfMass;
                _inertiaRotation = rb.rotation * rb.inertiaTensorRotation;
                _inverseInertiaRotation = Quaternion.Inverse(_inertiaRotation);
                Vector3 inertia = rb.inertiaTensor;
                _invInertia = new(
                    inertia.x > 0f ? 1f / inertia.x : 0f,
                    inertia.y > 0f ? 1f / inertia.y : 0f,
                    inertia.z > 0f ? 1f / inertia.z : 0f);
            }

            public Vector3 ApplyInverseInertia(Vector3 v) => _inertiaRotation * Vector3.Scale(_invInertia, _inverseInertiaRotation * v);

            /// <summary>The hull's effective mass at arm (from the centre of mass) along direction, rotation included.</summary>
            public float PointMass(Vector3 arm, Vector3 direction) =>
                1f / (InvMass + Vector3.Dot(Vector3.Cross(ApplyInverseInertia(Vector3.Cross(arm, direction)), arm), direction));
        }

        /// <summary>Drive, braking and grip for every grounded wheel, solved together.</summary>
        protected abstract void SolveFriction(Rigidbody rb, bool braking, float dt, bool applyReactions);

        /// <summary>The velocity the hull would end this tick with if the wheels had no friction at all.</summary>
        protected void PredictFrictionlessVelocity(Rigidbody rb, in HullMass hull, float dt, out Vector3 linear, out Vector3 angular)
        {
            linear = rb.linearVelocity + PendingForce * (hull.InvMass * dt);
            angular = rb.angularVelocity + hull.ApplyInverseInertia(PendingTorque) * dt;
        }

        /// <summary>Clears wheel i's friction row, and says whether the wheel is down and loaded.</summary>
        protected bool ResetFrictionRow(int i)
        {
            _frictionRows[i] = default;
            return _wheels[i] != null && _contacts[i].Grounded && _normalForces[i] > 0f;
        }

        /// <summary>
        /// Fills wheel i's friction row for a patch pointing along heading. False when the
        /// heading is edge-on to the ground and the row stays inactive.
        /// </summary>
        protected bool BuildFrictionRow(int i, Vector3 heading, in HullMass hull)
        {
            ref FrictionRow row = ref _frictionRows[i];
            WheelContact contact = _contacts[i];

            // Basis in the contact plane, so drive never pushes into or out of the ground.
            Vector3 normal = contact.Normal;
            Vector3 forward = Vector3.ProjectOnPlane(heading, normal);
            if (forward.sqrMagnitude < 1e-6f)
            {
                // Nose-on to the surface: fall back to the up axis.
                forward = Vector3.ProjectOnPlane(transform.up, normal);
                if (forward.sqrMagnitude < 1e-6f)
                    return false;
            }
            forward.Normalize();
            Vector3 right = Vector3.Cross(normal, forward);

            row.Active = true;
            row.Contact = contact;
            row.Point = contact.Point;
            row.GroundVelocity = GroundReaction.PointVelocity(contact.Body, contact.Point);
            row.Normal = normal;
            row.Arm = row.Point - hull.CenterOfMass;
            row.Forward = forward;
            row.Right = right;
            row.SpinForward = hull.ApplyInverseInertia(Vector3.Cross(row.Arm, row.Forward));
            row.SpinRight = hull.ApplyInverseInertia(Vector3.Cross(row.Arm, row.Right));
            row.MassForward = hull.PointMass(row.Arm, row.Forward);
            row.MassRight = hull.PointMass(row.Arm, row.Right);
            return true;
        }

        /// <summary>Holds a patch's impulses inside its friction ellipse, then applies the change to the predicted velocity.</summary>
        protected static void ApplyRowImpulse(ref FrictionRow row, float forward, float right, in HullMass hull, ref Vector3 linear, ref Vector3 angular)
        {
            // Over the limit, drive keeps its share and sideways gets what's left; drive past grip spins it.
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

            linear += (row.Forward * deltaForward + row.Right * deltaRight) * hull.InvMass;
            angular += row.SpinForward * deltaForward + row.SpinRight * deltaRight;
        }

        /// <summary>Applies every solved patch to the hull, and its reaction to what the patch stands on.</summary>
        protected void ApplyFrictionRows(bool braking, float dt, bool applyReactions, Vector3 linear, Vector3 angular)
        {
            for (int i = 0; i < _frictionRows.Length; i++)
            {
                ref FrictionRow row = ref _frictionRows[i];
                if (!row.Active)
                    continue;

                Vector3 friction = (row.Forward * row.ImpulseForward + row.Right * row.ImpulseRight) / dt;
                AddPendingForceAtPosition(friction, row.Point);

                // Push back on what it grips, dragging it no faster than the tread moves there.
                if (applyReactions)
                {
                    Vector3 hullPoint = linear + Vector3.Cross(angular, row.Arm);
                    float tread = TreadSpeed(i, in row, hullPoint, braking);
                    GroundReaction.Push(row.Contact.Body, row.Point, -friction, hullPoint - row.Forward * tread, dt);
                }
            }
        }

        /// <summary>How fast patch i's tread runs backward relative to the hull, meters/second.</summary>
        protected abstract float TreadSpeed(int i, in FrictionRow row, Vector3 hullPoint, bool braking);

        /// <summary>Hull-level forces that are not tied to a specific wheel.</summary>
        private void ApplyHullForces()
        {
            Rigidbody rb = _prb.Rigidbody;

            // Airborne: bleed spin so a jump doesn't become a tumble.
            if (_groundedWheelCount == 0 && _airborneAngularDamping > 0f)
                AddPendingTorque(-rb.angularVelocity * (_airborneAngularDamping * rb.mass));
        }

        /// <summary>Last resort for a wheel deep in the ground (spawned inside it, a hard landing): lift the hull, capped per tick.</summary>
        private void ApplyDepenetration()
        {
            if (_depenetrationThreshold <= 0f)
                return;

            float excess = _deepestPenetration - _depenetrationThreshold;
            if (excess <= 0f)
                return;

            _prb.Rigidbody.position += transform.up * Mathf.Min(excess, _maxDepenetrationPerTick);
        }
    }
}
