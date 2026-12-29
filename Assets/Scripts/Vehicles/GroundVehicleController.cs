using FishNet.Object;
using FishNet.Object.Prediction;
using UnityEngine;

namespace TankPrediction
{
    /// <summary>
    /// Shared ground model for client-side predicted vehicles on wheels or tracks, built on
    /// FishNet prediction v2.
    ///
    /// The hull is a single Rigidbody. All ground interaction comes from
    /// <see cref="DeterministicWheel"/> ray/sphere casts resolved fresh every tick, so a
    /// replayed tick reproduces the original tick exactly. This class owns everything tracked
    /// and wheeled vehicles do the same way: suspension, anti-roll, hull forces, ground safety,
    /// and the scaffolding of the sequential-impulse friction solver. Subclasses own their
    /// input and reconcile data, the [Replicate] and [Reconcile] methods (FishNet generates code
    /// for those per concrete class), how they drive, and how their contact patches grip.
    /// </summary>
    [RequireComponent(typeof(Rigidbody))]
    public abstract class GroundVehicleController : PredictedVehicle
    {
        #region Serialized.
        [Header("Wheels")]
        [Tooltip("All wheels. These must be children of this rigidbody, not of the graphical object.")]
        [SerializeField]
        protected DeterministicWheel[] _wheels = new DeterministicWheel[0];
        [Tooltip("Layers the wheels treat as drivable ground.")]
        [SerializeField]
        private LayerMask _groundMask = ~0;
        [Tooltip("Visual suspension smoothing rate. Higher tracks the simulation more tightly, lower looks softer.")]
        [SerializeField]
        protected float _visualSmoothing = 18f;

        [Header("Hull")]
        [Tooltip("Center of mass offset in local space. Pull this down so the vehicle resists tipping.")]
        [SerializeField]
        private Vector3 _centerOfMassOffset = new(0f, -0.5f, 0f);
        [Tooltip("Extra downward acceleration beyond gravity, in m/s^2. Keeps the vehicle planted over crests without making it feel heavy.")]
        [SerializeField]
        protected float _extraGravity = 6f;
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

        [Header("Ground Contact")]
        [Tooltip("Coulomb friction coefficient. Total grip per wheel is this times the suspension normal force.")]
        [SerializeField]
        protected float _frictionCoefficient = 1.3f;
        [Tooltip("How much of the gap to the drive speed each contact patch closes each tick. 1 corrects fully in one tick; lower reduces ringing.")]
        [Range(0.05f, 1f)]
        [SerializeField]
        protected float _tractionResponse = 0.9f;
        [Tooltip("Friction solver passes per tick. Each pass lets wheels that still have grip pick up load that sliding wheels cannot carry. 6-10 is plenty.")]
        [SerializeField]
        [Range(1, 20)]
        protected int _frictionIterations = 8;
        [Tooltip("Extra damping while a wheel is past full compression, as a multiple of its normal damping. Rubber bump stops soak up a hit rather than returning it, which is what stops a hard bump throwing the vehicle into the air.")]
        [SerializeField]
        [Min(1f)]
        private float _bumpStopDamping = 4f;
        [Tooltip("Fastest a wheel may push its corner of the hull away from the ground, meters/second. Every wheel force (spring, bump stop, recovery, anti-roll) is capped so it can stop the hull sinking but never throw it off the surface faster than this, however deep the wheel reads. This is what keeps a wheel caught in a wall, an edge or a bad cast from launching the vehicle.")]
        [SerializeField]
        [Min(0.1f)]
        private float _maxWheelPushSpeed = 0.5f;
        [Tooltip("Anti-roll bar stiffness between paired left/right wheels, Newtons per unit of compression difference. 0 disables.")]
        [SerializeField]
        private float _antiRollStiffness = 12000f;
        [Tooltip("Push back on dynamic objects the wheels rest on, so the vehicle can sink a raft or shove debris instead of standing on it weightlessly. Only affects non-kinematic rigidbodies.")]
        [SerializeField]
        private bool _applyReactionForces = true;
        [Tooltip("How hard kerbs, steps and walls hold a tyre back, 0 to 1. 1 is a rigid edge that takes away all the speed into it its angle allows; lower lets the tyre push in and ride up more softly.")]
        [SerializeField]
        [Range(0f, 1f)]
        private float _obstacleResistance = 0.2f;
        [Tooltip("Grip a turning wheel or track has against the edge of a kerb or step it is pressed into, times how hard it presses. Above 1 a driven wheel claws its way up the face; 0 means it can only climb by rolling onto it.")]
        [SerializeField]
        [Min(0f)]
        private float _edgeClimbGrip = 2f;
        [Tooltip("Grip, as a multiple of normal, of a tyre on a corner steeper than its Max Climb Edge Angle, so a driven wheel already on a kerb's edge pulls itself up rather than spinning.")]
        [SerializeField]
        [Min(1f)]
        private float _edgeGripMultiplier = 2f;
        #endregion

        /// <summary>
        /// How much faster, metres/second, a wheel's load may push a movable body down than the
        /// wheel itself is moving: enough for a crate on the ground to carry the weight on it, not
        /// enough to ram a loose one through the ground. See GroundReaction.
        /// </summary>
        private const float GroundLoadAllowance = 2f;

        #region Public.
        /// <summary>
        /// Number of wheels currently touching ground.
        /// </summary>
        public int GroundedWheelCount => _groundedWheelCount;
        /// <summary>Share of suspension travel used at rest; wheel meshes hang (1 - this) of their travel below the top at ride height.</summary>
        public float TargetRestCompression => _targetRestCompression;
        /// <summary>Number of wheels, grounded or not.</summary>
        public int WheelCount => _wheels.Length;
        public override float GravityAcceleration => base.GravityAcceleration + _extraGravity;
        #endregion

        #region Protected.
        /// <summary>
        /// Ground contacts from the most recent simulated tick. Rebuilt from scratch each tick.
        /// </summary>
        protected WheelContact[] _contacts;
        /// <summary>
        /// Suspension normal force per wheel, used to size the friction circle.
        /// </summary>
        protected float[] _normalForces;
        /// <summary>
        /// Per-wheel friction solver scratch. Rebuilt every tick, never reconciled.
        /// </summary>
        protected FrictionRow[] _frictionRows;
        protected int _groundedWheelCount;
        #endregion

        #region Private.
        /// <summary>Push, in Newtons along the wheel's suspension axis, each wheel may still add this tick before it would throw the hull off the ground.</summary>
        private float[] _pushHeadroom;
        /// <summary>Force each wheel's suspension already puts sideways through an edge this tick (the edge push), so obstacle resistance only adds what is missing.</summary>
        private Vector3[] _edgeForces;
        /// <summary>
        /// Index pairs of opposing wheels for anti-roll. -1 when a wheel has no partner.
        /// </summary>
        private int[] _antiRollPartners;
        /// <summary>
        /// Every non-friction force queued on the hull this tick, and its torque about the centre of mass.
        /// The friction solver needs these to know what the wheels have to resist.
        /// </summary>
        private Vector3 _queuedForce;
        private Vector3 _queuedTorque;
        private float _deepestPenetration;
        /// <summary>This tick's controls, for add-ons.</summary>
        private VehicleControls _controls;
        private float _inputThrottle;
        private float _inputSteer;
        private bool _inputBrake;
        #endregion

        /// <summary>
        /// Sets the defaults that differ between vehicle kinds, from a subclass's Reset. Unity
        /// only resets a newly added component or one reset from its menu; prefabs keep whatever
        /// they have serialized. (FishNet does not allow NetworkBehaviour constructors.)
        /// </summary>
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

            // Wheels must never mistake the vehicle's own colliders for ground.
            for (int i = 0; i < _wheels.Length; i++)
            {
                if (_wheels[i] != null)
                    _wheels[i].SetIgnoredBody(rb);
            }

            BuildAntiRollPairs();
            BuildDriveGeometry();

            if (_autoCalibrateSuspension)
                CalibrateSuspension();
            else
                ValidateSuspensionCapacity();
        }

        /// <summary>
        /// Reads whatever the subclass needs from the authored wheel layout, once, on Awake.
        /// </summary>
        protected abstract void BuildDriveGeometry();

        /// <summary>
        /// Called each tick once every wheel has cast, before any force: a chance to move wheels
        /// from where their own casts put them. Return true if any contact changed.
        /// </summary>
        protected virtual bool ShapeContacts() => false;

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
                 * the physics. The result is a vehicle that drives subtly wrong in a way that
                 * looks like a tuning problem, so it is worth catching at author time. */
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

            // Anti-roll pairs across sides, so a lopsided count leaves wheels unpaired.
            if (_antiRollStiffness > 0f && leftCount != rightCount)
                Debug.LogWarning($"[{name}] {leftCount} left wheels vs {rightCount} right; unmatched wheels get no anti-roll.", this);
#endif
        }

        #region Setup.
        /// <summary>
        /// Derives spring and damper for every wheel from hull mass, so the suspension can
        /// always hold the vehicle up regardless of how mass or wheel count were authored.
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
             * failure: springs too weak to carry the hull, so the vehicle rests bottomed out with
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
                    $"[{name}] Suspension is too weak for this hull and the vehicle will ride bottomed out. " +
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

        #region Input.
        /// <summary>
        /// What the driver asks for: throttle forward (1) to back (-1), steer right (1) to left (-1),
        /// and the brake, from a keyboard (see <see cref="KeyboardVehicleInput"/>), a gamepad, an AI
        /// or a server script. Only the machine that controls the vehicle uses it: the owning client, or the server when
        /// nobody owns it (an AI or server-driven vehicle); set anywhere else it is ignored. It holds
        /// until set again, and goes to the server and through replays like any predicted input.
        /// </summary>
        public void SetInput(float throttle, float steer, bool brake)
        {
            _inputThrottle = Clamp(throttle);
            _inputSteer = Clamp(steer);
            _inputBrake = brake;
        }

        /// <summary>The input last set, if this machine controls the vehicle; otherwise none.</summary>
        protected bool TryGetInput(out float throttle, out float steer, out bool brake)
        {
            bool control = IsController;
            throttle = control ? _inputThrottle : 0f;
            steer = control ? _inputSteer : 0f;
            brake = control && _inputBrake;
            return control;
        }

        /// <summary>-1 to 1, and 0 for NaN.</summary>
        protected static float Clamp(float axis) => float.IsNaN(axis) ? 0f : Mathf.Clamp(axis, -1f, 1f);
        #endregion

        #region Tick helpers.
        /// <summary>
        /// Everything after the drive update: wheel forces, hull forces, depenetration, then
        /// flushing the queued forces into the rigidbody.
        /// </summary>
        protected void SimulateHull(in VehicleControls controls, float dt, ReplicateState state)
        {
            _controls = controls;
            ApplyWheelForces(controls.Brake, dt, state);
            ApplyHullForces();
            ApplyDepenetration();

            // Flush every queued force into the rigidbody for this tick.
            _prb.Simulate();
        }
        #endregion

        #region Simulation.
        /// <summary>
        /// Casts every wheel, then applies suspension, anti-roll and friction.
        /// </summary>
        private void ApplyWheelForces(bool brake, float dt, ReplicateState state)
        {
            Rigidbody rb = _prb.Rigidbody;

            /* Reaction forces are applied only outside a replay.
             *
             * The bodies we push are not part of our reconciliation -- FishNet rewinds this
             * vehicle, not the crate under its wheels. A reconcile replays several ticks in a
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
                _edgeForces[i] = Vector3.zero;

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

            // A subclass may move wheels the casts placed, as a tank's track carries its wheels together.
            if (ShapeContacts())
            {
                _groundedWheelCount = 0;
                _deepestPenetration = 0f;
                for (int i = 0; i < _wheels.Length; i++)
                {
                    if (_wheels[i] == null)
                        continue;
                    if (_contacts[i].Grounded)
                    {
                        _groundedWheelCount++;
                        _deepestPenetration = Mathf.Max(_deepestPenetration, _contacts[i].Penetration * _contacts[i].Support);
                    }
                    _wheels[i].PlaceBody(_contacts[i]);
                }
            }

            /* Start the record of what friction must resist with the forces Unity and
             * ApplyHullForces add this tick. Suspension and anti-roll are added as they queue. */
            _queuedForce = (rb.useGravity ? Physics.gravity * rb.mass : Vector3.zero) + Vector3.down * (_extraGravity * rb.mass);
            _queuedTorque = Vector3.zero;

            // Add-ons (floating, say) push now, so friction below knows what it has to resist.
            ApplyAddOnForces(_controls, dt);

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
                 * when the vehicle is tipping onto its side, carries only part of it: the rest is the
                 * track side or hull on the ground, which the hull collider takes. */
                float normalForce = Mathf.Max(0f, springForce - suspensionVelocity * damping) * contact.Support;

                /* The spring only pushes along the suspension axis, but the ground pushes along its
                 * own normal, through the wheel's centre. On flat ground the two agree. Rolling into
                 * an edge they do not: the edge also pushes the wheel backwards, and the suspension
                 * arm, rigid in that direction, passes that to the hull. Without it a kerb could only
                 * ever lift the vehicle, never slow it, and all of the impact went into throwing it up. */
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
                 * hundreds of kilonewtons on one corner and the vehicle goes into orbit. So whatever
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
                {
                    _edgeForces[i] = edgePush * normalForce;
                    QueueForceAtPosition(_edgeForces[i], contact.HubPosition);
                }

                // Equal and opposite: whatever holds us up gets pressed down by our weight.
                if (applyReactions)
                    GroundReaction.Push(contact.Body, contact.Point, up * -normalForce, rb.GetPointVelocity(contact.Point), dt, GroundLoadAllowance);

                if (recovery > 0f)
                    QueueForceAtPosition(up * recovery, contact.HubPosition);
            }

            // Pass 3: kerbs, steps and walls the tyres are running into push back.
            ApplyObstacleResistance(rb, applyReactions, dt);

            // Pass 4: anti-roll. Transfers load across paired wheels to resist body roll.
            if (_antiRollStiffness > 0f)
                ApplyAntiRoll();

            // Pass 5: friction at the contact patches, solved for all wheels together.
            SolveFriction(rb, brake, dt, applyReactions);
        }

        /// <summary>
        /// The edge wheel i is running into this tick, if any: one it cannot stand on (Face), or
        /// the corner it is climbing when that corner is steeper than Max Climb Edge Angle.
        /// </summary>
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
            /* Gentle slopes are left alone: the suspension carries them, and resisting motion
             * into every tilted surface would brake the vehicle at the foot of every ramp. The
             * track run already climbs steps on its own terms. */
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

        /// <summary>
        /// Stops tyres moving into kerbs, steps and walls, by as much as the edge's angle allows.
        /// </summary>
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

            float invMass = 1f / rb.mass;
            Vector3 com = rb.worldCenterOfMass;
            Quaternion inertiaRotation = rb.rotation * rb.inertiaTensorRotation;
            Quaternion inverseInertiaRotation = Quaternion.Inverse(inertiaRotation);
            Vector3 inertia = rb.inertiaTensor;
            Vector3 invInertia = new(
                inertia.x > 0f ? 1f / inertia.x : 0f,
                inertia.y > 0f ? 1f / inertia.y : 0f,
                inertia.z > 0f ? 1f / inertia.z : 0f);

            for (int i = 0; i < _wheels.Length; i++)
            {
                if (!TryGetObstacle(i, out Vector3 normal, out Vector3 point, out Rigidbody body, out float depth))
                    continue;

                Vector3 up = _wheels[i].transform.up;
                Vector3 hub = _contacts[i].HubPosition;

                /* An edge pushes on a tyre along the line from the edge to the wheel's centre, and as
                 * a rigid contact it stops the tyre moving into it. Its upward part the suspension
                 * already carries; what is missing without this is the part across the suspension,
                 * which is the kerb holding the tyre back. Without it a tyre ran into a kerb or step
                 * unopposed until the casts found its top, then popped up onto it.
                 *
                 * For an edge at angle a from the suspension axis, a rigid contact takes away
                 * sin^2(a) of the speed into it: a low kerb meets the tyre near its bottom and
                 * barely slows it, a step half the tyre's height takes away about half, a wall
                 * all of it. Only motion across the suspension counts, so the hull bouncing on its
                 * springs is not read as hitting anything. The mass is shared between the tyres
                 * that are hitting something, so together they stop the hull rather than each
                 * stopping all of it, and the force can only remove speed into the edge, never
                 * push away from it, so nothing is thrown. Whatever the suspension already pushes
                 * sideways through the edge this tick counts toward it.
                 *
                 * The tyre climbs only by its own drive: friction pushes along the contact plane,
                 * which over an edge points up it. A step too tall for that holds the tyre back. */
                Vector3 across = Vector3.ProjectOnPlane(normal, up);
                float acrossLength = across.magnitude;
                Vector3 push = across / acrossLength;

                Vector3 velocity = rb.GetPointVelocity(hub) - GroundReaction.PointVelocity(body, point);
                float closing = -Vector3.Dot(Vector3.ProjectOnPlane(velocity, up), push);

                /* Stopping the speed into the edge each tick still lets drive or a sideways slide
                 * creep the tyre in a little at a time, until it is far enough over a kerb to be
                 * lifted onto it. So a tyre already overlapping the edge is also eased back out of
                 * it, no faster than Max Wheel Push Speed. */
                float recovery = Mathf.Min(depth * 0.1f / dt, 0.5f * _maxWheelPushSpeed);
                if (closing + recovery <= 0f)
                    continue;

                Vector3 arm = hub - com;
                Vector3 spin = inertiaRotation * Vector3.Scale(invInertia, inverseInertiaRotation * Vector3.Cross(arm, push));
                float pointMass = 1f / (invMass + Vector3.Dot(Vector3.Cross(spin, arm), push));
                float mass = Mathf.Min(pointMass, rb.mass / obstacles);

                // How hard a rigid edge would press back on the tyre this tick, and the softened share of it that does.
                float alreadyPushing = Mathf.Max(0f, Vector3.Dot(_edgeForces[i], push)) * dt;
                float rigidImpulse = mass * (closing + recovery) * acrossLength * acrossLength;
                float impulse = rigidImpulse * _obstacleResistance - alreadyPushing;
                if (impulse > 0f)
                {
                    Vector3 force = push * (impulse / dt);

                    /* Along its rolling direction, only the wheel's own share of resistance: pushed
                     * back, the edge is ahead of it; pushed forward, behind. A tank sets it on its
                     * front road wheels for edges ahead and its rear ones for edges behind, and
                     * none in between, as the belt rides over edges as one. A kerb at the wheel's
                     * side still pushes it sideways. */
                    Vector3 rolling = Vector3.ProjectOnPlane(_wheels[i].transform.forward, up).normalized;
                    float along = Vector3.Dot(force, rolling);
                    float share = along < 0f ? _wheels[i].ResistanceAhead : _wheels[i].ResistanceBehind;
                    force -= rolling * (along * (1f - share));
                    QueueForceAtPosition(force, hub);

                    // The kerb is pushed back too, if it can move: a crate shoved along, a seesaw's edge.
                    if (applyReactions)
                        GroundReaction.Push(body, point, -force, rb.GetPointVelocity(point), dt);
                }

                if (_contacts[i].Face)
                    ApplyEdgeClimb(i, rb, applyReactions, dt, up, hub, point, body, push, velocity, Mathf.Max(rigidImpulse, alreadyPushing) / dt, mass);
            }
        }

        /// <summary>
        /// A turning wheel or track pressed into the face of a kerb or step claws its way up it.
        /// </summary>
        private void ApplyEdgeClimb(int i, Rigidbody rb, bool applyReactions, float dt, Vector3 up, Vector3 hub, Vector3 point, Rigidbody body,
            Vector3 push, Vector3 velocity, float pressing, float mass)
        {
            if (_edgeClimbGrip <= 0f || pressing <= 0f)
                return;

            /* The front of a wheel rolling forward moves down. Pressed against a step, friction
             * between that tread and the step's face pushes the wheel up it, the harder the wheel
             * is pressed in, the harder: that is how a driven wheel or a track walks up a kerb
             * instead of just stopping at it. It needs the tread turning toward the face, so it
             * works driving forward into a step ahead or reversing into one behind, not against a
             * kerb at the tyre's side, which the tread does not touch. */
            Vector3 forward = Vector3.ProjectOnPlane(_wheels[i].transform.forward, up).normalized;
            float facing = -Vector3.Dot(push, forward);
            float turning = Mathf.Clamp01(TreadSurfaceSpeed(i) * facing / 0.5f);
            if (turning <= 0f)
                return;

            /* No faster than Max Wheel Push Speed upward, like every other wheel force, so a
             * hard press into a face lifts the corner, never throws it. */
            float rising = Vector3.Dot(velocity, up);
            float maxLift = mass * Mathf.Max(0f, _maxWheelPushSpeed - rising) / dt;
            float lift = Mathf.Min(_edgeClimbGrip * pressing * turning, maxLift);
            if (lift <= 0f)
                return;

            Vector3 force = up * lift;
            QueueForceAtPosition(force, hub);
            if (applyReactions)
                GroundReaction.Push(body, point, -force, rb.GetPointVelocity(point), dt);
        }

        /// <summary>
        /// How fast wheel i's tread is turning, meters/second along the wheel's forward axis: the
        /// track speed on its side for a tank, the drive speed for a driven wheel, 0 for a free one.
        /// </summary>
        protected abstract float TreadSurfaceSpeed(int i);

        /// <summary>
        /// Grip multiplier for wheel i's contact: Edge Grip Multiplier on a corner steeper than
        /// the wheel's Max Climb Edge Angle, so a driven wheel on a kerb's edge pulls itself up.
        /// </summary>
        protected float EdgeGripScale(int i)
        {
            WheelContact contact = _contacts[i];
            DeterministicWheel wheel = _wheels[i];
            if (wheel == null || !contact.Grounded || contact.TrackRun)
                return 1f;
            return Vector3.Angle(contact.Normal, wheel.transform.up) > wheel.MaxClimbEdgeAngle ? _edgeGripMultiplier : 1f;
        }

        /// <summary>
        /// Queues a force on the hull and records it for the friction solver.
        /// </summary>
        public override void AddHullForce(Vector3 force, Vector3 point) => QueueForceAtPosition(force, point);

        public override void AddHullTorque(Vector3 torque)
        {
            _prb.AddTorque(torque, ForceMode.Force);
            _queuedTorque += torque;
        }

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
        #endregion

        #region Friction.
        /// <summary>
        /// One wheel's contact patch as the friction solver sees it.
        /// </summary>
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

        /// <summary>
        /// The hull's mass and inertia this tick, as the friction solver uses them.
        /// </summary>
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
        }

        /// <summary>
        /// Drive, braking and grip for every grounded wheel, solved together.
        /// </summary>
        protected abstract void SolveFriction(Rigidbody rb, bool braking, float dt, bool applyReactions);

        /// <summary>
        /// The velocity the hull would end this tick with if the wheels had no friction at all.
        /// </summary>
        protected void PredictFrictionlessVelocity(Rigidbody rb, in HullMass hull, float dt, out Vector3 linear, out Vector3 angular)
        {
            linear = rb.linearVelocity + _queuedForce * (hull.InvMass * dt);
            angular = rb.angularVelocity + hull.ApplyInverseInertia(_queuedTorque) * dt;
        }

        /// <summary>
        /// Clears wheel i's friction row, and says whether the wheel is down and loaded.
        /// </summary>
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

            /* Build a contact-plane basis from the direction this patch points. Projecting onto
             * the surface normal is what lets the vehicle climb slopes without the drive force
             * pushing it into or out of the ground. */
            Vector3 normal = contact.Normal;
            Vector3 forward = Vector3.ProjectOnPlane(heading, normal);
            if (forward.sqrMagnitude < 1e-6f)
            {
                // Hull is nose-on to the surface, e.g. against a near-vertical face. Fall back to the up axis.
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
            row.MassForward = 1f / (hull.InvMass + Vector3.Dot(Vector3.Cross(row.SpinForward, row.Arm), row.Forward));
            row.MassRight = 1f / (hull.InvMass + Vector3.Dot(Vector3.Cross(row.SpinRight, row.Arm), row.Right));
            return true;
        }

        /// <summary>
        /// Holds a patch's impulses inside its friction ellipse, then applies the change to the
        /// predicted hull velocity.
        /// </summary>
        protected static void ApplyRowImpulse(ref FrictionRow row, float forward, float right, in HullMass hull, ref Vector3 linear, ref Vector3 angular)
        {
            /* Friction ellipse: grip is shared between driving and cornering and capped by the
             * load on this wheel, so a light wheel cannot make force out of nothing. When a patch
             * asks for more than it has, drive keeps its share and sideways grip gets what is
             * left. Only drive beyond the grip itself spins the patch, and then it has no
             * sideways bite left. */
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

        /// <summary>
        /// Applies every solved patch to the hull, and its reaction to what the patch stands on.
        /// </summary>
        protected void ApplyFrictionRows(bool braking, float dt, bool applyReactions, Vector3 linear, Vector3 angular)
        {
            for (int i = 0; i < _frictionRows.Length; i++)
            {
                ref FrictionRow row = ref _frictionRows[i];
                if (!row.Active)
                    continue;

                Vector3 friction = (row.Forward * row.ImpulseForward + row.Right * row.ImpulseRight) / dt;
                _prb.AddForceAtPosition(friction, row.Point, ForceMode.Force);

                /* The patch pushes back on the surface it grips, which is how a vehicle shoves a
                 * raft backwards as it drives onto it. But it can only drag what it touches up to
                 * its own tread speed there: the hull's speed less the tread's. */
                if (applyReactions)
                {
                    Vector3 hullPoint = linear + Vector3.Cross(angular, row.Arm);
                    float tread = TreadSpeed(i, in row, hullPoint, braking);
                    GroundReaction.Push(row.Contact.Body, row.Point, -friction, hullPoint - row.Forward * tread, dt);
                }
            }
        }

        /// <summary>
        /// How fast patch i's tread runs backward relative to the hull, meters/second.
        /// </summary>
        protected abstract float TreadSpeed(int i, in FrictionRow row, Vector3 hullPoint, bool braking);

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
             * airborne keeps landings readable without making the vehicle feel damped on ground. */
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
             * collider moving into the vehicle, or a hard landing on a sharp edge. Lifting the
             * hull directly makes recovery unconditional.
             *
             * This is deterministic and safe to replay: the lift is derived purely from the
             * reconciled rigidbody pose and the static world, so a replayed tick computes the
             * same value. It is capped per tick so recovery reads as a shove, not a teleport. */
            _prb.Rigidbody.position += transform.up * Mathf.Min(excess, _maxDepenetrationPerTick);
        }
        #endregion
    }
}
