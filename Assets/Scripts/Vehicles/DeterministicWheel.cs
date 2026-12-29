using UnityEngine;

namespace TankPrediction
{
    /// <summary>
    /// Which track this wheel is driven by.
    /// </summary>
    public enum TrackSide : byte
    {
        Left = 0,
        Right = 1,
    }

    /// <summary>
    /// Result of a single ground query. Everything here is derived fresh each tick.
    /// </summary>
    public struct WheelContact
    {
        /// <summary>
        /// True if the wheel found ground within suspension travel.
        /// </summary>
        public bool Grounded;
        /// <summary>
        /// World position of the contact patch.
        /// </summary>
        public Vector3 Point;
        /// <summary>
        /// Surface normal at the contact patch.
        /// </summary>
        public Vector3 Normal;
        /// <summary>
        /// World position of the wheel hub after suspension travel is applied.
        /// </summary>
        public Vector3 HubPosition;
        /// <summary>
        /// Distance the hub travelled down from the anchor. 0 is fully compressed.
        /// </summary>
        public float HubTravel;
        /// <summary>
        /// Normalized suspension compression. 0 is fully extended, 1 is bottomed out.
        /// Values above 1 mean the ground has intruded past the bump stop and the wheel is
        /// being pushed back out.
        /// </summary>
        public float Compression;
        /// <summary>
        /// How far the ground has intruded above the anchor, in meters. 0 when healthy.
        /// Anything above 0 means this wheel is recovering from penetration.
        /// </summary>
        public float Penetration;
        /// <summary>
        /// Share of the suspension force this contact can carry, 0 to 1. 1 on ground facing the
        /// suspension; it fades to 0 as the ground tilts away from it, toward the tank lying on its side.
        /// </summary>
        public float Support;
        /// <summary>
        /// Rigidbody of the surface underneath, or null for static ground. Used to push back
        /// on whatever the wheel is resting on.
        /// </summary>
        public Rigidbody Body;
    }

    /// <summary>
    /// A raycast/spherecast suspension wheel that replaces Unity's WheelCollider.
    ///
    /// The reason this exists: WheelCollider carries internal solver state that cannot be
    /// read back, snapshotted, or restored, so it silently desyncs the moment FishNet
    /// replays a tick during reconciliation. This component holds NO simulation state
    /// between ticks -- every value in <see cref="WheelContact"/> is recomputed from the
    /// rigidbody state and the static world, both of which FishNet already reconciles.
    /// That makes a replayed tick produce bit-identical results to the original tick.
    ///
    /// IMPORTANT: this component must live on a child of the physics rigidbody root, NOT
    /// under the NetworkObject's graphical object. The graphical object is offset every
    /// frame by prediction smoothing; casting from it would feed smoothing error back into
    /// the simulation. Assign the wheel mesh to <see cref="_visual"/> instead -- that one
    /// does belong under the graphical object.
    /// </summary>
    [DisallowMultipleComponent]
    public class DeterministicWheel : MonoBehaviour
    {
        #region Serialized.
        [Header("Drive")]
        [Tooltip("Which track drives this wheel. Determines the target track speed used for traction.")]
        [SerializeField]
        private TrackSide _side = TrackSide.Left;
        [Tooltip("True if this wheel receives drive force from its track. Uncheck for idler/return rollers that only carry suspension load.")]
        [SerializeField]
        private bool _powered = true;
        [Tooltip("Wheeled vehicles only: true if this wheel turns to steer. Wheels ahead of the fixed axles steer into the turn; wheels behind them steer the other way, as on long trucks. The controller works out every wheel's angle from one turning point so none of them scrub.")]
        [SerializeField]
        private bool _steerable;

        [Header("Suspension")]
        [Tooltip("Maximum suspension travel, in meters. The hub hangs this far below the anchor when fully extended.")]
        [SerializeField]
        private float _suspensionTravel = 0.35f;
        [Tooltip("Spring force at full compression, in Newtons. A good starting point is (rigidbody mass * 9.81 / wheelCount) * 4.")]
        [SerializeField]
        private float _springStrength = 45000f;
        [Tooltip("Damping force per meter/second of suspension velocity. Roughly 8-15% of spring strength is a stable range.")]
        [SerializeField]
        private float _damperStrength = 4500f;
        [Tooltip("Stiffness multiplier once compression passes 1. This is the bump stop that pushes the wheel back out when ground intrudes past full compression.")]
        [SerializeField]
        private float _bumpStopMultiplier = 10f;
        [Tooltip("Hard ceiling on compression, so a deep intrusion cannot produce an unbounded spring force.")]
        [SerializeField]
        private float _maxCompression = 3f;

        [Header("Wheel")]
        [Tooltip("Radius of the road wheel, in meters.")]
        [SerializeField]
        private float _radius = 0.32f;
        [Tooltip("Width of the wheel along its axle, in meters: the tyre, or for a tracked vehicle the track that wraps it. The wheel is a solid cylinder this wide, and on ground that slopes across it the edge touches first.")]
        [SerializeField]
        [Min(0.01f)]
        private float _width = 0.3f;
        [Tooltip("Give the wheel a solid body: a cylinder collider that follows the hub, so the wheel's sides and tread are solid to anything they hit (lying on its side, scraping a wall, a kerb side-on). The suspension still carries the vehicle; the body sits just clear of the ground while it does.")]
        [SerializeField]
        private bool _solidBody = true;
        [Tooltip("How much smaller in radius the solid body is than the wheel, in meters. That gap keeps it off the ground while the suspension is doing its job, so the two never fight.")]
        [SerializeField]
        [Range(0f, 0.2f)]
        private float _bodyClearance = 0.1f;
        [Tooltip("Degrees the vehicle must be tipped from upright before the solid body turns on. Below it the suspension handles all ground contact; above it (on its side, upside down) the wheel is solid.")]
        [SerializeField]
        [Range(20f, 90f)]
        private float _solidBodyTilt = 60f;
        [Tooltip("True to sweep a sphere instead of a ray. Sphere casts roll over rubble and gaps instead of dropping into them, at slightly higher cost.")]
        [SerializeField]
        private bool _useSphereCast = true;
        [Tooltip("How far above the anchor the cast begins, beyond the wheel radius. This is the headroom available to detect and recover from ground that has risen above the anchor.")]
        [SerializeField]
        private float _castLiftMargin = 0.25f;
        [Tooltip("Ground hit at an edge tilted more than this many degrees, above full compression, is a face the wheel is running into rather than ground it can roll onto. It is ignored here; the track run (below) is what climbs it.")]
        [SerializeField]
        [Range(5f, 85f)]
        private float _maxClimbEdgeAngle = 30f;
        [Tooltip("Ground tilted up to this many degrees from the suspension axis carries the wheel's full suspension force. Beyond it the force fades out, reaching nothing at Max Ground Angle.")]
        [SerializeField]
        [Range(10f, 85f)]
        private float _fullSupportAngle = 40f;
        [Tooltip("Ground tilted more than this many degrees from the suspension axis is never ground the wheel stands on. A road wheel presses the ground only through the bottom of its track, so past this it is the side of the track or the hull touching the ground, which the hull collider handles. Without it, a tank landing on its side or tipping over takes its whole weight on its wheels sideways and is flung into the air.")]
        [SerializeField]
        [Range(30f, 89f)]
        private float _maxGroundAngle = 60f;

        [Header("Track Run")]
        [Tooltip("For the end road wheels: which way the sloped track run leading up to the sprocket or idler faces, along this wheel's forward axis. +1 for the front wheels, -1 for the rear, 0 for wheels in the middle.")]
        [SerializeField]
        [Range(-1f, 1f)]
        private float _trackRunDirection;
        [Tooltip("How far ahead of the wheel the sloped track run reaches, along the ground, in meters.")]
        [SerializeField]
        [Min(0f)]
        private float _trackRunLength = 0.75f;
        [Tooltip("Slope of the track run, in degrees from the ground.")]
        [SerializeField]
        [Range(5f, 60f)]
        private float _trackRunAngle = 33f;
        [Tooltip("Ground checks along the track run. More follows small bumps more closely.")]
        [SerializeField]
        [Range(1, 8)]
        private int _trackRunSamples = 3;

        [Header("Visual")]
        [Tooltip("Optional wheel mesh. Should be a child of the NetworkObject's graphical object, not of this transform.")]
        [SerializeField]
        private Transform _visual;
        [Tooltip("True to spin the visual around its local X axis based on track speed.")]
        [SerializeField]
        private bool _spinVisual = true;
        #endregion

        #region Public.
        /// <summary>
        /// Which track drives this wheel.
        /// </summary>
        public TrackSide Side => _side;
        /// <summary>
        /// True if this wheel receives drive force.
        /// </summary>
        public bool Powered => _powered;
        /// <summary>
        /// True if this wheel steers (wheeled vehicles).
        /// </summary>
        public bool Steerable => _steerable;
        /// <summary>
        /// Radius of the road wheel.
        /// </summary>
        public float Radius => _radius;
        /// <summary>
        /// Width of the wheel along its axle.
        /// </summary>
        public float Width => _width;
        /// <summary>
        /// Maximum suspension travel.
        /// </summary>
        public float SuspensionTravel => _suspensionTravel;
        /// <summary>
        /// Spring force at full compression.
        /// </summary>
        public float SpringStrength => _springStrength;
        /// <summary>
        /// Suspension damping coefficient.
        /// </summary>
        public float DamperStrength => _damperStrength;
        #endregion

        #region Private.
        /// <summary>
        /// Local position of the visual at authoring time. Suspension offsets are applied relative to this.
        /// </summary>
        private Vector3 _visualRestLocalPosition;
        /// <summary>
        /// Resting rotation of the visual. Primitive cylinders have to be turned on their side to look
        /// like wheels; the spin is applied on top of this so that turn is kept.
        /// </summary>
        private Quaternion _visualRestLocalRotation = Quaternion.identity;
        /// <summary>
        /// Accumulated spin angle of the visual, in degrees. Cosmetic only -- never feeds the simulation.
        /// </summary>
        private float _visualSpinDegrees;
        /// <summary>
        /// Hub travel the visual is currently displaying. Smoothed toward the simulated value.
        /// </summary>
        private float _visualHubTravel;
        /// <summary>
        /// Rigidbody whose colliders are never treated as ground. Set by the controller.
        /// </summary>
        private Rigidbody _ignoredBody;
        /// <summary>
        /// Shared cast buffer. Used and consumed within a single call, so sharing is safe.
        /// </summary>
        private static readonly RaycastHit[] _hitBuffer = new RaycastHit[32];
        /// <summary>
        /// Solid cylinder that follows the hub. Lives on the rigidbody, not under this transform, so a scaled parent cannot squash it.
        /// </summary>
        private Transform _body;
        private Collider _bodyCollider;
        /// <summary>
        /// Low friction for the solid body: a wheel rolls, so scraping one along the ground should not grab like the hull.
        /// </summary>
        private static PhysicsMaterial _bodyMaterial;
        #endregion

        private void Awake()
        {
            if (_visual != null)
            {
                _visualRestLocalPosition = _visual.localPosition;
                _visualRestLocalRotation = _visual.localRotation;
            }

            _visualHubTravel = _suspensionTravel;
        }

        /// <summary>
        /// Queries the ground beneath this wheel.
        /// </summary>
        /// <param name = "layerMask">Layers considered drivable.</param>
        /// <param name = "extraLift">Additional cast headroom, in meters. The controller passes the distance this wheel travels in one tick so fast motion cannot tunnel.</param>
        /// <param name = "contact">Resulting contact information.</param>
        /// <returns>True if ground was found within suspension travel.</returns>
        public bool CastGround(LayerMask layerMask, float extraLift, out WheelContact contact)
        {
            contact = default;

            Transform t = transform;
            Vector3 anchor = t.position;
            Vector3 up = t.up;
            Vector3 down = -up;

            /* The cast starts ABOVE the anchor, never at it. Two reasons, both of which
             * caused wheels to sink through the ground when the cast began at the anchor:
             *
             * 1. Unity's SphereCast does not reliably report colliders the sphere already
             *    overlaps at the start -- it usually returns no hit at all. A sphere centred
             *    on the anchor starts overlapping as soon as ground comes within one radius,
             *    which is exactly what happens under load. The wheel then reads as airborne,
             *    applies no suspension force, sinks further, and never recovers.
             *
             * 2. Once the anchor is below the surface, a downward cast from inside a Terrain
             *    or Mesh collider finds nothing, so there is no restoring force at all.
             *
             * Starting high enough to clear the wheel entirely means the sweep is always
             * fully outside the ground at t=0, and ground that has risen above the anchor
             * still registers -- as negative hub travel, which the bump stop pushes back out. */
            float startOffset = _radius + _castLiftMargin + Mathf.Max(0f, extraLift);
            Vector3 castOrigin = anchor + up * startOffset;

            // Distance the hub may travel from the cast origin before it is out of suspension range.
            float maxHubDistance = startOffset + _suspensionTravel;

            float castLength = _useSphereCast ? maxHubDistance : maxHubDistance + _radius;
            // Where the hub would sit on what is directly below, or infinity if that is nothing it can roll on.
            float hubDistance = float.PositiveInfinity;
            if (CastFiltered(castOrigin, down, castLength, layerMask, out RaycastHit rh))
            {
                /* Defensive: if a sphere cast still manages to start overlapping (very deep
                 * intrusion, a collider that moved into us this tick, or the tank lying on its side)
                 * it reports distance 0, and its normal says nothing about the ground: it is either
                 * zero or simply the reverse of the cast direction, which would read as ground lined
                 * up perfectly with the suspension. Treat that as maximum intrusion and fall back to
                 * our own up axis, rather than letting that normal poison the friction basis. */
                Vector3 normal;
                float distance;
                bool facesUs;
                float groundAngle;
                if (_useSphereCast && rh.distance <= 0f)
                {
                    distance = 0f;
                    normal = up;
                    /* With no normal to go on, assume the ground faces up against gravity. Upright that
                     * changes nothing; lying on its side, the sweep starts inside the ground beside the
                     * tank, and pushing as if bottomed out would shove the hull sideways off the ground. */
                    groundAngle = Vector3.Angle(up, -Physics.gravity);
                    facesUs = groundAngle <= _maxGroundAngle;
                }
                else
                {
                    // A ray must travel the extra radius to reach the plane a sphere of the same radius would touch.
                    distance = _useSphereCast ? rh.distance : (rh.distance - _radius);
                    normal = rh.normal;
                    distance -= WidthLift(normal, up, t.right);
                    groundAngle = Vector3.Angle(normal, up);
                    facesUs = normal.sqrMagnitude >= 0.0001f && groundAngle <= _maxGroundAngle;
                }

                /* A degenerate normal, or one tilted further than _maxGroundAngle from our suspension
                 * axis, means we hit a wall, a backface, or flat ground while the tank lies on its
                 * side, rather than ground this wheel can stand on. Treating it as ground would apply
                 * suspension force sideways and drag the tank into the geometry or fling it upward.
                 *
                 * A sphere swept down from above also lands on the top corner of a step as soon as
                 * the wheel's front comes within one radius of it, even when the step is taller than
                 * the wheel could ever roll onto. Read as ground, that is an instant jump of the hub
                 * into the bump stop, which throws the hull into the air. A real wheel just meets the
                 * face, and the sloped track run in front of it is what climbs. So ground that is
                 * both above full compression and reached at a steep edge is left to the track run.
                 * Flat ground above full compression (sinking in, a hard landing) is still ground and
                 * still pushed back out. */
                bool steepEdgeAbove = distance < startOffset && Vector3.Angle(normal, up) > _maxClimbEdgeAngle;
                if (facesUs && !steepEdgeAbove)
                {
                    hubDistance = distance;
                    contact.Normal = normal;
                    contact.Support = SupportAt(groundAngle);
                    contact.Body = rh.rigidbody;
                }
            }

            /* The end road wheels sit under the sloped runs of track that lead up to the sprocket
             * and idler. When the tank drives at a step, that slope meets it first, and as the tank
             * rolls on, the point of contact slides down the slope, lifting the wheel a little more
             * each tick. So ground ahead along the run counts, lowered by how high the run is above
             * the ground at that distance. The wheel then rises at the slope's angle rather than
             * jumping onto the step in one tick, and the contact pushes along the slope's normal,
             * back as well as up, so climbing slows the tank like it should. Stateless, like the
             * rest of the wheel. */
            if (_trackRunDirection != 0f && _trackRunLength > 0f && _trackRunSamples > 0)
            {
                Vector3 runDirection = Vector3.ProjectOnPlane(t.forward * Mathf.Sign(_trackRunDirection), up).normalized;
                float slope = Mathf.Tan(_trackRunAngle * Mathf.Deg2Rad);
                for (int i = 1; i <= _trackRunSamples; i++)
                {
                    float along = _trackRunLength * i / _trackRunSamples;
                    if (!CastFiltered(castOrigin + runDirection * along, down, castLength, layerMask, out RaycastHit runHit))
                        continue;
                    float runAngle = Vector3.Angle(runHit.normal, up);
                    if (runHit.distance <= 0f || runAngle > _maxGroundAngle)
                        continue;

                    // Ground at this point lifts the wheel by its height less the run's height above the ground there.
                    float distance = (_useSphereCast ? runHit.distance : runHit.distance - _radius) - WidthLift(runHit.normal, up, t.right) + along * slope;
                    if (distance >= hubDistance)
                        continue;

                    hubDistance = distance;
                    contact.Normal = (up - runDirection * slope).normalized;
                    contact.Support = SupportAt(runAngle);
                    contact.Body = runHit.rigidbody;
                }
            }

            if (float.IsPositiveInfinity(hubDistance))
                return SetAirborne(ref contact, anchor, up, down);

            // Hub travel measured from the anchor. Negative means ground has intruded above it.
            float hubTravel = hubDistance - startOffset;

            // Ground is within the cast but beyond suspension reach, so the wheel is hanging.
            if (hubTravel > _suspensionTravel)
                return SetAirborne(ref contact, anchor, up, down);

            contact.Grounded = true;
            contact.HubTravel = hubTravel;
            contact.Penetration = Mathf.Max(0f, -hubTravel);

            // Compression above 1 drives the bump stop. Capped so a deep intrusion cannot produce unbounded force.
            contact.Compression = Mathf.Min(1f - (hubTravel / _suspensionTravel), _maxCompression);

            /* Force is applied at the physically reachable hub position, clamped to the
             * travel range, even though compression was measured unclamped. Applying force at
             * a point above the anchor would invent a torque the suspension cannot produce. */
            float clampedTravel = Mathf.Clamp(hubTravel, 0f, _suspensionTravel);
            contact.HubPosition = anchor + down * clampedTravel;

            // Derived from the hub rather than hit.point, which drifts on sphere casts over edges.
            contact.Point = contact.HubPosition + down * _radius;

            return true;
        }

        /// <summary>
        /// How much further along the suspension axis the hub must sit for the whole width of the wheel, not just its centre, to clear ground with this normal.
        /// </summary>
        private float WidthLift(Vector3 normal, Vector3 up, Vector3 axle)
        {
            /* The cast is a sphere (or a ray treated as one) of the wheel's radius, so it
             * touches tilted ground at the wheel's centre line. A wheel with width is a
             * cylinder: on ground that slopes across it, its downhill edge reaches further.
             * How far a cylinder reaches toward a plane is R cos(a) + W/2 sin(a), where a is
             * how far the plane's normal leans along the axle; the sphere reaches R. The hub
             * is lifted by the difference, measured along the suspension, so the edge carries
             * the load rather than digging into the slope. Ground facing straight up the
             * suspension, or an edge across the wheel's path, needs nothing. */
            float sinA = Mathf.Clamp01(Mathf.Abs(Vector3.Dot(normal, axle)));
            float cosA = Mathf.Sqrt(1f - sinA * sinA);
            float extra = _radius * cosA + 0.5f * _width * sinA - _radius;
            if (extra <= 0f)
                return 0f;
            return extra / Mathf.Max(0.2f, Vector3.Dot(normal, up));
        }

        /// <summary>
        /// Creates the wheel's solid body on the vehicle's rigidbody. Call once, before the first tick.
        /// </summary>
        public void CreateBody(Rigidbody rb)
        {
            if (!_solidBody || _body != null || rb == null)
                return;

            float radius = Mathf.Max(0.01f, _radius - _bodyClearance);
            GameObject go = new($"{name}Body");
            go.layer = rb.gameObject.layer;
            go.transform.SetParent(rb.transform, false);

            MeshCollider collider = go.AddComponent<MeshCollider>();
            collider.sharedMesh = BuildCylinder(radius, _width, 16);
            collider.convex = true;
            if (_bodyMaterial == null)
                _bodyMaterial = new PhysicsMaterial("WheelBody")
                {
                    dynamicFriction = 0.15f,
                    staticFriction = 0.15f,
                    frictionCombine = PhysicsMaterialCombine.Minimum,
                    bounciness = 0f,
                    bounceCombine = PhysicsMaterialCombine.Minimum,
                };
            collider.sharedMaterial = _bodyMaterial;

            _body = go.transform;
            _bodyCollider = collider;
            // Start fully compressed: tucked against the hull, where it cannot be inside the ground on spawn.
            _body.SetPositionAndRotation(transform.position, transform.rotation);
        }

        /// <summary>
        /// Moves the solid body to this tick's hub position and decides whether it is solid. Called every tick, replays included, so it always matches the simulated suspension.
        /// </summary>
        public void PlaceBody(in WheelContact contact)
        {
            if (_body == null)
                return;

            _body.SetPositionAndRotation(contact.HubPosition, transform.rotation);

            /* The solid body is only for when the vehicle is off its wheels: lying on its side or
             * upside down, where a wheel with no width sinks into whatever it lies on. Whenever
             * the vehicle is the right way up, the suspension owns the ground, even with this
             * wheel in the air: at speed the vehicle moves a fifth of a metre each tick, so a
             * solid wheel meets the ground at a crest, a landing or the foot of a slope a tick
             * before the suspension can lift it, and catches like a trip wire. Decided from the
             * pose alone, so a replay makes the same choice. */
            bool solid = Vector3.Angle(transform.up, -Physics.gravity) > _solidBodyTilt;
            if (_bodyCollider.enabled != solid)
                _bodyCollider.enabled = solid;
        }

        /// <summary>
        /// A closed cylinder around the local X axis (the axle), centred on the origin.
        /// </summary>
        private static Mesh BuildCylinder(float radius, float width, int sides)
        {
            Vector3[] vertices = new Vector3[sides * 2];
            int[] triangles = new int[sides * 12 - 12];
            float half = width * 0.5f;
            for (int i = 0; i < sides; i++)
            {
                float a = i * Mathf.PI * 2f / sides;
                Vector3 rim = new(0f, Mathf.Cos(a) * radius, Mathf.Sin(a) * radius);
                vertices[i] = rim + Vector3.left * half;
                vertices[i + sides] = rim + Vector3.right * half;
            }

            int t = 0;
            for (int i = 0; i < sides; i++)
            {
                int next = (i + 1) % sides;
                triangles[t++] = i; triangles[t++] = next; triangles[t++] = i + sides;
                triangles[t++] = next; triangles[t++] = next + sides; triangles[t++] = i + sides;
            }
            for (int i = 1; i < sides - 1; i++)
            {
                triangles[t++] = 0; triangles[t++] = i + 1; triangles[t++] = i;
                triangles[t++] = sides; triangles[t++] = sides + i; triangles[t++] = sides + i + 1;
            }

            Mesh mesh = new() { name = "WheelBody", vertices = vertices, triangles = triangles };
            mesh.RecalculateBounds();
            mesh.RecalculateNormals();
            return mesh;
        }

        /// <summary>
        /// Share of the suspension force ground at this angle to the suspension axis can carry.
        /// </summary>
        private float SupportAt(float groundAngle)
        {
            if (groundAngle <= _fullSupportAngle)
                return 1f;
            return 1f - Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(_fullSupportAngle, Mathf.Max(_maxGroundAngle, _fullSupportAngle + 0.01f), groundAngle));
        }

        /// <summary>
        /// Tells this wheel which rigidbody's colliders are its own, so they are never mistaken for ground.
        /// </summary>
        public void SetIgnoredBody(Rigidbody rb) => _ignoredBody = rb;

        /// <summary>
        /// Casts and returns the nearest hit that is not part of the tank itself.
        /// </summary>
        private bool CastFiltered(Vector3 origin, Vector3 direction, float distance, LayerMask layerMask, out RaycastHit best)
        {
            /* The cast starts above the anchor, which is usually inside the hull. A single-hit
             * cast would return the hull itself whenever the ground mask includes the tank's
             * own layer, and the wheel would then ride on its own chassis. Filtering by
             * rigidbody removes that failure mode regardless of how layers are configured. */
            int count = _useSphereCast
                ? Physics.SphereCastNonAlloc(origin, _radius, direction, _hitBuffer, distance, layerMask, QueryTriggerInteraction.Ignore)
                : Physics.RaycastNonAlloc(origin, direction, _hitBuffer, distance, layerMask, QueryTriggerInteraction.Ignore);

            best = default;
            float bestDistance = float.MaxValue;
            bool found = false;

            for (int i = 0; i < count; i++)
            {
                RaycastHit h = _hitBuffer[i];

                if (_ignoredBody != null && h.rigidbody == _ignoredBody)
                    continue;

                /* Strictly nearest, with no tie-break on instance id. Instance ids differ
                 * between server and client, so using one to break ties would be a genuine
                 * source of desync. */
                if (h.distance < bestDistance)
                {
                    bestDistance = h.distance;
                    best = h;
                    found = true;
                }
            }

            return found;
        }

        /// <summary>
        /// Fills contact with the fully extended, non-grounded pose.
        /// </summary>
        private bool SetAirborne(ref WheelContact contact, Vector3 anchor, Vector3 up, Vector3 down)
        {
            contact.Grounded = false;
            contact.HubTravel = _suspensionTravel;
            contact.Compression = 0f;
            contact.Penetration = 0f;
            contact.Support = 0f;
            contact.Body = null;
            contact.Normal = up;
            contact.HubPosition = anchor + down * _suspensionTravel;
            contact.Point = contact.HubPosition + down * _radius;
            return false;
        }

        /// <summary>
        /// Returns the spring force for a compression value, including bump stop stiffening past full compression.
        /// </summary>
        public float GetSpringForce(float compression)
        {
            if (compression <= 1f)
                return compression * _springStrength;

            /* Past full compression the ground is intruding into the suspension. Ramping
             * stiffness hard here is what actually ejects the wheel instead of letting it
             * settle deeper each tick. */
            return _springStrength + (compression - 1f) * _springStrength * _bumpStopMultiplier;
        }

        /// <summary>
        /// Overwrites spring and damper with values derived from the load this wheel must carry.
        /// </summary>
        /// <param name = "massPerWheel">Share of hull mass resting on this wheel.</param>
        /// <param name = "gravity">Total downward acceleration, including any extra gravity.</param>
        /// <param name = "targetCompression">Desired resting compression, 0 to 1.</param>
        /// <param name = "dampingRatio">1 is critically damped. Around 0.6 to 0.8 feels right for a tank.</param>
        public void Calibrate(float massPerWheel, float gravity, float targetCompression, float dampingRatio)
        {
            targetCompression = Mathf.Clamp(targetCompression, 0.05f, 0.9f);

            // Force needed at the target compression to hold this wheel's share of the hull up.
            _springStrength = (massPerWheel * gravity) / targetCompression;

            /* Critical damping for a spring-mass system is 2 * sqrt(k * m), where k is force
             * per meter of travel. Scaling by the ratio gives a predictable, slightly
             * underdamped response rather than a number guessed by feel. */
            float springPerMeter = _springStrength / Mathf.Max(0.0001f, _suspensionTravel);
            _damperStrength = 2f * dampingRatio * Mathf.Sqrt(springPerMeter * massPerWheel);
        }

        /// <summary>
        /// Updates the wheel mesh. Purely cosmetic -- safe to call at frame rate and never during a replay.
        /// </summary>
        /// <param name = "hubTravel">Simulated hub travel to display.</param>
        /// <param name = "trackSpeed">Surface speed of the track, in meters/second.</param>
        /// <param name = "deltaTime">Unscaled frame delta.</param>
        /// <param name = "smoothing">Suspension visual smoothing rate. Higher snaps faster.</param>
        /// <param name = "steerDegrees">Steering angle to show, degrees about the vehicle's up axis. Positive turns right.</param>
        public void UpdateVisual(float hubTravel, float trackSpeed, float deltaTime, float smoothing, float steerDegrees = 0f)
        {
            if (_visual == null)
                return;

            /* Suspension is simulated at tick rate but drawn at frame rate. Interpolating
             * here keeps wheels from stepping visibly on low tick rates, and costs nothing
             * because this value never re-enters the simulation. */
            // Simulated travel goes negative while recovering from penetration; the mesh must not follow it above the anchor.
            hubTravel = Mathf.Clamp(hubTravel, 0f, _suspensionTravel);
            _visualHubTravel = Mathf.Lerp(_visualHubTravel, hubTravel, 1f - Mathf.Exp(-smoothing * deltaTime));

            _visual.localPosition = _visualRestLocalPosition + Vector3.down * _visualHubTravel;

            if (_spinVisual && _radius > 0.0001f)
            {
                _visualSpinDegrees += (trackSpeed / _radius) * Mathf.Rad2Deg * deltaTime;
                _visualSpinDegrees %= 360f;
            }

            // Steer about the vehicle's up axis, then spin about the (steered) axle, keeping the rest pose.
            // Positive track speed (forward) rolls the top of the wheel forward.
            if (_spinVisual || _steerable)
                _visual.localRotation = Quaternion.Euler(0f, steerDegrees, 0f) * Quaternion.Euler(_visualSpinDegrees, 0f, 0f) * _visualRestLocalRotation;
        }

        private void OnDrawGizmosSelected()
        {
            Transform t = transform;
            Vector3 origin = t.position;
            Vector3 down = -t.up;
            Vector3 extended = origin + down * _suspensionTravel;

            // Travel range.
            Gizmos.color = Color.yellow;
            Gizmos.DrawLine(origin, extended);

            // Hub at full compression.
            Gizmos.color = new Color(1f, 0.4f, 0.1f, 1f);
            Gizmos.DrawWireSphere(origin, _radius);

            // Hub at full extension.
            Gizmos.color = Color.green;
            Gizmos.DrawWireSphere(extended, _radius);

            // Width of the solid wheel at full extension.
            Gizmos.color = Color.cyan;
            Vector3 halfWidth = t.right * (_width * 0.5f);
            Gizmos.DrawLine(extended - halfWidth + down * _radius, extended + halfWidth + down * _radius);
            Gizmos.DrawLine(extended - halfWidth - down * _radius, extended + halfWidth - down * _radius);
        }
    }
}
