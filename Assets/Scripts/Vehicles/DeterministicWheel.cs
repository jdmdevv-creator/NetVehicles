using UnityEngine;
using UnityEngine.Serialization;

namespace TankPrediction
{
    /// <summary>Which track this wheel is driven by.</summary>
    public enum TrackSide : byte
    {
        Left = 0,
        Right = 1,
    }

    /// <summary>One wheel's ground query, worked out fresh each tick.</summary>
    public struct WheelContact
    {
        public bool Grounded;
        public Vector3 Point;
        public Vector3 Normal;
        public Vector3 HubPosition;
        /// <summary>How far the hub hangs below its anchor; 0 is fully compressed.</summary>
        public float HubTravel;
        /// <summary>0 fully extended, 1 bottomed out, above 1 pushed past the bump stop.</summary>
        public float Compression;
        /// <summary>How far the ground has risen above the anchor, m (0 when healthy).</summary>
        public float Penetration;
        /// <summary>Share of the suspension force the ground can carry, fading as it tilts away from the axis.</summary>
        public float Support;
        /// <summary>The surface's rigidbody, or null for static ground.</summary>
        public Rigidbody Body;
        /// <summary>Ground found by a tank's sloped track run rather than the wheel itself.</summary>
        public bool TrackRun;
        /// <summary>The tyre presses on an edge it can't stand on (kerb, tall step, wall).</summary>
        public bool Face;
        public Vector3 FaceNormal; // out of the obstacle, toward the tyre
        public Vector3 FacePoint;
        public Rigidbody FaceBody;
        public float FaceDepth;    // overlap, m
    }

    /// <summary>
    /// Cast-based suspension wheel in place of WheelCollider, whose hidden state can't be replayed.
    /// It keeps no simulation state between ticks, so replays match. Put it under the rigidbody
    /// root, not the graphical object; the mesh goes in Visual.
    /// </summary>
    [DisallowMultipleComponent]
    public class DeterministicWheel : MonoBehaviour
    {
        [Header("Drive")]
        [Tooltip("Which track drives this wheel. Determines the target track speed used for traction.")]
        [SerializeField] private TrackSide _side = TrackSide.Left;
        [Tooltip("True if this wheel receives drive force from its track. Uncheck for idler/return rollers that only carry suspension load.")]
        [SerializeField] private bool _powered = true;
        [Tooltip("Wheeled vehicles only: true if this wheel turns to steer. Wheels ahead of the fixed axles steer into the turn; wheels behind them steer the other way, as on long trucks. The controller works out every wheel's angle from one turning point so none of them scrub.")]
        [SerializeField] private bool _steerable;

        [Header("Suspension")]
        [Tooltip("Maximum suspension travel, in meters. The hub hangs this far below the anchor when fully extended.")]
        [SerializeField] private float _suspensionTravel = 0.35f;
        [Tooltip("Spring force at full compression, in Newtons. A good starting point is (rigidbody mass * 9.81 / wheelCount) * 4.")]
        [SerializeField] private float _springStrength = 45000f;
        [Tooltip("Damping force per meter/second of suspension velocity. Roughly 8-15% of spring strength is a stable range.")]
        [SerializeField] private float _damperStrength = 4500f;
        [Tooltip("Stiffness multiplier once compression passes 1. This is the bump stop that pushes the wheel back out when ground intrudes past full compression.")]
        [SerializeField] private float _bumpStopMultiplier = 10f;
        [Tooltip("Hard ceiling on compression, so a deep intrusion cannot produce an unbounded spring force.")]
        [SerializeField] private float _maxCompression = 3f;

        [Header("Wheel")]
        [Tooltip("Radius of the road wheel, in meters.")]
        [SerializeField] private float _radius = 0.32f;
        [Tooltip("Width of the wheel along its axle, in meters: the tyre, or for a tracked vehicle the track that wraps it. The wheel is a solid cylinder this wide, and on ground that slopes across it the edge touches first.")]
        [SerializeField, Min(0.01f)] private float _width = 0.3f;
        [Tooltip("How rounded the tyre's (or track's) edges are, meters. Ground under the outer edge of the tread is felt through this rounding, so a low lip rolls under the edge smoothly, and anything taller presses on the tyre's side instead of lifting it.")]
        [SerializeField, Min(0.01f)] private float _shoulderRadius = 0.06f;
        [Tooltip("How much a kerb, step or wall ahead of this wheel holds it back, 0 to 1, on top of the vehicle's Obstacle Resistance. On a tank only the front road wheels need it: the track rides over edges as one belt, and the wheels behind follow it up. Edges at the wheel's side still push it sideways either way.")]
        [SerializeField, Range(0f, 1f), FormerlySerializedAs("_forwardResistance")] private float _resistanceAhead = 1f;
        [Tooltip("As Resistance Ahead, for a kerb, step or wall behind this wheel, which it meets reversing. On a tank only the rear road wheels need it.")]
        [SerializeField, Range(0f, 1f)] private float _resistanceBehind = 1f;
        [Tooltip("Give the wheel a solid body: a cylinder collider that follows the hub, so the wheel's sides and tread are solid to anything they hit (lying on its side, scraping a wall, a kerb side-on). The suspension still carries the vehicle; the body sits just clear of the ground while it does.")]
        [SerializeField] private bool _solidBody = true;
        [Tooltip("How much smaller in radius the solid body is than the wheel, in meters. That gap keeps it off the ground while the suspension is doing its job, so the two never fight.")]
        [SerializeField, Range(0f, 0.2f)] private float _bodyClearance = 0.1f;
        [Tooltip("Degrees the vehicle must be tipped from upright before the solid body turns on. Below it the suspension handles all ground contact; above it (on its side, upside down) the wheel is solid.")]
        [SerializeField, Range(20f, 90f)] private float _solidBodyTilt = 60f;
        [Tooltip("True to sweep a sphere instead of a ray. Sphere casts roll over rubble and gaps instead of dropping into them, at slightly higher cost.")]
        [SerializeField] private bool _useSphereCast = true;
        [Tooltip("How far above the anchor the cast begins, beyond the wheel radius. This is the headroom available to detect and recover from ground that has risen above the anchor.")]
        [SerializeField] private float _castLiftMargin = 0.25f;
        [Tooltip("Ground hit at an edge tilted more than this many degrees, above full compression, is a face the wheel is running into rather than ground it can roll onto. It is ignored here; the track run (below) is what climbs it.")]
        [SerializeField, Range(5f, 85f)] private float _maxClimbEdgeAngle = 30f;
        [Tooltip("Ground tilted up to this many degrees from the suspension axis carries the wheel's full suspension force. Beyond it the force fades out, reaching nothing at Max Ground Angle.")]
        [SerializeField, Range(10f, 85f)] private float _fullSupportAngle = 40f;
        [Tooltip("Ground tilted more than this many degrees from the suspension axis is never ground the wheel stands on. A road wheel presses the ground only through the bottom of its track, so past this it is the side of the track or the hull touching the ground, which the hull collider handles. Without it, a tank landing on its side or tipping over takes its whole weight on its wheels sideways and is flung into the air.")]
        [SerializeField, Range(30f, 89f)] private float _maxGroundAngle = 60f;

        [Header("Track Run")]
        [Tooltip("For the end road wheels: which way the sloped track run leading up to the sprocket or idler faces, along this wheel's forward axis. +1 for the front wheels, -1 for the rear, 0 for wheels in the middle.")]
        [SerializeField, Range(-1f, 1f)] private float _trackRunDirection;
        [Tooltip("How far ahead of the wheel the sloped track run reaches, along the ground, in meters.")]
        [SerializeField, Min(0f)] private float _trackRunLength = 0.75f;
        [Tooltip("Slope of the track run, in degrees from the ground.")]
        [SerializeField, Range(5f, 60f)] private float _trackRunAngle = 33f;
        [Tooltip("Ground checks along the track run. More follows small bumps more closely.")]
        [SerializeField, Range(1, 8)] private int _trackRunSamples = 3;

        [Header("Visual")]
        [Tooltip("Optional wheel mesh. Should be a child of the NetworkObject's graphical object, not of this transform.")]
        [SerializeField] private Transform _visual;
        [Tooltip("True to spin the visual around its local X axis based on track speed.")]
        [SerializeField] private bool _spinVisual = true;

        public TrackSide Side => _side;
        public bool Powered => _powered;
        public bool Steerable => _steerable;
        public float MaxClimbEdgeAngle => _maxClimbEdgeAngle;
        public float ResistanceAhead => _resistanceAhead;
        public float ResistanceBehind => _resistanceBehind;
        public float Radius => _radius;
        public float Width => _width;
        public float SuspensionTravel => _suspensionTravel;
        public Transform Visual => _visual;
        public float SpringStrength => _springStrength;
        public float DamperStrength => _damperStrength;

        // Visuals only; never read by the simulation.
        private Vector3 _visualRestLocalPosition;
        private Quaternion _visualRestLocalRotation = Quaternion.identity;
        private float _visualSpinDegrees;
        private float _visualHubTravel;
        private WheelContact _gizmoContact;
        private bool _hasGizmoContact;

        private Rigidbody _ignoredBody; // never ground
        private static readonly RaycastHit[] _hitBuffer = new RaycastHit[32];
        private static readonly RaycastHit[] _shoulderBuffer = new RaycastHit[32];
        // Colliders this cast touched that the tyre may press on (scratch for one CastGround).
        private readonly Collider[] _faceCandidates = new Collider[8];
        private int _faceCandidateCount;
        // The tyre's cylinder for ComputePenetration only: a trigger on Ignore Raycast, parked far below the world.
        private MeshCollider _probe;
        // Solid cylinder following the hub, on the rigidbody so a scaled parent can't squash it.
        private Transform _body;
        private Collider _bodyCollider;
        private static PhysicsMaterial _bodyMaterial; // low friction: a wheel rolls

        private void Awake()
        {
            if (_visual != null)
            {
                _visualRestLocalPosition = _visual.localPosition;
                _visualRestLocalRotation = _visual.localRotation;
            }

            _visualHubTravel = _suspensionTravel;
        }

        /// <summary>Queries the ground under this wheel; extraLift is extra headroom (how far it moves this tick). True if grounded.</summary>
        public bool CastGround(LayerMask layerMask, float extraLift, out WheelContact contact)
        {
            bool grounded = CastGroundCore(layerMask, extraLift, out contact);
            _gizmoContact = contact;
            _hasGizmoContact = true;
            return grounded;
        }

        private bool CastGroundCore(LayerMask layerMask, float extraLift, out WheelContact contact)
        {
            contact = default;
            _faceCandidateCount = 0;

            Transform t = transform;
            Vector3 anchor = t.position;
            Vector3 up = t.up;
            Vector3 down = -up;

            // Start above the wheel, so the sweep never begins inside the ground (it would miss it).
            // Ground above the anchor reads as negative travel, which the bump stop pushes back out.
            float startOffset = _radius + _castLiftMargin + Mathf.Max(0f, extraLift);
            Vector3 castOrigin = anchor + up * startOffset;

            // Distance the hub may travel from the cast origin before it is out of suspension range.
            float maxHubDistance = startOffset + _suspensionTravel;

            float castLength = _useSphereCast ? maxHubDistance : maxHubDistance + _radius;
            // Where the hub would sit on what is directly below, or infinity if that is nothing it can roll on.
            float hubDistance = float.PositiveInfinity;
            if (CastFiltered(castOrigin, down, castLength, layerMask, startOffset, out RaycastHit rh, out float castHubDistance))
            {
                // A sweep that starts overlapping says nothing about the ground: full intrusion, along our up axis.
                Vector3 normal;
                float distance;
                bool facesUs;
                float groundAngle;
                if (_useSphereCast && rh.distance <= 0f)
                {
                    distance = 0f;
                    normal = up;
                    // No normal: assume the ground faces up, so a tank on its side isn't shoved sideways.
                    groundAngle = Vector3.Angle(up, -Physics.gravity);
                    facesUs = groundAngle <= _maxGroundAngle;
                }
                else
                {
                    // Already converted to hub distance, width included (CastFiltered).
                    distance = castHubDistance;
                    normal = rh.normal;
                    groundAngle = Vector3.Angle(normal, up);
                    facesUs = normal.sqrMagnitude >= 0.0001f && groundAngle <= _maxGroundAngle;
                }

                /* Not ground: a normal too far off the suspension (a wall, a backface, lying on its side), or a
                 * steep edge above full compression (a step too tall to roll onto; the track run climbs those). */
                bool steepEdgeAbove = distance < startOffset && Vector3.Angle(normal, up) > _maxClimbEdgeAngle;
                if (facesUs && !steepEdgeAbove)
                {
                    hubDistance = distance;
                    contact.Normal = normal;
                    contact.Support = SupportAt(groundAngle);
                    contact.Body = rh.rigidbody;
                }
            }

            // End road wheels: ground ahead under the sloped track run lifts the wheel at the run's slope,
            // pushing back as well as up, so it climbs a step instead of jumping onto it.
            if (_trackRunDirection != 0f && _trackRunLength > 0f && _trackRunSamples > 0)
            {
                Vector3 runDirection = Vector3.ProjectOnPlane(t.forward * Mathf.Sign(_trackRunDirection), up).normalized;
                float slope = Mathf.Tan(_trackRunAngle * Mathf.Deg2Rad);
                for (int i = 1; i <= _trackRunSamples; i++)
                {
                    float along = _trackRunLength * i / _trackRunSamples;
                    if (!CastFiltered(castOrigin + runDirection * along, down, castLength, layerMask, float.NaN, out RaycastHit runHit, out float runHubDistance))
                        continue;
                    float runAngle = Vector3.Angle(runHit.normal, up);
                    if (runHit.distance <= 0f || runAngle > _maxGroundAngle)
                        continue;

                    // Ground at this point lifts the wheel by its height less the run's height above the ground there.
                    float distance = runHubDistance + along * slope;
                    if (distance >= hubDistance)
                        continue;

                    hubDistance = distance;
                    contact.Normal = (up - runDirection * slope).normalized;
                    contact.Support = SupportAt(runAngle);
                    contact.Body = runHit.rigidbody;
                    contact.TrackRun = true;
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

            // Force goes at the reachable hub position, so no torque the suspension couldn't make.
            float clampedTravel = Mathf.Clamp(hubTravel, 0f, _suspensionTravel);
            contact.HubPosition = anchor + down * clampedTravel;

            // Derived from the hub rather than hit.point, which drifts on sphere casts over edges.
            contact.Point = contact.HubPosition + down * _radius;

            ResolveFace(ref contact);
            return true;
        }

        /// <summary>Raises this wheel to hubTravel because the track is held up by a neighbour (whose ground it takes if it has none).</summary>
        public void LiftOnTrack(ref WheelContact contact, float hubTravel, in WheelContact neighbour)
        {
            if (!contact.Grounded)
            {
                contact.Normal = neighbour.Normal;
                contact.Support = neighbour.Support;
                contact.Body = neighbour.Body;
            }

            Transform t = transform;
            contact.Grounded = true;
            contact.TrackRun = true;
            contact.HubTravel = hubTravel;
            contact.Penetration = Mathf.Max(0f, -hubTravel);
            contact.Compression = Mathf.Min(1f - (hubTravel / _suspensionTravel), _maxCompression);
            contact.HubPosition = t.position - t.up * Mathf.Clamp(hubTravel, 0f, _suspensionTravel);
            contact.Point = contact.HubPosition - t.up * _radius;
            _gizmoContact = contact;
        }

        /// <summary>Notes a collider the casts touched, for ResolveFace to check.</summary>
        private void RecordFace(Collider collider)
        {
            for (int i = 0; i < _faceCandidateCount; i++)
            {
                if (_faceCandidates[i] == collider)
                    return;
            }
            if (_faceCandidateCount < _faceCandidates.Length)
                _faceCandidates[_faceCandidateCount++] = collider;
        }

        /// <summary>Once the hub is placed, finds what presses on the tyre from the side or front: a kerb, a step's face, a wall.</summary>
        private void ResolveFace(ref WheelContact contact)
        {
            if (_faceCandidateCount == 0)
                return;

            // Tipped over, the solid body takes over everything the wheel's sides touch.
            if (Vector3.Angle(transform.up, -Physics.gravity) > _solidBodyTilt)
                return;

            // The casts only see what's under the tyre, so test the tyre's cylinder against what they touched:
            // overlap pushed out sideways or back is pressing on it; straight up is just ground.
            if (_probe == null)
            {
                GameObject go = new($"{name}Probe") { hideFlags = HideFlags.HideAndDontSave, layer = 2 };
                go.transform.position = new Vector3(0f, -100000f, 0f);
                _probe = go.AddComponent<MeshCollider>();
                _probe.sharedMesh = BuildCylinder(_radius, _width, 24);
                _probe.convex = true;
                _probe.isTrigger = true;
            }

            Vector3 up = transform.up;
            Vector3 axle = transform.right;
            Quaternion rotation = transform.rotation;
            float deepest = 0f;
            Vector3 deepestDirection = default;
            Collider deepestCollider = null;

            for (int i = 0; i < _faceCandidateCount; i++)
            {
                Collider other = _faceCandidates[i];
                if (other == null || !other.enabled)
                    continue;
                if (!Physics.ComputePenetration(_probe, contact.HubPosition, rotation, other, other.transform.position, other.transform.rotation, out Vector3 direction, out float depth))
                    continue;
                if (Vector3.Angle(direction, up) <= _maxClimbEdgeAngle)
                    continue;
                // Strictly deepest; no tie-break on instance ids, which differ between machines.
                if (depth > deepest)
                {
                    deepest = depth;
                    deepestDirection = direction;
                    deepestCollider = other;
                }
            }

            if (deepestCollider == null)
                return;

            // Where the tyre's surface meets it: the tyre's furthest point against the push, less the overlap.
            float alongAxle = Mathf.Abs(Vector3.Dot(deepestDirection, axle));
            float reach = _radius * Mathf.Sqrt(Mathf.Max(0f, 1f - alongAxle * alongAxle)) + 0.5f * _width * alongAxle;

            contact.Face = true;
            contact.FaceNormal = deepestDirection;
            contact.FacePoint = contact.HubPosition - deepestDirection * (reach - deepest);
            contact.FaceBody = deepestCollider.attachedRigidbody;
            contact.FaceDepth = deepest;
        }

        private void OnDestroy()
        {
            if (_probe != null)
            {
                if (Application.isPlaying)
                    Destroy(_probe.gameObject);
                else
                    DestroyImmediate(_probe.gameObject);
            }
        }

        /// <summary>How much further along the suspension axis the hub must sit for the whole width of the wheel, not just its centre, to clear ground with this normal.</summary>
        private float WidthLift(Vector3 normal, Vector3 up, Vector3 axle)
        {
            // A wide wheel's downhill edge reaches further on a cross-slope (R cos a + W/2 sin a): lift the hub by the difference.
            float sinA = Mathf.Clamp01(Mathf.Abs(Vector3.Dot(normal, axle)));
            float cosA = Mathf.Sqrt(1f - sinA * sinA);
            float extra = _radius * cosA + 0.5f * _width * sinA - _radius;
            if (extra <= 0f)
                return 0f;
            return extra / Mathf.Max(0.2f, Vector3.Dot(normal, up));
        }

        /// <summary>Creates the wheel's solid body on the vehicle's rigidbody. Call once, before the first tick.</summary>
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

        /// <summary>Moves the solid body to this tick's hub position and decides whether it is solid. Called every tick, replays included, so it always matches the simulated suspension.</summary>
        public void PlaceBody(in WheelContact contact)
        {
            if (_body == null)
                return;

            _body.SetPositionAndRotation(contact.HubPosition, transform.rotation);

            // Solid only when tipped past Solid Body Tilt. Upright, a solid wheel would catch on crests a tick before the suspension lifts it.
            bool solid = Vector3.Angle(transform.up, -Physics.gravity) > _solidBodyTilt;
            if (_bodyCollider.enabled != solid)
                _bodyCollider.enabled = solid;
        }

        /// <summary>A closed cylinder around the local X axis (the axle), centred on the origin.</summary>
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

        /// <summary>Share of the suspension force ground at this angle to the suspension axis can carry.</summary>
        private float SupportAt(float groundAngle)
        {
            if (groundAngle <= _fullSupportAngle)
                return 1f;
            return 1f - Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(_fullSupportAngle, Mathf.Max(_maxGroundAngle, _fullSupportAngle + 0.01f), groundAngle));
        }

        /// <summary>Tells this wheel which rigidbody's colliders are its own, so they are never mistaken for ground.</summary>
        public void SetIgnoredBody(Rigidbody rb) => _ignoredBody = rb;

        /// <summary>
        /// Nearest hit the tyre could stand on (not the vehicle), as hub distance; every collider touched
        /// goes to RecordFace. climbLimit: steep edges nearer than this are faces (NaN: ground only).
        /// </summary>
        private bool CastFiltered(Vector3 origin, Vector3 direction, float distance, LayerMask layerMask, float climbLimit,
            out RaycastHit best, out float hubDistance)
        {
            // Filter by rigidbody so the wheel never rides on its own hull, however the layers are set.
            // The vehicle's own physics scene: the default one in a game, a tool's preview scene offline.
            PhysicsScene physics = gameObject.scene.GetPhysicsScene();
            int count = _useSphereCast
                ? physics.SphereCast(origin, _radius, direction, _hitBuffer, distance, layerMask, QueryTriggerInteraction.Ignore)
                : physics.Raycast(origin, direction, _hitBuffer, distance, layerMask, QueryTriggerInteraction.Ignore);

            best = default;
            hubDistance = float.MaxValue;
            bool found = false;

            Vector3 up = -direction;
            Vector3 axle = transform.right;
            float halfWidth = 0.5f * _width;
            float shoulder = Mathf.Min(_shoulderRadius, halfWidth, _radius);
            bool recordFaces = !float.IsNaN(climbLimit);

            for (int i = 0; i < count; i++)
            {
                RaycastHit h = _hitBuffer[i];

                if (_ignoredBody != null && h.rigidbody == _ignoredBody)
                    continue;

                // Anything the tyre's sweep touched may be pressing on its side or front.
                if (recordFaces)
                    RecordFace(h.collider);

                float candidate;
                if (!_useSphereCast)
                {
                    // A ray must travel the extra radius to reach the plane a sphere of the same radius would touch.
                    candidate = h.distance - _radius - WidthLift(h.normal, up, axle);
                }
                else if (h.distance <= 0f)
                {
                    // Started overlapping: no usable point or normal. CastGround treats it as maximum intrusion.
                    candidate = 0f;
                }
                else
                {
                    // Outside the tread's width, feel the collider through the tyre's rounded shoulder instead:
                    // a low lip rolls under it, anything taller presses on the tyre's side.
                    Vector3 centre = origin + direction * h.distance;
                    float lateral = Vector3.Dot(h.point - centre, axle);
                    // The outer Shoulder Radius of the tread is the rounding, not flat tread.
                    if (Mathf.Abs(lateral) <= halfWidth - shoulder + 0.001f)
                    {
                        candidate = h.distance - WidthLift(h.normal, up, axle);
                    }
                    else
                    {
                        Vector3 offset = axle * (Mathf.Sign(lateral) * (halfWidth - shoulder)) + direction * (_radius - shoulder);
                        if (!SweepShoulder(gameObject.scene.GetPhysicsScene(), origin + offset, shoulder, direction, distance, layerMask, h.collider, out RaycastHit edgeHit))
                            continue;
                        h = edgeHit;
                        // The shoulder moves with the hub, so its sweep distance is the hub's.
                        candidate = edgeHit.distance;
                    }
                }

                // Too steep to stand on, or a steep edge above full compression: not ground (ResolveFace decides if it presses).
                float angle = Vector3.Angle(h.normal, up);
                bool runningInto = recordFaces && candidate < climbLimit && angle > _maxClimbEdgeAngle;
                if (h.distance > 0f && (angle > _maxGroundAngle || runningInto))
                    continue;

                // Strictly nearest: no tie-break on instance ids, which differ between machines.
                if (candidate < hubDistance)
                {
                    hubDistance = candidate;
                    best = h;
                    found = true;
                }
            }

            return found;
        }

        /// <summary>Sweeps the rounded edge of the tread down against one collider.</summary>
        private static bool SweepShoulder(PhysicsScene physics, Vector3 origin, float radius, Vector3 direction, float distance, LayerMask layerMask, Collider target, out RaycastHit hit)
        {
            hit = default;
            int count = physics.SphereCast(origin, radius, direction, _shoulderBuffer, distance, layerMask, QueryTriggerInteraction.Ignore);
            bool found = false;
            for (int i = 0; i < count; i++)
            {
                RaycastHit h = _shoulderBuffer[i];
                // Started overlapping: no usable point or normal.
                if (h.collider != target || h.distance <= 0f)
                    continue;
                if (!found || h.distance < hit.distance)
                {
                    hit = h;
                    found = true;
                }
            }
            return found;
        }

        /// <summary>Fills contact with the fully extended, non-grounded pose.</summary>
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
            ResolveFace(ref contact);
            return false;
        }

        /// <summary>Returns the spring force for a compression value, including bump stop stiffening past full compression.</summary>
        public float GetSpringForce(float compression)
        {
            if (compression <= 1f)
                return compression * _springStrength;

            // Bump stop: much stiffer past full compression.
            return _springStrength + (compression - 1f) * _springStrength * _bumpStopMultiplier;
        }

        /// <summary>Sets spring and damper from the load this wheel carries (dampingRatio 1 = critical).</summary>
        public void Calibrate(float massPerWheel, float gravity, float targetCompression, float dampingRatio)
        {
            targetCompression = Mathf.Clamp(targetCompression, 0.05f, 0.9f);

            // Force needed at the target compression to hold this wheel's share of the hull up.
            _springStrength = (massPerWheel * gravity) / targetCompression;

            // Critical damping is 2 * sqrt(k * m).
            float springPerMeter = _springStrength / Mathf.Max(0.0001f, _suspensionTravel);
            _damperStrength = 2f * dampingRatio * Mathf.Sqrt(springPerMeter * massPerWheel);
        }

        /// <summary>Moves, spins and steers the mesh. Looks only: frame rate, never in a replay.</summary>
        public void UpdateVisual(float hubTravel, float trackSpeed, float deltaTime, float smoothing, float steerDegrees = 0f)
        {
            if (_visual == null)
                return;

            // Smoothed at frame rate, and kept between the anchor and full travel.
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
            Vector3 up = t.up;
            Vector3 top = t.position;
            Vector3 bottom = top - up * _suspensionTravel;

            // Range of motion: the travel line with a cap at each end.
            Gizmos.color = new Color(0.85f, 0.85f, 0.85f, 0.6f);
            Gizmos.DrawLine(top, bottom);
            Vector3 cap = t.forward * 0.06f;
            Gizmos.DrawLine(top - cap, top + cap);
            Gizmos.DrawLine(bottom - cap, bottom + cap);

            // The simulation's latest contact while playing; in the editor, a cast against the scene.
            WheelContact c;
            if (Application.isPlaying)
            {
                if (!_hasGizmoContact)
                    return;
                c = _gizmoContact;
            }
            else
            {
                Rigidbody ignored = _ignoredBody;
                _ignoredBody = GetComponentInParent<Rigidbody>();
                CastGroundCore(~0, 0f, out c);
                _ignoredBody = ignored;
            }
            float travel = Mathf.Clamp(c.HubTravel, 0f, _suspensionTravel);
            Vector3 hub = top - up * travel;

            {
                float compressed = Mathf.Clamp01(c.Compression);
                Color state = !c.Grounded ? new Color(0.6f, 0.6f, 0.6f)
                    : c.Compression > 1f ? Color.red
                    : Color.Lerp(Color.green, new Color(1f, 0.8f, 0f), compressed);

                Gizmos.color = state;
                DrawWireCylinder(hub, _radius, _width);
                // Hub marker on the travel line.
                Vector3 axle = t.right * 0.08f;
                Gizmos.DrawLine(hub - axle, hub + axle);
                Gizmos.DrawLine(hub - cap, hub + cap);

                if (c.Grounded)
                {
                    // Contact patch and the ground normal there.
                    Vector3 patch = hub - up * _radius;
                    Gizmos.DrawLine(patch - axle * 0.5f, patch + axle * 0.5f);
                    Gizmos.DrawLine(patch - cap, patch + cap);
                    Gizmos.DrawLine(patch, patch + c.Normal * 0.25f);
                }

#if UNITY_EDITOR
                string text = c.Grounded
                    ? $"{travel:0.00} / {_suspensionTravel:0.00} m  {compressed * 100f:0}%" + (c.Compression > 1f ? "  BUMP STOP" : "")
                    : "airborne";
                if (c.Face)
                    text += "  edge";
                UnityEditor.Handles.color = state;
                UnityEditor.Handles.Label(hub + t.right * (_width * 0.5f + 0.05f), text);
#endif
            }

            // Soft obstacle resistance, on the face of the tyre that meets edges, at its current position.
            DrawResistanceGizmo(hub, t.forward, _resistanceAhead, new Color(1f, 0.3f, 0.25f), "ahead");
            DrawResistanceGizmo(hub, -t.forward, _resistanceBehind, new Color(0.35f, 0.6f, 1f), "behind");
        }

        /// <summary>A wireframe cylinder around the wheel's axle (its right axis): both rims and the lines joining them.</summary>
        private void DrawWireCylinder(Vector3 centre, float radius, float width)
        {
            const int sides = 24;
            Transform t = transform;
            Vector3 half = t.right * (width * 0.5f);
            Vector3 previous = default;
            for (int i = 0; i <= sides; i++)
            {
                float a = i * Mathf.PI * 2f / sides;
                Vector3 rim = (t.up * Mathf.Cos(a) + t.forward * Mathf.Sin(a)) * radius;
                if (i > 0)
                {
                    Gizmos.DrawLine(centre - half + previous, centre - half + rim);
                    Gizmos.DrawLine(centre + half + previous, centre + half + rim);
                }
                // Every sixth segment, a line across the tread.
                if (i % 6 == 0 && i < sides)
                    Gizmos.DrawLine(centre - half + rim, centre + half + rim);
                previous = rim;
            }
        }

        /// <summary>A plate and arrow showing how much an edge ahead or behind holds the wheel back.</summary>
        private void DrawResistanceGizmo(Vector3 hub, Vector3 facing, float amount, Color color, string label)
        {
            if (amount <= 0f)
                return;

            Transform t = transform;
            Vector3 face = hub + facing * _radius;
            Matrix4x4 previous = Gizmos.matrix;
            Gizmos.matrix = Matrix4x4.TRS(face, Quaternion.LookRotation(facing, t.up), Vector3.one);
            Vector3 plate = new(_width, _radius, 0.01f);
            Gizmos.color = new Color(color.r, color.g, color.b, 0.1f + 0.25f * amount);
            Gizmos.DrawCube(Vector3.zero, plate);
            Gizmos.color = color;
            Gizmos.DrawWireCube(Vector3.zero, plate);
            Gizmos.matrix = previous;

            // The push the edge gives back, toward the hub.
            Vector3 tip = face - facing * (0.15f + 0.35f * amount);
            Gizmos.DrawLine(face, tip);
            Vector3 side = t.right * 0.06f, back = facing * 0.08f;
            Gizmos.DrawLine(tip, tip + back + side);
            Gizmos.DrawLine(tip, tip + back - side);

#if UNITY_EDITOR
            UnityEditor.Handles.color = color;
            UnityEditor.Handles.Label(face + t.up * (_radius * 0.55f), $"{label} {amount:0.##}");
#endif
        }
    }
}
