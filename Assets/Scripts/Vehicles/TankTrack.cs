using System.Collections.Generic;
using UnityEngine;

namespace TankPrediction
{
    /// <summary>
    /// The visual track for one side: a loop of links wrapped around the sprocket, under the road
    /// wheels and round the idler, that follows the wheels as the suspension moves and runs at exactly
    /// the speed the wheels spin, so it never looks like it slips on them. Cosmetic only.
    ///
    /// Put it on an empty child of the vehicle's graphical object, placed at the track's sideways
    /// position. The links are made at runtime; select it in the editor to see the path.
    /// </summary>
    [DefaultExecutionOrder(1050)] // After FishNet's late update, where the wheel visuals are moved and spun.
    public class TankTrack : MonoBehaviour
    {
        [Tooltip("Drive sprocket at the front. Spun by the track.")]
        [SerializeField] private Transform _sprocket;
        [SerializeField, Min(0.01f)] private float _sprocketRadius = 0.31f;
        [Tooltip("Idler wheel at the rear. Spun by the track.")]
        [SerializeField] private Transform _idler;
        [SerializeField, Min(0.01f)] private float _idlerRadius = 0.28f;
        [Tooltip("Road wheel visuals on this side, in any order. Their spin sets how fast the track runs.")]
        [SerializeField] private Transform[] _roadWheels;
        [SerializeField, Min(0.01f)] private float _roadWheelRadius = 0.32f;

        [Header("Links")]
        [Tooltip("Length of one link, meters. The belt's length and number of links are fixed from this at start, sized at ride height.")]
        [SerializeField, Min(0.02f)] private float _linkPitch = 0.16f;
        [SerializeField, Min(0.01f)] private float _width = 0.45f;
        [SerializeField, Min(0.005f)] private float _thickness = 0.05f;
        [SerializeField] private Material _material;

        [Header("Obstacle Wrap")]
        [Tooltip("Drape the belt over whatever it runs across (rocks, kerbs, step edges) instead of passing through it. Casts along the lower runs every frame; cosmetic only.")]
        [SerializeField] private bool _wrapObstacles;
        [Tooltip("Layers the belt drapes over. The vehicle's own colliders and triggers are always ignored.")]
        [SerializeField] private LayerMask _wrapMask = Physics.DefaultRaycastLayers;
        [Tooltip("How far into the loop an obstacle can push the belt, meters.")]
        [SerializeField, Min(0.01f)] private float _wrapReach = 0.35f;
        [Tooltip("Distance between casts along each lower run, meters. Smaller follows small bumps better and costs more.")]
        [SerializeField, Min(0.03f)] private float _wrapSpacing = 0.12f;
        [Header("Tension")]
        [Tooltip("Sag of the top run at ride height, meters. The belt is a fixed length: when the loop needs less (suspension pushed up) the top run droops further, when it needs more (wheels hanging, wrapping over rocks) it pulls tight. Once tight, the belt rides flatter over obstacles rather than stretching.")]
        [SerializeField, Min(0f)] private float _topRunSag = 0.07f;
        [Tooltip("Deepest the top run may droop, meters. Past this the links bunch up a little instead.")]
        [SerializeField, Min(0f)] private float _maxTopRunSag = 0.3f;
        [Tooltip("How much the belt may stretch when pulled tight before it starts riding flatter over obstacles, as a share of its length. Links have gaps between them, so 1% does not show. 0 = never stretch.")]
        [SerializeField, Range(0f, 0.05f)] private float _stretchAllowance = 0.01f;
        [Tooltip("How hard the top run's droop speeds up and slows down, m/s². It falls and lifts like a weight under gravity: picking up speed, then easing in to where the tension wants it, instead of flicking with every bump. While it catches up the links take up the difference.")]
        [SerializeField, Min(0.1f)] private float _sagGravity = 9.81f;
        [Tooltip("Fastest the top run's droop may move, meters per second.")]
        [SerializeField, Min(0.01f)] private float _sagSpeed = 2f;

        private struct Circle
        {
            public Vector2 Center; // (z, y) in this object's space.
            public float Radius;
            public bool Anchor;    // The road wheel the links are measured from.
            public bool Road;      // A road wheel: the belt leaves it when the wheel is lifted off it.
            public bool Peak;      // An obstacle point the belt is wrapped over.
            public Vector2 Base;   // For a peak: where the unwrapped run passed, so it can be eased back flat.
        }

        private struct Segment
        {
            public bool IsArc;
            public bool IsSag;                // A line from A to B that hangs inward by Depth in the middle.
            public float Depth;
            public Vector2 A, B;              // Line ends.
            public Vector2 Center;            // Arc.
            public float Radius, Start, Sweep; // Arc angles in radians; sweep is negative (clockwise).
            public float Length;
        }

        private readonly List<Circle> _circles = new();
        private readonly List<Segment> _segments = new();
        private Vector2[] _normals = new Vector2[0];
        private Transform[] _ordered;   // Road wheels, front to rear.
        private Transform[] _links;
        private float _length;
        private float _phase;           // Track position, in links.
        private int _topSegment = -1;   // The top run: the line from the rear circle back to the front one.
        private float _targetLength;    // Belt length the links were made for, sag included.
        private float _anchorDistance;  // Distance along the loop to the bottom of the anchor wheel.
        private Vector2 _anchorBottom;  // Bottom of the anchor wheel's path circle.
        private float _sagDepth;        // Top-run droop being shown, eased towards what the tension asks for.
        private float _sagVelocity;

        // Obstacle wrap scratch.
        private readonly List<Circle> _baseCircles = new();
        private readonly List<Vector2> _spanPoints = new();
        private readonly List<Vector2> _spanBases = new();
        private readonly List<Circle> _joined = new();
        private bool _hasPeaks;
        private readonly RaycastHit[] _wrapHits = new RaycastHit[16];
        private Rigidbody _ownBody;
        private Transform _vehicleRoot;

        private Transform _speedWheel;  // Road wheel whose spin we read.
        private Quaternion _speedWheelRest, _sprocketRest, _idlerRest;
        private float _lastWheelSpin;
        private float _sprocketAngle, _idlerAngle;

        private void Awake()
        {
            _ordered = OrderedWheels();
            if (_ordered.Length == 0)
            {
                Debug.LogError($"{name}: TankTrack needs road wheels.", this);
                enabled = false;
                return;
            }

            // Read rest poses now, before anything spins.
            _speedWheel = _ordered[0];
            _speedWheelRest = _speedWheel.localRotation;
            if (_sprocket != null)
                _sprocketRest = _sprocket.localRotation;
            if (_idler != null)
                _idlerRest = _idler.localRotation;

            FindVehicle();

            /* Size the belt once, at ride height, unwrapped, plus the slack the top-run sag holds.
             * Its length never changes after this; tension takes up the difference. */
            BuildPath(_ordered, false, RideOffsets());
            _targetLength = _length;
            if (_topSegment >= 0)
            {
                float chord = _segments[_topSegment].Length;
                _targetLength += SagExtraLength(chord, Mathf.Min(_topRunSag, _maxTopRunSag));
            }
            int count = Mathf.Max(4, Mathf.RoundToInt(_targetLength / _linkPitch));
            CreateLinks(count);
            BuildPath(_ordered, false);
            ApplyTension(-1f);
            PlaceLinks();
        }

        /// <summary>
        /// How far each road wheel's mesh sits below its authored pose at ride height, in this
        /// object's space. Wheel meshes are authored at the top of their travel and hang lower in
        /// play, so a belt sized from the authored pose would always be too short. Zero when the
        /// track has no vehicle (a cinematic copy of the model).
        /// </summary>
        private Vector2[] RideOffsets()
        {
            var offsets = new Vector2[_ordered.Length];
            var vehicle = GetComponentInParent<GroundVehicleController>();
            if (vehicle == null)
                return offsets;
            DeterministicWheel[] wheels = vehicle.GetComponentsInChildren<DeterministicWheel>(true);
            for (int i = 0; i < _ordered.Length; i++)
            {
                foreach (DeterministicWheel wheel in wheels)
                {
                    if (wheel.Visual != _ordered[i] || _ordered[i].parent == null)
                        continue;
                    float drop = wheel.SuspensionTravel * (1f - vehicle.TargetRestCompression);
                    Vector3 local = transform.InverseTransformVector(_ordered[i].parent.TransformVector(Vector3.down * drop));
                    offsets[i] = new Vector2(local.z, local.y);
                    break;
                }
            }
            return offsets;
        }

        private void FindVehicle()
        {
            _ownBody = GetComponentInParent<Rigidbody>();
            _vehicleRoot = _ownBody != null ? _ownBody.transform : transform.root;
        }

        private void LateUpdate()
        {
            // How far the belt moved since last frame, from how far the road wheels turned.
            float spin = WheelSpinDegrees();
            float travel = Mathf.DeltaAngle(_lastWheelSpin, spin) * Mathf.Deg2Rad * _roadWheelRadius;
            _lastWheelSpin = spin;

            BuildPath(_ordered, _wrapObstacles);
            ApplyTension(Time.deltaTime);
            _phase = Mathf.Repeat(_phase + travel / (_length / _links.Length), _links.Length);
            PlaceLinks();

            // Sprocket and idler turn with the belt, the same way the road wheels do.
            if (_sprocket != null)
            {
                _sprocketAngle = Mathf.Repeat(_sprocketAngle + travel / _sprocketRadius * Mathf.Rad2Deg, 360f);
                _sprocket.localRotation = Quaternion.Euler(_sprocketAngle, 0f, 0f) * _sprocketRest;
            }
            if (_idler != null)
            {
                _idlerAngle = Mathf.Repeat(_idlerAngle + travel / _idlerRadius * Mathf.Rad2Deg, 360f);
                _idler.localRotation = Quaternion.Euler(_idlerAngle, 0f, 0f) * _idlerRest;
            }
        }

        /// <summary>The reference wheel's spin about the sideways axis, from its rest pose. + = top rolling forward.</summary>
        private float WheelSpinDegrees()
        {
            Quaternion turn = _speedWheel.localRotation * Quaternion.Inverse(_speedWheelRest);
            turn.ToAngleAxis(out float angle, out Vector3 axis);
            if (angle > 180f)
                angle -= 360f;
            return Vector3.Dot(axis, Vector3.right) < 0f ? -angle : angle;
        }

        private Transform[] OrderedWheels()
        {
            var list = new List<Transform>();
            if (_roadWheels != null)
                foreach (Transform wheel in _roadWheels)
                    if (wheel != null)
                        list.Add(wheel);
            list.Sort((a, b) => transform.InverseTransformPoint(b.position).z.CompareTo(transform.InverseTransformPoint(a.position).z));
            return list.ToArray();
        }

        #region Path.
        /* The loop runs clockwise seen from the right: down round the sprocket, rearward under the
         * road wheels, up round the idler, and forward along the top. Each pair of neighbours is joined
         * by the tangent on the outside, and each wheel by the arc between its two tangents. A wheel
         * pushed up into the loop (a bump) would give an arc the wrong way round; that becomes a short
         * straight instead, so the belt simply bridges it. */
        private void BuildPath(Transform[] wheels, bool wrap, Vector2[] wheelOffsets = null)
        {
            _circles.Clear();
            _hasPeaks = false;
            if (_sprocket != null)
                AddCircle(_sprocket, _sprocketRadius);
            /* The road wheels stand on the ground, so a belt wrapped round the outside of them
             * would sink into it by its own thickness. Tuck it inside their rims instead so its
             * outer face meets the ground; the wheels hide the overlap. */
            float roadPathRadius = Mathf.Max(0.01f, _roadWheelRadius - OuterThickness);
            int anchor = _circles.Count + wheels.Length / 2;
            for (int w = 0; w < wheels.Length; w++)
            {
                AddCircle(wheels[w], roadPathRadius);
                Circle c = _circles[_circles.Count - 1];
                c.Road = true;
                if (wheelOffsets != null && w < wheelOffsets.Length)
                    c.Center += wheelOffsets[w];
                _circles[_circles.Count - 1] = c;
            }
            /* Links are laid out from under the middle road wheel, where the belt is pressed to the
             * ground. Any change in loop length (suspension, wrap, sag) then spreads out from there
             * towards the top run, and the links on the ground stay put. */
            if (anchor < _circles.Count)
            {
                Circle mid = _circles[anchor];
                mid.Anchor = true;
                _circles[anchor] = mid;
                _anchorBottom = mid.Center + Vector2.down * mid.Radius;
            }
            if (_idler != null)
                AddCircle(_idler, _idlerRadius);
            if (wrap && _circles.Count >= 2)
                WrapObstacles();
            JoinCircles(1f);
        }

        /// <summary>
        /// Lays the loop round the circles. Obstacle peaks are eased towards where the unwrapped run
        /// passed by 1 - peakScale: 1 = fully wrapped, 0 = straight across as if they were not there.
        /// </summary>
        private void JoinCircles(float peakScale)
        {
            _joined.Clear();
            foreach (Circle source in _circles)
            {
                Circle c = source;
                if (c.Peak)
                    c.Center = Vector2.Lerp(c.Base, c.Center, peakScale);
                _joined.Add(c);
            }

            /* A road wheel lifted above the line between its neighbours (riding a crest, or hung
             * up on the track's flex) bends the belt inward. A belt cannot wrap a wheel that way:
             * it runs straight past underneath and the wheel sits on it or floats above. Drop
             * such wheels, worst first, until every road wheel the belt touches bends it outward. */
            for (int pass = 0; pass < 16 && _joined.Count > 3; pass++)
            {
                int m = _joined.Count;
                int worst = -1;
                float worstSweep = Mathf.PI;
                for (int k = 0; k < m; k++)
                {
                    Circle c = _joined[k];
                    if (!c.Road)
                        continue;
                    Vector2 into = TangentNormal(_joined[(k + m - 1) % m], c);
                    Vector2 outOf = TangentNormal(c, _joined[(k + 1) % m]);
                    float sweep = Mathf.Repeat(Mathf.Atan2(into.y, into.x) - Mathf.Atan2(outOf.y, outOf.x), 2f * Mathf.PI);
                    if (sweep > worstSweep)
                    {
                        worstSweep = sweep;
                        worst = k;
                    }
                }
                if (worst < 0)
                    break;
                _joined.RemoveAt(worst);
            }

            _topSegment = -1;
            int n = _joined.Count;
            _segments.Clear();
            _length = 0f;
            _anchorDistance = 0f;
            if (n < 2)
                return;

            if (_normals.Length != n)
                _normals = new Vector2[n];
            for (int k = 0; k < n; k++)
                _normals[k] = TangentNormal(_joined[k], _joined[(k + 1) % n]);

            for (int k = 0; k < n; k++)
            {
                Circle c = _joined[k];
                Vector2 into = _normals[(k + n - 1) % n];
                Vector2 outOf = _normals[k];

                float start = Mathf.Atan2(into.y, into.x);
                float sweep = Mathf.Repeat(start - Mathf.Atan2(outOf.y, outOf.x), 2f * Mathf.PI);
                if (sweep < 1.75f * Mathf.PI)
                    AddSegment(new Segment { IsArc = true, Center = c.Center, Radius = c.Radius, Start = start, Sweep = -sweep, Length = sweep * c.Radius });
                else
                    AddLine(c.Center + into * c.Radius, c.Center + outOf * c.Radius);

                Circle next = _joined[(k + 1) % n];
                AddLine(c.Center + outOf * c.Radius, next.Center + outOf * next.Radius);
            }
            _topSegment = _segments.Count - 1; // The last span closes the loop: rear circle back to the front one.
            _anchorDistance = NearestDistance(_anchorBottom);
        }

        /// <summary>
        /// Distance along the loop to the point nearest p, top run excluded. The links are laid out
        /// from under the anchor wheel even when the belt has left that wheel.
        /// </summary>
        private float NearestDistance(Vector2 p)
        {
            float best = float.PositiveInfinity, at = 0f, along = 0f;
            for (int i = 0; i < _segments.Count; i++)
            {
                Segment s = _segments[i];
                if (i != _topSegment && s.Length > 1e-6f)
                {
                    float t;
                    Vector2 q;
                    if (s.IsArc)
                    {
                        float angle = Mathf.Atan2(p.y - s.Center.y, p.x - s.Center.x);
                        float into = Mathf.Repeat(s.Start - angle, 2f * Mathf.PI); // Clockwise from the start.
                        float sweep = -s.Sweep;
                        if (into > sweep)
                            into = into - sweep < 2f * Mathf.PI - into ? sweep : 0f;
                        t = into / sweep;
                        float a = s.Start - into;
                        q = s.Center + new Vector2(Mathf.Cos(a), Mathf.Sin(a)) * s.Radius;
                    }
                    else
                    {
                        Vector2 d = s.B - s.A;
                        t = Mathf.Clamp01(Vector2.Dot(p - s.A, d) / d.sqrMagnitude);
                        q = s.A + d * t;
                    }
                    float distance = (q - p).sqrMagnitude;
                    if (distance < best)
                    {
                        best = distance;
                        at = along + t * s.Length;
                    }
                }
                along += s.Length;
            }
            return at;
        }

        /* Obstacle wrap. Each lower run (front circle to each road wheel in turn, to the rear circle)
         * is probed with thin boxes cast outward from inside the loop. Wherever something sticks up
         * through the belt, the point where the belt's outer face would rest on it is kept. The belt
         * then stretches over the outermost of those points, like a string pulled over pegs: the
         * points become zero-radius circles between the two wheels, and the usual tangent joining
         * lays straight runs from wheel to peak to wheel. Points under that hull are dropped. */
        private void WrapObstacles()
        {
            if (_vehicleRoot == null)
                FindVehicle();

            _baseCircles.Clear();
            _baseCircles.AddRange(_circles);
            _circles.Clear();

            int n = _baseCircles.Count;
            for (int k = 0; k < n; k++)
            {
                _circles.Add(_baseCircles[k]);
                if (k < n - 1)
                    WrapSpan(_baseCircles[k], _baseCircles[k + 1]);
            }
        }

        private void WrapSpan(Circle a, Circle b)
        {
            Vector2 outward = TangentNormal(a, b);
            Vector2 start = a.Center + outward * a.Radius;
            Vector2 end = b.Center + outward * b.Radius;
            float span = Vector2.Distance(start, end);
            if (span < _wrapSpacing * 0.5f)
                return;

            const float eps = 0.005f;
            const float halfThin = 0.005f;
            int samples = Mathf.Clamp(Mathf.FloorToInt(span / _wrapSpacing), 1, 24);
            float step = span / samples;
            Vector2 along = (end - start) / span;

            Vector3 worldOut = transform.TransformDirection(new Vector3(0f, outward.y, outward.x));
            Vector3 worldAlong = transform.TransformDirection(new Vector3(0f, along.y, along.x));
            Quaternion boxRotation = Quaternion.LookRotation(worldAlong, -worldOut);
            Vector3 halfExtents = new(_width * 0.5f, halfThin, step * 0.5f);
            float outer = OuterThickness;
            float castDistance = _wrapReach + outer - halfThin;

            _spanPoints.Clear();
            _spanBases.Clear();
            for (int s = 0; s < samples; s++)
            {
                Vector2 onLine = start + along * ((s + 0.5f) * step);
                Vector3 origin = transform.TransformPoint(new Vector3(0f, onLine.y, onLine.x)) - worldOut * _wrapReach;

                int count = Physics.BoxCastNonAlloc(origin, halfExtents, worldOut, _wrapHits, boxRotation,
                    castDistance, _wrapMask, QueryTriggerInteraction.Ignore);
                float nearest = float.PositiveInfinity;
                for (int h = 0; h < count; h++)
                {
                    Collider hitCollider = _wrapHits[h].collider;
                    if (hitCollider == null || IsOwnCollider(hitCollider))
                        continue;
                    // A box that starts inside something reports distance 0: lift the belt the full reach.
                    nearest = Mathf.Min(nearest, _wrapHits[h].distance);
                }
                if (float.IsPositiveInfinity(nearest))
                    continue;

                // Where the path must sit so the belt's outer face rests on the surface. Negative = pushed into the loop.
                float offset = nearest + halfThin - _wrapReach - outer;
                if (offset > -eps)
                    continue;
                Vector2 point = onLine + outward * offset;
                // Inside a wheel the wheel hides it, and the wheel's own suspension deals with it.
                if ((point - a.Center).sqrMagnitude < a.Radius * a.Radius || (point - b.Center).sqrMagnitude < b.Radius * b.Radius)
                    continue;
                _spanPoints.Add(point);
                _spanBases.Add(onLine);
            }

            // Walk the hull from a to b: from the current anchor, the next peak is the one with every
            // later point on the outside of the line to it (the farthest such, on ties).
            Circle anchor = a;
            int from = 0;
            while (from < _spanPoints.Count && !Clears(anchor, b, from, eps))
            {
                int chosen = -1;
                for (int q = from; q < _spanPoints.Count; q++)
                {
                    Circle peak = new() { Center = _spanPoints[q], Radius = 0f };
                    Vector2 normal = TangentNormal(anchor, peak);
                    Vector2 touch = anchor.Center + normal * anchor.Radius;
                    bool hull = true;
                    for (int x = from; x < _spanPoints.Count && hull; x++)
                        if (x != q && Vector2.Dot(_spanPoints[x] - touch, normal) < -eps)
                            hull = false;
                    if (hull)
                        chosen = q;
                }
                if (chosen < 0)
                    break;
                anchor = new Circle { Center = _spanPoints[chosen], Radius = 0f };
                Circle peakCircle = anchor;
                peakCircle.Peak = true;
                peakCircle.Base = _spanBases[chosen];
                _circles.Add(peakCircle);
                _hasPeaks = true;
                from = chosen + 1;
            }
        }

        /// <summary>True if the straight run from anchor to b passes inside every span point from index from on.</summary>
        private bool Clears(Circle anchor, Circle b, int from, float eps)
        {
            Vector2 normal = TangentNormal(anchor, b);
            Vector2 touch = anchor.Center + normal * anchor.Radius;
            for (int x = from; x < _spanPoints.Count; x++)
                if (Vector2.Dot(_spanPoints[x] - touch, normal) < -eps)
                    return false;
            return true;
        }

        private bool IsOwnCollider(Collider c) =>
            (_ownBody != null && c.attachedRigidbody == _ownBody) ||
            (_vehicleRoot != null && c.transform.IsChildOf(_vehicleRoot));

        /// <summary>Extra length a shallow sag of this depth adds over a straight chord (parabola).</summary>
        private static float SagExtraLength(float chord, float depth) =>
            chord > 1e-4f ? 8f * depth * depth / (3f * chord) : 0f;

        /// <summary>
        /// Keeps the loop at the belt's fixed length. Slack goes into the top run, which droops; when
        /// the loop needs more belt than there is, the top run pulls straight and then the belt rides
        /// flatter over any obstacles. Whatever is left past both (the droop limit, or a loop too
        /// long even straight across) is spread over the links as a little bunching or stretch.
        /// </summary>
        /// <param name="deltaTime">Time to ease the droop by; negative snaps it, 0 holds it.</param>
        private void ApplyTension(float deltaTime)
        {
            if (_targetLength <= 0f || _topSegment < 0 || _topSegment >= _segments.Count)
                return;

            float longest = _targetLength * (1f + _stretchAllowance);
            if (_length > longest && _hasPeaks)
            {
                // Too tight: find how far the peaks can stay wrapped with the loop still fitting.
                float low = 0f, high = 1f;
                for (int k = 0; k < 8; k++)
                {
                    float mid = 0.5f * (low + high);
                    JoinCircles(mid);
                    if (_length > longest)
                        high = mid;
                    else
                        low = mid;
                }
                JoinCircles(low);
            }

            if (_topRunSag <= 0f)
                return;
            Segment top = _segments[_topSegment];
            if (top.IsArc || top.Length < 1e-3f)
                return;

            float need = _targetLength - (_length - top.Length);
            float wanted = need <= top.Length ? 0f // Pulled tight.
                : Mathf.Min(Mathf.Sqrt(3f * top.Length * (need - top.Length) / 8f), _maxTopRunSag);
            if (deltaTime < 0f)
            {
                _sagDepth = wanted;
                _sagVelocity = 0f;
            }
            else if (deltaTime > 0f)
            {
                /* Accelerate towards the wanted droop at gravity, no faster than lets it still stop
                 * there at the same rate, so it falls, then settles without overshooting. */
                float gap = wanted - _sagDepth;
                float aim = Mathf.Sign(gap) * Mathf.Min(Mathf.Sqrt(2f * _sagGravity * Mathf.Abs(gap)), _sagSpeed);
                _sagVelocity = Mathf.MoveTowards(_sagVelocity, aim, _sagGravity * deltaTime);
                float next = _sagDepth + _sagVelocity * deltaTime;
                if ((next - wanted) * gap > 0f) // Passed it this frame.
                {
                    next = wanted;
                    _sagVelocity = 0f;
                }
                _sagDepth = Mathf.Clamp(next, 0f, _maxTopRunSag);
            }
            float depth = _sagDepth;
            if (depth <= 1e-5f)
                return;
            float length = top.Length + SagExtraLength(top.Length, depth);

            _length += length - top.Length;
            top.IsSag = true;
            top.Depth = depth;
            top.Length = length;
            _segments[_topSegment] = top;
        }

        private void AddCircle(Transform t, float radius)
        {
            Vector3 local = transform.InverseTransformPoint(t.position);
            _circles.Add(new Circle { Center = new Vector2(local.z, local.y), Radius = radius });
        }

        private void AddLine(Vector2 a, Vector2 b) => AddSegment(new Segment { A = a, B = b, Length = Vector2.Distance(a, b) });

        private void AddSegment(Segment segment)
        {
            _segments.Add(segment);
            _length += segment.Length;
        }

        /// <summary>Outward normal of the outside tangent from a to b; both tangent points are center + radius * normal.</summary>
        private static Vector2 TangentNormal(Circle a, Circle b)
        {
            Vector2 d = b.Center - a.Center;
            float distance = d.magnitude;
            if (distance < 1e-5f)
                return Vector2.up;
            d /= distance;
            Vector2 left = new(-d.y, d.x); // Outside is on the left when going round clockwise.
            float along = Mathf.Clamp((a.Radius - b.Radius) / distance, -1f, 1f);
            return d * along + left * Mathf.Sqrt(1f - along * along);
        }

        /// <summary>Point, direction of travel and outward normal at a distance along the loop.</summary>
        private void Sample(float distance, out Vector2 point, out Vector2 tangent, out Vector2 normal)
        {
            for (int i = 0; i < _segments.Count; i++)
            {
                Segment s = _segments[i];
                if (distance > s.Length && i < _segments.Count - 1)
                {
                    distance -= s.Length;
                    continue;
                }

                float t = s.Length > 1e-6f ? Mathf.Clamp01(distance / s.Length) : 0f;
                if (s.IsArc)
                {
                    float angle = s.Start + s.Sweep * t;
                    normal = new Vector2(Mathf.Cos(angle), Mathf.Sin(angle));
                    point = s.Center + normal * s.Radius;
                    tangent = new Vector2(normal.y, -normal.x);
                }
                else if (s.IsSag)
                {
                    // Shallow parabola hanging inward; close enough to even spacing at these depths.
                    Vector2 chord = s.B - s.A;
                    Vector2 dir = chord.normalized;
                    Vector2 outward = new(-dir.y, dir.x);
                    point = Vector2.Lerp(s.A, s.B, t) - outward * (4f * s.Depth * t * (1f - t));
                    tangent = (chord - outward * (4f * s.Depth * (1f - 2f * t))).normalized;
                    normal = new Vector2(-tangent.y, tangent.x);
                }
                else
                {
                    point = Vector2.Lerp(s.A, s.B, t);
                    tangent = s.Length > 1e-6f ? (s.B - s.A) / s.Length : Vector2.right;
                    normal = new Vector2(-tangent.y, tangent.x);
                }
                return;
            }

            point = Vector2.zero;
            tangent = Vector2.right;
            normal = Vector2.up;
        }
        #endregion

        #region Links.
        private void CreateLinks(int count)
        {
            Mesh mesh = BuildLinkMesh();
            _links = new Transform[count];
            for (int i = 0; i < count; i++)
            {
                var link = new GameObject("Link");
                link.transform.SetParent(transform, false);
                link.AddComponent<MeshFilter>().sharedMesh = mesh;
                var meshRenderer = link.AddComponent<MeshRenderer>();
                meshRenderer.sharedMaterial = _material;
                _links[i] = link.transform;
            }
        }

        private void PlaceLinks()
        {
            float spacing = _length / _links.Length;
            float half = _links.Length * 0.5f;
            for (int i = 0; i < _links.Length; i++)
            {
                // Measured either way from the anchor, so stretch moves the links furthest from it most.
                float fromAnchor = (Mathf.Repeat(i + _phase + half, _links.Length) - half) * spacing;
                Sample(Mathf.Repeat(_anchorDistance + fromAnchor, _length), out Vector2 point, out Vector2 tangent, out Vector2 normal);
                _links[i].SetLocalPositionAndRotation(
                    new Vector3(0f, point.y, point.x),
                    Quaternion.LookRotation(new Vector3(0f, tangent.y, tangent.x), new Vector3(0f, normal.y, normal.x)));
            }
        }

        /// <summary>How far a link reaches out from the path, grouser included.</summary>
        private float OuterThickness => _thickness * 1.6f;

        /// <summary>A plate sitting outside the path, with a grouser bar across its outer face.</summary>
        private Mesh BuildLinkMesh()
        {
            var vertices = new List<Vector3>();
            var normals = new List<Vector3>();
            var triangles = new List<int>();
            float length = _linkPitch * 0.88f; // A small gap between links.
            AddBox(vertices, normals, triangles, new Vector3(0f, _thickness * 0.5f, 0f), new Vector3(_width, _thickness, length));
            AddBox(vertices, normals, triangles, new Vector3(0f, _thickness * 1.3f, 0f), new Vector3(_width * 0.92f, _thickness * 0.6f, length * 0.28f));

            var mesh = new Mesh { name = "TrackLink" };
            mesh.SetVertices(vertices);
            mesh.SetNormals(normals);
            mesh.SetTriangles(triangles, 0);
            mesh.RecalculateBounds();
            return mesh;
        }

        private static void AddBox(List<Vector3> vertices, List<Vector3> normals, List<int> triangles, Vector3 center, Vector3 size)
        {
            Vector3 h = size * 0.5f;
            Vector3[] faceNormals = { Vector3.right, Vector3.left, Vector3.up, Vector3.down, Vector3.forward, Vector3.back };
            foreach (Vector3 n in faceNormals)
            {
                // Two axes spanning the face. Unity treats a triangle as front-facing along cross(b - a, c - a).
                Vector3 u = n.x != 0f ? Vector3.forward : Vector3.right;
                Vector3 v = Vector3.Cross(n, u);
                int start = vertices.Count;
                Vector3 c = center + Vector3.Scale(n, h);
                Vector3 du = Vector3.Scale(u, h), dv = Vector3.Scale(v, h);
                vertices.Add(c - du - dv);
                vertices.Add(c - du + dv);
                vertices.Add(c + du + dv);
                vertices.Add(c + du - dv);
                for (int i = 0; i < 4; i++)
                    normals.Add(n);
                triangles.AddRange(new[] { start, start + 2, start + 1, start, start + 3, start + 2 });
            }
        }
        #endregion

        private void OnDrawGizmosSelected()
        {
            BuildPath(OrderedWheels(), _wrapObstacles);
            if (Application.isPlaying)
                ApplyTension(0f);
            if (_length <= 0f)
                return;

            Gizmos.color = Color.cyan;
            Gizmos.matrix = transform.localToWorldMatrix;
            const int steps = 200;
            Sample(0f, out Vector2 previous, out _, out _);
            for (int i = 1; i <= steps; i++)
            {
                Sample(_length * i / steps, out Vector2 point, out _, out _);
                Gizmos.DrawLine(new Vector3(0f, previous.y, previous.x), new Vector3(0f, point.y, point.x));
                previous = point;
            }
        }
    }
}
