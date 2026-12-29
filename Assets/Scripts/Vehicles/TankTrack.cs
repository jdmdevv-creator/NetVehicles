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
        [Tooltip("Length of one link, meters. The number of links is fixed from this at start; spacing stretches a little as the suspension moves.")]
        [SerializeField, Min(0.02f)] private float _linkPitch = 0.16f;
        [SerializeField, Min(0.01f)] private float _width = 0.45f;
        [SerializeField, Min(0.005f)] private float _thickness = 0.05f;
        [SerializeField] private Material _material;

        private struct Circle
        {
            public Vector2 Center; // (z, y) in this object's space.
            public float Radius;
        }

        private struct Segment
        {
            public bool IsArc;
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

            BuildPath(_ordered);
            int count = Mathf.Max(4, Mathf.RoundToInt(_length / _linkPitch));
            CreateLinks(count);
            PlaceLinks();
        }

        private void LateUpdate()
        {
            // How far the belt moved since last frame, from how far the road wheels turned.
            float spin = WheelSpinDegrees();
            float travel = Mathf.DeltaAngle(_lastWheelSpin, spin) * Mathf.Deg2Rad * _roadWheelRadius;
            _lastWheelSpin = spin;

            BuildPath(_ordered);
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
        private void BuildPath(Transform[] wheels)
        {
            _circles.Clear();
            if (_sprocket != null)
                AddCircle(_sprocket, _sprocketRadius);
            /* The road wheels stand on the ground, so a belt wrapped round the outside of them
             * would sink into it by its own thickness. Tuck it inside their rims instead so its
             * outer face meets the ground; the wheels hide the overlap. */
            float roadPathRadius = Mathf.Max(0.01f, _roadWheelRadius - OuterThickness);
            foreach (Transform wheel in wheels)
                AddCircle(wheel, roadPathRadius);
            if (_idler != null)
                AddCircle(_idler, _idlerRadius);

            int n = _circles.Count;
            _segments.Clear();
            _length = 0f;
            if (n < 2)
                return;

            if (_normals.Length != n)
                _normals = new Vector2[n];
            for (int k = 0; k < n; k++)
                _normals[k] = TangentNormal(_circles[k], _circles[(k + 1) % n]);

            for (int k = 0; k < n; k++)
            {
                Circle c = _circles[k];
                Vector2 into = _normals[(k + n - 1) % n];
                Vector2 outOf = _normals[k];

                float start = Mathf.Atan2(into.y, into.x);
                float sweep = Mathf.Repeat(start - Mathf.Atan2(outOf.y, outOf.x), 2f * Mathf.PI);
                if (sweep < 1.75f * Mathf.PI)
                    AddSegment(new Segment { IsArc = true, Center = c.Center, Radius = c.Radius, Start = start, Sweep = -sweep, Length = sweep * c.Radius });
                else
                    AddLine(c.Center + into * c.Radius, c.Center + outOf * c.Radius);

                Circle next = _circles[(k + 1) % n];
                AddLine(c.Center + outOf * c.Radius, next.Center + outOf * next.Radius);
            }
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
            for (int i = 0; i < _links.Length; i++)
            {
                Sample(Mathf.Repeat(i + _phase, _links.Length) * spacing, out Vector2 point, out Vector2 tangent, out Vector2 normal);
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
            BuildPath(OrderedWheels());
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
