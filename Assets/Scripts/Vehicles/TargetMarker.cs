using System.Collections.Generic;
using FishNet.Object;
using UnityEngine;

namespace Targeting
{
    /// <summary>
    /// Marks an object as a target for TargetBoxHUD. Put it on anything that should get a box:
    /// tanks, aircraft, buildings. The box fits the object's renderers. The local player's own object is skipped.
    /// </summary>
    public class TargetMarker : MonoBehaviour
    {
        /// <summary>Every active marker.</summary>
        public static readonly List<TargetMarker> All = new();

        [Tooltip("Shown under the box. Empty = the GameObject's name.")]
        [SerializeField] private string _label;
        [SerializeField] private Color _color = new(1f, 0.25f, 0.2f);
        [Tooltip("The transform the visuals move with. For networked objects, use the smoothed graphical child so the box doesn't jitter. Empty = this transform.")]
        [SerializeField] private Transform _anchor;

        public string Label => string.IsNullOrEmpty(_label) ? name : _label;
        public Color Color => _color;
        public Vector3 Center => Anchor.TransformPoint(_localBounds.center);
        public Vector3 Top => Anchor.TransformPoint(_localBounds.center + Vector3.up * _localBounds.extents.y);

        /// <summary>True for the object the local player owns (their own tank).</summary>
        public bool IsLocalPlayer => _networkObject != null && _networkObject.IsSpawned && _networkObject.IsOwner;

        /// <summary>True while the local player is locked onto this target (set by <see cref="TargetLock"/>).</summary>
        public bool IsLockedOn { get; set; }

        /// <summary>
        /// True unless something blocks both the center and the top of the target as seen from <paramref name="from"/>.
        /// Ignores the target itself and the local player's own vehicle. <paramref name="hits"/> is a reusable buffer.
        /// </summary>
        public bool IsVisibleFrom(Vector3 from, RaycastHit[] hits) => !IsLineBlocked(from, Center, hits) || !IsLineBlocked(from, Top, hits);

        private bool IsLineBlocked(Vector3 from, Vector3 to, RaycastHit[] hits)
        {
            Vector3 dir = to - from;
            float length = dir.magnitude;
            if (length < 0.01f)
                return false;
            int count = Physics.RaycastNonAlloc(from, dir / length, hits, length, ~0, QueryTriggerInteraction.Ignore);
            for (int i = 0; i < count; i++)
            {
                Transform hit = hits[i].collider.transform;
                if (hit.IsChildOf(transform))
                    continue;
                NetworkObject owner = hit.GetComponentInParent<NetworkObject>();
                if (owner != null && owner.IsOwner)
                    continue; // The local player's own vehicle.
                return true;
            }
            return false;
        }

        private Transform Anchor => _anchor != null ? _anchor : transform;
        private Bounds _localBounds;
        private NetworkObject _networkObject;

        private void Awake()
        {
            _networkObject = GetComponentInParent<NetworkObject>();
            _localBounds = CalculateLocalBounds();
        }

        private void OnEnable() => All.Add(this);
        private void OnDisable()
        {
            All.Remove(this);
            IsLockedOn = false;
        }

        /// <summary>Fills <paramref name="corners"/> (8) with the world corners of the object's box.</summary>
        public void GetWorldCorners(Vector3[] corners)
        {
            Vector3 c = _localBounds.center, e = _localBounds.extents;
            Matrix4x4 m = Anchor.localToWorldMatrix;
            for (int i = 0; i < 8; i++)
                corners[i] = m.MultiplyPoint3x4(c + new Vector3((i & 1) == 0 ? -e.x : e.x, (i & 2) == 0 ? -e.y : e.y, (i & 4) == 0 ? -e.z : e.z));
        }

        /// <summary>Box around all child renderers, in the anchor's space. Measured once, at start.</summary>
        private Bounds CalculateLocalBounds()
        {
            Transform anchor = Anchor;
            bool any = false;
            Bounds result = new(Vector3.zero, Vector3.one);
            foreach (Renderer r in GetComponentsInChildren<Renderer>())
            {
                if (r is ParticleSystemRenderer || r is TrailRenderer || r is LineRenderer)
                    continue;
                Bounds b = r.localBounds;
                Matrix4x4 toAnchor = anchor.worldToLocalMatrix * r.transform.localToWorldMatrix;
                for (int i = 0; i < 8; i++)
                {
                    Vector3 p = toAnchor.MultiplyPoint3x4(b.center + Vector3.Scale(b.extents, new Vector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1)));
                    if (!any) { result = new Bounds(p, Vector3.zero); any = true; }
                    else result.Encapsulate(p);
                }
            }
            return result;
        }
    }
}
