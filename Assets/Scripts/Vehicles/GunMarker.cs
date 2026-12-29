using FishNet.Object;
using UnityEngine;

namespace Aiming
{
    /// <summary>
    /// Shows where a <see cref="NetworkAimRotator"/> is actually pointing: a ring on screen where the
    /// barrel's line hits the world. With a turn speed the ring trails the camera crosshair while the
    /// turret catches up, and turns green once the gun is on whatever the turret is aiming at
    /// (the crosshair, or a locked target).
    ///
    /// Put it in the player's prefab. It shows only for the owner, on its own overlay Canvas.
    /// </summary>
    [DefaultExecutionOrder(1200)] // After NetworkAimRotator (1100) has turned the turret this frame.
    public class GunMarker : MonoBehaviour
    {
        [SerializeField] private NetworkAimRotator _rotator;
        [Tooltip("Where shots come from. Empty = the rotator's barrel pivot.")]
        [SerializeField] private Transform _muzzle;
        [Tooltip("Empty = the AimCamera inside this NetworkObject.")]
        [SerializeField] private AimCamera _aimCamera;
        [SerializeField] private float _range = 1000f;
        [SerializeField] private float _size = 36f;
        [SerializeField] private Color _color = new(1f, 1f, 1f, 0.9f);
        [SerializeField] private Color _onTargetColor = new(0.3f, 1f, 0.4f, 0.9f);
        [Tooltip("Degrees between the gun and its aim that count as on target.")]
        [SerializeField] private float _onTargetAngle = 0.5f;

        private NetworkObject _owner;
        private Camera _camera;
        private Canvas _canvas;
        private RectTransform _marker;
        private UnityEngine.UI.Image _ring;
        private readonly RaycastHit[] _hits = new RaycastHit[16];

        private void Awake()
        {
            _owner = GetComponentInParent<NetworkObject>();
            Transform root = _owner != null ? _owner.transform : transform;
            if (_rotator == null)
                _rotator = root.GetComponentInChildren<NetworkAimRotator>(true);
            // Find the camera now, while it's still inside the prefab (it detaches once it becomes active).
            if (_aimCamera == null)
                _aimCamera = root.GetComponentInChildren<AimCamera>(true);
            if (_aimCamera != null)
                _camera = _aimCamera.GetComponent<Camera>();
        }

        private void OnDestroy()
        {
            if (_canvas != null)
                Destroy(_canvas.gameObject);
        }

        private void LateUpdate()
        {
            bool show = _rotator != null && _aimCamera != null && _aimCamera.IsActive && _owner != null && _owner.IsOwner;
            if (!show)
            {
                if (_canvas != null && _canvas.enabled)
                    _canvas.enabled = false;
                return;
            }

            if (_canvas == null)
                CreateUI();
            _canvas.enabled = true;

            // Where would a shot from the barrel land? First hit along its line, ignoring our own vehicle.
            Vector3 origin = _muzzle != null ? _muzzle.position : _rotator.Tip.position;
            Vector3 dir = _rotator.Forward;
            Vector3 point = origin + dir * _range;
            float best = float.MaxValue;
            int count = Physics.RaycastNonAlloc(origin, dir, _hits, _range, ~0, QueryTriggerInteraction.Ignore);
            for (int i = 0; i < count; i++)
            {
                RaycastHit hit = _hits[i];
                if (hit.distance >= best || hit.collider.transform.IsChildOf(_owner.transform))
                    continue;
                best = hit.distance;
                point = hit.point;
            }

            Vector3 screen = _camera.WorldToScreenPoint(point);
            bool visible = screen.z > 0f;
            _marker.gameObject.SetActive(visible);
            if (!visible)
                return;

            _marker.anchoredPosition = new Vector2(screen.x, screen.y) / _canvas.scaleFactor;
            Vector3? aim = _rotator.AimTarget;
            bool onTarget = aim.HasValue && Vector3.Angle(dir, aim.Value - _rotator.Tip.position) <= _onTargetAngle;
            _ring.color = onTarget ? _onTargetColor : _color;
        }

        private void CreateUI()
        {
            var canvasObject = new GameObject("GunMarkerCanvas", typeof(RectTransform), typeof(Canvas), typeof(UnityEngine.UI.CanvasScaler));
            _canvas = canvasObject.GetComponent<Canvas>();
            _canvas.renderMode = RenderMode.ScreenSpaceOverlay;
            _canvas.sortingOrder = 10;
            var scaler = canvasObject.GetComponent<UnityEngine.UI.CanvasScaler>();
            scaler.uiScaleMode = UnityEngine.UI.CanvasScaler.ScaleMode.ScaleWithScreenSize;
            scaler.referenceResolution = new Vector2(1920f, 1080f);
            scaler.matchWidthOrHeight = 0.5f;

            _ring = new GameObject("GunMarker", typeof(RectTransform), typeof(UnityEngine.UI.Image)).GetComponent<UnityEngine.UI.Image>();
            _ring.sprite = CreateRingSprite();
            _ring.raycastTarget = false;
            _marker = _ring.rectTransform;
            _marker.SetParent(canvasObject.transform, false);
            _marker.anchorMin = _marker.anchorMax = Vector2.zero; // Measured from the bottom-left, like screen pixels.
            _marker.pivot = new Vector2(0.5f, 0.5f);
            _marker.sizeDelta = new Vector2(_size, _size);
        }

        /// <summary>A white ring with a center dot, drawn once at runtime so no texture asset is needed.</summary>
        private static Sprite CreateRingSprite()
        {
            const int size = 64;
            var texture = new Texture2D(size, size, TextureFormat.RGBA32, false) { filterMode = FilterMode.Bilinear, wrapMode = TextureWrapMode.Clamp };
            var pixels = new Color32[size * size];
            float c = (size - 1) * 0.5f;
            for (int y = 0; y < size; y++)
            {
                for (int x = 0; x < size; x++)
                {
                    float d = Mathf.Sqrt((x - c) * (x - c) + (y - c) * (y - c));
                    // Ring between radius 26 and 30, dot inside radius 3, with a 1-pixel soft edge.
                    float ring = Mathf.Clamp01(1f - Mathf.Abs(d - 28f) + 1f);
                    float dot = Mathf.Clamp01(3.5f - d);
                    byte a = (byte)(Mathf.Max(ring, dot) * 255f);
                    pixels[y * size + x] = new Color32(255, 255, 255, a);
                }
            }
            texture.SetPixels32(pixels);
            texture.Apply(false, true);
            return Sprite.Create(texture, new Rect(0, 0, size, size), new Vector2(0.5f, 0.5f), 100f);
        }
    }
}
