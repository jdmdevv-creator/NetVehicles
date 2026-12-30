using Aiming;
using UnityEngine;
using UnityEngine.InputSystem;

namespace TankPrediction
{
    /// <summary>
    /// Keyboard driver for the ground vehicle or drone on this object, on the machine that controls
    /// it. W/S throttle, A/D steer, Space brake or climb, Left Ctrl/C descend, Left Shift boost; the
    /// drone faces where the camera looks unless Left Alt is held. Remove it to drive another way.
    /// </summary>
    [DefaultExecutionOrder(-100)]
    public class KeyboardVehicleInput : MonoBehaviour
    {
        [Tooltip("Hold to look around without turning a vehicle that follows the camera.")]
        [SerializeField] private Key _freeLookKey = Key.LeftAlt;
        private PredictedVehicle _vehicle;
        private GroundVehicleController _ground;
        private DronePredictionController _drone;
        private AimCamera _aimCamera;

        private void Awake()
        {
            _vehicle = GetComponent<PredictedVehicle>();
            _ground = _vehicle as GroundVehicleController;
            _drone = _vehicle as DronePredictionController;
            // Found now, while still inside the prefab (it detaches once active).
            _aimCamera = GetComponentInChildren<AimCamera>(true);
        }

        private void OnDisable()
        {
            if (_ground != null)
                _ground.SetInput(0f, 0f, false);
            if (_drone != null)
                _drone.SetInput(Vector2.zero, 0f, false);
        }

        private void Update()
        {
            if (_vehicle == null || !_vehicle.IsSpawned || !_vehicle.IsController)
                return;

            Keyboard kb = Keyboard.current;
            Vector2 move = kb != null ? ReadMove(kb) : Vector2.zero;

            if (_ground != null)
            {
                _ground.SetInput(move.y, move.x, kb != null && kb.spaceKey.isPressed);
                return;
            }

            if (_drone != null)
            {
                float lift = 0f;
                bool boost = false;
                if (kb != null)
                {
                    if (kb.spaceKey.isPressed)
                        lift += 1f;
                    if (kb.leftCtrlKey.isPressed || kb.cKey.isPressed)
                        lift -= 1f;
                    boost = kb.leftShiftKey.isPressed;
                }

                // Face where the camera looks, unless free-looking.
                float heading = float.NaN;
                if (kb != null && !kb[_freeLookKey].isPressed && _aimCamera != null && _aimCamera.IsActive)
                {
                    Vector3 look = Vector3.ProjectOnPlane(_aimCamera.transform.forward, Vector3.up);
                    if (look.sqrMagnitude > 1e-4f)
                        heading = Mathf.Atan2(look.x, look.z) * Mathf.Rad2Deg;
                }
                _drone.SetInput(move, lift, boost, heading);
            }
        }

        /// <summary>WASD or the arrow keys: x is right minus left, y is forward minus back.</summary>
        public static Vector2 ReadMove(Keyboard kb)
        {
            Vector2 move = Vector2.zero;
            if (kb.wKey.isPressed || kb.upArrowKey.isPressed)
                move.y += 1f;
            if (kb.sKey.isPressed || kb.downArrowKey.isPressed)
                move.y -= 1f;
            if (kb.dKey.isPressed || kb.rightArrowKey.isPressed)
                move.x += 1f;
            if (kb.aKey.isPressed || kb.leftArrowKey.isPressed)
                move.x -= 1f;
            return move;
        }
    }
}
