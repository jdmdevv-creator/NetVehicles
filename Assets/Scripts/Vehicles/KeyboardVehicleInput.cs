using Aiming;
using UnityEngine;
using UnityEngine.InputSystem;

namespace TankPrediction
{
    /// <summary>
    /// Drives the ground vehicle or drone on this object from the keyboard, on the machine that
    /// controls it: W/S throttle, A/D steer, Space brake (or climb), Left Ctrl or C descend, Left Shift
    /// boost. The drone turns to where the <see cref="AimCamera"/> looks, unless Left Alt is held.
    ///
    /// It is one input source among any: an AI, a gamepad or a server script can call the vehicle's
    /// own SetInput instead. Disable or remove this to let one of those drive.
    /// </summary>
    [DefaultExecutionOrder(-100)]
    public class KeyboardVehicleInput : MonoBehaviour
    {
        [Tooltip("Hold to look around without turning a vehicle that follows the camera.")]
        [SerializeField] private Key _freeLookKey = Key.LeftAlt;
        [Tooltip("Drive only a vehicle this player owns. Off: also an unowned one when this machine is its server, as before.")]
        [SerializeField] private bool _ownedOnly;

        private PredictedVehicle _vehicle;
        private GroundVehicleController _ground;
        private DronePredictionController _drone;
        private AimCamera _aimCamera;

        private void Awake()
        {
            _vehicle = GetComponent<PredictedVehicle>();
            _ground = _vehicle as GroundVehicleController;
            _drone = _vehicle as DronePredictionController;
            // Find the camera now, while it's still inside the prefab (it detaches once it becomes active).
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
            if (_vehicle == null || !_vehicle.IsSpawned || !_vehicle.IsController || (_ownedOnly && !_vehicle.IsOwner))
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
                if (kb != null && !kb[_freeLookKey].isPressed && _aimCamera != null && _aimCamera.IsActive)
                {
                    Vector3 look = Vector3.ProjectOnPlane(_aimCamera.transform.forward, Vector3.up);
                    if (look.sqrMagnitude > 1e-4f)
                    {
                        _drone.SetInput(move, lift, boost, Mathf.Atan2(look.x, look.z) * Mathf.Rad2Deg);
                        return;
                    }
                }
                _drone.SetInput(move, lift, boost);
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
