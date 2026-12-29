using FishNet.Object;
using UnityEngine;
using UnityEngine.InputSystem;

namespace TankPrediction
{
    /// <summary>
    /// Lets the owner swap their tank for another variant: number keys 1 to 9, then 0, minus and equals, pick the first to twelfth
    /// entry of <see cref="_variants"/>. The server spawns the new tank where the old one is,
    /// upright and facing the same way, gives it to the same player and despawns the old one.
    /// Every variant prefab carries this component with the same list, so switching works from any of them.
    /// </summary>
    public class TankSwitcher : NetworkBehaviour
    {
        [Tooltip("Tank prefabs to switch between, in key order: 1, 2, 3 ... 9, 0, -, = Each needs a NetworkObject and must be in the spawnable prefabs.")]
        [SerializeField]
        private NetworkObject[] _variants = new NetworkObject[0];
        [Tooltip("Which entry of the list this prefab is, so pressing its own key does nothing.")]
        [SerializeField]
        private int _variantIndex;
        [Tooltip("How far above its current position the new tank appears, so its wheels start above the ground.")]
        [SerializeField, Min(0f)]
        private float _spawnLift = 1f;

        private static readonly Key[] Keys = { Key.Digit1, Key.Digit2, Key.Digit3, Key.Digit4, Key.Digit5, Key.Digit6, Key.Digit7, Key.Digit8, Key.Digit9, Key.Digit0, Key.Minus, Key.Equals };

        private bool _requested;

        private void Update()
        {
            if (!IsSpawned || !IsOwner || _requested || Keyboard.current == null)
                return;

            for (int i = 0; i < _variants.Length && i < Keys.Length; i++)
            {
                if (i == _variantIndex || _variants[i] == null || !Keyboard.current[Keys[i]].wasPressedThisFrame)
                    continue;
                _requested = true;
                RequestSwitch(i);
                return;
            }
        }

        [ServerRpc]
        private void RequestSwitch(int index)
        {
            if (index < 0 || index >= _variants.Length || index == _variantIndex || _variants[index] == null || !IsSpawned)
                return;

            Vector3 forward = Vector3.ProjectOnPlane(transform.forward, Vector3.up);
            Quaternion rotation = forward.sqrMagnitude > 1e-4f ? Quaternion.LookRotation(forward, Vector3.up) : Quaternion.identity;
            Vector3 position = transform.position + Vector3.up * _spawnLift;
            // Leaving a drone in the air: put a ground vehicle back down on the ground, not where the drone was.
            if (!_variants[index].TryGetComponent(out DronePredictionController _) && TryFindGround(out float groundY))
                position.y = Mathf.Min(position.y, groundY + 2f + _spawnLift);

            NetworkObject replacement = Instantiate(_variants[index], position, rotation);
            ServerManager.Spawn(replacement, Owner);
            Despawn(NetworkObject);
        }

        /// <summary>Height of the first solid thing below this object, ignoring itself.</summary>
        private bool TryFindGround(out float y)
        {
            y = 0f;
            float best = float.MaxValue;
            RaycastHit[] hits = Physics.RaycastAll(transform.position, Vector3.down, 1000f, ~0, QueryTriggerInteraction.Ignore);
            foreach (RaycastHit hit in hits)
            {
                if (hit.collider.transform.IsChildOf(transform) || hit.distance >= best)
                    continue;
                best = hit.distance;
                y = hit.point.y;
            }
            return best < float.MaxValue;
        }
    }
}
