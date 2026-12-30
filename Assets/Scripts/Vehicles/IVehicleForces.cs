using UnityEngine;

namespace TankPrediction
{
    /// <summary>The driver's controls this tick, after input fallback: the same on every machine and replay.</summary>
    public struct VehicleControls
    {
        /// <summary>Forward (1) to back (-1).</summary>
        public float Throttle;
        /// <summary>Right (1) to left (-1).</summary>
        public float Steer;
        public bool Brake;
    }

    /// <summary>
    /// An add-on that pushes a <see cref="PredictedVehicle"/>'s hull every tick (floating, say). Put it on
    /// the vehicle root. It runs in replays too, so work only from the hull's state, the controls and the
    /// static world, keep no state between ticks, and push only through the AddPending* calls.
    /// </summary>
    public interface IVehicleForces
    {
        void ApplyForces(PredictedVehicle vehicle, in VehicleControls controls, float deltaTime);
    }
}
