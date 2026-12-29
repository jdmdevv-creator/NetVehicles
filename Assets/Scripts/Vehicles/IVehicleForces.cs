using UnityEngine;

namespace TankPrediction
{
    /// <summary>
    /// What the driver is asking for this tick, after input fallback: the same on every machine
    /// and in every replay of the tick.
    /// </summary>
    public struct VehicleControls
    {
        /// <summary>Forward (1) to back (-1).</summary>
        public float Throttle;
        /// <summary>Right (1) to left (-1).</summary>
        public float Steer;
        public bool Brake;
    }

    /// <summary>
    /// An add-on that pushes on a <see cref="PredictedVehicle"/>'s hull every simulated tick, such as
    /// floating it on water. Put a component that implements this on the vehicle's root and the
    /// vehicle finds it on Awake; nothing in this folder needs to know what it is.
    ///
    /// It runs inside the vehicle's replicate, replays included, so it must work out its forces only
    /// from the hull's state, the controls and the static world, and keep no state of its own between
    /// ticks. Push only through <see cref="PredictedVehicle.AddHullForce"/> and
    /// <see cref="PredictedVehicle.AddHullTorque"/>.
    /// </summary>
    public interface IVehicleForces
    {
        void ApplyForces(PredictedVehicle vehicle, in VehicleControls controls, float deltaTime);
    }
}
