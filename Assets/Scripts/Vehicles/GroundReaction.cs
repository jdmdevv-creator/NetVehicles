using UnityEngine;

namespace TankPrediction
{
    /// <summary>
    /// Pushes back on a movable body a wheel or track is standing on, without ever throwing it.
    /// </summary>
    public static class GroundReaction
    {
        /// <summary>
        /// Applies <paramref name="force"/> to <paramref name="body"/> at <paramref name="point"/>
        /// for one tick, but only as much of it as the surface touching the body can actually pass on.
        ///
        /// The vehicle works out its wheel forces as if the ground were immovable, and against
        /// terrain the full reaction is right. Against a 40 kg crate it is not: the same tens of
        /// kilonewtons that hold up a 30 t hull would fling the crate at hundreds of metres a second,
        /// and keep pushing every tick it stays under the wheel. Real contact can't do that. A tyre or
        /// a track belt can only drag what it touches until that point moves at the surface's own
        /// speed, then there is no slip left to push with. So the push here is capped at the impulse
        /// that brings the body's contact point up to <paramref name="surfaceVelocity"/> along the
        /// push, through the body's real mass and inertia at that point. Heavy or anchored bodies
        /// take the full force, light loose ones are carried along at most at the surface's speed.
        /// </summary>
        /// <param name="surfaceVelocity">World velocity of the touching surface: the hull's velocity
        /// at the contact, plus the belt or tyre's own motion for a driven track or wheel.</param>
        /// <param name="allowance">Extra speed, metres/second, the push may give the point beyond
        /// keeping up with the surface. Zero for friction. For a wheel's load, a little, so a body
        /// held up by something else still carries the weight on it (it can't move, so it never
        /// closes on anything), while a loose one can't be rammed into the ground.</param>
        public static void Push(Rigidbody body, Vector3 point, Vector3 force, Vector3 surfaceVelocity, float dt, float allowance = 0f)
        {
            // Static geometry and kinematic bodies ignore forces.
            if (body == null || body.isKinematic || dt <= 0f)
                return;

            float magnitude = force.magnitude;
            if (magnitude < 1e-3f)
                return;
            Vector3 direction = force / magnitude;

            // How much faster the surface moves along the push than the body's point does. If the body
            // is already keeping up there is nothing to push it with.
            float closing = Vector3.Dot(surfaceVelocity - body.GetPointVelocity(point), direction) + allowance;
            if (closing <= 0f)
                return;

            float limit = closing * EffectiveMass(body, point, direction) / dt;
            body.AddForceAtPosition(direction * Mathf.Min(magnitude, limit), point, ForceMode.Force);
        }

        /// <summary>
        /// Mass the body presents at a point along a direction, rotation included.
        /// </summary>
        public static float EffectiveMass(Rigidbody body, Vector3 point, Vector3 direction)
        {
            Quaternion rotation = body.rotation * body.inertiaTensorRotation;
            Vector3 inertia = body.inertiaTensor;
            Vector3 invInertia = new(
                inertia.x > 0f ? 1f / inertia.x : 0f,
                inertia.y > 0f ? 1f / inertia.y : 0f,
                inertia.z > 0f ? 1f / inertia.z : 0f);
            Vector3 arm = point - body.worldCenterOfMass;
            Vector3 spin = rotation * Vector3.Scale(invInertia, Quaternion.Inverse(rotation) * Vector3.Cross(arm, direction));
            return 1f / (1f / body.mass + Vector3.Dot(Vector3.Cross(spin, arm), direction));
        }

        /// <summary>
        /// Velocity of the ground at a contact point: zero for static geometry.
        /// </summary>
        public static Vector3 PointVelocity(Rigidbody body, Vector3 point) => body != null ? body.GetPointVelocity(point) : Vector3.zero;
    }
}
