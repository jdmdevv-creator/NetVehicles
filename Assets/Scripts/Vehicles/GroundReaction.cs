using UnityEngine;

namespace TankPrediction
{
    /// <summary>Pushes back on a movable body a wheel or track is standing on, without ever throwing it.</summary>
    public static class GroundReaction
    {
        /// <summary>
        /// Pushes body at point for one tick, but no harder than brings its contact point up to
        /// surfaceVelocity (plus allowance) along the push: a tyre can only drag what it touches up to its
        /// own speed. Heavy or anchored bodies take the full force; light loose ones are just carried along.
        /// </summary>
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

        /// <summary>Mass the body presents at a point along a direction, rotation included.</summary>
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

        /// <summary>Velocity of the ground at a contact point: zero for static geometry.</summary>
        public static Vector3 PointVelocity(Rigidbody body, Vector3 point) => body != null ? body.GetPointVelocity(point) : Vector3.zero;
    }
}
