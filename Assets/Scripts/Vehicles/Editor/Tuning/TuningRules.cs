using UnityEngine;

namespace TankPrediction.Tuning
{
    /// <summary>
    /// Size-scaling rules taken from this project's tuned vehicles: Tank.prefab (20 t, 5 wheels a side,
    /// track 3 m wide and 3 m long) and Wheeled_4x4.prefab. Each rule keeps a vehicle behaving like its
    /// reference at its own mass, size and wheel count. Never proposes a value from <see cref="NeverTouched"/>.
    /// </summary>
    public static class TuningRules
    {
        /// <summary>Controller fields the tuner never writes: the vehicle's character, not its size.</summary>
        public static readonly string[] NeverTouched =
        {
            "_maxSpeed", "_reverseSpeedFactor", "_carStyleReverseSteering", "_reverseSteerSpeed",
            "_trackAcceleration", "_trackDeceleration", "_coastDeceleration", "_acceleration", "_deceleration",
            "_maxTrackSlip", "_maxWheelSlip", "_maxSteerAngle", "_steerSpeed",
            "_driftStartSpeed", "_driftFullSpeed", "_maxDriftAngle", "_driftCatchRate", "_lateralGrip",
            "_frictionCoefficient", "_extraGravity", "_tyreSideGrip", "_absGrip", "_steerLimitGrip",
            "_targetRestCompression", "_autoCalibrateSuspension",
        };

        // ---- Tank reference (Tank.prefab). ----
        private const float TankInertiaY = 41666.67f / (20000f * (3f * 3f + 3f * 3f)); // per kg per m²
        private static readonly Vector3 TankInertiaShape = new(33333.33f / 41666.67f, 1f, 21666.67f / 41666.67f);
        private const float TankForcePerKg = 30000f * 10f / 20000f;   // all wheels together, N per kg
        private const float TankPivotPerWidth = 1f / 3f;              // pivot track speed per meter of track width
        private const float TankAntiRollPerKgM2 = 12000f / (20000f * 3f * 3f);
        private const float TankLateralGripSlow = 0.75f;
        private const float TankLongTrackGripSlow = 0.5f;
        private const float TankSlidingGrip = 0.9f;
        private const float TankSlideSpeed = 2f;
        private const float TankTrackFlexAngle = 15f;
        private const float TankComShare = (-0.5f - -1f) / (0.5f - -1f);                // centre of mass: share from hubs to hull top

        // ---- Wheeled reference (Wheeled_4x4.prefab); filled from its measured layout. ----
        private const float WheeledInertiaY = 12580f / (6000f * (2.4f * 2.4f + 2.9f * 2.9f));
        private static readonly Vector3 WheeledInertiaShape = new(1f, 1f, 4000f / 12580f);
        private const float WheeledForcePerKg = 30000f * 4f / 6000f;
        private const float WheeledAntiRollPerKgM2 = 33878.57f / (6000f * 2.4f * 2.4f);
        private const float WheeledComShare = (-0.4f - -0.6f) / (0.5f - -0.6f);

        private const float DampingRatio = 0.7f;

        public static TunedValues Propose(VehicleLayout l, TunedValues current)
        {
            TunedValues t = current.Clone();
            t.Reasons.Clear();
            if (l.WheelCount == 0 || l.Mass <= 0f)
                return t;

            float w = Mathf.Max(0.1f, l.TrackWidth);
            float len = Mathf.Max(0.1f, l.TrackLength);
            float spread = w * w + len * len;
            bool tank = l.IsTank;

            Vector3 shape = tank ? TankInertiaShape : WheeledInertiaShape;
            float iy = (tank ? TankInertiaY : WheeledInertiaY) * l.Mass * spread;
            t.Inertia = shape * iy;
            t.Reasons["Inertia"] = $"mass × (width² + length²) like the reference {(tank ? "tank" : "wheeled vehicle")}; Unity's automatic value comes from the colliders and is usually far off";

            float share = tank ? TankComShare : WheeledComShare;
            t.CenterOfMassHeight = l.HubHeight + share * (l.HullTop - l.HubHeight);
            t.Reasons["Centre of mass"] = "same height between the wheel hubs and the hull top as the reference";

            t.ForcePerWheel = (tank ? TankForcePerKg : WheeledForcePerKg) * l.Mass / l.WheelCount;
            t.Reasons["Force per wheel"] = $"same pull per kilogram as the reference, shared over {l.WheelCount} wheels";

            t.AntiRoll = (tank ? TankAntiRollPerKgM2 : WheeledAntiRollPerKgM2) * l.Mass * w * w;
            t.Reasons["Anti-roll"] = "scaled with mass × track width²";

            t.DampingRatio = DampingRatio;
            t.Reasons["Damping ratio"] = "settles without bouncing";

            if (tank)
            {
                t.PivotSpeed = TankPivotPerWidth * w;
                t.Reasons["Pivot speed"] = "same turn rate on the spot: a wider track needs faster tracks";

                // A track much longer than it is wide fights a pivot: let it slip sideways more easily.
                float longness = Mathf.Clamp01((len / w - 1.5f) / 1.5f);
                t.LateralGripSlow = Mathf.Lerp(TankLateralGripSlow, TankLongTrackGripSlow, longness);
                t.SlidingGrip = TankSlidingGrip;
                t.SlideSpeed = TankSlideSpeed;
                t.TrackFlexAngle = TankTrackFlexAngle;
                t.Reasons["Pivot grip"] = longness > 0f
                    ? $"track is {len / w:F1}× longer than wide: less sideways grip so it pivots steadily"
                    : "reference grip";
            }

            SetWheels(l, t, tank);
            return t;
        }

        /// <summary>Tank: soft resistance and sloped track runs on the end wheels only. Wheeled: every tyre resists both ways.</summary>
        private static void SetWheels(VehicleLayout l, TunedValues t, bool tank)
        {
            if (l.WheelEnd == null)
                return;
            for (int i = 0; i < l.WheelEnd.Length && i < t.ResistanceAhead.Length; i++)
            {
                int end = l.WheelEnd[i];
                if (tank)
                {
                    // Track wheels roll over what's under the belt; only the end wheels meet a step first.
                    t.ResistanceAhead[i] = end > 0 ? 1f : 0f;
                    t.ResistanceBehind[i] = end < 0 ? 1f : 0f;
                    t.TrackRunDirection[i] = end;
                    t.TrackRunLength[i] = l.WheelSpacing;
                }
                else
                {
                    t.ResistanceAhead[i] = 1f;
                    t.ResistanceBehind[i] = 1f;
                    t.TrackRunDirection[i] = 0f;
                }
            }
            t.Reasons["Wheels"] = tank
                ? "end wheels meet steps and carry the sloped track run; the rest ride the belt"
                : "every tyre meets a step on its own";
        }
    }
}
