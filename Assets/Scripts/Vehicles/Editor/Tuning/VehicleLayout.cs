using System.Collections.Generic;
using UnityEngine;

namespace TankPrediction.Tuning
{
    /// <summary>A ground vehicle's size and wheel layout, measured in its own space.</summary>
    public struct VehicleLayout
    {
        public float Mass;
        public bool IsTank;
        public int WheelCount;
        public int LeftCount;
        public int RightCount;
        /// <summary>Between the left and right wheel rows, meters.</summary>
        public float TrackWidth;
        /// <summary>First to last wheel, meters.</summary>
        public float TrackLength;
        public float WheelRadius;
        /// <summary>Mean wheel hub height in the vehicle's space, meters.</summary>
        public float HubHeight;
        /// <summary>Top of the hull colliders in the vehicle's space, meters.</summary>
        public float HullTop;
        public List<string> Warnings;
        /// <summary>Per wheel slot: +1 the front-most wheel on its side, -1 the rear-most, 0 between (or an empty slot).</summary>
        public int[] WheelEnd;

        /// <summary>Gap between neighbouring wheels along one side, meters.</summary>
        public float WheelSpacing
        {
            get
            {
                int perSide = Mathf.Max(LeftCount, RightCount);
                return perSide > 1 ? TrackLength / (perSide - 1) : TrackLength;
            }
        }

        public static VehicleLayout Measure(GroundVehicleController v)
        {
            var l = new VehicleLayout { Warnings = new List<string>(), IsTank = v is TankPredictionController };
            Rigidbody rb = v.GetComponent<Rigidbody>();
            l.Mass = rb != null ? rb.mass : 0f;
            Transform root = v.transform;

            float leftX = 0f, rightX = 0f, minZ = float.MaxValue, maxZ = float.MinValue, radius = 0f, hub = 0f;
            int nulls = 0;
            for (int i = 0; i < v.WheelCount; i++)
            {
                DeterministicWheel w = v.GetWheel(i);
                if (w == null)
                {
                    nulls++;
                    continue;
                }
                Vector3 p = root.InverseTransformPoint(w.transform.position);
                if (w.Side == TrackSide.Left)
                {
                    l.LeftCount++;
                    leftX += p.x;
                }
                else
                {
                    l.RightCount++;
                    rightX += p.x;
                }
                minZ = Mathf.Min(minZ, p.z);
                maxZ = Mathf.Max(maxZ, p.z);
                radius += w.Radius;
                hub += p.y;
                l.WheelCount++;

                float twist = Vector3.Angle(root.forward, w.transform.forward);
                if (twist > 5f)
                    l.Warnings.Add($"{w.name} faces {twist:F0}° away from the hull's forward: grip will act the wrong way. Rotate its Visual, not the wheel.");
            }

            if (nulls > 0)
                l.Warnings.Add($"{nulls} empty wheel slot(s).");
            if (l.WheelCount == 0)
            {
                l.Warnings.Add("No wheels.");
                return l;
            }
            if (l.LeftCount == 0 || l.RightCount == 0)
                l.Warnings.Add($"All wheels are on the {(l.LeftCount == 0 ? "Right" : "Left")} side: set each wheel's Side.");

            if (l.LeftCount > 0 && l.RightCount > 0)
                l.TrackWidth = Mathf.Abs(rightX / l.RightCount - leftX / l.LeftCount);
            l.TrackLength = maxZ - minZ;
            l.WheelRadius = radius / l.WheelCount;
            l.HubHeight = hub / l.WheelCount;

            l.HullTop = l.HubHeight;
            foreach (BoxCollider box in v.GetComponents<BoxCollider>())
                if (!box.isTrigger)
                    l.HullTop = Mathf.Max(l.HullTop, box.center.y + box.size.y * 0.5f);

            l.WheelEnd = new int[v.WheelCount];
            foreach (TrackSide side in new[] { TrackSide.Left, TrackSide.Right })
            {
                int front = -1, rear = -1;
                float frontZ = float.MinValue, rearZ = float.MaxValue;
                for (int i = 0; i < v.WheelCount; i++)
                {
                    DeterministicWheel w = v.GetWheel(i);
                    if (w == null || w.Side != side)
                        continue;
                    float z = root.InverseTransformPoint(w.transform.position).z;
                    if (z > frontZ) { frontZ = z; front = i; }
                    if (z < rearZ) { rearZ = z; rear = i; }
                }
                if (front >= 0 && front != rear)
                {
                    l.WheelEnd[front] = 1;
                    l.WheelEnd[rear] = -1;
                }
            }

            if (l.Mass <= 1f)
                l.Warnings.Add($"Mass is {l.Mass} kg: set the Rigidbody's real mass first; everything scales from it.");
            return l;
        }
    }
}
