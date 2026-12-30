using NUnit.Framework;
using TankPrediction.Tuning;
using UnityEditor;
using UnityEngine;

namespace TankPrediction.Tests
{
    public class TuningRulesTests
    {
        private static GroundVehicleController Load(string path) =>
            AssetDatabase.LoadAssetAtPath<GameObject>(path).GetComponent<GroundVehicleController>();

        private static void Near(float expected, float actual, float share, string what) =>
            Assert.AreEqual(expected, actual, Mathf.Abs(expected) * share, what);

        [Test]
        public void TankLayout_Measured()
        {
            VehicleLayout l = VehicleLayout.Measure(Load("Assets/Tank.prefab"));
            Assert.IsTrue(l.IsTank);
            Assert.AreEqual(5, l.LeftCount);
            Assert.AreEqual(5, l.RightCount);
            Assert.AreEqual(3f, l.TrackWidth, 0.05f);
            Assert.AreEqual(3f, l.TrackLength, 0.05f);
            Assert.AreEqual(20000f, l.Mass, 1f);
        }

        [Test]
        public void Rules_ReproduceTankPrefab()
        {
            GroundVehicleController tank = Load("Assets/Tank.prefab");
            TunedValues t = TuningRules.Propose(VehicleLayout.Measure(tank), TunedValues.Read(tank));
            Near(41666.67f, t.Inertia.y, 0.05f, "inertia y");
            Near(30000f, t.ForcePerWheel, 0.05f, "track force per wheel");
            Near(1f, t.PivotSpeed, 0.05f, "pivot speed");
            Near(0.75f, t.LateralGripSlow, 0.05f, "lateral grip slow");
            Near(0.9f, t.SlidingGrip, 0.05f, "sliding grip");
            Near(12000f, t.AntiRoll, 0.05f, "anti-roll");
        }

        [Test]
        public void Rules_ReproduceWheeled4x4()
        {
            GroundVehicleController car = Load("Assets/Wheeled_4x4.prefab");
            TunedValues t = TuningRules.Propose(VehicleLayout.Measure(car), TunedValues.Read(car));
            Near(12580f, t.Inertia.y, 0.05f, "inertia y");
            Near(30000f, t.ForcePerWheel, 0.05f, "drive force per wheel");
            Near(33878.574f, t.AntiRoll, 0.05f, "anti-roll");
        }

        [Test]
        public void Rules_ScaleWithSize()
        {
            GroundVehicleController tank = Load("Assets/Tank.prefab");
            VehicleLayout l = VehicleLayout.Measure(tank);
            TunedValues current = TunedValues.Read(tank);
            TunedValues baseline = TuningRules.Propose(l, current);

            VehicleLayout big = l;
            big.TrackWidth *= 2f;
            big.TrackLength *= 2f;
            TunedValues scaled = TuningRules.Propose(big, current);
            Near(4f * baseline.Inertia.y, scaled.Inertia.y, 0.02f, "inertia grows with size squared");
            Near(2f * baseline.PivotSpeed, scaled.PivotSpeed, 0.02f, "pivot speed grows with width");

            VehicleLayout heavy = l;
            heavy.Mass *= 2f;
            Near(2f * baseline.ForcePerWheel, TuningRules.Propose(heavy, current).ForcePerWheel, 0.02f, "force grows with mass");
        }

        [Test]
        public void Rules_LongTrackLoosensPivotGrip()
        {
            GroundVehicleController tank = Load("Assets/Tank.prefab");
            VehicleLayout l = VehicleLayout.Measure(tank);
            l.TrackLength = l.TrackWidth * 2.5f;
            TunedValues t = TuningRules.Propose(l, TunedValues.Read(tank));
            Assert.Less(t.LateralGripSlow, 0.75f);
        }

        [Test]
        public void Apply_NeverTouchesCoreValues()
        {
            GameObject copy = Object.Instantiate(AssetDatabase.LoadAssetAtPath<GameObject>("Assets/Tank.prefab"));
            try
            {
                var v = copy.GetComponent<GroundVehicleController>();
                string before = CoreSnapshot(v);
                VehicleLayout l = VehicleLayout.Measure(v);
                l.Mass *= 3f;
                l.TrackLength *= 2f;
                TunedValues.Apply(v, TuningRules.Propose(l, TunedValues.Read(v)), undo: false);
                Assert.AreEqual(before, CoreSnapshot(v));
            }
            finally
            {
                Object.DestroyImmediate(copy);
            }
        }

        [Test]
        public void Apply_TurnsOffAutomaticInertia()
        {
            GameObject copy = Object.Instantiate(AssetDatabase.LoadAssetAtPath<GameObject>("Assets/Tank.prefab"));
            try
            {
                var v = copy.GetComponent<GroundVehicleController>();
                Rigidbody rb = copy.GetComponent<Rigidbody>();
                rb.automaticInertiaTensor = true;
                TunedValues t = TuningRules.Propose(VehicleLayout.Measure(v), TunedValues.Read(v));
                TunedValues.Apply(v, t, undo: false);
                Assert.IsFalse(rb.automaticInertiaTensor);
                Assert.AreEqual(t.Inertia.y, rb.inertiaTensor.y, 1f);
            }
            finally
            {
                Object.DestroyImmediate(copy);
            }
        }

        /// <summary>Every never-touched value, as text.</summary>
        private static string CoreSnapshot(GroundVehicleController v)
        {
            var sb = new System.Text.StringBuilder();
            sb.Append(v.GetComponent<Rigidbody>().mass).Append('|');
            SerializedObject so = new(v);
            foreach (string f in TuningRules.NeverTouched)
            {
                SerializedProperty p = so.FindProperty(f);
                if (p != null)
                    sb.Append(f).Append('=').Append(p.propertyType == SerializedPropertyType.Boolean ? p.boolValue.ToString() : p.floatValue.ToString("R")).Append('|');
            }
            for (int i = 0; i < v.WheelCount; i++)
            {
                DeterministicWheel w = v.GetWheel(i);
                if (w == null) continue;
                sb.Append(w.transform.localPosition).Append(w.Radius).Append(w.Width).Append(w.SuspensionTravel)
                  .Append(w.Side).Append(w.Powered).Append(w.Steerable).Append('|');
            }
            return sb.ToString();
        }
    }
}
