using System;
using NUnit.Framework;
using TankPrediction.Tuning;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using Object = UnityEngine.Object;

namespace TankPrediction.Tests
{
    public class TunerTests
    {
        /// <summary>A copy of a prefab in its own preview scene, broken by <paramref name="damage"/>, handed to <paramref name="test"/>.</summary>
        private static void WithVehicle(string path, Action<GroundVehicleController> damage, Action<GroundVehicleController> test)
        {
            Scene scene = EditorSceneManager.NewPreviewScene();
            try
            {
                GameObject copy = Object.Instantiate(AssetDatabase.LoadAssetAtPath<GameObject>(path));
                SceneManager.MoveGameObjectToScene(copy, scene);
                var v = copy.GetComponent<GroundVehicleController>();
                damage(v);
                test(v);
            }
            finally
            {
                EditorSceneManager.ClosePreviewScene(scene);
            }
        }

        /// <summary>What a user's own vehicle often looks like: Unity's automatic inertia from oversized hull colliders.</summary>
        private static void AutomaticInertiaFromBigHull(GroundVehicleController v)
        {
            foreach (BoxCollider box in v.GetComponents<BoxCollider>())
                box.size *= 2f;
            Rigidbody rb = v.GetComponent<Rigidbody>();
            rb.automaticInertiaTensor = true;
            rb.ResetInertiaTensor();
        }

        [Test]
        public void Tank_WithAutomaticInertia_IsFixed()
        {
            WithVehicle("Assets/Tank.prefab", AutomaticInertiaFromBigHull, v =>
            {
                Vector3 before = v.GetComponent<Rigidbody>().inertiaTensor;
                TuneResult r = Tuner.Tune(v);
                CollectionAssert.IsEmpty(r.Failing);
                Assert.AreEqual(41666.67f, r.Values.Inertia.y, 41666.67f * 0.05f, "back to the reference tank's yaw inertia");
                Assert.AreEqual(before, v.GetComponent<Rigidbody>().inertiaTensor, "Tune must not write the vehicle");
            });
        }

        [Test]
        public void Wheeled4x4_WithAutomaticInertia_IsFixed()
        {
            WithVehicle("Assets/Wheeled_4x4.prefab", AutomaticInertiaFromBigHull, v =>
            {
                TuneResult r = Tuner.Tune(v);
                CollectionAssert.IsNotEmpty(Tuner.Check(r.Before, false), "the broken copy should fail before tuning");
                CollectionAssert.IsEmpty(r.Failing);
            });
        }

        [Test]
        public void LongTank_Pivots()
        {
            // Stretch Tank.prefab's track to 7.5 m on its 3 m width: 2.5 times longer than wide.
            WithVehicle("Assets/Tank.prefab", v =>
            {
                for (int i = 0; i < v.WheelCount; i++)
                {
                    Transform w = v.GetWheel(i).transform;
                    Vector3 p = w.localPosition;
                    w.localPosition = new Vector3(p.x, p.y, p.z * 2.5f);
                }
            }, v =>
            {
                TuneResult r = Tuner.Tune(v);
                Assert.LessOrEqual(r.After.YawRiseTime, Tuner.MaxYawRiseTime);
                CollectionAssert.IsEmpty(r.Failing);
            });
        }
    
        private static readonly string[] GroundPrefabs =
        {
            "Tank", "Tank_Medium", "Tank_Long", "Tank_Amphibious",
            "Wheeled_4x4", "Wheeled_8x8", "Wheeled_12x12", "Wheeled_16x16", "Wheeled_8x8_Amphibious",
        };

        /// <summary>Every ground vehicle, once tuned, pulls away, turns, and doesn't slide around.</summary>
        [Test]
        public void EveryGroundPrefab_Tuned_DrivesTurnsAndHoldsGrip()
        {
            var problems = new System.Collections.Generic.List<string>();
            foreach (string name in GroundPrefabs)
            {
                WithVehicle($"Assets/{name}.prefab", _ => { }, v =>
                {
                    TestDriveReport a = Tuner.Tune(v).After;
                    if (a.TopSpeedReached < Tuner.MinSpeedShare * a.ExpectedSpeed)
                        problems.Add($"{name}: only reaches {a.TopSpeedReached:F1} of {a.ExpectedSpeed:F1} m/s");
                    if (a.SteadyYawRate < 10f)
                        problems.Add($"{name}: turns at only {a.SteadyYawRate:F1}°/s");
                    if (a.PeakSlip > Tuner.MaxSlip)
                        problems.Add($"{name}: drive slips {a.PeakSlip:F1} m/s");
                    if (a.FastTurnSlipDeg > Tuner.MaxFastTurnSlip)
                        problems.Add($"{name}: slides {a.FastTurnSlipDeg:F1}° in a fast turn");
                    if (a.ReleaseOvershootDeg > Tuner.MaxReleaseOvershoot)
                        problems.Add($"{name}: keeps turning {a.ReleaseOvershootDeg:F1}° after letting go");
                    foreach (string f in Tuner.Check(a, v is TankPredictionController))
                        problems.Add($"{name}: {f}");
                });
            }
            CollectionAssert.IsEmpty(problems);
        }
    }
}
