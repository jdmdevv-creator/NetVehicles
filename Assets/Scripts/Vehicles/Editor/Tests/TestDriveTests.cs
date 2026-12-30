using NUnit.Framework;
using TankPrediction.Tuning;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace TankPrediction.Tests
{
    public class TestDriveTests
    {
        private static GroundVehicleController Load(string path) =>
            AssetDatabase.LoadAssetAtPath<GameObject>(path).GetComponent<GroundVehicleController>();

        [Test]
        public void TankPrefab_SettlesAboveGround()
        {
            TestDriveReport r = TestDrive.Run(Load("Assets/Tank.prefab"));
            Assert.IsTrue(r.HullClear, "hull touching the ground");
            Assert.Less(r.SettleBounce, 0.05f);
        }

        [Test]
        public void Wheeled4x4_RestsAtItsCalibratedCompression()
        {
            // Wheeled_4x4 calibrates to 0.35 of its 0.45 m travel.
            TestDriveReport r = TestDrive.Run(Load("Assets/Wheeled_4x4.prefab"));
            Assert.AreEqual(0.35f, r.RestCompression, 0.08f);
        }

        [Test]
        public void TankPrefab_Pivots()
        {
            TestDriveReport r = TestDrive.Run(Load("Assets/Tank.prefab"));
            Assert.Greater(r.SteadyYawRate, 5f, "degrees/second while pivoting");
        }

        [Test]
        public void Wheeled4x4_TurnsAndAccelerates()
        {
            TestDriveReport r = TestDrive.Run(Load("Assets/Wheeled_4x4.prefab"));
            Assert.Greater(r.SteadyYawRate, 5f);
            Assert.Greater(r.TopSpeedReached, 0.5f * r.ExpectedSpeed);
        }

        [Test]
        public void TestDrive_DrivesAnInactiveVehicle()
        {
            GameObject copy = Object.Instantiate(AssetDatabase.LoadAssetAtPath<GameObject>("Assets/Tank.prefab"));
            try
            {
                copy.SetActive(false);
                TestDriveReport r = TestDrive.Run(copy.GetComponent<GroundVehicleController>());
                Assert.Greater(r.SteadyYawRate, 5f, "degrees/second while pivoting");
                Assert.IsFalse(copy.activeSelf, "the vehicle itself stays inactive");
            }
            finally
            {
                Object.DestroyImmediate(copy);
            }
        }

        [Test]
        public void TestDrive_LeavesNoScenes()
        {
            int before = EditorSceneManager.previewSceneCount;
            TestDrive.Run(Load("Assets/Tank.prefab"));
            Assert.AreEqual(before, EditorSceneManager.previewSceneCount);
        }
    }
}
