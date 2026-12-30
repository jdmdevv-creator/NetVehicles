using NUnit.Framework;
using TankPrediction;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace TankPrediction.Tests
{
    public class OfflineStepTests
    {
        [Test]
        public void TankStepsOffline_InPreviewScene_ComesToRestOnSlab()
        {
            Scene scene = EditorSceneManager.NewPreviewScene();
            try
            {
                GameObject slab = GameObject.CreatePrimitive(PrimitiveType.Cube);
                slab.transform.localScale = new Vector3(200f, 1f, 200f);
                slab.transform.position = new Vector3(0f, -0.5f, 0f);
                SceneManager.MoveGameObjectToScene(slab, scene);

                GameObject prefab = AssetDatabase.LoadAssetAtPath<GameObject>("Assets/Tank.prefab");
                GameObject tank = (GameObject)PrefabUtility.InstantiatePrefab(prefab, scene);
                tank.transform.position = new Vector3(0f, 1.5f, 0f);
                var vehicle = tank.GetComponent<TankPredictionController>();
                vehicle.PrepareOffline();

                PhysicsScene physics = scene.GetPhysicsScene();
                float dt = 1f / 60f;
                for (int i = 0; i < 180; i++)
                {
                    vehicle.StepOffline(0f, 0f, false, dt);
                    physics.Simulate(dt);
                }

                Rigidbody rb = tank.GetComponent<Rigidbody>();
                Assert.Greater(rb.position.y, 0.2f, "hull should ride on its wheels above the slab");
                Assert.Less(rb.position.y, 3f, "hull should have come down onto the slab");
                Assert.Less(rb.linearVelocity.magnitude, 0.2f, "hull should be at rest");
            }
            finally
            {
                EditorSceneManager.ClosePreviewScene(scene);
            }
        }
    }
}
