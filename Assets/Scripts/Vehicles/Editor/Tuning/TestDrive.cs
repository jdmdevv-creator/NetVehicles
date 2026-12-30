using System;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using Object = UnityEngine.Object;

namespace TankPrediction.Tuning
{
    /// <summary>What a test drive measured.</summary>
    public struct TestDriveReport
    {
        /// <summary>Mean wheel compression at rest, 0-1 of travel.</summary>
        public float RestCompression;
        /// <summary>Hull height wobble once settled, meters, peak to peak.</summary>
        public float SettleBounce;
        /// <summary>True if no hull collider touches the ground at rest.</summary>
        public bool HullClear;
        public float TopSpeedReached;
        /// <summary>What its own acceleration and top speed allow in the time given, m/s.</summary>
        public float ExpectedSpeed;
        /// <summary>Most the tracks or driven wheels ran ahead of the ground while accelerating, m/s.</summary>
        public float PeakSlip;
        /// <summary>Seconds to reach 63 % of the steady turn rate (pivot for tanks, full lock at 5 m/s for wheeled).</summary>
        public float YawRiseTime;
        /// <summary>Steady turn rate, degrees/second.</summary>
        public float SteadyYawRate;
        /// <summary>Degrees it kept turning after the steering was released.</summary>
        public float ReleaseOvershootDeg;
        /// <summary>Most angle between heading and travel in a fast full-lock turn, degrees.</summary>
        public float FastTurnSlipDeg;
        /// <summary>Most roll in that turn, degrees.</summary>
        public float FastTurnRollDeg;
        /// <summary>Most pitch change in a full stop from speed, degrees.</summary>
        public float BrakePitchDeg;
    }

    /// <summary>
    /// Drives a copy of a vehicle in a hidden preview scene, on a flat slab, without the network: settle,
    /// accelerate, turn, fast turn, brake. Nothing in the open scene moves; the preview scene is always closed.
    /// </summary>
    public static class TestDrive
    {
        public const float Dt = 1f / 60f;

        /// <param name="configure">Changes the copy before it is set up (proposed values, say).</param>
        public static TestDriveReport Run(GroundVehicleController source, Action<GroundVehicleController> configure = null)
        {
            TestDriveReport r = default;
            Settle(source, configure, ref r);
            Accelerate(source, configure, ref r);
            Turn(source, configure, ref r);
            FastTurn(source, configure, ref r);
            Brake(source, configure, ref r);
            return r;
        }

        // ---- Stages. Each runs on a fresh copy so one can't spoil the next. ----

        private static void Settle(GroundVehicleController source, Action<GroundVehicleController> configure, ref TestDriveReport r)
        {
            TestDriveReport report = r;
            WithCopy(source, configure, (v, scene) =>
            {
                Rigidbody rb = v.Body;
                float min = float.MaxValue, max = float.MinValue;
                for (int i = 0; i < 150; i++)
                {
                    Step(v, scene, 0f, 0f, false);
                    if (i >= 60)
                    {
                        min = Mathf.Min(min, rb.position.y);
                        max = Mathf.Max(max, rb.position.y);
                    }
                }
                report.SettleBounce = max - min;
                report.HullClear = HullClear(v, scene);

                float sum = 0f;
                int n = 0;
                for (int i = 0; i < v.WheelCount; i++)
                {
                    DeterministicWheel w = v.GetWheel(i);
                    WheelContact c = v.GetContact(i);
                    if (w == null || !c.Grounded)
                        continue;
                    sum += c.Compression;
                    n++;
                }
                report.RestCompression = n > 0 ? sum / n : 0f;
            });
            r = report;
        }

        private static void Accelerate(GroundVehicleController source, Action<GroundVehicleController> configure, ref TestDriveReport r)
        {
            TestDriveReport report = r;
            WithCopy(source, configure, (v, scene) =>
            {
                SettleQuietly(v, scene);
                const float seconds = 5f;
                float top = 0f, slip = 0f;
                for (int i = 0; i < seconds / Dt; i++)
                {
                    Step(v, scene, 1f, 0f, false);
                    float speed = ForwardSpeed(v);
                    top = Mathf.Max(top, speed);
                    slip = Mathf.Max(slip, DriveSpeed(v) - speed);
                }
                report.TopSpeedReached = top;
                report.ExpectedSpeed = Mathf.Min(MaxSpeed(v), Acceleration(v) * seconds);
                report.PeakSlip = slip;
            });
            r = report;
        }

        private static void Turn(GroundVehicleController source, Action<GroundVehicleController> configure, ref TestDriveReport r)
        {
            TestDriveReport report = r;
            WithCopy(source, configure, (v, scene) =>
            {
                SettleQuietly(v, scene);
                bool tank = v is TankPredictionController;
                if (!tank)
                    HoldSpeed(v, scene, 5f, 0f, 4f);

                const int steerTicks = 180;
                float[] rates = new float[steerTicks];
                for (int i = 0; i < steerTicks; i++)
                {
                    float throttle = tank ? 0f : SpeedThrottle(v, 5f);
                    Step(v, scene, throttle, 1f, false);
                    rates[i] = YawRate(v);
                }

                float steady = 0f;
                for (int i = steerTicks - 60; i < steerTicks; i++)
                    steady += rates[i];
                steady /= 60f;
                report.SteadyYawRate = steady;

                report.YawRiseTime = steerTicks * Dt;
                for (int i = 0; i < steerTicks; i++)
                {
                    if (rates[i] >= 0.63f * steady)
                    {
                        report.YawRiseTime = i * Dt;
                        break;
                    }
                }

                float turned = 0f;
                for (int i = 0; i < 90; i++)
                {
                    Step(v, scene, 0f, 0f, tank ? false : true);
                    turned += YawRate(v) * Dt;
                }
                report.ReleaseOvershootDeg = Mathf.Abs(turned);
            });
            r = report;
        }

        private static void FastTurn(GroundVehicleController source, Action<GroundVehicleController> configure, ref TestDriveReport r)
        {
            TestDriveReport report = r;
            WithCopy(source, configure, (v, scene) =>
            {
                SettleQuietly(v, scene);
                float target = 0.6f * MaxSpeed(v);
                HoldSpeed(v, scene, target, 0f, 8f);

                float slip = 0f, roll = 0f;
                Rigidbody rb = v.Body;
                for (int i = 0; i < 180; i++)
                {
                    Step(v, scene, SpeedThrottle(v, target), 1f, false);
                    Vector3 velocity = Vector3.ProjectOnPlane(rb.linearVelocity, Vector3.up);
                    Vector3 forward = Vector3.ProjectOnPlane(rb.rotation * Vector3.forward, Vector3.up);
                    if (velocity.magnitude > 1f)
                        slip = Mathf.Max(slip, Vector3.Angle(forward, velocity));
                    roll = Mathf.Max(roll, Mathf.Abs(Mathf.DeltaAngle(0f, rb.rotation.eulerAngles.z)));
                }
                report.FastTurnSlipDeg = slip;
                report.FastTurnRollDeg = roll;
            });
            r = report;
        }

        private static void Brake(GroundVehicleController source, Action<GroundVehicleController> configure, ref TestDriveReport r)
        {
            TestDriveReport report = r;
            WithCopy(source, configure, (v, scene) =>
            {
                SettleQuietly(v, scene);
                Rigidbody rb = v.Body;
                float rest = rb.rotation.eulerAngles.x;
                HoldSpeed(v, scene, 0.8f * MaxSpeed(v), 0f, 8f);

                float pitch = 0f;
                for (int i = 0; i < 180; i++)
                {
                    Step(v, scene, 0f, 0f, true);
                    pitch = Mathf.Max(pitch, Mathf.Abs(Mathf.DeltaAngle(rest, rb.rotation.eulerAngles.x)));
                }
                report.BrakePitchDeg = pitch;
            });
            r = report;
        }

        // ---- Driving helpers. ----

        private static void Step(GroundVehicleController v, Scene scene, float throttle, float steer, bool brake)
        {
            switch (v)
            {
                case TankPredictionController tank:
                    tank.StepOffline(throttle, steer, brake, Dt);
                    break;
                case WheeledPredictionController wheeled:
                    wheeled.StepOffline(throttle, steer, brake, Dt);
                    break;
            }
            scene.GetPhysicsScene().Simulate(Dt);
        }

        private static void SettleQuietly(GroundVehicleController v, Scene scene)
        {
            for (int i = 0; i < 90; i++)
                Step(v, scene, 0f, 0f, false);
        }

        /// <summary>Drives straight up to a speed, for at most so many seconds.</summary>
        private static void HoldSpeed(GroundVehicleController v, Scene scene, float speed, float steer, float maxSeconds)
        {
            for (int i = 0; i < maxSeconds / Dt; i++)
            {
                Step(v, scene, SpeedThrottle(v, speed), steer, false);
                if (ForwardSpeed(v) >= speed * 0.97f)
                    break;
            }
        }

        private static float SpeedThrottle(GroundVehicleController v, float speed)
        {
            float max = Mathf.Max(0.1f, MaxSpeed(v));
            return Mathf.Clamp01(speed / max + (speed - ForwardSpeed(v)) * 0.3f);
        }

        private static float ForwardSpeed(GroundVehicleController v) =>
            Vector3.Dot(v.Body.linearVelocity, v.Body.rotation * Vector3.forward);

        private static float YawRate(GroundVehicleController v) => v.Body.angularVelocity.y * Mathf.Rad2Deg;

        private static float DriveSpeed(GroundVehicleController v) => v switch
        {
            TankPredictionController tank => (tank.LeftTrackSpeed + tank.RightTrackSpeed) * 0.5f,
            WheeledPredictionController wheeled => wheeled.DriveSpeed,
            _ => 0f,
        };

        private static float MaxSpeed(GroundVehicleController v) => Read(v, "_maxSpeed");

        private static float Acceleration(GroundVehicleController v) =>
            v is TankPredictionController ? Read(v, "_trackAcceleration") : Read(v, "_acceleration");

        private static float Read(Object o, string field)
        {
            SerializedProperty p = new SerializedObject(o).FindProperty(field);
            return p != null ? p.floatValue : 0f;
        }

        // ---- The preview scene. ----

        private static void WithCopy(GroundVehicleController source, Action<GroundVehicleController> configure, Action<GroundVehicleController, Scene> drive)
        {
            Scene scene = EditorSceneManager.NewPreviewScene();
            try
            {
                int mask = new SerializedObject(source).FindProperty("_groundMask").intValue;
                int layer = 0;
                while (layer < 32 && (mask & (1 << layer)) == 0)
                    layer++;
                if (layer == 32)
                    layer = 0;

                GameObject slab = GameObject.CreatePrimitive(PrimitiveType.Cube);
                slab.name = "Test Slab";
                slab.layer = layer;
                slab.transform.localScale = new Vector3(600f, 1f, 600f);
                slab.transform.position = new Vector3(0f, -0.5f, 0f);
                SceneManager.MoveGameObjectToScene(slab, scene);

                GameObject copy = Object.Instantiate(source.gameObject);
                SceneManager.MoveGameObjectToScene(copy, scene);
                copy.transform.SetPositionAndRotation(Vector3.zero, Quaternion.identity);
                // An inactive vehicle isn't simulated: switch the copy on (the source is untouched).
                // Children stay as authored, the way they'd be in game.
                copy.SetActive(true);

                GroundVehicleController v = copy.GetComponent<GroundVehicleController>();
                v.enabled = true;
                configure?.Invoke(v);

                // Start with the lowest wheel a little above the slab.
                float lowest = float.MaxValue;
                for (int i = 0; i < v.WheelCount; i++)
                {
                    DeterministicWheel w = v.GetWheel(i);
                    if (w != null)
                        lowest = Mathf.Min(lowest, w.transform.position.y - w.Radius);
                }
                if (lowest == float.MaxValue)
                    lowest = 0f;
                copy.transform.position = new Vector3(0f, 0.2f - lowest, 0f);
                Physics.SyncTransforms();

                v.PrepareOffline();
                drive(v, scene);
            }
            finally
            {
                EditorSceneManager.ClosePreviewScene(scene);
            }
        }

        private static bool HullClear(GroundVehicleController v, Scene scene)
        {
            Rigidbody rb = v.Body;
            Collider ground = null;
            foreach (GameObject root in scene.GetRootGameObjects())
                if (root.name == "Test Slab")
                    ground = root.GetComponent<Collider>();
            if (ground == null)
                return true;

            foreach (Collider c in v.GetComponentsInChildren<Collider>())
            {
                if (c.isTrigger || c.GetComponentInParent<DeterministicWheel>() != null)
                    continue;
                if (Physics.ComputePenetration(c, c.transform.position, c.transform.rotation,
                        ground, ground.transform.position, ground.transform.rotation, out _, out _))
                    return false;
            }
            return true;
        }
    }
}
