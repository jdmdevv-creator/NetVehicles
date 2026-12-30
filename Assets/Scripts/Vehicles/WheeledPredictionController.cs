using FishNet.Managing.Timing;
using FishNet.Object.Prediction;
using FishNet.Transporting;
using UnityEngine;

namespace TankPrediction
{
    /// <summary>
    /// Predicted wheeled vehicle (4x4, 8x8...) on <see cref="GroundVehicleController"/>'s ground
    /// model: steered wheels share one turning point, and drive is shared like open differentials.
    /// State between ticks is the rigidbody, drive speed and steering angle, all reconciled.
    /// </summary>
    public class WheeledPredictionController : GroundVehicleController
    {
        public struct WheeledInputData : IReplicateData
        {
            public float Throttle;
            public float Steer;
            public bool Brake;

            private uint _tick;

            public void Dispose() { }
            public uint GetTick() => _tick;
            public void SetTick(uint value) => _tick = value;
        }

        public struct WheeledReconcileData : IReconcileData
        {
            public PredictionRigidbody Hull;
            public float DriveSpeed;
            public float SteerAngle;

            private uint _tick;

            public WheeledReconcileData(PredictionRigidbody hull, float driveSpeed, float steerAngle)
            {
                Hull = hull;
                DriveSpeed = driveSpeed;
                SteerAngle = steerAngle;

                _tick = 0;
            }

            public void Dispose() { }
            public uint GetTick() => _tick;
            public void SetTick(uint value) => _tick = value;
        }

        [Header("Drive")]
        [Tooltip("Top speed, meters/second.")]
        [SerializeField] private float _maxSpeed = 22f;
        [Tooltip("Top reverse speed as a fraction of top speed.")]
        [SerializeField, Range(0.1f, 1f)] private float _reverseSpeedFactor = 0.35f;
        [Tooltip("How fast the vehicle picks up speed on the flat, meters/second^2. Hills and grip can hold it to less.")]
        [SerializeField] private float _acceleration = 4f;
        [Tooltip("How fast the drive winds down when reversing direction, meters/second^2.")]
        [SerializeField] private float _deceleration = 14f;
        [Tooltip("Engine braking when you let go of the throttle, meters/second^2.")]
        [SerializeField] private float _coastDeceleration = 1.5f;
        [Tooltip("How far the drive speed may run ahead of the vehicle's own speed, meters/second. Stops it winding up while the vehicle is held back and then lurching forward when the wheels bite.")]
        [SerializeField, Min(0.1f)] private float _maxWheelSlip = 1.5f;

        [Header("Steering")]
        [Tooltip("Steering lock of the front steered wheel at low speed, degrees. The other steered wheels follow from the geometry.")]
        [SerializeField, Range(5f, 60f)] private float _maxSteerAngle = 35f;
        [Tooltip("How fast the steering turns, degrees/second at the front wheel.")]
        [SerializeField, Min(1f)] private float _steerSpeed = 70f;
        [Tooltip("At speed, steering lock is held to the turn the tyres can hold, times this. Below 1 the vehicle corners without sliding and keeps its wheels down; above 1 a full turn at speed can slide or tip it. Like the speed-sensitive steering of a real road vehicle.")]
        [SerializeField, Range(0.2f, 2f)] private float _steerLimitGrip = 0.6f;

        [Header("Traction")]
        [Tooltip("Most one wheel can push or brake with, Newtons: low gear and brake limits, before grip is considered. Climbing needs at least the vehicle's weight share times sin(slope) times (9.81 + Extra Gravity).")]
        [SerializeField] private float _maxDriveForcePerWheel = 30000f;
        [Tooltip("Sideways grip of a tyre, as a fraction of its forward grip.")]
        [SerializeField, Range(0.1f, 1.5f)] private float _tyreSideGrip = 1f;
        [Tooltip("Most of a tyre's grip the engine or brakes may use, 0 to 1. Below 1 a tyre that is driving or braking keeps some sideways grip, as anti-lock brakes and traction control do, so a hard stop in a turn does not spin the vehicle.")]
        [SerializeField, Range(0.3f, 1f)] private float _absGrip = 0.8f;

        /// <summary>Speed the drivetrain drives toward, m/s.</summary>
        public float DriveSpeed => _driveSpeed;
        /// <summary>Front steered wheel's angle, degrees, positive right.</summary>
        public float SteerAngle => _steerAngle;
        /// <summary>Tightest turn at full lock, meters from the turning point to the middle of the fixed axles. 0 with no steered wheels.</summary>
        public float MinTurnRadius => _steerWheelbase > 0.01f ? _steerWheelbase / Mathf.Tan(_maxSteerAngle * Mathf.Deg2Rad) : 0f;

        private float _driveSpeed;
        private float _steerAngle;
        private float[] _wheelX; // authored local positions
        private float[] _wheelZ;
        private float _steerPivotZ;    // where the fixed wheels hold the turning point
        private float _steerWheelbase; // front steered wheel ahead of it
        private WheeledInputData _lastCreatedInput;

        protected override void Reset()
        {
            base.Reset();
            SetGroundDefaults(new Vector3(0f, -0.4f, 0f), 1.1f, 30000f);
        }

        /// <summary>Records where every wheel sits and finds the line the fixed wheels turn about.</summary>
        protected override void BuildDriveGeometry()
        {
            _wheelX = new float[_wheels.Length];
            _wheelZ = new float[_wheels.Length];

            // It turns about a point level with the middle of the fixed (unsteered) axles.
            float fixedZ = 0f, frontZ = float.NegativeInfinity;
            int fixedCount = 0;
            for (int i = 0; i < _wheels.Length; i++)
            {
                if (_wheels[i] == null)
                    continue;
                Vector3 local = transform.InverseTransformPoint(_wheels[i].transform.position);
                _wheelX[i] = local.x;
                _wheelZ[i] = local.z;
                if (_wheels[i].Steerable)
                    frontZ = Mathf.Max(frontZ, local.z);
                else
                {
                    fixedZ += local.z;
                    fixedCount++;
                }
            }

            _steerPivotZ = fixedCount > 0 ? fixedZ / fixedCount : 0f;
            _steerWheelbase = float.IsNegativeInfinity(frontZ) ? 0f : frontZ - _steerPivotZ;
        }

        /// <summary>Turn curvature (1 / radius, positive turning right) the steering angle asks for.</summary>
        private float SteerCurvature()
        {
            if (_steerWheelbase <= 0.01f)
                return 0f;
            return Mathf.Tan(_steerAngle * Mathf.Deg2Rad) / _steerWheelbase;
        }

        /// <summary>Ackermann: a wheel's steer angle, and its speed relative to the fixed axles' middle.</summary>
        private void WheelSteer(int index, float curvature, out float angle, out float speedFactor)
        {
            if (_wheelX == null || Mathf.Abs(curvature) < 1e-5f)
            {
                angle = 0f;
                speedFactor = 1f;
                return;
            }

            // Each wheel points along its circle round the turning point; steered wheels behind it steer the other way.
            float across = 1f - curvature * _wheelX[index];
            float along = curvature * (_wheelZ[index] - _steerPivotZ);
            across = Mathf.Max(across, 0.1f);
            angle = _wheels[index].Steerable ? Mathf.Atan2(along, across) * Mathf.Rad2Deg : 0f;
            speedFactor = Mathf.Sqrt(across * across + along * along);
        }

        protected override void TimeManager_OnTick() => RunVehicle(BuildInput());

        private WheeledInputData BuildInput() => IsController
            ? new WheeledInputData { Throttle = _inputThrottle, Steer = _inputSteer, Brake = _inputBrake }
            : default;

        public override void CreateReconcile()
        {
            if (SkipServerReconcile())
                return;

            ReconcileVehicle(new WheeledReconcileData(_prb, _driveSpeed, _steerAngle));
        }

        [Replicate]
        private void RunVehicle(WheeledInputData d, ReplicateState state = ReplicateState.Invalid, Channel channel = Channel.Unreliable) => Step(d, TickDelta, state);

        /// <summary>
        /// One tick without the network, for editor tools (see <see cref="PredictedVehicle.PrepareOffline"/>).
        /// Queues and applies this tick's forces; the caller then steps the vehicle's physics scene.
        /// </summary>
        public void StepOffline(float throttle, float steer, bool brake, float dt)
        {
            BeginOfflineStep(dt);
            Step(new WheeledInputData { Throttle = throttle, Steer = steer, Brake = brake }, dt, OfflineState);
        }

        private void Step(WheeledInputData d, float dt, ReplicateState state)
        {
            d = ResolveInput(d, state, ref _lastCreatedInput);
            d.Throttle = Axis(d.Throttle);
            d.Steer = Axis(d.Steer);

            UpdateDrive(d, dt);
            SimulateHull(d.Brake, dt, state);
        }

        [Reconcile]
        private void ReconcileVehicle(WheeledReconcileData rd, Channel channel = Channel.Unreliable)
        {
            _driveSpeed = rd.DriveSpeed;
            _steerAngle = rd.SteerAngle;
            _prb.Reconcile(rd.Hull);
        }

        /// <summary>Converts throttle into the speed the drivetrain drives toward, and steer into a steering angle.</summary>
        private void UpdateDrive(WheeledInputData d, float dt)
        {
            float target = 0f;
            if (!d.Brake)
                target = d.Throttle * (d.Throttle >= 0f ? _maxSpeed : _maxSpeed * _reverseSpeedFactor);

            // Off the brake the wheels roll with the ground; the engine only adds to or takes from that.
            float hullForward = Vector3.Dot(_prb.Rigidbody.linearVelocity, transform.forward);
            float drive = d.Brake ? _driveSpeed : hullForward;

            bool coasting = !d.Brake && Mathf.Abs(d.Throttle) < 0.01f;
            float rate = Mathf.Abs(target) > Mathf.Abs(drive) ? _acceleration
                : coasting ? _coastDeceleration : _deceleration;
            drive = Mathf.MoveTowards(drive, target, rate * dt);

            // No further ahead of the vehicle than Max Wheel Slip, or it lurches when the wheels bite.
            if (drive > 0f)
                drive = Mathf.Min(drive, Mathf.Max(hullForward, 0f) + _maxWheelSlip);
            else if (drive < 0f)
                drive = Mathf.Max(drive, Mathf.Min(hullForward, 0f) - _maxWheelSlip);

            _driveSpeed = drive;
            UpdateSteering(d, hullForward, dt);
        }

        /// <summary>Turns the front steered wheel toward the steering input, at a lock that narrows with speed.</summary>
        private void UpdateSteering(WheeledInputData d, float hullForward, float dt)
        {
            float limit = _maxSteerAngle;

            // At speed, hold the lock to the turn the tyres can hold (v^2 / r), times Steer Limit Grip.
            float speed = Mathf.Abs(hullForward);
            if (_steerWheelbase > 0.01f && speed > 0.5f)
            {
                float gravity = Mathf.Abs(Physics.gravity.y) + _extraGravity;
                float sideways = _frictionCoefficient * gravity * _tyreSideGrip * _steerLimitGrip;
                float curvature = sideways / (speed * speed);
                limit = Mathf.Min(limit, Mathf.Atan(curvature * _steerWheelbase) * Mathf.Rad2Deg);
            }

            float target = d.Steer * limit;
            _steerAngle = Mathf.MoveTowards(_steerAngle, target, _steerSpeed * dt);
        }

        /// <summary>Solves drive, braking and grip for every grounded wheel together.</summary>
        protected override void SolveFriction(Rigidbody rb, bool braking, float dt, bool applyReactions)
        {
            // Sequential impulses: each wheel gets its drive share, then holds against sliding sideways.
            HullMass hull = new(rb);

            float curvature = SteerCurvature();

            PredictFrictionlessVelocity(rb, hull, dt, out Vector3 linear, out Vector3 angular);

            float driveLimit = _maxDriveForcePerWheel * dt;

            for (int i = 0; i < _wheels.Length; i++)
            {
                if (!ResetFrictionRow(i))
                    continue;

                WheelSteer(i, curvature, out float steerAngle, out _);
                Vector3 heading = steerAngle != 0f ? Quaternion.AngleAxis(steerAngle, _wheels[i].transform.up) * transform.forward : transform.forward;
                if (!BuildFrictionRow(i, heading, hull))
                    continue;

                ref FrictionRow row = ref _frictionRows[i];
                float grip = _frictionCoefficient * _normalForces[i] * dt * EdgeGripScale(i);
                row.GripForward = grip;
                row.GripRight = grip * _tyreSideGrip;
            }

            ShareWheelDrive(braking, linear, rb.mass, driveLimit);

            for (int pass = 0; pass < _frictionIterations; pass++)
            {
                for (int i = 0; i < _frictionRows.Length; i++)
                {
                    ref FrictionRow row = ref _frictionRows[i];
                    if (!row.Active)
                        continue;

                    Vector3 pointVelocity = linear + Vector3.Cross(angular, row.Arm) - row.GroundVelocity;
                    float sideways = Vector3.Dot(pointVelocity, row.Right);

                    float forward = Mathf.Clamp(row.Drive, -driveLimit, driveLimit);
                    float right = row.ImpulseRight - sideways * row.MassRight;

                    ApplyRowImpulse(ref row, forward, right, hull, ref linear, ref angular);
                }
            }

            ApplyFrictionRows(braking, dt, applyReactions, linear, angular);
        }

        protected override float TreadSurfaceSpeed(int i) => _wheels[i].Powered ? _driveSpeed : 0f;

        protected override float TreadSpeed(int i, in FrictionRow row, Vector3 hullPoint, bool braking)
            => braking ? 0f : _wheels[i].Powered ? _driveSpeed : Vector3.Dot(hullPoint - row.GroundVelocity, row.Forward);

        /// <summary>How much of the engine's push, or the brakes' hold, each grounded wheel carries this tick.</summary>
        private void ShareWheelDrive(bool braking, Vector3 predictedVelocity, float mass, float driveLimit)
        {
            /* Like open differentials: the push to reach drive speed is split evenly over driven wheels
             * (brakes split by load), and a wheel without the grip for its share passes the rest on.
             * None uses more than Abs Grip, so driving or braking tyres keep some sideways grip. */
            float target = braking ? 0f : _driveSpeed;
            float forwardVelocity = Vector3.Dot(predictedVelocity, transform.forward);
            float total = mass * (target - forwardVelocity) * _tractionResponse;

            int count = 0;
            float load = 0f;
            for (int i = 0; i < _frictionRows.Length; i++)
            {
                if (!_frictionRows[i].Active || !_wheels[i].Powered)
                    continue;
                count++;
                load += _frictionRows[i].GripForward;
            }
            if (count == 0 || load <= 0f)
                return;

            total = Mathf.Clamp(total, -driveLimit * count, driveLimit * count);

            // Each round caps at least one more wheel or finishes.
            float remaining = total;
            float openWeight = braking ? load : count;
            for (int i = 0; i < _frictionRows.Length; i++)
                _frictionRows[i].Drive = float.NaN;

            for (int round = 0; round < _frictionRows.Length && openWeight > 0f; round++)
            {
                bool capped = false;
                for (int i = 0; i < _frictionRows.Length; i++)
                {
                    ref FrictionRow row = ref _frictionRows[i];
                    if (!row.Active || !_wheels[i].Powered || !float.IsNaN(row.Drive))
                        continue;
                    float weight = braking ? row.GripForward : 1f;
                    float limit = Mathf.Min(driveLimit, row.GripForward * _absGrip);
                    float share = remaining * weight / openWeight;
                    if (Mathf.Abs(share) > limit)
                    {
                        row.Drive = Mathf.Sign(share) * limit;
                        remaining -= row.Drive;
                        openWeight -= weight;
                        capped = true;
                    }
                }
                if (!capped)
                    break;
            }

            for (int i = 0; i < _frictionRows.Length; i++)
            {
                ref FrictionRow row = ref _frictionRows[i];
                if (!row.Active)
                    continue;
                if (!_wheels[i].Powered)
                    row.Drive = 0f;
                else if (float.IsNaN(row.Drive))
                    row.Drive = openWeight > 0f ? remaining * (braking ? row.GripForward : 1f) / openWeight : 0f;
            }
        }

        // Visuals only: must write nothing the simulation reads.
        protected override void TimeManager_OnLateUpdate()
        {
            float dt = Time.deltaTime;
            float curvature = SteerCurvature();

            for (int i = 0; i < _wheels.Length; i++)
            {
                DeterministicWheel wheel = _wheels[i];
                if (wheel == null)
                    continue;

                WheelSteer(i, curvature, out float steerAngle, out float speedFactor);
                wheel.UpdateVisual(_contacts[i].HubTravel, _driveSpeed * speedFactor, dt, _visualSmoothing, steerAngle);
            }
        }
    }
}
