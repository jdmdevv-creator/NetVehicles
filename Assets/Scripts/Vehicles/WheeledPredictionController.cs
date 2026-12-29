using FishNet.Managing.Timing;
using FishNet.Object.Prediction;
using FishNet.Transporting;
using UnityEngine;

namespace TankPrediction
{
    /// <summary>
    /// Client-side predicted wheeled vehicle (4x4, 8x8 and the like) built on FishNet prediction v2.
    ///
    /// The ground model is <see cref="GroundVehicleController"/>'s, shared with
    /// <see cref="TankPredictionController"/>. What differs is how it drives and steers: the Steerable
    /// wheels turn about one shared turning point, and the engine and brakes push through every
    /// wheel the way differentials share torque. The only state that survives between ticks is the
    /// rigidbody, the drive speed and the steering angle, and all of it is reconciled.
    /// </summary>
    public class WheeledPredictionController : GroundVehicleController
    {
        #region Types.
        public struct WheeledInputData : IReplicateData
        {
            /// <summary>
            /// Forward/reverse, -1 to 1.
            /// </summary>
            public float Throttle;
            /// <summary>
            /// Steering, -1 (left) to 1 (right).
            /// </summary>
            public float Steer;
            /// <summary>
            /// True to brake.
            /// </summary>
            public bool Brake;

            private uint _tick;

            public void Dispose() { }
            public uint GetTick() => _tick;
            public void SetTick(uint value) => _tick = value;
        }

        public struct WheeledReconcileData : IReconcileData
        {
            public PredictionRigidbody Hull;
            /// <summary>Speed the drivetrain is driving toward, meters/second.</summary>
            public float DriveSpeed;
            /// <summary>Steering angle of the front steered wheel, degrees.</summary>
            public float SteerAngle;

            private uint _tick;

            public WheeledReconcileData(PredictionRigidbody hull, float driveSpeed, float steerAngle)
            {
                Hull = hull;
                DriveSpeed = driveSpeed;
                SteerAngle = steerAngle;

                _tick = 0;
            }

            // PredictionRigidbody is pooled by FishNet; nothing to release here.
            public void Dispose() { }
            public uint GetTick() => _tick;
            public void SetTick(uint value) => _tick = value;
        }
        #endregion

        #region Serialized.
        [Header("Drive")]
        [Tooltip("Top speed, meters/second.")]
        [SerializeField]
        private float _maxSpeed = 22f;
        [Tooltip("Top reverse speed as a fraction of top speed.")]
        [Range(0.1f, 1f)]
        [SerializeField]
        private float _reverseSpeedFactor = 0.35f;
        [Tooltip("How fast the vehicle picks up speed on the flat, meters/second^2. Hills and grip can hold it to less.")]
        [SerializeField]
        private float _acceleration = 4f;
        [Tooltip("How fast the drive winds down when reversing direction, meters/second^2.")]
        [SerializeField]
        private float _deceleration = 14f;
        [Tooltip("Engine braking when you let go of the throttle, meters/second^2.")]
        [SerializeField]
        private float _coastDeceleration = 1.5f;
        [Tooltip("How far the drive speed may run ahead of the vehicle's own speed, meters/second. Stops it winding up while the vehicle is held back and then lurching forward when the wheels bite.")]
        [SerializeField]
        [Min(0.1f)]
        private float _maxWheelSlip = 1.5f;

        [Header("Steering")]
        [Tooltip("Steering lock of the front steered wheel at low speed, degrees. The other steered wheels follow from the geometry.")]
        [SerializeField]
        [Range(5f, 60f)]
        private float _maxSteerAngle = 35f;
        [Tooltip("How fast the steering turns, degrees/second at the front wheel.")]
        [SerializeField]
        [Min(1f)]
        private float _steerSpeed = 70f;
        [Tooltip("At speed, steering lock is held to the turn the tyres can hold, times this. Below 1 the vehicle corners without sliding and keeps its wheels down; above 1 a full turn at speed can slide or tip it. Like the speed-sensitive steering of a real road vehicle.")]
        [SerializeField]
        [Range(0.2f, 2f)]
        private float _steerLimitGrip = 0.6f;

        [Header("Traction")]
        [Tooltip("Most one wheel can push or brake with, Newtons: low gear and brake limits, before grip is considered. Climbing needs at least the vehicle's weight share times sin(slope) times (9.81 + Extra Gravity).")]
        [SerializeField]
        private float _maxDriveForcePerWheel = 30000f;
        [Tooltip("Sideways grip of a tyre, as a fraction of its forward grip.")]
        [SerializeField]
        [Range(0.1f, 1.5f)]
        private float _tyreSideGrip = 1f;
        [Tooltip("Most of a tyre's grip the engine or brakes may use, 0 to 1. Below 1 a tyre that is driving or braking keeps some sideways grip, as anti-lock brakes and traction control do, so a hard stop in a turn does not spin the vehicle.")]
        [SerializeField]
        [Range(0.3f, 1f)]
        private float _absGrip = 0.8f;
        #endregion

        #region Public.
        /// <summary>
        /// Speed the drivetrain is driving toward, meters/second.
        /// </summary>
        public float DriveSpeed => _driveSpeed;
        /// <summary>
        /// Steering angle of the front steered wheel, degrees, positive right.
        /// </summary>
        public float SteerAngle => _steerAngle;
        #endregion

        #region Private.
        /// <summary>Speed the drivetrain is driving toward, meters/second. Reconciled.</summary>
        private float _driveSpeed;
        /// <summary>Steering angle of the front steered wheel, degrees, positive right. Reconciled.</summary>
        private float _steerAngle;
        /// <summary>Each wheel's authored position across (x) and along (z) the hull, local space.</summary>
        private float[] _wheelX;
        private float[] _wheelZ;
        /// <summary>Where along the hull the fixed wheels hold the turning point, and how far ahead of it the front steered wheel is.</summary>
        private float _steerPivotZ;
        private float _steerWheelbase;

        /// <summary>
        /// Last input flagged as Created, reused while running ahead of known data.
        /// </summary>
        private WheeledInputData _lastCreatedInput;
        #endregion

        protected override void Reset()
        {
            base.Reset();
            SetGroundDefaults(new Vector3(0f, -0.4f, 0f), 1.1f, 30000f);
        }

        #region Setup.
        /// <summary>
        /// Records where every wheel sits and finds the line the fixed wheels turn about.
        /// </summary>
        protected override void BuildDriveGeometry()
        {
            _wheelX = new float[_wheels.Length];
            _wheelZ = new float[_wheels.Length];

            /* A wheeled vehicle turns about a point level with its fixed (unsteered) axles:
             * those wheels cannot slide sideways, so the turning point has to lie on the line
             * through them. With several fixed axles, as on an 8x8, there is no single line and
             * the tyres scrub a little; the middle of them is where a real one turns. Read from
             * the authored transforms, so every machine gets the same numbers. */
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

        /// <summary>
        /// Turn curvature (1 / radius, positive turning right) the steering angle asks for.
        /// </summary>
        private float SteerCurvature()
        {
            if (_steerWheelbase <= 0.01f)
                return 0f;
            return Mathf.Tan(_steerAngle * Mathf.Deg2Rad) / _steerWheelbase;
        }

        /// <summary>
        /// The angle a wheel steers to, degrees, and how fast it rolls compared with the
        /// middle of the fixed axles, for one turning point shared by every wheel (Ackermann).
        /// </summary>
        private void WheelSteer(int index, float curvature, out float angle, out float speedFactor)
        {
            if (_wheelX == null || Mathf.Abs(curvature) < 1e-5f)
            {
                angle = 0f;
                speedFactor = 1f;
                return;
            }

            /* The turning point is 1/curvature to the side of the pivot line. A wheel rolls along
             * a circle round it: it has to point along that circle, and goes as fast as its
             * distance from the point. Steered wheels behind the pivot line come out pointing
             * the other way, which is the rear steer of a long truck. Fixed wheels away from the
             * line get no angle and scrub, as they do in life. */
            float across = 1f - curvature * _wheelX[index];
            float along = curvature * (_wheelZ[index] - _steerPivotZ);
            // A turning point inside the vehicle is past any real steering lock; keep the maths sane.
            across = Mathf.Max(across, 0.1f);
            angle = _wheels[index].Steerable ? Mathf.Atan2(along, across) * Mathf.Rad2Deg : 0f;
            speedFactor = Mathf.Sqrt(across * across + along * along);
        }
        #endregion

        #region Tick loop.
        protected override void TimeManager_OnTick() => RunVehicle(BuildInput());

        /// <summary>
        /// Samples input for this tick. Only the controller builds real data.
        /// </summary>
        private WheeledInputData BuildInput()
        {
            TryGetInput(out float throttle, out float steer, out bool brake);
            return new WheeledInputData { Throttle = throttle, Steer = steer, Brake = brake };
        }

        public override void CreateReconcile()
        {
            if (SkipServerReconcile())
                return;

            ReconcileVehicle(new WheeledReconcileData(_prb, _driveSpeed, _steerAngle));
        }

        [Replicate]
        private void RunVehicle(WheeledInputData d, ReplicateState state = ReplicateState.Invalid, Channel channel = Channel.Unreliable)
        {
            float dt = (float)TimeManager.TickDelta;

            d = ResolveInput(d, state, ref _lastCreatedInput);
            // The server never trusts a client to ask for more than full.
            d.Throttle = Mathf.Clamp(d.Throttle, -1f, 1f);
            d.Steer = Mathf.Clamp(d.Steer, -1f, 1f);

            UpdateDrive(d, dt);
            SimulateHull(new VehicleControls { Throttle = d.Throttle, Steer = d.Steer, Brake = d.Brake }, dt, state);
        }

        [Reconcile]
        private void ReconcileVehicle(WheeledReconcileData rd, Channel channel = Channel.Unreliable)
        {
            _driveSpeed = rd.DriveSpeed;
            _steerAngle = rd.SteerAngle;
            _prb.Reconcile(rd.Hull);
        }
        #endregion

        #region Simulation.
        /// <summary>
        /// Converts throttle into the speed the drivetrain drives toward, and steer into a steering angle.
        /// </summary>
        private void UpdateDrive(WheeledInputData d, float dt)
        {
            float target = 0f;
            if (!d.Brake)
            {
                float throttle = Mathf.Clamp(d.Throttle, -1f, 1f);
                target = throttle * (throttle >= 0f ? _maxSpeed : _maxSpeed * _reverseSpeedFactor);
            }

            /* Off the brake, a wheel rolls with the ground: its speed is the vehicle's, and the
             * engine only ever adds to or takes from that. Spooling it from where it was instead
             * leaves the wheels creeping up from zero after a stop on the brakes while the
             * vehicle is still rolling, so they skid the moment you steer. */
            float hullForward = Vector3.Dot(_prb.Rigidbody.linearVelocity, transform.forward);
            float drive = d.Brake ? _driveSpeed : hullForward;

            // Letting go of the throttle is engine braking, not the brakes.
            bool coasting = !d.Brake && Mathf.Abs(d.Throttle) < 0.01f;
            float rate = Mathf.Abs(target) > Mathf.Abs(drive) ? _acceleration
                : coasting ? _coastDeceleration : _deceleration;
            drive = Mathf.MoveTowards(drive, target, rate * dt);

            // The drive cannot run far ahead of the vehicle, or it stores speed while held back and lurches when the wheels bite.
            if (drive > 0f)
                drive = Mathf.Min(drive, Mathf.Max(hullForward, 0f) + _maxWheelSlip);
            else if (drive < 0f)
                drive = Mathf.Max(drive, Mathf.Min(hullForward, 0f) - _maxWheelSlip);

            _driveSpeed = drive;
            UpdateSteering(d, hullForward, dt);
        }

        /// <summary>
        /// Turns the front steered wheel toward the steering input, at a lock that narrows with speed.
        /// </summary>
        private void UpdateSteering(WheeledInputData d, float hullForward, float dt)
        {
            float limit = _maxSteerAngle;

            /* A turn at speed needs sideways grip of v^2 / radius. Full lock at 20 m/s asks for many
             * times what tyres have, and the vehicle either slides straight on or rolls over. So
             * the lock is held to the turn the tyres can hold, times Steer Limit Grip -- the way
             * a road vehicle's steering gets heavier and slower the faster it goes. Read from
             * this tick's reconciled state, so a replay makes the same choice. */
            float speed = Mathf.Abs(hullForward);
            if (_steerWheelbase > 0.01f && speed > 0.5f)
            {
                float gravity = Mathf.Abs(Physics.gravity.y) + _extraGravity;
                float sideways = _frictionCoefficient * gravity * _tyreSideGrip * _steerLimitGrip;
                float curvature = sideways / (speed * speed);
                limit = Mathf.Min(limit, Mathf.Atan(curvature * _steerWheelbase) * Mathf.Rad2Deg);
            }

            float target = Mathf.Clamp(d.Steer, -1f, 1f) * limit;
            _steerAngle = Mathf.MoveTowards(_steerAngle, target, _steerSpeed * dt);
        }

        /// <summary>
        /// Solves drive, braking and grip for every grounded wheel together.
        /// </summary>
        protected override void SolveFriction(Rigidbody rb, bool braking, float dt, bool applyReactions)
        {
            /* Sequential impulses, the method PhysX uses for its own contacts. Predict the hull's
             * velocity at the end of the tick from every other force, give each wheel its share
             * of the drivetrain's push (ShareWheelDrive), then let each wheel hold its contact
             * patch against sliding sideways in turn, through the hull's real mass and inertia,
             * until it holds or runs out of grip. The fixed wheel order and pass count keep it
             * deterministic for replays, and nothing carries over between ticks, so there is
             * nothing extra to reconcile. */
            HullMass hull = new(rb);

            float curvature = SteerCurvature();

            // The velocity the hull would end this tick with if the tyres had no friction at all.
            PredictFrictionlessVelocity(rb, hull, dt, out Vector3 linear, out Vector3 angular);

            // The most each wheel can push or brake, whatever the grip.
            float driveLimit = _maxDriveForcePerWheel * dt;

            for (int i = 0; i < _wheels.Length; i++)
            {
                if (!ResetFrictionRow(i))
                    continue;

                // Each tyre grips along the direction it is steered to.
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

                    /* A steered wheel already points along the turn, so sideways slip is plain
                     * sideways motion. Fixed wheels away from the turning line scrub a little,
                     * as they do on a real multi-axle truck. */
                    // Slip is against the ground under the tyre, which may be moving.
                    Vector3 pointVelocity = linear + Vector3.Cross(angular, row.Arm) - row.GroundVelocity;
                    float sideways = Vector3.Dot(pointVelocity, row.Right);

                    // Drive is this wheel's fixed share for the tick; only sideways grip is solved.
                    float forward = Mathf.Clamp(row.Drive, -driveLimit, driveLimit);
                    float right = row.ImpulseRight - sideways * row.MassRight;

                    /* Friction ellipse (ApplyRowImpulse): drive keeps its share (it is already held
                     * under the grip by Abs Grip) and sideways grip gets what is left. */
                    ApplyRowImpulse(ref row, forward, right, hull, ref linear, ref angular);
                }
            }

            ApplyFrictionRows(braking, dt, applyReactions, linear, angular);
        }

        /// <summary>
        /// A tyre drags the surface it grips only as fast as its tread moves there: a driven tyre's
        /// tread runs back at the drive speed, a free one rolls with the ground, a braked one moves
        /// with the hull.
        /// </summary>
        protected override float TreadSurfaceSpeed(int i) => _wheels[i].Powered ? _driveSpeed : 0f;

        protected override float TreadSpeed(int i, in FrictionRow row, Vector3 hullPoint, bool braking)
            => braking ? 0f : _wheels[i].Powered ? _driveSpeed : Vector3.Dot(hullPoint - row.GroundVelocity, row.Forward);

        /// <summary>
        /// How much of the engine's push, or the brakes' hold, each grounded wheel carries this tick.
        /// </summary>
        private void ShareWheelDrive(bool braking, Vector3 predictedVelocity, float mass, float driveLimit)
        {
            /* Wheels are not geared together like tank tracks. Through open differentials the engine
             * pushes every driven wheel equally, whatever speed each one is turning at, so on a
             * slope transition the front wheels never fight the rears, and in a turn the outer
             * wheels never push the vehicle round harder than the inner ones. The vehicle as a
             * whole is driven toward the drive speed (UpdateTrackSpeeds has already limited how
             * fast that may change), the push that takes is split evenly, and a wheel without
             * the grip for its share hands the rest to the others, the way traction control
             * does. Brakes share by load instead, the way brake bias does. No wheel is asked
             * for more than Abs Grip of what it can hold, so a tyre that is driving or braking
             * keeps some sideways grip: anti-lock brakes and traction control, so a hard stop
             * in a turn does not spin the vehicle. Fixed order and passes: deterministic. */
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

            /* Hand out shares, capping wheels that cannot take theirs and spreading what they drop
             * over the rest. Each round caps at least one more wheel or finishes. */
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
        #endregion


        /// <summary>
        /// Drives wheel meshes at frame rate from simulated state. Nothing here may write to a
        /// field the simulation reads, or a client's frame rate would change its physics.
        /// </summary>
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
