using FishNet.Managing.Timing;
using FishNet.Object.Prediction;
using FishNet.Transporting;
using UnityEngine;

namespace TankPrediction
{
    /// <summary>
    /// Predicted tracked vehicle: two belt speeds from differential steering, and track friction
    /// with powerslides, on <see cref="GroundVehicleController"/>'s ground model. State between
    /// ticks is the rigidbody and the two track speeds, all reconciled.
    /// </summary>
    public class TankPredictionController : GroundVehicleController
    {
        public struct TankInputData : IReplicateData
        {
            public float Throttle;
            public float Steer;
            public bool Brake;

            private uint _tick;

            public void Dispose() { }
            public uint GetTick() => _tick;
            public void SetTick(uint value) => _tick = value;
        }

        public struct TankReconcileData : IReconcileData
        {
            public PredictionRigidbody Hull;
            public float LeftTrackSpeed;
            public float RightTrackSpeed;

            private uint _tick;

            public TankReconcileData(PredictionRigidbody hull, float leftTrackSpeed, float rightTrackSpeed)
            {
                Hull = hull;
                LeftTrackSpeed = leftTrackSpeed;
                RightTrackSpeed = rightTrackSpeed;

                _tick = 0;
            }

            public void Dispose() { }
            public uint GetTick() => _tick;
            public void SetTick(uint value) => _tick = value;
        }

        [Header("Drive")]
        [Tooltip("Maximum track surface speed, meters/second.")]
        [SerializeField] private float _maxSpeed = 12f;
        [Tooltip("Maximum reverse track speed as a fraction of max speed.")]
        [SerializeField, Range(0.1f, 1f)] private float _reverseSpeedFactor = 0.5f;
        [Tooltip("Flip steering while reversing, like a car: right swings the back of the tank to the right. Off is true tank steering, where right always turns the nose right. Pivoting on the spot is the same either way.")]
        [SerializeField] private bool _carStyleReverseSteering = true;
        [Tooltip("With car-style reverse steering, steering only flips once the tank is no longer rolling forward faster than this, meters/second. Pulling back on the throttle while still moving forward keeps forward steering until the tank has slowed to a stop.")]
        [SerializeField, Min(0f)] private float _reverseSteerSpeed = 0.25f;
        [Tooltip("How fast track speed spools up, meters/second^2. Lower feels heavier.")]
        [SerializeField] private float _trackAcceleration = 14f;
        [Tooltip("How fast track speed spools down when braking or reversing direction, meters/second^2.")]
        [SerializeField] private float _trackDeceleration = 26f;
        [Tooltip("How fast track speed spools down when you just let go of the throttle, meters/second^2. Keep it below what the tracks can grip (roughly Friction Coefficient x gravity) so they roll with the ground instead of skidding, which is what lets you steer while slowing down.")]
        [SerializeField] private float _coastDeceleration = 6f;
        [Tooltip("How far track speed may run ahead of the hull's own speed, meters/second. Stops tracks winding up to full speed while the tank is held back (steep climb, wall) and then flinging it forward when they bite. Lower is gentler at crests; too low softens acceleration.")]
        [SerializeField, Min(0.1f)] private float _maxTrackSlip = 1.5f;
        [Tooltip("Track speed applied for a full-lock neutral pivot, meters/second.")]
        [SerializeField] private float _pivotSpeed = 5f;

        [Header("Traction")]
        [Tooltip("Peak force one track can put down per wheel, Newtons. Models engine and track limits, before grip is considered.")]
        [SerializeField] private float _maxTrackForcePerWheel = 30000f;
        [Tooltip("Sideways grip in a powerslide (fast and turning), as a fraction of forward grip. Lower drifts more. Reached at Drift Full Speed with full steering; otherwise grip is Traction Grip.")]
        [SerializeField, Range(0.05f, 1f)] private float _lateralGrip = 0.75f;
        [Tooltip("Sideways grip whenever the tank is not powersliding (driving straight, slow, pivoting, on hills), as a fraction of forward grip.")]
        [SerializeField, Range(0.05f, 1.5f)] private float _lateralGripSlow = 0.75f;
        [Tooltip("Forward speed, m/s, below which turning never powerslides. Drift eases in above it.")]
        [SerializeField, Min(0f)] private float _driftStartSpeed = 4f;
        [Tooltip("Forward speed, m/s, at and above which a full turn is a full powerslide.")]
        [SerializeField, Min(0.1f)] private float _driftFullSpeed = 9f;
        [Tooltip("Grip while a track patch is sliding, as a fraction of its grip while holding. Real friction drops once something slides, so below 1 a slide carries on once it starts: that is what lets the tank drift. 1 = no difference.")]
        [SerializeField, Range(0.1f, 1f)] private float _slidingGrip = 0.6f;
        [Tooltip("Slip speed, m/s, at which a patch counts as fully sliding and has only Sliding Grip. It eases in from half this speed so grip doesn't snap.")]
        [SerializeField, Min(0.1f)] private float _slideSpeed = 2f;
        [Tooltip("Largest drift angle, degrees between where the hull points and where it is going, a turn at speed builds to before steering is held back to what grip can follow. Without a limit a full turn at speed slides wider and faster forever.")]
        [SerializeField, Range(0f, 60f)] private float _maxDriftAngle = 15f;
        [Tooltip("How quickly the drift angle is caught, per second. Higher snaps to Max Drift Angle; lower lets it overshoot and swing.")]
        [SerializeField, Min(0f)] private float _driftCatchRate = 2f;

        [Header("Track")]
        [Tooltip("How far the track may bend between two neighbouring road wheels, degrees. A wheel riding up on a rock lifts the track, and the track lifts the wheels either side of it, less with each wheel further away: the load spreads along the track instead of landing on one wheel. Lower is a stiffer track that lifts more wheels further; 0 lets every wheel move on its own.")]
        [SerializeField, Range(0f, 60f)] private float _trackFlexAngle = 15f;

        [Tooltip("Visual only. A grounded track's wheels, sprocket and links run at the speed the hull moves over the ground, so the belt stays put on the ground. Slip between track and ground shows only past this much, m/s; 0 shows all of it.")]
        [SerializeField, Min(0f)]
        private float _visualSlipDeadzone = 0.3f;

        public float LeftTrackSpeed => _leftTrackSpeed;
        public float RightTrackSpeed => _rightTrackSpeed;

        private float _trackGauge = 3f; // between the tracks, m
        // Each side's wheels front to back, and where each sits along the hull.
        private int[] _leftTrack;
        private int[] _rightTrack;
        private float[] _wheelAlong;
        private float _leftTrackSpeed;
        private float _rightTrackSpeed;

        private TankInputData _lastCreatedInput;

        protected override void Reset()
        {
            base.Reset();
            SetGroundDefaults(new Vector3(0f, -0.5f, 0f), 1.3f, 12000f);
        }

        /// <summary>Measures the distance between the tracks from where the wheels sit.</summary>
        protected override void BuildDriveGeometry()
        {
            BuildTrackOrder();

            float left = 0f, right = 0f;
            int leftCount = 0, rightCount = 0;
            foreach (DeterministicWheel wheel in _wheels)
            {
                if (wheel == null)
                    continue;
                float x = transform.InverseTransformPoint(wheel.transform.position).x;
                if (wheel.Side == TrackSide.Left)
                {
                    left += x;
                    leftCount++;
                }
                else
                {
                    right += x;
                    rightCount++;
                }
            }

            if (leftCount > 0 && rightCount > 0)
                _trackGauge = Mathf.Max(0.1f, Mathf.Abs(right / rightCount - left / leftCount));
        }

        /// <summary>Orders each side's wheels along the hull (ties by index, so the same on every machine).</summary>
        private void BuildTrackOrder()
        {
            _wheelAlong = new float[_wheels.Length];
            System.Collections.Generic.List<int> left = new(), right = new();
            for (int i = 0; i < _wheels.Length; i++)
            {
                if (_wheels[i] == null)
                    continue;
                _wheelAlong[i] = transform.InverseTransformPoint(_wheels[i].transform.position).z;
                (_wheels[i].Side == TrackSide.Left ? left : right).Add(i);
            }
            System.Comparison<int> byAlong = (a, b) => _wheelAlong[b] != _wheelAlong[a] ? _wheelAlong[b].CompareTo(_wheelAlong[a]) : a.CompareTo(b);
            left.Sort(byAlong);
            right.Sort(byAlong);
            _leftTrack = left.ToArray();
            _rightTrack = right.ToArray();
        }

        /// <summary>The track carries its wheels together: none hangs below a neighbour further than the track can bend.</summary>
        protected override bool ShapeContacts()
        {
            if (_trackFlexAngle <= 0f)
                return false;

            float slope = Mathf.Tan(_trackFlexAngle * Mathf.Deg2Rad);
            return FlexTrack(_leftTrack, slope) | FlexTrack(_rightTrack, slope);
        }

        private bool FlexTrack(int[] track, float slope)
        {
            // Swept front to back, then back to front. Only a grounded wheel lifts its neighbours,
            // from no higher than full compression.
            bool changed = false;
            int count = track.Length;
            for (int pass = 0; pass < 2; pass++)
            {
                for (int k = 1; k < count; k++)
                {
                    int from = pass == 0 ? track[k - 1] : track[count - k];
                    int to = pass == 0 ? track[k] : track[count - k - 1];
                    if (!_contacts[from].Grounded)
                        continue;

                    float limit = Mathf.Max(0f, _contacts[from].HubTravel) + Mathf.Abs(_wheelAlong[from] - _wheelAlong[to]) * slope;
                    if (_contacts[to].HubTravel <= limit)
                        continue;

                    _wheels[to].LiftOnTrack(ref _contacts[to], limit, _contacts[from]);
                    changed = true;
                }
            }
            return changed;
        }

        protected override void TimeManager_OnTick() => RunTank(BuildInput());

        private TankInputData BuildInput() => IsController
            ? new TankInputData { Throttle = _inputThrottle, Steer = _inputSteer, Brake = _inputBrake }
            : default;

        public override void CreateReconcile()
        {
            if (SkipServerReconcile())
                return;

            ReconcileTank(new TankReconcileData(_prb, _leftTrackSpeed, _rightTrackSpeed));
        }

        [Replicate]
        private void RunTank(TankInputData d, ReplicateState state = ReplicateState.Invalid, Channel channel = Channel.Unreliable) => Step(d, TickDelta, state);

        /// <summary>
        /// One tick without the network, for editor tools (see <see cref="PredictedVehicle.PrepareOffline"/>).
        /// Queues and applies this tick's forces; the caller then steps the vehicle's physics scene.
        /// </summary>
        public void StepOffline(float throttle, float steer, bool brake, float dt)
        {
            BeginOfflineStep(dt);
            Step(new TankInputData { Throttle = throttle, Steer = steer, Brake = brake }, dt, OfflineState);
        }

        private void Step(TankInputData d, float dt, ReplicateState state)
        {
            d = ResolveInput(d, state, ref _lastCreatedInput);
            d.Throttle = Axis(d.Throttle);
            d.Steer = Axis(d.Steer);

            UpdateTrackSpeeds(d, dt);
            SimulateHull(d.Brake, dt, state);
        }

        [Reconcile]
        private void ReconcileTank(TankReconcileData rd, Channel channel = Channel.Unreliable)
        {
            _leftTrackSpeed = rd.LeftTrackSpeed;
            _rightTrackSpeed = rd.RightTrackSpeed;
            _prb.Reconcile(rd.Hull);
        }

        /// <summary>Converts throttle and steer into per-track surface speeds.</summary>
        private void UpdateTrackSpeeds(TankInputData d, float dt)
        {
            float targetLeft = 0f;
            float targetRight = 0f;

            if (!d.Brake)
            {
                float throttle = d.Throttle;
                float steer = d.Steer;
                // Flip only once actually rolling back: reverse while still going forward is braking.
                float rolling = Vector3.Dot(_prb.Rigidbody.linearVelocity, transform.forward);
                if (_carStyleReverseSteering && throttle < -0.01f && rolling < _reverseSteerSpeed)
                    steer = -steer;

                float speedLimit = throttle >= 0f ? _maxSpeed : _maxSpeed * _reverseSpeedFactor;

                // Differential steering: the same track difference moving or pivoting, so turns are as fast.
                float cruise = throttle * speedLimit;
                targetLeft = cruise + steer * _pivotSpeed;
                targetRight = cruise - steer * _pivotSpeed;

                // Past the limit, slow both tracks by the excess, keeping the difference (the turn).
                float excess = Mathf.Max(Mathf.Abs(targetLeft), Mathf.Abs(targetRight)) - speedLimit;
                if (excess > 0f && Mathf.Abs(throttle) >= 0.01f)
                {
                    float shift = Mathf.Sign(throttle) * excess;
                    targetLeft -= shift;
                    targetRight -= shift;
                }
            }

            float accelRate = _trackAcceleration;

            // Spool drive and turn separately, so a turn comes in straight away while coasting down.
            float drive = (_leftTrackSpeed + _rightTrackSpeed) * 0.5f;
            float turn = (_leftTrackSpeed - _rightTrackSpeed) * 0.5f;
            float targetDrive = (targetLeft + targetRight) * 0.5f;
            float targetTurn = (targetLeft - targetRight) * 0.5f;

            // Letting go coasts (gently, so the tracks keep grip to steer); braking and reversing bite hard.
            bool coasting = !d.Brake && Mathf.Abs(d.Throttle) < 0.01f;
            float driveRate = Mathf.Abs(targetDrive) > Mathf.Abs(drive) ? accelRate
                : coasting ? _coastDeceleration : _trackDeceleration;
            float turnRate = Mathf.Abs(targetTurn) > Mathf.Abs(turn) ? accelRate : _trackDeceleration;
            drive = Mathf.MoveTowards(drive, targetDrive, driveRate * dt);
            turn = Mathf.MoveTowards(turn, targetTurn, turnRate * dt);

            // Tracks may lead the hull by only Max Track Slip, or a held-back tank stores speed and lurches.
            float hullForward = Vector3.Dot(_prb.Rigidbody.linearVelocity, transform.forward);
            if (drive > 0f)
                drive = Mathf.Min(drive, Mathf.Max(hullForward, 0f) + _maxTrackSlip);
            else if (drive < 0f)
                drive = Mathf.Max(drive, Mathf.Min(hullForward, 0f) - _maxTrackSlip);

            _leftTrackSpeed = drive + turn;
            _rightTrackSpeed = drive - turn;
        }

        /// <summary>Solves drive, braking and grip for every grounded wheel together.</summary>
        protected override void SolveFriction(Rigidbody rb, bool braking, float dt, bool applyReactions)
        {
            /* Sequential impulses over the whole hull: predict its velocity from every other force, then
             * let each patch push on it in turn until it moves at track speed or runs out of grip.
             * Fixed order and pass count keep replays identical; nothing carries over between ticks. */
            HullMass hull = new(rb);

            // Grip is lost sideways only in a powerslide: fast forward AND turning.
            float forwardSpeed = Mathf.Abs(Vector3.Dot(rb.linearVelocity, transform.forward));
            float atSpeed = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(_driftStartSpeed, Mathf.Max(_driftStartSpeed + 0.01f, _driftFullSpeed), forwardSpeed));
            float turning = Mathf.Clamp01(Mathf.Abs(_leftTrackSpeed - _rightTrackSpeed) / Mathf.Max(0.01f, 2f * _pivotSpeed));
            float powerslide = atSpeed * turning;
            float lateralGrip = Mathf.Lerp(_lateralGripSlow, _lateralGrip, powerslide);

            /* The path can bend only as fast as sideways grip allows (a = v * w). At speed, hold the track
             * difference to that, plus a margin that closes as the slide reaches Max Drift Angle. */
            float planarSpeed = Vector3.ProjectOnPlane(rb.linearVelocity, transform.up).magnitude;
            float trackTurn = (_leftTrackSpeed - _rightTrackSpeed) * 0.5f;
            if (_groundedWheelCount > 0 && Mathf.Abs(trackTurn) > 0.0001f)
            {
                float normalSum = 0f;
                for (int i = 0; i < _normalForces.Length; i++)
                    normalSum += _normalForces[i];
                float sidewaysAccel = _frictionCoefficient * normalSum * hull.InvMass * lateralGrip * Mathf.Lerp(1f, _slidingGrip, powerslide);
                float sustainable = sidewaysAccel / Mathf.Max(0.5f, planarSpeed);

                // How far the tail has stepped out toward the turn.
                float forwardVelocity = Vector3.Dot(rb.linearVelocity, transform.forward);
                float sideVelocity = Vector3.Dot(rb.linearVelocity, transform.right);
                float slide = Mathf.Atan2(-sideVelocity * Mathf.Sign(trackTurn) * Mathf.Sign(forwardVelocity == 0f ? 1f : forwardVelocity), Mathf.Abs(forwardVelocity));
                float maxSlide = _maxDriftAngle * Mathf.Deg2Rad;
                float allowed = Mathf.Max(0f, sustainable + (maxSlide - slide) * _driftCatchRate);

                float maxTrackTurn = allowed * _trackGauge * 0.5f;
                if (Mathf.Abs(trackTurn) > maxTrackTurn)
                {
                    float drive = (_leftTrackSpeed + _rightTrackSpeed) * 0.5f;
                    trackTurn = Mathf.Sign(trackTurn) * maxTrackTurn;
                    _leftTrackSpeed = drive + trackTurn;
                    _rightTrackSpeed = drive - trackTurn;
                }
            }

            // Turn rate (rad/s) the tracks ask for; left faster turns right.
            float commandedTurn = (_leftTrackSpeed - _rightTrackSpeed) / _trackGauge;

            PredictFrictionlessVelocity(rb, hull, dt, out Vector3 linear, out Vector3 angular);

            float driveLimit = _maxTrackForcePerWheel * dt;

            for (int i = 0; i < _wheels.Length; i++)
            {
                if (!ResetFrictionRow(i) || !BuildFrictionRow(i, transform.forward, hull))
                    continue;

                ref FrictionRow row = ref _frictionRows[i];
                DeterministicWheel wheel = _wheels[i];
                Vector3 normal = row.Normal;

                row.TargetSpeed = wheel.Powered && !braking
                    ? (wheel.Side == TrackSide.Left ? _leftTrackSpeed : _rightTrackSpeed)
                    : 0f;

                // A sliding patch grips less (only in a powerslide), so a drift carries on once it starts.
                Vector3 patchVelocity = rb.GetPointVelocity(row.Point) - row.GroundVelocity;
                Vector3 patchTurn = Vector3.Cross(normal * commandedTurn, row.Arm);
                float slip = new Vector2(Vector3.Dot(patchVelocity, row.Forward) - row.TargetSpeed, Vector3.Dot(patchVelocity - patchTurn, row.Right)).magnitude;
                float sliding = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(_slideSpeed * 0.5f, _slideSpeed, slip)) * powerslide;

                float grip = _frictionCoefficient * _normalForces[i] * dt * Mathf.Lerp(1f, _slidingGrip, sliding) * EdgeGripScale(i);
                row.GripForward = grip;
                row.GripRight = grip * lateralGrip;
            }

            for (int pass = 0; pass < _frictionIterations; pass++)
            {
                for (int i = 0; i < _frictionRows.Length; i++)
                {
                    ref FrictionRow row = ref _frictionRows[i];
                    if (!row.Active)
                        continue;

                    Vector3 pointVelocity = linear + Vector3.Cross(angular, row.Arm) - row.GroundVelocity;

                    // Sideways slip is measured against the asked-for turn, so a pivot costs no sideways grip.
                    Vector3 yaw = row.Normal * commandedTurn;
                    float sideways = Vector3.Dot(pointVelocity - Vector3.Cross(yaw, row.Arm), row.Right);

                    float forward = row.ImpulseForward + (row.TargetSpeed - Vector3.Dot(pointVelocity, row.Forward)) * row.MassForward * _tractionResponse;
                    float right = row.ImpulseRight - sideways * row.MassRight;

                    forward = Mathf.Clamp(forward, -driveLimit, driveLimit);

                    ApplyRowImpulse(ref row, forward, right, hull, ref linear, ref angular);
                }
            }

            ApplyFrictionRows(braking, dt, applyReactions, linear, angular);
        }

        protected override float TreadSpeed(int i, in FrictionRow row, Vector3 hullPoint, bool braking) => row.TargetSpeed;

        protected override float TreadSurfaceSpeed(int i) => _wheels[i].Side == TrackSide.Left ? _leftTrackSpeed : _rightTrackSpeed;

        // Visuals only: must write nothing the simulation reads.
        protected override void TimeManager_OnLateUpdate()
        {
            float dt = Time.deltaTime;
            float left = VisualTrackSpeed(_leftTrack, _leftTrackSpeed);
            float right = VisualTrackSpeed(_rightTrack, _rightTrackSpeed);

            for (int i = 0; i < _wheels.Length; i++)
            {
                DeterministicWheel wheel = _wheels[i];
                if (wheel == null)
                    continue;

                float trackSpeed = wheel.Side == TrackSide.Left ? left : right;
                wheel.UpdateVisual(_contacts[i].HubTravel, trackSpeed, dt, _visualSmoothing);
            }
        }

        /// <summary>A grounded track looks to run at the hull's ground speed, showing only slip past the deadzone.</summary>
        private float VisualTrackSpeed(int[] track, float trackSpeed)
        {
            Rigidbody rb = _prb?.Rigidbody;
            if (track == null || rb == null || rb.isKinematic)
                return trackSpeed;

            Vector3 forward = transform.forward;
            float ground = 0f;
            int grounded = 0;
            foreach (int i in track)
            {
                WheelContact contact = _contacts[i];
                if (!contact.Grounded)
                    continue;
                Vector3 velocity = rb.GetPointVelocity(contact.Point);
                if (contact.Body != null && contact.Body != rb)
                    velocity -= contact.Body.GetPointVelocity(contact.Point);
                ground += Vector3.Dot(velocity, forward);
                grounded++;
            }
            if (grounded == 0)
                return trackSpeed;

            ground /= grounded;
            float slip = trackSpeed - ground;
            float shown = Mathf.Sign(slip) * Mathf.Max(0f, Mathf.Abs(slip) - _visualSlipDeadzone);
            return ground + shown;
        }
    }
}
