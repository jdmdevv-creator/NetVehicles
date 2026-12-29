using FishNet.Managing.Timing;
using FishNet.Object.Prediction;
using FishNet.Transporting;
using UnityEngine;

namespace TankPrediction
{
    /// <summary>
    /// Client-side predicted tracked vehicle built on FishNet prediction v2.
    ///
    /// The ground model (suspension, anti-roll, hull forces, friction solver scaffolding) is
    /// <see cref="GroundVehicleController"/>'s. This class adds the tracks: two belt speeds
    /// driven by differential steering, and per-patch track friction with powerslides. The only
    /// simulation state that survives between ticks is the rigidbody itself plus the two track
    /// speeds -- and all of it is reconciled, which is what keeps the owner from fighting the
    /// server and keeps spectators from drifting.
    /// </summary>
    public class TankPredictionController : GroundVehicleController
    {
        #region Types.
        public struct TankInputData : IReplicateData
        {
            /// <summary>
            /// Forward/reverse, -1 to 1.
            /// </summary>
            public float Throttle;
            /// <summary>
            /// Differential steering, -1 to 1. Applied even at zero throttle for neutral pivots.
            /// </summary>
            public float Steer;
            /// <summary>
            /// True to lock the tracks.
            /// </summary>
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

            // PredictionRigidbody is pooled by FishNet; nothing to release here.
            public void Dispose() { }
            public uint GetTick() => _tick;
            public void SetTick(uint value) => _tick = value;
        }

        #endregion

        #region Serialized.
        [Header("Drive")]
        [Tooltip("Maximum track surface speed, meters/second.")]
        [SerializeField]
        private float _maxSpeed = 12f;
        [Tooltip("Maximum reverse track speed as a fraction of max speed.")]
        [Range(0.1f, 1f)]
        [SerializeField]
        private float _reverseSpeedFactor = 0.5f;
        [Tooltip("Flip steering while reversing, like a car: right swings the back of the tank to the right. Off is true tank steering, where right always turns the nose right. Pivoting on the spot is the same either way.")]
        [SerializeField]
        private bool _carStyleReverseSteering = true;
        [Tooltip("With car-style reverse steering, steering only flips once the tank is no longer rolling forward faster than this, meters/second. Pulling back on the throttle while still moving forward keeps forward steering until the tank has slowed to a stop.")]
        [SerializeField]
        [Min(0f)]
        private float _reverseSteerSpeed = 0.25f;
        [Tooltip("How fast track speed spools up, meters/second^2. Lower feels heavier.")]
        [SerializeField]
        private float _trackAcceleration = 14f;
        [Tooltip("How fast track speed spools down when braking or reversing direction, meters/second^2.")]
        [SerializeField]
        private float _trackDeceleration = 26f;
        [Tooltip("How fast track speed spools down when you just let go of the throttle, meters/second^2. Keep it below what the tracks can grip (roughly Friction Coefficient x gravity) so they roll with the ground instead of skidding, which is what lets you steer while slowing down.")]
        [SerializeField]
        private float _coastDeceleration = 6f;
        [Tooltip("How far track speed may run ahead of the hull's own speed, meters/second. Stops tracks winding up to full speed while the tank is held back (steep climb, wall) and then flinging it forward when they bite. Lower is gentler at crests; too low softens acceleration.")]
        [SerializeField]
        [Min(0.1f)]
        private float _maxTrackSlip = 1.5f;
        [Tooltip("Track speed applied for a full-lock neutral pivot, meters/second.")]
        [SerializeField]
        private float _pivotSpeed = 5f;

        [Header("Traction")]
        [Tooltip("Peak force one track can put down per wheel, Newtons. Models engine and track limits, before grip is considered.")]
        [SerializeField]
        private float _maxTrackForcePerWheel = 30000f;
        [Tooltip("Sideways grip in a powerslide (fast and turning), as a fraction of forward grip. Lower drifts more. Reached at Drift Full Speed with full steering; otherwise grip is Traction Grip.")]
        [SerializeField]
        [Range(0.05f, 1f)]
        private float _lateralGrip = 0.75f;
        [Tooltip("Sideways grip whenever the tank is not powersliding (driving straight, slow, pivoting, on hills), as a fraction of forward grip.")]
        [SerializeField]
        [Range(0.05f, 1.5f)]
        private float _lateralGripSlow = 0.75f;
        [Tooltip("Forward speed, m/s, below which turning never powerslides. Drift eases in above it.")]
        [SerializeField]
        [Min(0f)]
        private float _driftStartSpeed = 4f;
        [Tooltip("Forward speed, m/s, at and above which a full turn is a full powerslide.")]
        [SerializeField]
        [Min(0.1f)]
        private float _driftFullSpeed = 9f;
        [Tooltip("Grip while a track patch is sliding, as a fraction of its grip while holding. Real friction drops once something slides, so below 1 a slide carries on once it starts: that is what lets the tank drift. 1 = no difference.")]
        [SerializeField]
        [Range(0.1f, 1f)]
        private float _slidingGrip = 0.6f;
        [Tooltip("Slip speed, m/s, at which a patch counts as fully sliding and has only Sliding Grip. It eases in from half this speed so grip doesn't snap.")]
        [SerializeField]
        [Min(0.1f)]
        private float _slideSpeed = 2f;
        [Tooltip("Largest drift angle, degrees between where the hull points and where it is going, a turn at speed builds to before steering is held back to what grip can follow. Without a limit a full turn at speed slides wider and faster forever.")]
        [SerializeField]
        [Range(0f, 60f)]
        private float _maxDriftAngle = 15f;
        [Tooltip("How quickly the drift angle is caught, per second. Higher snaps to Max Drift Angle; lower lets it overshoot and swing.")]
        [SerializeField]
        [Min(0f)]
        private float _driftCatchRate = 2f;

        [Header("Track")]
        [Tooltip("How far the track may bend between two neighbouring road wheels, degrees. A wheel riding up on a rock lifts the track, and the track lifts the wheels either side of it, less with each wheel further away: the load spreads along the track instead of landing on one wheel. Lower is a stiffer track that lifts more wheels further; 0 lets every wheel move on its own.")]
        [SerializeField]
        [Range(0f, 60f)]
        private float _trackFlexAngle = 15f;

        [Tooltip("Visual only. A grounded track's wheels, sprocket and links run at the speed the hull moves over the ground, so the belt stays put on the ground. Slip between track and ground shows only past this much, m/s; 0 shows all of it.")]
        [SerializeField, Min(0f)]
        private float _visualSlipDeadzone = 0.3f;
        #endregion

        #region Public.
        /// <summary>
        /// Surface speed of the left track, meters/second.
        /// </summary>
        public float LeftTrackSpeed => _leftTrackSpeed;
        /// <summary>
        /// Surface speed of the right track, meters/second.
        /// </summary>
        public float RightTrackSpeed => _rightTrackSpeed;
        #endregion

        #region Private.
        /// <summary>
        /// Distance between the left and right tracks, meters. Turns a track speed difference into the turn rate it asks for.
        /// </summary>
        private float _trackGauge = 3f;
        /// <summary>Each side's wheels, front to back, and where each wheel sits along the hull.</summary>
        private int[] _leftTrack;
        private int[] _rightTrack;
        private float[] _wheelAlong;
        private float _leftTrackSpeed;
        private float _rightTrackSpeed;

        /// <summary>
        /// Last input flagged as Created, reused while running ahead of known data.
        /// </summary>
        private TankInputData _lastCreatedInput;
        #endregion

        protected override void Reset()
        {
            base.Reset();
            SetGroundDefaults(new Vector3(0f, -0.5f, 0f), 1.3f, 12000f);
        }

        #region Setup.
        /// <summary>
        /// Measures the distance between the tracks from where the wheels sit.
        /// </summary>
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
        #endregion

        /// <summary>
        /// Orders each side's wheels along the hull, from the authored transforms, so the same
        /// on every machine.
        /// </summary>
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
            // Ties broken by index, which is authored, never by anything that differs between machines.
            System.Comparison<int> byAlong = (a, b) => _wheelAlong[b] != _wheelAlong[a] ? _wheelAlong[b].CompareTo(_wheelAlong[a]) : a.CompareTo(b);
            left.Sort(byAlong);
            right.Sort(byAlong);
            _leftTrack = left.ToArray();
            _rightTrack = right.ToArray();
        }

        /// <summary>
        /// The track carries its wheels together: none may hang further below its neighbour than
        /// the track can bend between them.
        /// </summary>
        protected override bool ShapeContacts()
        {
            if (_trackFlexAngle <= 0f)
                return false;

            float slope = Mathf.Tan(_trackFlexAngle * Mathf.Deg2Rad);
            bool changed = FlexTrack(_leftTrack, slope);
            changed |= FlexTrack(_rightTrack, slope);
            return changed;
        }

        private bool FlexTrack(int[] track, float slope)
        {
            /* The belt is a chain over the road wheels. Where one wheel stands higher -- a rock, a
             * kerb, the crest of a ridge -- the belt runs from it down to the next wheel at no more
             * than the angle it can bend, so that wheel is held up too, and the one after it a
             * little less. Swept front to back and then back to front, so a lift spreads both
             * ways. Lifted wheels compress their springs and take some of the load, which is how a
             * real track spreads one rock over several wheels. Only a wheel standing on something
             * lifts its neighbours, and from no higher than full compression, so a wheel already
             * deep in the ground does not drag others in with it. Fixed order: deterministic. */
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

        #region Tick loop.
        protected override void TimeManager_OnTick() => RunTank(BuildInput());

        /// <summary>
        /// Samples input for this tick. Only the controller builds real data.
        /// </summary>
        private TankInputData BuildInput()
        {
            TryGetInput(out float throttle, out float steer, out bool brake);
            return new TankInputData { Throttle = throttle, Steer = steer, Brake = brake };
        }

        public override void CreateReconcile()
        {
            if (SkipServerReconcile())
                return;

            ReconcileTank(new TankReconcileData(_prb, _leftTrackSpeed, _rightTrackSpeed));
        }

        [Replicate]
        private void RunTank(TankInputData d, ReplicateState state = ReplicateState.Invalid, Channel channel = Channel.Unreliable)
        {
            float dt = (float)TimeManager.TickDelta;

            d = ResolveInput(d, state, ref _lastCreatedInput);
            // The server never trusts a client to ask for more than full.
            d.Throttle = Mathf.Clamp(d.Throttle, -1f, 1f);
            d.Steer = Mathf.Clamp(d.Steer, -1f, 1f);

            UpdateTrackSpeeds(d, dt);
            SimulateHull(new VehicleControls { Throttle = d.Throttle, Steer = d.Steer, Brake = d.Brake }, dt, state);
        }

        [Reconcile]
        private void ReconcileTank(TankReconcileData rd, Channel channel = Channel.Unreliable)
        {
            _leftTrackSpeed = rd.LeftTrackSpeed;
            _rightTrackSpeed = rd.RightTrackSpeed;
            _prb.Reconcile(rd.Hull);
        }
        #endregion

        #region Simulation.
        /// <summary>
        /// Converts throttle and steer into per-track surface speeds.
        /// </summary>
        private void UpdateTrackSpeeds(TankInputData d, float dt)
        {
            float targetLeft = 0f;
            float targetRight = 0f;

            if (!d.Brake)
            {
                float throttle = Mathf.Clamp(d.Throttle, -1f, 1f);
                float steer = Mathf.Clamp(d.Steer, -1f, 1f);
                /* Flip only once the tank is actually going backwards, or near enough stopped. Holding
                 * reverse to slow down while still rolling forward is braking, not reversing, and
                 * flipping the steering then turns the tank the wrong way. Read from the reconciled
                 * hull velocity, so a replay makes the same choice. */
                float rolling = Vector3.Dot(_prb.Rigidbody.linearVelocity, transform.forward);
                if (_carStyleReverseSteering && throttle < -0.01f && rolling < _reverseSteerSpeed)
                    steer = -steer;

                float speedLimit = throttle >= 0f ? _maxSpeed : _maxSpeed * _reverseSpeedFactor;

                /* Differential steering: one track speeds up while the other slows. With no
                 * throttle the tracks counter-rotate, which is what produces a neutral pivot
                 * and is the whole reason a tank feels like a tank rather than a car.
                 *
                 * The turn rate comes from the speed difference between the tracks, so using
                 * the same difference whether moving or not makes turning on the move exactly
                 * as fast as pivoting. */
                float cruise = throttle * speedLimit;
                targetLeft = cruise + steer * _pivotSpeed;
                targetRight = cruise - steer * _pivotSpeed;

                /* At full speed the outer track would need to go faster than the limit. Slow
                 * both tracks by the excess rather than scaling them, which keeps the
                 * difference and so the turn rate, at the cost of a little forward speed. */
                float excess = Mathf.Max(Mathf.Abs(targetLeft), Mathf.Abs(targetRight)) - speedLimit;
                if (excess > 0f && Mathf.Abs(throttle) >= 0.01f)
                {
                    float shift = Mathf.Sign(throttle) * excess;
                    targetLeft -= shift;
                    targetRight -= shift;
                }
            }

            float accelRate = _trackAcceleration;

            /* Spool forward speed and steering separately rather than each track on its own.
             * Spooled per track, letting go of the throttle and steering at speed slows both
             * tracks at the same rate, so their difference -- the turn -- stays near zero until
             * the inner track reaches its target, and the tank seems to wait until it has
             * nearly stopped before it pivots. Split this way, the turn comes in straight away
             * while the tank coasts down. */
            float drive = (_leftTrackSpeed + _rightTrackSpeed) * 0.5f;
            float turn = (_leftTrackSpeed - _rightTrackSpeed) * 0.5f;
            float targetDrive = (targetLeft + targetRight) * 0.5f;
            float targetTurn = (targetLeft - targetRight) * 0.5f;

            /* Letting go of the throttle coasts rather than brakes. Spooling the tracks down
             * faster than the hull can slow makes every track skid at its braking limit with
             * the same force on both sides, which leaves nothing to steer with: the tank
             * ploughs straight on until it stops. Braking and reversing still bite hard. */
            bool coasting = !d.Brake && Mathf.Abs(d.Throttle) < 0.01f;
            float driveRate = Mathf.Abs(targetDrive) > Mathf.Abs(drive) ? accelRate
                : coasting ? _coastDeceleration : _trackDeceleration;
            float turnRate = Mathf.Abs(targetTurn) > Mathf.Abs(turn) ? accelRate : _trackDeceleration;
            drive = Mathf.MoveTowards(drive, targetDrive, driveRate * dt);
            turn = Mathf.MoveTowards(turn, targetTurn, turnRate * dt);

            /* The tracks are driven through the ground, so they cannot run far ahead of the hull.
             * Track speed here is not slowed by load, so a tank held back on a steep climb or
             * against a wall would otherwise spool its tracks to full speed while barely moving,
             * then dump all of it into the hull the moment they bite again -- cresting a slope
             * at walking pace and leaving at full speed. Capping how far drive leads the hull
             * keeps the push at full grip (any slip already gives that) without the stored
             * speed. Only the spinning-ahead direction is capped: braking still bites hard. */
            float hullForward = Vector3.Dot(_prb.Rigidbody.linearVelocity, transform.forward);
            if (drive > 0f)
                drive = Mathf.Min(drive, Mathf.Max(hullForward, 0f) + _maxTrackSlip);
            else if (drive < 0f)
                drive = Mathf.Max(drive, Mathf.Min(hullForward, 0f) - _maxTrackSlip);

            _leftTrackSpeed = drive + turn;
            _rightTrackSpeed = drive - turn;
        }

        /// <summary>
        /// Solves drive, braking and grip for every grounded wheel together.
        /// </summary>
        protected override void SolveFriction(Rigidbody rb, bool braking, float dt, bool applyReactions)
        {
            /* Friction holds the whole hull, not each wheel on its own. In a pivot the end
             * wheels skid sideways at their grip limit and cannot hold the tank on a slope,
             * while the middle wheels barely slip and have grip to spare. Sizing every wheel
             * from a fixed share of the mass never lets the middle wheels take up what the end
             * wheels drop, which is why the tank used to slide downhill while pivoting.
             *
             * This is sequential impulses, the method PhysX uses for its own contacts. Predict
             * the hull's velocity at the end of the tick from every other force, then let each
             * wheel push on that prediction in turn, through the hull's real mass and inertia,
             * until each contact patch moves at track speed or runs out of grip. Wheels with
             * grip left hold the tank still, and sliding wheels stay capped by Coulomb friction,
             * so a slope too steep for the tracks still slides. The fixed wheel order and pass
             * count keep it deterministic for replays, and nothing carries over between ticks,
             * so there is nothing extra to reconcile. */
            HullMass hull = new(rb);

            /* Drift is a powerslide, and nothing else: only when the tank is going fast AND
             * turning do the tracks lose sideways grip and break loose. Driving straight at any
             * speed, crawling, pivoting, climbing or sitting on a hill, they have full traction.
             * Forward speed only, so sliding down a hill never counts as speed. The turn is read
             * from the track speed difference, which is already part of the reconciled state. */
            float forwardSpeed = Mathf.Abs(Vector3.Dot(rb.linearVelocity, transform.forward));
            float atSpeed = Mathf.SmoothStep(0f, 1f, Mathf.InverseLerp(_driftStartSpeed, Mathf.Max(_driftStartSpeed + 0.01f, _driftFullSpeed), forwardSpeed));
            float turning = Mathf.Clamp01(Mathf.Abs(_leftTrackSpeed - _rightTrackSpeed) / Mathf.Max(0.01f, 2f * _pivotSpeed));
            float powerslide = atSpeed * turning;
            float lateralGrip = Mathf.Lerp(_lateralGripSlow, _lateralGrip, powerslide);

            /* A tank's turn rate is set by its tracks: the speed difference between them over the
             * gauge. Its path can only bend as fast as sideways grip allows, a = v * w. At speed the
             * steering can ask for more turn than grip follows -- at 11 m/s a 38 deg/s turn needs
             * 7.3 m/s^2 of sideways grip -- and then the hull keeps rotating at the full rate while
             * its path lags further behind every second: a slide that grows without end, with the
             * tracks driving it sideways faster and faster. Real steering gear has the same limit
             * built in: the faster the tank goes, the wider its turn.
             *
             * So at speed the track difference is held to the turn grip can sustain, plus a margin
             * while the slide is still small, so the tail still steps out. The margin closes as the
             * slide reaches Max Drift Angle, and goes negative past it, so a drift builds to that
             * angle and holds. Changes the reconciled track speeds from this tick's own state, so a
             * replay does the same. Pivots and slow turns are far below the limit. */
            float planarSpeed = Vector3.ProjectOnPlane(rb.linearVelocity, transform.up).magnitude;
            float trackTurn = (_leftTrackSpeed - _rightTrackSpeed) * 0.5f;
            if (_groundedWheelCount > 0 && Mathf.Abs(trackTurn) > 0.0001f)
            {
                float normalSum = 0f;
                for (int i = 0; i < _normalForces.Length; i++)
                    normalSum += _normalForces[i];
                float sidewaysAccel = _frictionCoefficient * normalSum * hull.InvMass * lateralGrip * Mathf.Lerp(1f, _slidingGrip, powerslide);
                float sustainable = sidewaysAccel / Mathf.Max(0.5f, planarSpeed);

                // How far the tail has already stepped out, toward the turn. Negative when sliding the other way.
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

            // The turn rate, radians/second, the track speed difference asks for. Left faster turns right.
            float commandedTurn = (_leftTrackSpeed - _rightTrackSpeed) / _trackGauge;

            // The velocity the hull would end this tick with if the tracks had no friction at all.
            PredictFrictionlessVelocity(rb, hull, dt, out Vector3 linear, out Vector3 angular);

            // The most each wheel's stretch of track can push, whatever the grip.
            float driveLimit = _maxTrackForcePerWheel * dt;

            for (int i = 0; i < _wheels.Length; i++)
            {
                // Tracks grip along the hull heading.
                if (!ResetFrictionRow(i) || !BuildFrictionRow(i, transform.forward, hull))
                    continue;

                ref FrictionRow row = ref _frictionRows[i];
                DeterministicWheel wheel = _wheels[i];
                Vector3 normal = row.Normal;

                // Unpowered rollers carry load and resist sideslip but never drive.
                row.TargetSpeed = wheel.Powered && !braking
                    ? (wheel.Side == TrackSide.Left ? _leftTrackSpeed : _rightTrackSpeed)
                    : 0f;

                /* Static against kinetic friction: a patch already sliding has less grip than one
                 * holding. Read from how fast the patch was slipping against its track coming
                 * into the tick, so it needs no stored state, and eased in so grip doesn't snap
                 * at the threshold. Once a hard turn at speed breaks traction, the lower grip
                 * keeps it sliding until speed comes down: a drift. Only in a powerslide;
                 * anywhere else a sliding patch losing grip would let the tank slither down
                 * hills and lock slow pivots onto whichever patches happened to be holding. */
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

                    // Slip is against the ground under the track, which may be moving.
                    Vector3 pointVelocity = linear + Vector3.Cross(angular, row.Arm) - row.GroundVelocity;

                    /* Sideways slip is measured against the turn the tracks are asking for, about
                     * the hull's centre. A track touches the ground along its whole length and
                     * pivots about its middle, but the solver only sees five points per side:
                     * measured against no turn at all, sideways grip fought the pivot, whichever
                     * wheel happened to be holding became the pivot point, and on a slope the tank
                     * swung round a wheel 0.75 m off centre and walked downhill. Measured against
                     * the asked-for turn, a pivot costs no sideways grip, so every wheel holds the
                     * hull against the slope. Any turn the tracks are NOT asking for, such as
                     * landing unevenly after a jump with the tracks still running, is fought by the
                     * full sideways grip, like real tracks scrubbing against it. */
                    Vector3 yaw = row.Normal * commandedTurn;
                    float sideways = Vector3.Dot(pointVelocity - Vector3.Cross(yaw, row.Arm), row.Right);

                    // Total impulse that would bring this patch to track speed and stop it sliding sideways.
                    float forward = row.ImpulseForward + (row.TargetSpeed - Vector3.Dot(pointVelocity, row.Forward)) * row.MassForward * _tractionResponse;
                    float right = row.ImpulseRight - sideways * row.MassRight;

                    // The drivetrain and brakes can only push so hard, whatever the grip.
                    forward = Mathf.Clamp(forward, -driveLimit, driveLimit);

                    /* Friction ellipse (ApplyRowImpulse). When a patch asks for more than it has, it
                     * does not shrink both forces evenly. A track rolls along its length with the
                     * ground and skids sideways, which is how a pivot works: the ends of the tracks
                     * scrub sideways while the belt keeps driving. So drive keeps its share and
                     * sideways grip gets what is left. This is what makes the tank slide on steep
                     * ground and lose bite over crests instead of behaving like it is on rails. */
                    ApplyRowImpulse(ref row, forward, right, hull, ref linear, ref angular);
                }
            }

            ApplyFrictionRows(braking, dt, applyReactions, linear, angular);
        }

        /// <summary>
        /// A belt can only drag what it touches up to its own speed there: the hull's speed less the track speed.
        /// </summary>
        protected override float TreadSpeed(int i, in FrictionRow row, Vector3 hullPoint, bool braking) => row.TargetSpeed;

        /// <summary>
        /// The track wraps every wheel on its side, so all of them turn with it.
        /// </summary>
        protected override float TreadSurfaceSpeed(int i) => _wheels[i].Side == TrackSide.Left ? _leftTrackSpeed : _rightTrackSpeed;
        #endregion

        /// <summary>
        /// Drives wheel meshes at frame rate from simulated state. Nothing here may write to a
        /// field the simulation reads, or a client's frame rate would change its physics.
        /// </summary>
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

        /// <summary>
        /// How fast a track looks to run. The simulated track speed leads the hull by up to the
        /// allowed slip while accelerating, and drawn at that speed the belt creeps along the ground.
        /// While the track is down it runs at the hull's speed over the ground instead, and only
        /// slip past the deadzone shows: real grip loss, not the solver's small give.
        /// </summary>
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
