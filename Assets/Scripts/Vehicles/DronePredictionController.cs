using Aiming;
using FishNet.Object;
using FishNet.Object.Prediction;
using FishNet.Transporting;
using UnityEngine;

namespace TankPrediction
{
    /// <summary>
    /// Client-side predicted quadcopter, flown through the same <see cref="AimCamera"/> as the
    /// vehicles. With a KeyboardVehicleInput, the drone turns to face where the camera looks, and WASD flies it relative to
    /// that heading: W forward, S back, A and D sideways. Space climbs, Left Ctrl or C descends,
    /// Left Shift is a speed boost, and holding Left Alt keeps the heading still so you can look
    /// around while it flies on. Let go of everything and it holds its position.
    ///
    /// The flight model is arcade: each tick the hull's velocity is steered toward the speed the
    /// sticks ask for, at a capped acceleration, and its yaw toward the heading. Only the
    /// rigidbody is reconciled; the camera heading travels in the input, so a replay flies the
    /// same path. The tilt into a move and the spinning rotors are looks only, worked out at
    /// frame rate from the hull's velocity.
    ///
    /// The camera gimbal is a <see cref="NetworkAimRotator"/>, so everyone sees where the
    /// operator is looking. F5 (the AimCamera view key) swaps between first and third person.
    /// </summary>
    [RequireComponent(typeof(Rigidbody))]
    public class DronePredictionController : PredictedVehicle
    {
        #region Types.
        public struct DroneInputData : IReplicateData
        {
            /// <summary>Sideways (x, right positive) and forward (y) stick, each -1 to 1.</summary>
            public Vector2 Move;
            /// <summary>Climb (1) or descend (-1).</summary>
            public float Lift;
            /// <summary>World yaw the drone should face, degrees.</summary>
            public float Heading;
            public bool Boost;

            private uint _tick;

            public void Dispose() { }
            public uint GetTick() => _tick;
            public void SetTick(uint value) => _tick = value;
        }

        public struct DroneReconcileData : IReconcileData
        {
            public PredictionRigidbody Hull;

            private uint _tick;

            public DroneReconcileData(PredictionRigidbody hull)
            {
                Hull = hull;
                _tick = 0;
            }

            public void Dispose() { }
            public uint GetTick() => _tick;
            public void SetTick(uint value) => _tick = value;
        }
        #endregion

        #region Serialized.
        [Header("Flight")]
        [Tooltip("Top speed across the ground, meters/second.")]
        [SerializeField, Min(0.1f)] private float _maxSpeed = 18f;
        [Tooltip("Top speed with the boost held, meters/second.")]
        [SerializeField, Min(0.1f)] private float _boostSpeed = 32f;
        [Tooltip("Fastest climb and descent, meters/second.")]
        [SerializeField, Min(0.1f)] private float _climbSpeed = 8f;
        [Tooltip("How quickly it picks up or sheds speed across the ground, meters/second^2.")]
        [SerializeField, Min(0.1f)] private float _acceleration = 16f;
        [Tooltip("How quickly it picks up or sheds climb rate, meters/second^2.")]
        [SerializeField, Min(0.1f)] private float _verticalAcceleration = 14f;
        [Tooltip("Fastest turn, degrees/second.")]
        [SerializeField, Min(1f)] private float _maxYawRate = 220f;
        [Tooltip("How hard it turns toward the heading: turn rate, in degrees/second, per degree still to go.")]
        [SerializeField, Min(0.1f)] private float _yawResponse = 8f;
        [Tooltip("World height, meters, it won't climb past.")]
        [SerializeField] private float _ceiling = 400f;

        [Header("Camera")]
        [Tooltip("The operator's camera; the drone faces where it looks. Empty = the AimCamera inside this NetworkObject.")]
        [SerializeField] private AimCamera _aimCamera;

        [Header("Looks")]
        [Tooltip("Tilted toward the way it is accelerating and moving, like a real quadcopter. Must sit under the graphical object.")]
        [SerializeField] private Transform _frame;
        [Tooltip("Spun about their local Y.")]
        [SerializeField] private Transform[] _rotors = new Transform[0];
        [Tooltip("Lean at top speed, degrees.")]
        [SerializeField, Range(0f, 45f)] private float _maxTilt = 22f;
        [SerializeField, Min(0.1f)] private float _tiltSmoothing = 6f;
        [Tooltip("Rotor speed while hovering, revolutions/second (the look only).")]
        [SerializeField, Min(0f)] private float _rotorSpin = 18f;
        [Tooltip("Hidden from the operator in first person, where the camera sits inside them (their shadow stays).")]
        [SerializeField] private Transform _hideInFirstPerson;
        #endregion

        /// <summary>Speed the sticks currently ask for, as a fraction of top speed (0 to about 1.8 with boost). Looks only.</summary>
        public float Effort { get; private set; }

        private DroneInputData _lastCreatedInput;
        /// <summary>The heading the operator asked for last, held while free-looking. Controller only, input side.</summary>
        private float _heading;
        private bool _hasHeading;
        private Vector2 _inputMove;
        private float _inputLift;
        private bool _inputBoost;
        private float _inputHeading;
        private bool _inputHasHeading;
        private Quaternion _tilt = Quaternion.identity;
        private float _rotorAngle;
        private Renderer[] _hidden = new Renderer[0];
        private bool _isHidden;

        protected override void Reset()
        {
            base.Reset();
            _maxDepenetrationSpeed = 3f;
        }

        protected override void Awake()
        {
            base.Awake();
            Rigidbody rb = _prb.Rigidbody;
            // It flies by holding a velocity, so gravity would only be something to cancel.
            rb.useGravity = false;
            // It stays level: the lean is drawn on the frame, not simulated.
            rb.constraints = RigidbodyConstraints.FreezeRotationX | RigidbodyConstraints.FreezeRotationZ;

            // Find the camera now, while it's still inside the prefab (it detaches once it becomes active).
            if (_aimCamera == null)
                _aimCamera = GetComponentInChildren<AimCamera>(true);
            if (_hideInFirstPerson != null)
                _hidden = _hideInFirstPerson.GetComponentsInChildren<Renderer>(true);
        }

        public override void OnStartNetwork()
        {
            base.OnStartNetwork();
            _hasHeading = false;
        }

        #region Input.
        /// <summary>
        /// What the operator asks for: move (x right, y forward, relative to the heading), lift
        /// (climb 1 to descend -1), boost, and the world yaw in degrees to face. Only the machine that
        /// controls the drone uses it: the owning client, or the server when nobody owns it; set
        /// anywhere else it is ignored. It holds until set again.
        /// </summary>
        public void SetInput(Vector2 move, float lift, bool boost, float heading)
        {
            SetInput(move, lift, boost);
            if (float.IsNaN(heading) || float.IsInfinity(heading))
                return;
            _inputHeading = heading;
            _inputHasHeading = true;
        }

        /// <summary>As above, keeping the heading it has.</summary>
        public void SetInput(Vector2 move, float lift, bool boost)
        {
            if (float.IsNaN(move.x) || float.IsNaN(move.y))
                move = Vector2.zero;
            _inputMove = Vector2.ClampMagnitude(move, 1f);
            _inputLift = float.IsNaN(lift) ? 0f : Mathf.Clamp(lift, -1f, 1f);
            _inputBoost = boost;
            _inputHasHeading = false;
        }
        #endregion

        #region Tick loop.
        protected override void TimeManager_OnTick() => RunDrone(BuildInput());

        private DroneInputData BuildInput()
        {
            if (!IsController)
                return default;

            if (!_hasHeading)
            {
                _heading = transform.eulerAngles.y;
                _hasHeading = true;
            }

            // Turn to the heading asked for; without one, hold the last.
            if (_inputHasHeading)
                _heading = _inputHeading;

            return new DroneInputData
            {
                Move = _inputMove,
                Lift = _inputLift,
                Heading = _heading,
                Boost = _inputBoost,
            };
        }

        public override void CreateReconcile()
        {
            if (SkipServerReconcile())
                return;

            ReconcileDrone(new DroneReconcileData(_prb));
        }

        [Replicate]
        private void RunDrone(DroneInputData d, ReplicateState state = ReplicateState.Invalid, Channel channel = Channel.Unreliable)
        {
            // Out of input: stop where it is, still facing the same way.
            d = ResolveInput(d, state, ref _lastCreatedInput, new DroneInputData { Heading = _lastCreatedInput.Heading });
            // The server never trusts a client to ask for more than full.
            d.Move = Vector2.ClampMagnitude(d.Move, 1f);
            d.Lift = Mathf.Clamp(d.Lift, -1f, 1f);
            float dt = (float)TimeManager.TickDelta;
            Rigidbody rb = _prb.Rigidbody;

            // Velocity the sticks ask for, in the world, from the commanded heading.
            float speed = d.Boost ? _boostSpeed : _maxSpeed;
            Quaternion heading = Quaternion.Euler(0f, d.Heading, 0f);
            Vector3 wanted = heading * new Vector3(d.Move.x, 0f, d.Move.y) * speed;
            wanted.y = d.Lift * _climbSpeed;
            if (rb.position.y >= _ceiling && wanted.y > 0f)
                wanted.y = 0f;

            // Steer toward it at a capped acceleration, across and up separately.
            Vector3 v = rb.linearVelocity;
            Vector3 across = new(wanted.x - v.x, 0f, wanted.z - v.z);
            across = Vector3.ClampMagnitude(across, _acceleration * dt);
            float up = Mathf.Clamp(wanted.y - v.y, -_verticalAcceleration * dt, _verticalAcceleration * dt);
            _prb.AddForce(new Vector3(across.x, up, across.z), ForceMode.VelocityChange);

            // Turn toward the heading, easing in over the last few degrees.
            float yawError = Mathf.DeltaAngle(rb.rotation.eulerAngles.y, d.Heading);
            float yawRate = Mathf.Clamp(yawError * _yawResponse, -_maxYawRate, _maxYawRate);
            // Never overshoot within one tick.
            if (Mathf.Abs(yawRate * dt) > Mathf.Abs(yawError))
                yawRate = yawError / dt;
            _prb.AngularVelocity(new Vector3(0f, yawRate * Mathf.Deg2Rad, 0f));

            ApplyAddOnForces(new VehicleControls { Throttle = d.Move.y, Steer = d.Move.x }, dt);
            _prb.Simulate();
        }

        [Reconcile]
        private void ReconcileDrone(DroneReconcileData rd, Channel channel = Channel.Unreliable) => _prb.Reconcile(rd.Hull);

        #endregion

        /// <summary>
        /// Lean and rotor spin, at frame rate, from the hull's velocity. Writes nothing the simulation reads.
        /// </summary>
        protected override void TimeManager_OnLateUpdate()
        {
            Rigidbody rb = _prb.Rigidbody;
            if (rb == null)
                return;

            bool hide = IsOwner && _aimCamera != null && _aimCamera.IsActive && _aimCamera.IsFirstPerson;
            if (hide != _isHidden)
            {
                _isHidden = hide;
                foreach (Renderer r in _hidden)
                    r.shadowCastingMode = hide ? UnityEngine.Rendering.ShadowCastingMode.ShadowsOnly : UnityEngine.Rendering.ShadowCastingMode.On;
            }

            float dt = Time.deltaTime;
            Vector3 local = Quaternion.Inverse(rb.rotation) * rb.linearVelocity;
            float fx = Mathf.Clamp(local.x / _maxSpeed, -1.5f, 1.5f);
            float fz = Mathf.Clamp(local.z / _maxSpeed, -1.5f, 1.5f);
            Effort = new Vector2(fx, fz).magnitude;

            if (_frame != null)
            {
                // Nose down to fly forward, roll into a sideways move.
                Quaternion target = Quaternion.Euler(fz * _maxTilt, 0f, -fx * _maxTilt);
                _tilt = Quaternion.Slerp(_tilt, target, 1f - Mathf.Exp(-_tiltSmoothing * dt));
                _frame.localRotation = _tilt;
            }

            // Rotors spin up with effort and climb.
            float climb = Mathf.Clamp(rb.linearVelocity.y / _climbSpeed, -0.5f, 1f);
            _rotorAngle = Mathf.Repeat(_rotorAngle + _rotorSpin * 360f * (1f + 0.4f * Effort + 0.3f * climb) * dt, 360f);
            for (int i = 0; i < _rotors.Length; i++)
            {
                if (_rotors[i] != null)
                    _rotors[i].localRotation = Quaternion.Euler(0f, (i % 2 == 0 ? 1f : -1f) * _rotorAngle + i * 45f, 0f);
            }
        }
    }
}
