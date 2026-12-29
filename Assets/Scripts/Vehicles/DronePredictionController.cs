using Aiming;
using FishNet.Object;
using FishNet.Object.Prediction;
using FishNet.Serializing;
using FishNet.Transporting;
using FishNet.Utility.Template;
using UnityEngine;
using UnityEngine.InputSystem;

namespace TankPrediction
{
    /// <summary>
    /// Client-side predicted quadcopter, flown through the same <see cref="AimCamera"/> as the
    /// vehicles. The drone turns to face where the camera looks, and WASD flies it relative to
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
    public class DronePredictionController : TickNetworkBehaviour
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
        [Tooltip("Hold to keep the heading still and look around without turning the drone.")]
        [SerializeField] private Key _freeLookKey = Key.LeftAlt;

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

        [Header("Network")]
        [Tooltip("How many ticks to keep reusing the last known input when prediction runs past received data.")]
        [SerializeField] private byte _maxExtrapolationTicks = 8;
        [Tooltip("Send hull rotation at full precision. Costs 12 bytes a reconcile, removes rotational jitter.")]
        [SerializeField] private bool _highPrecisionRotation = true;
        [Tooltip("Fastest Unity may push the hull out of the ground or a wall, meters/second.")]
        [SerializeField, Min(0.1f)] private float _maxDepenetrationSpeed = 3f;
        #endregion

        /// <summary>Speed the sticks currently ask for, as a fraction of top speed (0 to about 1.8 with boost). Looks only.</summary>
        public float Effort { get; private set; }

        private readonly PredictionRigidbody _prb = new();
        private DroneInputData _lastCreatedInput;
        private uint _extrapolatedTicks;
        /// <summary>The heading the operator asked for last, held while free-looking. Controller only, input side.</summary>
        private float _heading;
        private bool _hasHeading;
        private Quaternion _tilt = Quaternion.identity;
        private float _rotorAngle;
        private Renderer[] _hidden = new Renderer[0];
        private bool _isHidden;

        private void Awake()
        {
            Rigidbody rb = GetComponent<Rigidbody>();
            // FishNet's smoother moves the graphical object; Unity's own interpolation would fight it.
            rb.interpolation = RigidbodyInterpolation.None;
            // It flies by holding a velocity, so gravity would only be something to cancel.
            rb.useGravity = false;
            // It stays level: the lean is drawn on the frame, not simulated.
            rb.constraints = RigidbodyConstraints.FreezeRotationX | RigidbodyConstraints.FreezeRotationZ;
            rb.maxDepenetrationVelocity = _maxDepenetrationSpeed;
            _prb.Initialize(rb, _highPrecisionRotation ? AutoPackType.Unpacked : AutoPackType.Packed);

            // Find the camera now, while it's still inside the prefab (it detaches once it becomes active).
            if (_aimCamera == null)
                _aimCamera = GetComponentInChildren<AimCamera>(true);
            if (_hideInFirstPerson != null)
                _hidden = _hideInFirstPerson.GetComponentsInChildren<Renderer>(true);
        }

        public override void OnStartNetwork()
        {
            SetTickCallbacks(TickCallback.Tick | TickCallback.PostTick | TickCallback.LateUpdate);
            _hasHeading = false;
        }

        #region Tick loop.
        protected override void TimeManager_OnTick() => RunDrone(BuildInput());

        protected override void TimeManager_OnPostTick() => CreateReconcile();

        private DroneInputData BuildInput()
        {
            if (!IsController)
                return default;

            if (!_hasHeading)
            {
                _heading = transform.eulerAngles.y;
                _hasHeading = true;
            }

            Keyboard kb = Keyboard.current;
            if (kb == null)
                return new DroneInputData { Heading = _heading };

            // Face where the camera looks, unless free-looking.
            if (!kb[_freeLookKey].isPressed && _aimCamera != null && _aimCamera.IsActive)
            {
                Vector3 look = Vector3.ProjectOnPlane(_aimCamera.transform.forward, Vector3.up);
                if (look.sqrMagnitude > 1e-4f)
                    _heading = Mathf.Atan2(look.x, look.z) * Mathf.Rad2Deg;
            }

            Vector2 move = Vector2.zero;
            if (kb.wKey.isPressed || kb.upArrowKey.isPressed)
                move.y += 1f;
            if (kb.sKey.isPressed || kb.downArrowKey.isPressed)
                move.y -= 1f;
            if (kb.dKey.isPressed || kb.rightArrowKey.isPressed)
                move.x += 1f;
            if (kb.aKey.isPressed || kb.leftArrowKey.isPressed)
                move.x -= 1f;

            float lift = 0f;
            if (kb.spaceKey.isPressed)
                lift += 1f;
            if (kb.leftCtrlKey.isPressed || kb.cKey.isPressed)
                lift -= 1f;

            return new DroneInputData
            {
                Move = Vector2.ClampMagnitude(move, 1f),
                Lift = lift,
                Heading = _heading,
                Boost = kb.leftShiftKey.isPressed,
            };
        }

        public override void CreateReconcile() => ReconcileDrone(new DroneReconcileData(_prb));

        [Replicate]
        private void RunDrone(DroneInputData d, ReplicateState state = ReplicateState.Invalid, Channel channel = Channel.Unreliable)
        {
            d = ResolveInput(d, state);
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

            _prb.Simulate();
        }

        [Reconcile]
        private void ReconcileDrone(DroneReconcileData rd, Channel channel = Channel.Unreliable) => _prb.Reconcile(rd.Hull);

        /// <summary>Holds the last known input for a few ticks when running ahead of received data, then lets go (it hovers).</summary>
        private DroneInputData ResolveInput(DroneInputData d, ReplicateState state)
        {
            if (state.ContainsCreated())
            {
                _lastCreatedInput = d;
                _extrapolatedTicks = 0;
                return d;
            }

            _extrapolatedTicks++;
            if (_extrapolatedTicks <= _maxExtrapolationTicks)
                return _lastCreatedInput;
            // Out of input: stop where it is, still facing the same way.
            return new DroneInputData { Heading = _lastCreatedInput.Heading };
        }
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
