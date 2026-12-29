using System.Collections.Generic;
using UnityEngine;

namespace Aiming
{
    /// <summary>
    /// Smooth playback of a stream of time-stamped angle pairs received over the network (turret
    /// yaw/pitch, a radar dish, a hatch). Plays slightly in the past so there is always something to
    /// blend toward, grows that delay when packets arrive unevenly, and speeds up or slows down a
    /// little to hold it instead of jumping. Plain C#: no Unity or networking calls, so it can be tested alone.
    /// </summary>
    public class AngleSnapshotBuffer
    {
        private struct Snapshot
        {
            public double Time;
            public Vector2 Angles;
        }

        private readonly List<Snapshot> _snapshots = new();
        private double _playbackTime, _lastArrival, _lastSent;
        private float _jitter;

        /// <summary>Seconds between sends. Sets the smallest delay the buffer will use.</summary>
        public float SendInterval { get; set; } = 1f / 30f;
        /// <summary>How long to keep moving past the newest snapshot when packets are late.</summary>
        public float MaxExtrapolation { get; set; } = 0.1f;

        public int Count => _snapshots.Count;
        /// <summary>Current playback time, on the sender's clock.</summary>
        public double PlaybackTime => _playbackTime;
        /// <summary>Send time of the newest snapshot.</summary>
        public double NewestTime => _snapshots.Count > 0 ? _snapshots[^1].Time : 0d;
        /// <summary>How far behind the newest snapshot playback aims to be: two sends, plus room for jitter.</summary>
        public float TargetDelay => Mathf.Clamp(SendInterval * 2f + _jitter * 2.5f, SendInterval, 0.5f);

        public void Clear()
        {
            _snapshots.Clear();
            _jitter = 0f;
        }

        /// <summary>Adds a snapshot. <paramref name="now"/> is the local arrival time. Returns false for late or duplicate packets.</summary>
        public bool Add(double sentTime, Vector2 angles, double now)
        {
            if (_snapshots.Count == 0)
            {
                _playbackTime = sentTime - TargetDelay;
            }
            else
            {
                if (sentTime <= _snapshots[^1].Time)
                    return false;

                // Jitter: how unevenly packets arrive compared to how they were sent.
                float sample = (float)System.Math.Abs((now - _lastArrival) - (sentTime - _lastSent));
                _jitter = Mathf.Lerp(_jitter, sample, sample > _jitter ? 0.25f : 0.05f);
            }

            _lastArrival = now;
            _lastSent = sentTime;
            _snapshots.Add(new Snapshot { Time = sentTime, Angles = angles });
            return true;
        }

        /// <summary>Advances playback by <paramref name="dt"/> and returns the angles to show. False if nothing has arrived yet.</summary>
        public bool TrySample(double now, float dt, out Vector2 angles)
        {
            angles = default;
            if (_snapshots.Count == 0)
                return false;

            // Only steer the clock while data is flowing. When the sender goes quiet (idle, or a long
            // gap), play on at normal speed rather than slowing down or jumping.
            bool flowing = now - _lastArrival < TargetDelay + SendInterval * 2f;
            double error = (_snapshots[^1].Time - _playbackTime) - TargetDelay;
            if (flowing && System.Math.Abs(error) > 1.0)
                _playbackTime = _snapshots[^1].Time - TargetDelay;
            else
                _playbackTime += dt * (flowing ? 1.0 + System.Math.Clamp(error * 0.5, -0.1, 0.1) : 1.0);

            // Drop snapshots we've passed, keeping one behind the playback time.
            while (_snapshots.Count > 2 && _snapshots[1].Time <= _playbackTime)
                _snapshots.RemoveAt(0);

            Snapshot a = _snapshots[0];
            if (_snapshots.Count == 1 || _playbackTime <= a.Time)
            {
                angles = a.Angles;
                return true;
            }

            // Blend between the two snapshots around the playback time. Past the newest one
            // (packets late), keep moving for MaxExtrapolation, then ease back to the newest
            // snapshot over the same time, so a wrong guess never sticks.
            Snapshot b = _snapshots[1];
            double span = b.Time - a.Time;
            double past = _playbackTime - b.Time;
            double extra = past <= 0 ? past : past <= MaxExtrapolation ? past : System.Math.Max(0.0, 2.0 * MaxExtrapolation - past);
            float t = (float)(1.0 + extra / span);
            angles = new Vector2(
                a.Angles.x + Mathf.DeltaAngle(a.Angles.x, b.Angles.x) * t,
                a.Angles.y + Mathf.DeltaAngle(a.Angles.y, b.Angles.y) * t);
            return true;
        }
    }
}
