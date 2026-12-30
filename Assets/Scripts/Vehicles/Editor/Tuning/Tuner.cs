using System.Collections.Generic;
using UnityEngine;

namespace TankPrediction.Tuning
{
    /// <summary>What a tune proposes and how the vehicle drove before and after.</summary>
    public class TuneResult
    {
        public VehicleLayout Layout;
        public TunedValues Current;
        public TunedValues Values;
        public TestDriveReport Before;
        public TestDriveReport After;
        public List<string> Failing = new();
        public List<string> Notes = new();
    }

    /// <summary>
    /// Proposes values from <see cref="TuningRules"/>, test drives a copy with them, and nudges whatever
    /// fails, at most a few rounds. Never writes the vehicle itself: apply the result with
    /// <see cref="TunedValues.Apply"/>.
    /// </summary>
    public static class Tuner
    {
        private const int MaxRounds = 5;

        // Pass marks, from the reference vehicles' own test drives with margin.
        public const float MaxSettleBounce = 0.03f;
        public const float MinSpeedShare = 0.75f;        // of what its acceleration allows
        public const float MaxSlip = 3f;                 // m/s the drive runs ahead of the ground
        public const float MaxYawRiseTime = 0.75f;       // seconds
        public const float MaxReleaseOvershoot = 12f;    // degrees after letting go
        public const float MaxFastTurnSlip = 10f;        // degrees between heading and travel
        public const float MaxFastTurnRoll = 8f;         // degrees
        public const float MaxBrakePitch = 12f;          // degrees

        public static TuneResult Tune(GroundVehicleController v)
        {
            var result = new TuneResult
            {
                Layout = VehicleLayout.Measure(v),
                Current = TunedValues.Read(v),
            };
            result.Before = TestDrive.Run(v);
            if (result.Layout.WheelCount == 0 || result.Layout.Mass <= 0f)
            {
                result.Values = result.Current;
                result.After = result.Before;
                result.Failing.Add("No wheels or no mass: nothing to tune.");
                return result;
            }

            TunedValues values = TuningRules.Propose(result.Layout, result.Current);
            TestDriveReport report = Drive(v, values);
            for (int round = 0; round < MaxRounds; round++)
            {
                List<string> failing = Check(report, result.Layout.IsTank);
                if (failing.Count == 0 || !Nudge(values, report, result.Layout.IsTank, result.Notes))
                    break;
                report = Drive(v, values);
            }

            result.Values = values;
            result.After = report;
            result.Failing = Check(report, result.Layout.IsTank);
            return result;
        }

        private static TestDriveReport Drive(GroundVehicleController v, TunedValues values) =>
            TestDrive.Run(v, copy => TunedValues.Apply(copy, values, undo: false));

        /// <summary>What fails the pass marks, in words.</summary>
        public static List<string> Check(TestDriveReport r, bool tank)
        {
            var f = new List<string>();
            if (!r.HullClear) f.Add("Hull touches the ground at rest.");
            if (r.SettleBounce > MaxSettleBounce) f.Add($"Bounces {r.SettleBounce * 100f:F1} cm at rest.");
            if (r.ExpectedSpeed > 0.5f && r.TopSpeedReached < MinSpeedShare * r.ExpectedSpeed)
                f.Add($"Reaches {r.TopSpeedReached:F1} of an expected {r.ExpectedSpeed:F1} m/s.");
            if (r.PeakSlip > MaxSlip) f.Add($"{(tank ? "Tracks" : "Wheels")} slip {r.PeakSlip:F1} m/s pulling away.");
            if (r.YawRiseTime > MaxYawRiseTime) f.Add($"Takes {r.YawRiseTime:F2} s to get turning.");
            if (r.ReleaseOvershootDeg > MaxReleaseOvershoot) f.Add($"Keeps turning {r.ReleaseOvershootDeg:F0}° after letting go.");
            if (r.FastTurnSlipDeg > MaxFastTurnSlip) f.Add($"Slides {r.FastTurnSlipDeg:F0}° in a fast turn.");
            if (r.FastTurnRollDeg > MaxFastTurnRoll) f.Add($"Rolls {r.FastTurnRollDeg:F0}° in a fast turn.");
            if (r.BrakePitchDeg > MaxBrakePitch) f.Add($"Pitches {r.BrakePitchDeg:F0}° braking.");
            return f;
        }

        /// <summary>Adjusts the one value that owns the worst failure. False if nothing is left to adjust.</summary>
        private static bool Nudge(TunedValues t, TestDriveReport r, bool tank, List<string> notes)
        {
            if (r.SettleBounce > MaxSettleBounce && t.DampingRatio < 1.2f)
            {
                t.DampingRatio = Mathf.Min(1.2f, t.DampingRatio + 0.15f);
                notes.Add($"Damping ratio → {t.DampingRatio:F2} (bouncing at rest).");
                return true;
            }
            if (r.PeakSlip > MaxSlip && t.ForcePerWheel > 1000f)
            {
                t.ForcePerWheel *= 0.8f;
                notes.Add($"Force per wheel → {t.ForcePerWheel:F0} N (wheelspin).");
                return true;
            }
            if (r.ExpectedSpeed > 0.5f && r.TopSpeedReached < MinSpeedShare * r.ExpectedSpeed && r.PeakSlip <= MaxSlip)
            {
                t.ForcePerWheel *= 1.25f;
                notes.Add($"Force per wheel → {t.ForcePerWheel:F0} N (slow to pull away).");
                return true;
            }
            if (tank && r.YawRiseTime > MaxYawRiseTime)
            {
                if (t.LateralGripSlow > 0.4f)
                {
                    t.LateralGripSlow = Mathf.Max(0.4f, t.LateralGripSlow - 0.1f);
                    notes.Add($"Lateral grip slow → {t.LateralGripSlow:F2} (slow to start a pivot).");
                }
                else
                {
                    t.PivotSpeed *= 1.25f;
                    notes.Add($"Pivot speed → {t.PivotSpeed:F2} (slow to start a pivot).");
                }
                return true;
            }
            if (tank && r.ReleaseOvershootDeg > MaxReleaseOvershoot && t.SlidingGrip < 1f)
            {
                t.SlidingGrip = Mathf.Min(1f, t.SlidingGrip + 0.05f);
                notes.Add($"Sliding grip → {t.SlidingGrip:F2} (keeps spinning after letting go).");
                return true;
            }
            if (r.FastTurnRollDeg > MaxFastTurnRoll || r.BrakePitchDeg > MaxBrakePitch)
            {
                t.AntiRoll *= 1.5f;
                t.CenterOfMassHeight -= 0.1f;
                notes.Add($"Anti-roll → {t.AntiRoll:F0}, centre of mass lowered to {t.CenterOfMassHeight:F2} (tips over).");
                return true;
            }
            return false;
        }
    }
}
