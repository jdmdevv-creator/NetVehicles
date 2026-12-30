using System.Collections.Generic;
using UnityEditor;
using UnityEngine;

namespace TankPrediction.Tuning
{
    /// <summary>
    /// Tools > Vehicles > Vehicle Tuner. Measures a tank or wheeled vehicle, proposes the values that
    /// depend on its size and layout, test drives a hidden copy and refines them, then applies them in one
    /// undoable step. Mass, speeds, acceleration, steering and drift feel are never changed.
    /// </summary>
    public class VehicleTunerWindow : EditorWindow
    {
        private GroundVehicleController _vehicle;
        private TuneResult _result;
        private Vector2 _scroll;

        [MenuItem("Tools/Vehicles/Vehicle Tuner")]
        public static void Open() => GetWindow<VehicleTunerWindow>("Vehicle Tuner");

        private void OnEnable() => PickSelection();

        private void OnSelectionChange()
        {
            if (_result == null)
                PickSelection();
            Repaint();
        }

        private void PickSelection()
        {
            if (Selection.activeGameObject != null)
            {
                var v = Selection.activeGameObject.GetComponentInParent<GroundVehicleController>();
                if (v != null)
                    _vehicle = v;
            }
        }

        private void OnGUI()
        {
            EditorGUI.BeginChangeCheck();
            _vehicle = (GroundVehicleController)EditorGUILayout.ObjectField("Vehicle", _vehicle, typeof(GroundVehicleController), true);
            if (EditorGUI.EndChangeCheck())
                _result = null;

            if (_vehicle == null)
            {
                EditorGUILayout.HelpBox("Pick a tank or wheeled vehicle: a prefab or one in the scene.", MessageType.Info);
                return;
            }
            if (EditorApplication.isPlayingOrWillChangePlaymode)
            {
                EditorGUILayout.HelpBox("Stop play mode to tune.", MessageType.Warning);
                return;
            }

            _scroll = EditorGUILayout.BeginScrollView(_scroll);
            VehicleLayout layout = _result != null ? _result.Layout : VehicleLayout.Measure(_vehicle);
            DrawLayout(layout);

            EditorGUILayout.Space();
            using (new EditorGUILayout.HorizontalScope())
            {
                if (GUILayout.Button("Tune (test drive)", GUILayout.Height(28)))
                    RunTune();
                using (new EditorGUI.DisabledScope(_result == null))
                {
                    if (GUILayout.Button("Apply", GUILayout.Height(28)))
                    {
                        TunedValues.Apply(_vehicle, _result.Values);
                        _result = null;
                        ShowNotification(new GUIContent("Applied. Undo restores the old values."));
                    }
                }
            }

            if (_result != null)
            {
                DrawValues(_result);
                DrawReport(_result);
            }
            EditorGUILayout.EndScrollView();
        }

        private void RunTune()
        {
            try
            {
                EditorUtility.DisplayProgressBar("Vehicle Tuner", "Test driving...", 0.5f);
                _result = Tuner.Tune(_vehicle);
            }
            finally
            {
                EditorUtility.ClearProgressBar();
            }
        }

        private static void DrawLayout(VehicleLayout l)
        {
            EditorGUILayout.LabelField("Measured", EditorStyles.boldLabel);
            EditorGUILayout.LabelField(l.IsTank ? "Tracked" : "Wheeled",
                $"{l.Mass:F0} kg, {l.LeftCount} + {l.RightCount} wheels, track {l.TrackWidth:F2} m wide × {l.TrackLength:F2} m long");
            if (l.Warnings != null)
                foreach (string w in l.Warnings)
                    EditorGUILayout.HelpBox(w, MessageType.Warning);
        }

        private static void DrawValues(TuneResult r)
        {
            EditorGUILayout.Space();
            EditorGUILayout.LabelField("Proposed (nothing changes until Apply)", EditorStyles.boldLabel);
            TunedValues c = r.Current, p = r.Values;
            Row("Inertia", c.Inertia.ToString("F0"), p.Inertia.ToString("F0"), r, "Inertia");
            Row("Centre of mass height", c.CenterOfMassHeight.ToString("F2"), p.CenterOfMassHeight.ToString("F2"), r, "Centre of mass");
            Row(r.Layout.IsTank ? "Max track force per wheel" : "Max drive force per wheel", c.ForcePerWheel.ToString("F0"), p.ForcePerWheel.ToString("F0"), r, "Force per wheel");
            Row("Anti-roll stiffness", c.AntiRoll.ToString("F0"), p.AntiRoll.ToString("F0"), r, "Anti-roll");
            Row("Suspension damping ratio", c.DampingRatio.ToString("F2"), p.DampingRatio.ToString("F2"), r, "Damping ratio");
            if (r.Layout.IsTank)
            {
                Row("Pivot speed", c.PivotSpeed.ToString("F2"), p.PivotSpeed.ToString("F2"), r, "Pivot speed");
                Row("Lateral grip slow", c.LateralGripSlow.ToString("F2"), p.LateralGripSlow.ToString("F2"), r, "Pivot grip");
                Row("Sliding grip", c.SlidingGrip.ToString("F2"), p.SlidingGrip.ToString("F2"), r, "Pivot grip");
            }
            Row("Wheel resistance and track runs", "", "per wheel", r, "Wheels");
            foreach (string n in r.Notes)
                EditorGUILayout.LabelField("  " + n, EditorStyles.miniLabel);
        }

        private static void Row(string label, string current, string proposed, TuneResult r, string reasonKey)
        {
            using (new EditorGUILayout.HorizontalScope())
            {
                EditorGUILayout.LabelField(label, GUILayout.Width(200));
                EditorGUILayout.LabelField(current, GUILayout.Width(140));
                EditorGUILayout.LabelField("→ " + proposed, EditorStyles.boldLabel, GUILayout.Width(160));
            }
            if (r.Values.Reasons.TryGetValue(reasonKey, out string why))
                EditorGUILayout.LabelField("    " + why, EditorStyles.wordWrappedMiniLabel);
        }

        private static void DrawReport(TuneResult r)
        {
            EditorGUILayout.Space();
            EditorGUILayout.LabelField("Test drive: now → tuned", EditorStyles.boldLabel);
            TestDriveReport b = r.Before, a = r.After;
            Line("Bounce at rest (cm)", b.SettleBounce * 100f, a.SettleBounce * 100f, Tuner.MaxSettleBounce * 100f);
            Line("Speed reached (m/s)", b.TopSpeedReached, a.TopSpeedReached, -Tuner.MinSpeedShare * a.ExpectedSpeed);
            Line("Drive slip (m/s)", b.PeakSlip, a.PeakSlip, Tuner.MaxSlip);
            Line(r.Layout.IsTank ? "Pivot start (s)" : "Turn start (s)", b.YawRiseTime, a.YawRiseTime, Tuner.MaxYawRiseTime);
            Line("Turn rate (°/s)", b.SteadyYawRate, a.SteadyYawRate, 0f);
            Line("Turn after letting go (°)", b.ReleaseOvershootDeg, a.ReleaseOvershootDeg, Tuner.MaxReleaseOvershoot);
            Line("Slide in fast turn (°)", b.FastTurnSlipDeg, a.FastTurnSlipDeg, Tuner.MaxFastTurnSlip);
            Line("Roll in fast turn (°)", b.FastTurnRollDeg, a.FastTurnRollDeg, Tuner.MaxFastTurnRoll);
            Line("Pitch braking (°)", b.BrakePitchDeg, a.BrakePitchDeg, Tuner.MaxBrakePitch);

            if (r.Failing.Count == 0)
                EditorGUILayout.HelpBox("Passes every check.", MessageType.Info);
            else
                foreach (string f in r.Failing)
                    EditorGUILayout.HelpBox("Still failing: " + f, MessageType.Warning);
        }

        /// <param name="limit">Positive: at most this. Negative: at least minus this. Zero: no limit.</param>
        private static void Line(string label, float before, float after, float limit)
        {
            bool ok = limit == 0f || (limit > 0f ? after <= limit : after >= -limit);
            using (new EditorGUILayout.HorizontalScope())
            {
                EditorGUILayout.LabelField(label, GUILayout.Width(200));
                EditorGUILayout.LabelField(before.ToString("F2"), GUILayout.Width(80));
                EditorGUILayout.LabelField("→ " + after.ToString("F2") + (ok ? "" : "  ✗"), ok ? EditorStyles.label : EditorStyles.boldLabel);
            }
        }
    }
}
