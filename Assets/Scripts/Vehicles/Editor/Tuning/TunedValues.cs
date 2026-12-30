using System.Collections.Generic;
using UnityEditor;
using UnityEngine;

namespace TankPrediction.Tuning
{
    /// <summary>Every value the tuner may set on a vehicle, with why it was proposed.</summary>
    public class TunedValues
    {
        public Vector3 Inertia;
        /// <summary>Centre of mass offset's height; x and z are kept.</summary>
        public float CenterOfMassHeight;
        /// <summary>Max Track Force Per Wheel (tank) or Max Drive Force Per Wheel (wheeled), newtons.</summary>
        public float ForcePerWheel;
        public float AntiRoll;
        public float DampingRatio;

        // Tank only.
        public float PivotSpeed;
        public float LateralGripSlow;
        public float SlidingGrip;
        public float SlideSpeed;
        public float TrackFlexAngle;

        // Per wheel slot (null slots kept as zero).
        public float[] ResistanceAhead = new float[0];
        public float[] ResistanceBehind = new float[0];
        public float[] TrackRunDirection = new float[0];
        public float[] TrackRunLength = new float[0];

        /// <summary>Why each value is what it is, by setting name.</summary>
        public Dictionary<string, string> Reasons = new();

        public TunedValues Clone()
        {
            var c = (TunedValues)MemberwiseClone();
            c.ResistanceAhead = (float[])ResistanceAhead.Clone();
            c.ResistanceBehind = (float[])ResistanceBehind.Clone();
            c.TrackRunDirection = (float[])TrackRunDirection.Clone();
            c.TrackRunLength = (float[])TrackRunLength.Clone();
            c.Reasons = new Dictionary<string, string>(Reasons);
            return c;
        }

        private static string ForceField(GroundVehicleController v) =>
            v is TankPredictionController ? "_maxTrackForcePerWheel" : "_maxDriveForcePerWheel";

        public static TunedValues Read(GroundVehicleController v)
        {
            var t = new TunedValues();
            Rigidbody rb = v.GetComponent<Rigidbody>();
            t.Inertia = rb.inertiaTensor;

            SerializedObject so = new(v);
            t.CenterOfMassHeight = so.FindProperty("_centerOfMassOffset").vector3Value.y;
            t.ForcePerWheel = so.FindProperty(ForceField(v)).floatValue;
            t.AntiRoll = so.FindProperty("_antiRollStiffness").floatValue;
            t.DampingRatio = so.FindProperty("_suspensionDampingRatio").floatValue;
            if (v is TankPredictionController)
            {
                t.PivotSpeed = so.FindProperty("_pivotSpeed").floatValue;
                t.LateralGripSlow = so.FindProperty("_lateralGripSlow").floatValue;
                t.SlidingGrip = so.FindProperty("_slidingGrip").floatValue;
                t.SlideSpeed = so.FindProperty("_slideSpeed").floatValue;
                t.TrackFlexAngle = so.FindProperty("_trackFlexAngle").floatValue;
            }

            int n = v.WheelCount;
            t.ResistanceAhead = new float[n];
            t.ResistanceBehind = new float[n];
            t.TrackRunDirection = new float[n];
            t.TrackRunLength = new float[n];
            for (int i = 0; i < n; i++)
            {
                DeterministicWheel w = v.GetWheel(i);
                if (w == null)
                    continue;
                SerializedObject ws = new(w);
                t.ResistanceAhead[i] = ws.FindProperty("_resistanceAhead").floatValue;
                t.ResistanceBehind[i] = ws.FindProperty("_resistanceBehind").floatValue;
                t.TrackRunDirection[i] = ws.FindProperty("_trackRunDirection").floatValue;
                t.TrackRunLength[i] = ws.FindProperty("_trackRunLength").floatValue;
            }
            return t;
        }

        /// <summary>
        /// Writes the values onto the vehicle through SerializedObject, so prefabs and overrides work.
        /// With <paramref name="undo"/>, every change is one Undo step. Turns off Automatic Tensor so the
        /// inertia sticks, and re-sizes springs when the vehicle doesn't calibrate them itself.
        /// </summary>
        public static void Apply(GroundVehicleController v, TunedValues t, bool undo = true)
        {
            int group = Undo.GetCurrentGroup();
            if (undo)
                Undo.SetCurrentGroupName("Tune Vehicle");

            Rigidbody rb = v.GetComponent<Rigidbody>();
            SerializedObject body = new(rb);
            body.FindProperty("m_ImplicitTensor").boolValue = false;
            body.FindProperty("m_InertiaTensor").vector3Value = t.Inertia;
            Commit(body, undo);
            // Edit-mode bodies don't always pick serialized changes up straight away.
            rb.automaticInertiaTensor = false;
            rb.inertiaTensor = t.Inertia;

            SerializedObject so = new(v);
            SerializedProperty com = so.FindProperty("_centerOfMassOffset");
            Vector3 offset = com.vector3Value;
            offset.y = t.CenterOfMassHeight;
            com.vector3Value = offset;
            so.FindProperty(ForceField(v)).floatValue = t.ForcePerWheel;
            so.FindProperty("_antiRollStiffness").floatValue = t.AntiRoll;
            so.FindProperty("_suspensionDampingRatio").floatValue = t.DampingRatio;
            if (v is TankPredictionController)
            {
                so.FindProperty("_pivotSpeed").floatValue = t.PivotSpeed;
                so.FindProperty("_lateralGripSlow").floatValue = t.LateralGripSlow;
                so.FindProperty("_slidingGrip").floatValue = t.SlidingGrip;
                so.FindProperty("_slideSpeed").floatValue = t.SlideSpeed;
                so.FindProperty("_trackFlexAngle").floatValue = t.TrackFlexAngle;
            }
            bool autoCalibrate = so.FindProperty("_autoCalibrateSuspension").boolValue;
            Commit(so, undo);

            for (int i = 0; i < v.WheelCount && i < t.ResistanceAhead.Length; i++)
            {
                DeterministicWheel w = v.GetWheel(i);
                if (w == null)
                    continue;
                SerializedObject ws = new(w);
                ws.FindProperty("_resistanceAhead").floatValue = t.ResistanceAhead[i];
                ws.FindProperty("_resistanceBehind").floatValue = t.ResistanceBehind[i];
                ws.FindProperty("_trackRunDirection").floatValue = t.TrackRunDirection[i];
                ws.FindProperty("_trackRunLength").floatValue = t.TrackRunLength[i];
                Commit(ws, undo);
            }

            if (!autoCalibrate)
            {
                // The vehicle won't size its own springs at start: size them now from its mass.
                var wheels = new List<Object>();
                for (int i = 0; i < v.WheelCount; i++)
                    if (v.GetWheel(i) != null)
                        wheels.Add(v.GetWheel(i));
                if (undo)
                    Undo.RecordObjects(wheels.ToArray(), "Tune Vehicle");
                v.CalibrateSuspension();
                foreach (Object w in wheels)
                {
                    EditorUtility.SetDirty(w);
                    PrefabUtility.RecordPrefabInstancePropertyModifications(w);
                }
            }

            if (undo)
                Undo.CollapseUndoOperations(group);
        }

        private static void Commit(SerializedObject so, bool undo)
        {
            if (undo)
                so.ApplyModifiedProperties();
            else
                so.ApplyModifiedPropertiesWithoutUndo();
        }
    }
}
