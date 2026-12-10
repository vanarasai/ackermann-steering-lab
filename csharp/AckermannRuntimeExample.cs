// Example: the same algorithm driven at RUNTIME in Unity (no inspector plugin, no JSON).
// Drop AckermannGuidelines.cs + this file into Assets/, add this component to your car (pivot = rear-axle centre,
// +Z forward). Steer with A/D, drive with W/S. Every parameter is changed from code via engine.Params.
#if UNITY_5_3_OR_NEWER
using AckermannSteeringLab;
using UnityEngine;

public class AckermannRuntimeExample : MonoBehaviour
{
    public Transform wheelFL, wheelFR, wheelRL, wheelRR;   // optional, steered about local Y

    AckermannGuidelineEngine _engine;
    Mesh _mesh;
    Quaternion[] _wheelBase;

    void Start()
    {
        _engine = new AckermannGuidelineEngine();
        var p = _engine.Params;                 // tweak anything here, or later in Update()
        p.SteerInput = SteerInput.SteeringWheelAngle;
        p.SwaSign = SwaSign.PlusIsRight;
        p.ShowAvm = true; p.ShowStatic = true;

        var go = new GameObject("Guidelines");
        go.transform.SetParent(transform, false);
        _mesh = new Mesh { indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
        go.AddComponent<MeshFilter>().sharedMesh = _mesh;
        go.AddComponent<MeshRenderer>().sharedMaterial = new Material(Shader.Find("Sprites/Default"));   // vertex colour, no culling

        var w = new[] { wheelFL, wheelFR, wheelRL, wheelRR };
        _wheelBase = new Quaternion[4];
        for (int i = 0; i < 4; i++) if (w[i]) _wheelBase[i] = w[i].localRotation;
    }

    void Update()
    {
        var p = _engine.Params;

        // ---- runtime tweaks: plain assignments (from input, CAN, your own UI, ...)
        p.SteeringWheelAngle = Mathf.Clamp((float)p.SteeringWheelAngle + Input.GetAxisRaw("Horizontal") * 360f * Time.deltaTime, -540f, 540f);
        float drive = Input.GetAxisRaw("Vertical");
        if (drive != 0) p.AvmDirection = drive > 0 ? AvmDirection.Forward : AvmDirection.Backward;
        if (Input.GetKeyDown(KeyCode.M)) p.TubeMargin += 50;              // e.g. live margin tweak
        if (Input.GetKeyDown(KeyCode.T)) p.ShowTyreTracks = !p.ShowTyreTracks;

        // ---- rebuild only when something changed
        if (_engine.Update())
        {
            var m = _engine.Mesh;
            var v = new Vector3[m.Positions.Count];
            var c = new Color32[m.Positions.Count];
            for (int i = 0; i < v.Length; i++)
            {
                v[i] = new Vector3((float)(m.Positions[i].X * 0.001), 0.01f + m.Layers[i] * 0.001f, (float)(m.Positions[i].Y * 0.001));
                var col = m.Colors[i]; c[i] = new Color32(col.R, col.G, col.B, col.A);
            }
            _mesh.Clear();
            _mesh.vertices = v; _mesh.colors32 = c;
            _mesh.SetTriangles(m.Indices, 0);
            _mesh.RecalculateBounds();

            var wheels = new[] { wheelFL, wheelFR, wheelRL, wheelRR };
            for (int i = 0; i < 4; i++)   // Unity yaw is clockwise from above -> + = right, same as the algorithm
                if (wheels[i]) wheels[i].localRotation = Quaternion.Euler(0, (float)_engine.Solution.Wheels[i].AngleDeg, 0) * _wheelBase[i];
        }

        // ---- drive along the exact Ackermann path
        if (drive != 0)
        {
            var s = _engine.Solution;
            float dist = drive * 2000f * Time.deltaTime;   // mm
            if (s.Straight) transform.Translate(new Vector3((float)s.Dir.X, 0, (float)s.Dir.Y) * dist * 0.001f, Space.Self);
            else
            {
                Vector3 icr = transform.TransformPoint(new Vector3((float)(s.Xc * 0.001), 0, (float)(s.Yc * 0.001)));
                transform.RotateAround(icr, Vector3.up, -(float)(AckermannMath.HeadingChange(s, dist) * AckermannMath.R2D));
            }
        }
    }
}
#endif
