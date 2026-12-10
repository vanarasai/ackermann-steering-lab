// Example: using AckermannGuidelines.cs inside your own render loop.
// Replace IMyRenderer with your engine's API. Everything is tweakable at runtime by plain assignment.
using System;
using AckermannSteeringLab;

public interface IMyRenderer
{
    // Option A: upload triangles (vehicle frame, mm). Draw them in the vehicle's local space, in index order
    //           (painter's order is already sorted by layer), alpha blending on, back-face culling off.
    void UploadTriangles(float[] xyz, byte[] rgba, int[] indices);
    // Option B: draw polylines yourself (if your engine has a thick-line primitive).
    void DrawPolyline(Vec2[] pointsMm, Rgba color, double widthMm, bool dashed);
}

public sealed class GuidelineOverlay
{
    readonly AckermannGuidelineEngine _engine = new AckermannGuidelineEngine();
    public GuidelineParams Params => _engine.Params;   // expose to your debug UI / sliders
    public VehiclePose VehiclePose = new VehiclePose(0, 0, 0);       // world pose (mm, rad) if you also want to move the car

    public GuidelineOverlay()
    {
        // One-time setup (all of it can also be changed later, every frame if you like)
        var p = Params;
        p.Wheelbase = 2500; p.TrackFront = 1470; p.TrackRear = 1450;
        p.OverhangFront = 750; p.OverhangRear = 650; p.BodyWidth = 1730;
        p.SteerInput = SteerInput.SteeringWheelAngle;
        p.SwaSign = SwaSign.PlusIsLeftISO8855;          // CAN convention: + = left
        p.SteeringRatio = 15;
        p.ShowTyreTracks = false; p.ShowTurnCentre = false;
        p.ShowAvm = true; p.AvmDirection = AvmDirection.Forward;
        p.AvmVehicleWidth = 1800; p.TubeMargin = 100; p.TubeLength = 3000; p.TubeThickness = 80;
        p.ShowStatic = true; p.StaticLength = 2000; p.StaticMarks.Clear(); p.StaticMarks.AddRange(new double[] { 500, 1000, 2000 });

        // Optional: match measured wheel angles at full lock (sets AckermannPct, MaxSteer, SwaTable)
        // _engine.CalibrateFromLock(lockSwa: 540, innerDeg: 38, outerDeg: 32);
    }

    /// <summary>Call every frame.</summary>
    public void Tick(IMyRenderer r, double steeringWheelDeg, int gear /* +1 drive, -1 reverse */, double travelledMm)
    {
        // live inputs - just assign
        Params.SteeringWheelAngle = steeringWheelDeg;
        Params.AvmDirection = gear < 0 ? AvmDirection.Backward : AvmDirection.Forward;

        // rebuild only when something changed (steering, any tweak from your UI, ...)
        if (_engine.Update())
        {
            var m = _engine.Mesh;
            var xyz = new float[m.Positions.Count * 3];
            var rgba = new byte[m.Positions.Count * 4];
            for (int i = 0; i < m.Positions.Count; i++)
            {
                xyz[i * 3 + 0] = (float)m.Positions[i].X;           // lateral (mm)
                xyz[i * 3 + 1] = m.Layers[i] * 0.5f;                // tiny lift per layer (mm) to avoid z-fighting
                xyz[i * 3 + 2] = (float)m.Positions[i].Y;           // forward (mm)
                rgba[i * 4 + 0] = m.Colors[i].R; rgba[i * 4 + 1] = m.Colors[i].G;
                rgba[i * 4 + 2] = m.Colors[i].B; rgba[i * 4 + 3] = m.Colors[i].A;
            }
            r.UploadTriangles(xyz, rgba, m.Indices.ToArray());

            // Option B instead:
            // foreach (var it in _engine.Items) r.DrawPolyline(it.Points.ToArray(), it.Color, it.WidthMm, it.Dashed);
        }

        // optional: move the vehicle exactly along its Ackermann path
        if (travelledMm != 0) VehiclePose = _engine.Advance(VehiclePose, travelledMm);

        // read-outs for your HUD / logs
        var s = _engine.Solution;
        Console.WriteLine($"delta {s.SteerDeg:F2}°  FL {s.Wheels[0].AngleDeg:F2}°  FR {s.Wheels[1].AngleDeg:F2}°  R {s.RRef:F0} mm");
    }
}
