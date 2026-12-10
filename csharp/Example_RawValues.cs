// Example: use only the raw VALUES (polylines, points, angles) and draw them with your own code.
// No mesh / triangulation is used. Replace IMyCanvas with your engine's drawing calls.
//
// All coordinates are millimetres in the vehicle frame on the ground:
//   x = right, y = forward, origin = rear-axle centre. Convert to your screen / camera space yourself.
using System.Collections.Generic;
using AckermannSteeringLab;

public interface IMyCanvas
{
    void Polyline(IList<Vec2> pointsMm, double widthMm, Rgba color, bool dashed, double dashMm, double gapMm);
    void Band(IList<Vec2> edgeA, IList<Vec2> edgeB, Rgba color);   // filled area between two edges (tyre tracks)
    void Disc(Vec2 centreMm, double radiusMm, Rgba color);
    void Text(string text);
}

public sealed class RawValuesOverlay
{
    readonly AckermannGuidelineEngine _engine = new AckermannGuidelineEngine();
    public GuidelineParams Params => _engine.Params;     // tweak any field at runtime

    public RawValuesOverlay()
    {
        _engine.BuildMesh = false;                       // values only - no triangles are built

        var p = Params;                                  // generic example vehicle
        p.Wheelbase = 2500; p.TrackFront = 1470; p.TrackRear = 1450;
        p.OverhangFront = 750; p.OverhangRear = 650; p.BodyWidth = 1730;
        p.SteerInput = SteerInput.SteeringWheelAngle;
        p.SwaSign = SwaSign.PlusIsLeftISO8855;
        p.SteeringRatio = 15;
        p.ShowAvm = true; p.ShowStatic = true; p.ShowTyreTracks = false;
    }

    /// <summary>Option 1: draw every item with its own style (tube, static guidelines, bumper line, ...).</summary>
    public void DrawAllItems(IMyCanvas canvas, double steeringWheelDeg, bool reverse)
    {
        Params.SteeringWheelAngle = steeringWheelDeg;
        Params.AvmDirection = reverse ? AvmDirection.Backward : AvmDirection.Forward;
        _engine.Update();                                // cheap no-op when nothing changed

        foreach (DrawItem it in _engine.Items)           // already sorted in draw order (Layer)
        {
            switch (it.Kind)
            {
                case DrawKind.TyreTrack:
                    canvas.Band(it.Points, it.Points2, it.Color);
                    break;
                case DrawKind.TurnCentre:
                    canvas.Disc(it.Centre, it.RadiusMm, it.Color);
                    break;
                default:                                 // TubeOuter, TubeInner, TubeEnd, StaticSide, StaticMarker,
                                                         // StaticCrossLine, BumperLine, WheelCentrePath
                    canvas.Polyline(it.Points, it.WidthMm, it.Color, it.Dashed, it.DashMm, it.GapMm);
                    break;
            }
        }
    }

    /// <summary>Option 2: take just the driving-tube lines and style them yourself.</summary>
    public void DrawTubeOnly(IMyCanvas canvas, double steeringWheelDeg, bool reverse)
    {
        Params.SteeringWheelAngle = steeringWheelDeg;
        Params.AvmDirection = reverse ? AvmDirection.Backward : AvmDirection.Forward;
        _engine.Update();

        var blue = new Rgba(0x15, 0x65, 0xc0, 235);
        foreach (TubeResult t in _engine.Tubes)
        {
            canvas.Polyline(t.Outer, 100, blue, false, 0, 0);                         // front-wheel side line
            canvas.Polyline(t.Inner, 100, blue, false, 0, 0);                         // rear-wheel side line
            canvas.Polyline(new[] { t.EndA, t.EndB }, 25, blue, true, 60, 36);        // end line (final bumper)
        }

        // the numbers, e.g. for a HUD or logging
        var s = _engine.Solution;
        canvas.Text($"delta {s.SteerDeg:F2} deg | FL {s.Wheels[0].AngleDeg:F2} | FR {s.Wheels[1].AngleDeg:F2} | " +
                    $"R {(s.Straight ? "straight" : s.RRef.ToString("F0") + " mm")}");
    }

    /// <summary>Option 3: your own wheel trajectories in, tube lines out (no mesh).</summary>
    public static TubeResult TubeFromMyTrajectories(IList<Vec2> fl, IList<Vec2> fr, IList<Vec2> rl, IList<Vec2> rr)
    {
        var settings = new TrajectoryTubeSettings
        {
            VehicleWidth = 1730, Margin = 100,
            FrontBumperY = 2500 + 750, RearBumperY = -650,   // wheelbase + front overhang, -rear overhang
            TubeLength = 3000,
        };
        return TrajectoryGuidelines.BuildTube(fl, fr, rl, rr, settings);   // t.Outer, t.Inner, t.EndA, t.EndB
    }
}
