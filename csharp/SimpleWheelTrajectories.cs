// SimpleWheelTrajectories.cs - the four wheel trajectories from a steering-wheel angle. Nothing else.
//
// Usage:
//     var t = new SimpleWheelTrajectories();
//     t.Wheelbase = 2500;                 // set any parameter, any time
//     t.Generate(steeringWheelAngle);     // fills the arrays below
//     for (int i = 0; i < t.FLx.Length; i++) { double x = t.FLx[i], y = t.FLy[i]; ... }
//
// Units: millimetres and degrees.
// Points: vehicle frame on the ground. x = right, y = forward, origin = middle of the rear axle.
// Model: at low speed the whole car turns about one point (the turn centre) on the rear-axle line,
//        so every wheel moves on a circle around that point.
using System;

public class SimpleWheelTrajectories
{
    // ---------------- parameters (change any of them, then call Generate again)
    public double Wheelbase = 2850;           // rear axle to front axle
    public double TrackFront = 1580;          // front wheel centre to wheel centre
    public double TrackRear = 1600;           // rear wheel centre to wheel centre
    public double SteeringRatio = 15;         // steering-wheel degrees per road-wheel degree
    public double MaxRoadWheelAngle = 38;     // steering lock (centre road-wheel angle)
    public bool PositiveIsLeft = false;       // true if +steering-wheel angle means a left turn (ISO 8855)
    public bool Reverse = false;              // true = draw the paths backwards (reversing)
    public double PathLength = 5000;          // how far each path goes (travel of the rear-axle middle)
    public double Step = 50;                  // distance between points

    // ---------------- results (filled by Generate)
    public double[] FLx, FLy, FRx, FRy, RLx, RLy, RRx, RRy;   // front-left, front-right, rear-left, rear-right
    public double RoadWheelAngle;             // centre road-wheel angle used (deg, + = right)
    public double FrontLeftAngle, FrontRightAngle;            // each front wheel's steer angle (deg, + = right)
    public double TurnCentreX;                // turn centre on the rear-axle line (mm); infinity when straight
    public double TurnRadius;                 // radius of the rear-axle middle (mm); infinity when straight

    public void Generate(double steeringWheelAngle)
    {
        // 1) steering-wheel angle -> road-wheel angle (+ = right)
        double delta = steeringWheelAngle / SteeringRatio;
        if (PositiveIsLeft) delta = -delta;
        delta = Math.Max(-MaxRoadWheelAngle, Math.Min(MaxRoadWheelAngle, delta));
        RoadWheelAngle = delta;

        int count = (int)Math.Ceiling(PathLength / Step) + 1;
        FLx = new double[count]; FLy = new double[count];
        FRx = new double[count]; FRy = new double[count];
        RLx = new double[count]; RLy = new double[count];
        RRx = new double[count]; RRy = new double[count];
        double direction = Reverse ? -1 : 1;

        // straight ahead: four straight lines
        if (Math.Abs(delta) < 1e-6)
        {
            TurnCentreX = double.PositiveInfinity; TurnRadius = double.PositiveInfinity;
            FrontLeftAngle = FrontRightAngle = 0;
            for (int i = 0; i < count; i++)
            {
                double d = direction * Math.Min(i * Step, PathLength);
                FLx[i] = -TrackFront / 2; FLy[i] = Wheelbase + d;
                FRx[i] = TrackFront / 2;  FRy[i] = Wheelbase + d;
                RLx[i] = -TrackRear / 2;  RLy[i] = d;
                RRx[i] = TrackRear / 2;   RRy[i] = d;
            }
            return;
        }

        // 2) turn centre: on the rear-axle line, wheelbase / tan(delta) to the side
        double rad = delta * Math.PI / 180.0;
        double cx = Wheelbase / Math.Tan(rad);          // + = right of the car, - = left
        TurnCentreX = cx;
        TurnRadius = Math.Abs(cx);

        // front wheel angles: each wheel points square to its own line to the turn centre
        FrontLeftAngle = Math.Atan(Wheelbase / (cx + TrackFront / 2)) * 180.0 / Math.PI;
        FrontRightAngle = Math.Atan(Wheelbase / (cx - TrackFront / 2)) * 180.0 / Math.PI;

        // 3) every wheel turns around (cx, 0): rotation = distance / radius
        //    right turn -> clockwise (negative angle), left turn -> counter-clockwise
        double spin = cx > 0 ? -1 : 1;
        for (int i = 0; i < count; i++)
        {
            double d = direction * Math.Min(i * Step, PathLength);
            double a = spin * d / TurnRadius;
            double c = Math.Cos(a), s = Math.Sin(a);
            Rotate(-TrackFront / 2, Wheelbase, cx, c, s, out FLx[i], out FLy[i]);
            Rotate(TrackFront / 2, Wheelbase, cx, c, s, out FRx[i], out FRy[i]);
            Rotate(-TrackRear / 2, 0, cx, c, s, out RLx[i], out RLy[i]);
            Rotate(TrackRear / 2, 0, cx, c, s, out RRx[i], out RRy[i]);
        }
    }

    // rotate point (x, y) around the turn centre (cx, 0) by the angle whose cos/sin are c/s
    static void Rotate(double x, double y, double cx, double c, double s, out double rx, out double ry)
    {
        double dx = x - cx;
        rx = cx + dx * c - y * s;
        ry = dx * s + y * c;
    }
}
