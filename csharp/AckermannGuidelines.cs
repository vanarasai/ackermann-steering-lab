// =====================================================================================================
//  AckermannGuidelines.cs  -  Ackermann steering + AVM guideline algorithm (runtime, engine independent)
//
//  One self-contained file, plain C# (System only): no Unity, no JSON, no editor code.
//  Same model as the Ackermann Steering Lab web page, Blender add-on and C++ export.
//
//  HOW TO USE (every frame, or whenever something changes):
//      var engine = new AckermannGuidelineEngine();
//      engine.Params.Wheelbase = 2500;                 // tweak ANY field at runtime, any time
//      engine.Params.SteeringWheelAngle = canSwa;      // e.g. live steering-wheel angle
//      if (engine.Update())                            // true = something changed, geometry was rebuilt
//          myRenderer.Upload(engine.Mesh);             // triangles (or draw engine.Items as polylines)
//
//  COORDINATES (output): vehicle frame on the ground, millimetres.
//      x = lateral (+ right), y = forward (+ front), origin = rear-axle centre.
//      Map to your engine, e.g. Unity: new Vector3(x * 0.001f, 0, y * 0.001f).
//  SIGNS: steer angles + = right, - = left (SwaSign lets the steering-wheel input use ISO 8855: + = left).
//  MODEL: low-speed rigid-body kinematics about one (bicycle-model) turn centre, no tyre slip.
// =====================================================================================================
using System;
using System.Collections.Generic;

namespace AckermannSteeringLab
{
    // ------------------------------------------------------------------------------------------------ types

    public enum WheelId { FL = 0, FR = 1, RL = 2, RR = 3 }
    public enum SteerInput { RoadWheelAngle, SteeringWheelAngle }
    public enum SwaSign { PlusIsRight, PlusIsLeftISO8855 }
    public enum AvmDirection { Forward, Backward, Both }
    public enum TubeShape { FromWheels, SweptEnvelope, BumperCorners }
    public enum DrawKind { TyreTrack, WheelCentrePath, TurnCentre, BumperLine, TubeOuter, TubeInner, TubeEnd, StaticSide, StaticMarker, StaticCrossLine }

    public struct Vec2
    {
        public double X, Y;
        public Vec2(double x, double y) { X = x; Y = y; }
        public override string ToString() => "(" + X.ToString("F1") + ", " + Y.ToString("F1") + ")";
    }

    public struct Rgba
    {
        public byte R, G, B, A;
        public Rgba(byte r, byte g, byte b, byte a = 255) { R = r; G = g; B = b; A = a; }
        public Rgba WithAlpha(byte a) => new Rgba(R, G, B, a);
    }

    /// <summary>Vehicle pose in your world (mm). Heading in radians, 0 = facing world +Y, counter-clockwise positive.</summary>
    public struct VehiclePose
    {
        public double X, Y, Heading;
        public VehiclePose(double x, double y, double heading) { X = x; Y = y; Heading = heading; }
    }

    // ------------------------------------------------------------------------------------------------ parameters

    /// <summary>
    /// Every tweakable variable. Change any field at runtime; the next engine.Update() rebuilds the guidelines.
    /// Lengths in mm, angles in degrees.
    /// </summary>
    public sealed class GuidelineParams
    {
        // vehicle
        public double Wheelbase = 2850, TrackFront = 1580, TrackRear = 1600;
        public double OverhangFront = 950, OverhangRear = 1050;     // axle to bumper
        public double BodyWidth = 1850, WheelDiameter = 680, TyreWidth = 225;

        // steering
        public SteerInput SteerInput = SteerInput.RoadWheelAngle;
        public double SteerAngle = 0;                 // centre road-wheel angle (deg, + right) when SteerInput = RoadWheelAngle
        public double SteeringWheelAngle = 0;         // deg, in SwaSign convention, when SteerInput = SteeringWheelAngle
        public SwaSign SwaSign = SwaSign.PlusIsRight;
        public double SteeringRatio = 15;             // used when SwaTable is empty: delta = SWA / ratio
        public List<Vec2> SwaTable = new List<Vec2>(); // optional lookup, X = |SWA| deg, Y = |centre road-wheel angle| deg
        public double MaxSteer = 38;                  // centre-angle lock (deg)
        public double AckermannPct = 100;             // 100 = true Ackermann, 0 = parallel
        public double RearSteerRatio = 0;             // rear angle = -ratio * front angle (+ counter-phase)

        // Ackermann guidelines
        public bool ShowTyreTracks = true, ShowCentrePaths = false, ShowTurnCentre = true;
        public double PathLength = 6000;              // length of tyre-track guides (rear-axle-centre travel)

        // AVM guidelines (camera overlay)
        public bool ShowAvm = true;
        public AvmDirection AvmDirection = AvmDirection.Forward;
        public double AvmVehicleWidth = 1850;         // width used for AVM lines (e.g. mirror to mirror)
        public bool ShowBumperLine = true;
        public bool ShowDrivingTube = true;
        public TubeShape TubeShape = TubeShape.FromWheels;   // FromWheels = outer line from the front wheel, inner from the rear wheel
        public double TubeMargin = 100, TubeLength = 3000, TubeThickness = 80;
        public bool ShowStatic = false;
        public double StaticMargin = 100, StaticLength = 2000, StaticThickness = 50, MarkerLength = 200;
        public List<double> StaticMarks = new List<double> { 500, 1000, 2000 };   // distances from bumper (mm)

        // drawing
        public int ArcSegments = 72;
        public Rgba TubeColor = new Rgba(0x15, 0x65, 0xc0, 235);
        public Rgba BumperColor = new Rgba(0xe8, 0x73, 0x1a, 200);
        public Rgba[] StaticColors = { new Rgba(0xe5, 0x39, 0x35, 235), new Rgba(0xf9, 0xa8, 0x25, 235), new Rgba(0x43, 0xa0, 0x47, 235) };
        public Rgba[] WheelColors = { new Rgba(0xe4, 0x57, 0x2e, 140), new Rgba(0x2e, 0x86, 0xab, 140), new Rgba(0x3d, 0x9a, 0x3f, 140), new Rgba(0x9c, 0x27, 0xb0, 140) };
        public Rgba TurnCentreColor = new Rgba(0x44, 0x72, 0xc4, 255);

        /// <summary>Hash of every field - the engine rebuilds only when this changes.</summary>
        public ulong ComputeHash()
        {
            var h = new Fnv();
            h.Add(Wheelbase); h.Add(TrackFront); h.Add(TrackRear); h.Add(OverhangFront); h.Add(OverhangRear);
            h.Add(BodyWidth); h.Add(WheelDiameter); h.Add(TyreWidth);
            h.Add((int)SteerInput); h.Add(SteerAngle); h.Add(SteeringWheelAngle); h.Add((int)SwaSign); h.Add(SteeringRatio);
            h.Add(SwaTable.Count); foreach (var p in SwaTable) { h.Add(p.X); h.Add(p.Y); }
            h.Add(MaxSteer); h.Add(AckermannPct); h.Add(RearSteerRatio);
            h.Add(ShowTyreTracks); h.Add(ShowCentrePaths); h.Add(ShowTurnCentre); h.Add(PathLength);
            h.Add(ShowAvm); h.Add((int)AvmDirection); h.Add(AvmVehicleWidth); h.Add(ShowBumperLine); h.Add(ShowDrivingTube);
            h.Add((int)TubeShape); h.Add(TubeMargin); h.Add(TubeLength); h.Add(TubeThickness);
            h.Add(ShowStatic); h.Add(StaticMargin); h.Add(StaticLength); h.Add(StaticThickness); h.Add(MarkerLength);
            h.Add(StaticMarks.Count); foreach (var m in StaticMarks) h.Add(m);
            h.Add(ArcSegments); h.Add(TubeColor); h.Add(BumperColor); h.Add(TurnCentreColor);
            foreach (var c in StaticColors) h.Add(c);
            foreach (var c in WheelColors) h.Add(c);
            return h.Value;
        }

        struct Fnv
        {
            ulong _v; bool _init;
            public ulong Value => _init ? _v : 14695981039346656037UL;
            void Mix(ulong x)
            {
                if (!_init) { _v = 14695981039346656037UL; _init = true; }
                for (int i = 0; i < 8; i++) { _v ^= (x >> (i * 8)) & 0xff; _v *= 1099511628211UL; }
            }
            public void Add(double d) => Mix((ulong)BitConverter.DoubleToInt64Bits(d));
            public void Add(int i) => Mix((ulong)(uint)i);
            public void Add(bool b) => Mix(b ? 1UL : 2UL);
            public void Add(Rgba c) => Mix(((ulong)c.R << 24) | ((ulong)c.G << 16) | ((ulong)c.B << 8) | c.A);
        }
    }

    // ------------------------------------------------------------------------------------------------ results

    public sealed class WheelState
    {
        public WheelId Id;
        public double X, Y;                 // wheel centre (mm)
        public double Angle, Ideal, Par;    // radians, + right. Ideal = true-Ackermann angle, Par = parallel (centre) angle
        public double Ax, Ay;               // axle unit vector (points right at 0 steer)
        public Vec2 EdgeA, EdgeB;           // tyre side edges (mm)
        public double Radius;               // wheel-centre path radius (mm), +inf when straight
        public bool Inner, Front;
        public double AngleDeg => Angle * AckermannMath.R2D;
        public double IdealDeg => Ideal * AckermannMath.R2D;
    }

    public sealed class Solution
    {
        public bool Straight;
        public double Xc = double.PositiveInfinity, Yc;      // turn centre (mm)
        public double D, Dr;                                  // centre front / rear steer (rad)
        public double RRef = double.PositiveInfinity;         // radius of the rear-axle centre (mm)
        public double OmegaSign;                              // -1 right turn, +1 left turn (CCW positive)
        public Vec2 Dir = new Vec2(0, 1);                     // travel direction when straight
        public readonly WheelState[] Wheels = new WheelState[4];
        public Vec2[] Corners = new Vec2[4];                  // body corners FL, FR, RL, RR (mm)
        public Vec2 OuterCorner, InnerPoint;
        public double KerbToKerb = double.PositiveInfinity, WallToWall = double.PositiveInfinity, SweptWidth, OffTracking;
        public double SteerDeg => D * AckermannMath.R2D;
    }

    public sealed class TubeResult
    {
        public int Direction;                                  // +1 forward, -1 backward
        public List<Vec2> Outer = new List<Vec2>(), Inner = new List<Vec2>();
        public Vec2 EndA, EndB;                                // final bumper position (end of tube)
        public double ROuter, RInner;                          // mm, +inf when straight
    }

    /// <summary>One thing to draw: a polyline (mm, vehicle frame) with style. TyreTrack is a filled ribbon between Points and Points2.</summary>
    public sealed class DrawItem
    {
        public DrawKind Kind;
        public int Wheel = -1;              // WheelId for wheel items, else -1
        public int Direction;               // +1 forward / -1 backward for AVM items
        public int Layer;                   // draw order (higher = on top)
        internal int Order;
        public Rgba Color;
        public double WidthMm;              // line thickness (0 for filled ribbons / discs)
        public bool Dashed; public double DashMm, GapMm;
        public List<Vec2> Points = new List<Vec2>();
        public List<Vec2> Points2;          // second edge for filled ribbons
        public Vec2 Centre; public double RadiusMm;   // TurnCentre disc
    }

    /// <summary>Triangle mesh in the vehicle frame (mm). Indices are clockwise seen from above (x right, y forward).</summary>
    public sealed class GuidelineMesh
    {
        public readonly List<Vec2> Positions = new List<Vec2>();
        public readonly List<Rgba> Colors = new List<Rgba>();
        public readonly List<int> Layers = new List<int>();   // per vertex, use as a small height / depth offset
        public readonly List<int> Indices = new List<int>();
        public void Clear() { Positions.Clear(); Colors.Clear(); Layers.Clear(); Indices.Clear(); }
    }

    // ------------------------------------------------------------------------------------------------ engine

    public sealed class AckermannGuidelineEngine
    {
        /// <summary>Tweak these at runtime.</summary>
        public GuidelineParams Params;
        public Solution Solution { get; private set; }
        public readonly List<TubeResult> Tubes = new List<TubeResult>();
        public readonly List<DrawItem> Items = new List<DrawItem>();
        public readonly GuidelineMesh Mesh = new GuidelineMesh();
        /// <summary>Build triangles in Update(). Turn off if you draw Items as lines yourself.</summary>
        public bool BuildMesh = true;

        ulong _hash; bool _built;

        public AckermannGuidelineEngine(GuidelineParams p = null) { Params = p ?? new GuidelineParams(); }

        /// <summary>Rebuild if any parameter changed. Returns true when Items / Mesh / Solution were rebuilt.</summary>
        public bool Update(bool force = false)
        {
            ulong h = Params.ComputeHash();
            if (!force && _built && h == _hash) return false;
            _hash = h; _built = true;
            Rebuild();
            return true;
        }

        /// <summary>Centre road-wheel angle (deg, + right, before the lock clamp) from the current input.</summary>
        public double InputSteerDeg()
        {
            var p = Params;
            return p.SteerInput == SteerInput.RoadWheelAngle ? p.SteerAngle
                 : AckermannMath.SwaToSteer(p.SteeringWheelAngle, p.SwaSign, p.SteeringRatio, p.SwaTable);
        }

        /// <summary>
        /// Fit AckermannPct and MaxSteer so the front wheels hit measured inner/outer angles at full lock,
        /// and set a linear steering-wheel table (0,0)-(lockSwa, lock). Uses Wheelbase and TrackFront.
        /// </summary>
        public bool CalibrateFromLock(double lockSwa, double innerDeg, double outerDeg)
        {
            var p = Params;
            if (!AckermannMath.CalibrateLock(p.Wheelbase, p.TrackFront, innerDeg, outerDeg, out var ack, out var lockDeg)) return false;
            p.AckermannPct = ack; p.MaxSteer = lockDeg; p.RearSteerRatio = 0;
            p.SwaTable = new List<Vec2> { new Vec2(0, 0), new Vec2(Math.Abs(lockSwa), lockDeg) };
            p.SteerInput = SteerInput.SteeringWheelAngle;
            return true;
        }

        /// <summary>Move a world pose along the current Ackermann path by distMm of rear-axle travel (negative = reverse).</summary>
        public VehiclePose Advance(VehiclePose pose, double distMm)
        {
            Update();                                  // make sure the path uses the latest parameters
            var s = Solution;
            double c = Math.Cos(pose.Heading), sn = Math.Sin(pose.Heading);
            if (s.Straight)
                return new VehiclePose(pose.X + (s.Dir.X * c - s.Dir.Y * sn) * distMm, pose.Y + (s.Dir.X * sn + s.Dir.Y * c) * distMm, pose.Heading);
            double wx = pose.X + s.Xc * c - s.Yc * sn, wy = pose.Y + s.Xc * sn + s.Yc * c;   // turn centre in world
            double a = AckermannMath.HeadingChange(s, distMm), ca = Math.Cos(a), sa = Math.Sin(a);
            double dx = pose.X - wx, dy = pose.Y - wy;
            return new VehiclePose(wx + dx * ca - dy * sa, wy + dx * sa + dy * ca, pose.Heading + a);
        }

        public VehicleGeometry Geometry()
        {
            var p = Params;
            return new VehicleGeometry
            {
                Wheelbase = p.Wheelbase, TrackFront = p.TrackFront, TrackRear = p.TrackRear,
                OverhangFront = p.OverhangFront, OverhangRear = p.OverhangRear, BodyWidth = p.BodyWidth,
                TyreWidth = p.TyreWidth, MaxSteer = p.MaxSteer, AckermannPct = p.AckermannPct, RearSteerRatio = p.RearSteerRatio,
            };
        }

        void Rebuild()
        {
            var p = Params;
            var g = Geometry();
            var s = AckermannMath.Solve(g, InputSteerDeg());
            Solution = s;
            Tubes.Clear(); Items.Clear();
            double S = Math.Max(p.Wheelbase, Math.Max(p.TrackFront, p.TrackRear));

            // Ackermann guides
            foreach (var w in s.Wheels)
            {
                var col = WheelColor((int)w.Id);
                if (p.ShowTyreTracks)
                    Items.Add(new DrawItem { Kind = DrawKind.TyreTrack, Wheel = (int)w.Id, Layer = 0, Color = col,
                        Points = AckermannMath.Trace(s, w.EdgeA, p.PathLength), Points2 = AckermannMath.Trace(s, w.EdgeB, p.PathLength) });
                if (p.ShowCentrePaths)
                    Items.Add(new DrawItem { Kind = DrawKind.WheelCentrePath, Wheel = (int)w.Id, Layer = 1, Color = col.WithAlpha(255),
                        WidthMm = S * 0.004, Dashed = true, DashMm = S * 0.03, GapMm = S * 0.018,
                        Points = AckermannMath.Trace(s, new Vec2(w.X, w.Y), p.PathLength) });
            }
            if (p.ShowTurnCentre && !s.Straight && s.RRef < 60 * S)
                Items.Add(new DrawItem { Kind = DrawKind.TurnCentre, Layer = 2, Color = p.TurnCentreColor, Centre = new Vec2(s.Xc, s.Yc), RadiusMm = S * 0.03 });

            // AVM overlay
            if (p.ShowAvm)
            {
                var a = new AvmSettings { VehicleWidth = p.AvmVehicleWidth, TubeMargin = p.TubeMargin, TubeLength = p.TubeLength,
                                          StaticMargin = p.StaticMargin, StaticLength = p.StaticLength, Shape = p.TubeShape };
                int[] dirs = p.AvmDirection == AvmDirection.Both ? new[] { 1, -1 } : p.AvmDirection == AvmDirection.Backward ? new[] { -1 } : new[] { 1 };
                foreach (int dir in dirs)
                {
                    double yB = dir > 0 ? p.Wheelbase + p.OverhangFront : -p.OverhangRear;
                    if (p.ShowBumperLine)
                    {
                        double ext = Math.Max(a.VehicleWidth / 2 + a.TubeMargin, a.VehicleWidth / 2 + a.StaticMargin) + 250;
                        Items.Add(new DrawItem { Kind = DrawKind.BumperLine, Direction = dir, Layer = 3, Color = p.BumperColor, WidthMm = 15,
                            Dashed = true, DashMm = 80, GapMm = 50, Points = { new Vec2(-ext, yB), new Vec2(ext, yB) } });
                    }
                    if (p.ShowStatic)
                        foreach (var seg in AckermannMath.StaticGuides(g, a, p.StaticMarks, p.MarkerLength, dir))
                        {
                            var col = StaticColor(seg.Zone);
                            Items.Add(new DrawItem
                            {
                                Kind = seg.IsCrossLine ? DrawKind.StaticCrossLine : seg.IsMarker ? DrawKind.StaticMarker : DrawKind.StaticSide,
                                Direction = dir, Layer = 4, Color = seg.IsCrossLine ? col.WithAlpha((byte)(col.A * 0.6)) : col,
                                WidthMm = seg.IsCrossLine ? Math.Max(5, p.StaticThickness * 0.2) : p.StaticThickness,
                                Points = { seg.A, seg.B },
                            });
                        }
                    if (p.ShowDrivingTube)
                    {
                        var t = AckermannMath.Tube(g, a, s, dir, p.ArcSegments);
                        Tubes.Add(t);
                        Items.Add(new DrawItem { Kind = DrawKind.TubeOuter, Direction = dir, Layer = 5, Color = p.TubeColor, WidthMm = p.TubeThickness, Points = t.Outer });
                        Items.Add(new DrawItem { Kind = DrawKind.TubeInner, Direction = dir, Layer = 5, Color = p.TubeColor, WidthMm = p.TubeThickness, Points = t.Inner });
                        Items.Add(new DrawItem { Kind = DrawKind.TubeEnd, Direction = dir, Layer = 5, Color = p.TubeColor.WithAlpha((byte)(p.TubeColor.A / 2)),
                            WidthMm = Math.Max(10, p.TubeThickness * 0.25), Dashed = true, DashMm = 60, GapMm = 36, Points = { t.EndA, t.EndB } });
                    }
                }
            }

            // stable sort by layer (keeps insertion order inside a layer, so alpha overlaps never flicker)
            for (int i = 0; i < Items.Count; i++) Items[i].Order = i;
            Items.Sort((x, y) => x.Layer != y.Layer ? x.Layer.CompareTo(y.Layer) : x.Order.CompareTo(y.Order));
            if (BuildMesh) MeshBuilder.Build(Items, Mesh);
        }

        Rgba WheelColor(int i) => Params.WheelColors != null && Params.WheelColors.Length > i ? Params.WheelColors[i] : new Rgba(128, 128, 128, 140);
        Rgba StaticColor(int zone)
        {
            var c = Params.StaticColors;
            return c != null && c.Length > 0 ? c[Math.Min(zone, c.Length - 1)] : new Rgba(0x43, 0xa0, 0x47);
        }
    }

    // ------------------------------------------------------------------------------------------------ triangulation

    /// <summary>Turns DrawItems into triangles: thick lines -> quads strips, dashes split, tyre tracks -> filled ribbons, discs -> fans.</summary>
    public static class MeshBuilder
    {
        public static void Build(IList<DrawItem> items, GuidelineMesh m)
        {
            m.Clear();
            foreach (var it in items)
            {
                if (it.Kind == DrawKind.TurnCentre) { Disc(m, it.Centre, it.RadiusMm, it.Color, it.Layer); continue; }
                if (it.Points2 != null) { Ribbon(m, it.Points, it.Points2, it.Color, it.Layer); continue; }
                if (it.Points.Count < 2 || it.WidthMm <= 0) continue;
                if (it.Dashed) foreach (var d in Dashes(it.Points, it.DashMm, it.GapMm)) Thick(m, d, it.WidthMm, it.Color, it.Layer);
                else Thick(m, it.Points, it.WidthMm, it.Color, it.Layer);
            }
        }

        public static void Ribbon(GuidelineMesh m, IList<Vec2> a, IList<Vec2> b, Rgba col, int layer)
        {
            int start = m.Positions.Count, n = Math.Min(a.Count, b.Count);
            for (int i = 0; i < n; i++)
            {
                m.Positions.Add(a[i]); m.Positions.Add(b[i]);
                m.Colors.Add(col); m.Colors.Add(col); m.Layers.Add(layer); m.Layers.Add(layer);
            }
            for (int i = 0; i < n - 1; i++)
            {
                int k = start + 2 * i;
                m.Indices.Add(k); m.Indices.Add(k + 2); m.Indices.Add(k + 1);
                m.Indices.Add(k + 1); m.Indices.Add(k + 2); m.Indices.Add(k + 3);
            }
        }

        /// <summary>Polyline offset sideways by off mm (+ = right of travel direction).</summary>
        public static List<Vec2> Offset(IList<Vec2> pts, double off)
        {
            var o = new List<Vec2>(pts.Count);
            for (int i = 0; i < pts.Count; i++)
            {
                Vec2 a = pts[Math.Max(0, i - 1)], b = pts[Math.Min(pts.Count - 1, i + 1)];
                double dx = b.X - a.X, dy = b.Y - a.Y, n = Math.Sqrt(dx * dx + dy * dy);
                if (n < 1e-12) n = 1;
                o.Add(new Vec2(pts[i].X + dy / n * off, pts[i].Y - dx / n * off));
            }
            return o;
        }

        public static void Thick(GuidelineMesh m, IList<Vec2> pts, double width, Rgba col, int layer)
            => Ribbon(m, Offset(pts, -width / 2), Offset(pts, width / 2), col, layer);

        public static List<List<Vec2>> Dashes(IList<Vec2> pts, double dash, double gap)
        {
            var outp = new List<List<Vec2>>();
            if (dash <= 0) { outp.Add(new List<Vec2>(pts)); return outp; }
            double left = dash; bool on = true;
            var cur = new List<Vec2> { pts[0] };
            for (int i = 0; i < pts.Count - 1; i++)
            {
                Vec2 p0 = pts[i], p1 = pts[i + 1];
                double seg = Math.Sqrt((p1.X - p0.X) * (p1.X - p0.X) + (p1.Y - p0.Y) * (p1.Y - p0.Y)), t = 0;
                while (seg - t > left)
                {
                    t += left;
                    var p = new Vec2(p0.X + (p1.X - p0.X) * t / seg, p0.Y + (p1.Y - p0.Y) * t / seg);
                    if (on) { cur.Add(p); outp.Add(cur); }
                    cur = new List<Vec2> { p };
                    on = !on; left = on ? dash : gap;
                }
                left -= seg - t;
                if (on) cur.Add(p1);
            }
            if (on && cur.Count > 1) outp.Add(cur);
            return outp;
        }

        public static void Disc(GuidelineMesh m, Vec2 c, double r, Rgba col, int layer, int n = 32)
        {
            int start = m.Positions.Count;
            m.Positions.Add(c); m.Colors.Add(col); m.Layers.Add(layer);
            for (int i = 0; i < n; i++)
            {
                double a = 2 * Math.PI * i / n;
                m.Positions.Add(new Vec2(c.X + r * Math.Cos(a), c.Y + r * Math.Sin(a))); m.Colors.Add(col); m.Layers.Add(layer);
            }
            for (int i = 0; i < n; i++) { m.Indices.Add(start); m.Indices.Add(start + 1 + (i + 1) % n); m.Indices.Add(start + 1 + i); }
        }
    }

    // ------------------------------------------------------------------------------------------------ math

    public struct VehicleGeometry
    {
        public double Wheelbase, TrackFront, TrackRear, OverhangFront, OverhangRear, BodyWidth, TyreWidth;
        public double MaxSteer, AckermannPct, RearSteerRatio;
    }

    public struct AvmSettings
    {
        public double VehicleWidth, TubeMargin, TubeLength, StaticMargin, StaticLength;
        public TubeShape Shape;
    }

    public struct StaticSegment
    {
        public Vec2 A, B; public int Zone;           // zone 0 = first colour (red), 1 = yellow, 2+ = green
        public bool IsMarker, IsCrossLine;
    }

    public static class AckermannMath
    {
        public const double D2R = Math.PI / 180.0, R2D = 180.0 / Math.PI;

        static double Clamp(double v, double lo, double hi) => v < lo ? lo : (v > hi ? hi : v);
        static double Hyp(double x, double y) => Math.Sqrt(x * x + y * y);

        /// <summary>Turn centre and per-wheel angles for a centre steer angle (deg, + right). Clamped to MaxSteer.</summary>
        public static Solution Solve(VehicleGeometry g, double steerDeg)
        {
            var s = new Solution();
            double L = g.Wheelbase;
            double d = Clamp(steerDeg, -g.MaxSteer, g.MaxSteer) * D2R;      // bicycle-model front angle
            double dr = -g.RearSteerRatio * d;                                // bicycle-model rear angle
            double denom = Math.Tan(d) - Math.Tan(dr);
            s.Straight = Math.Abs(denom) < 1e-6;
            s.D = d; s.Dr = dr;
            double xc = double.PositiveInfinity, yc = 0;
            if (!s.Straight) { xc = L / denom; yc = -xc * Math.Tan(dr); }   // turn centre (ICR)
            s.Xc = xc; s.Yc = yc;
            double A = g.AckermannPct / 100.0, hw = g.TyreWidth / 2;
            bool right = s.Straight || xc > 0;
            double[] wx = { -g.TrackFront / 2, g.TrackFront / 2, -g.TrackRear / 2, g.TrackRear / 2 };
            double[] wy = { L, L, 0, 0 };
            double maxTyre = 0;
            for (int i = 0; i < 4; i++)
            {
                double x = wx[i], y = wy[i], par = i < 2 ? d : dr;
                var w = new WheelState { Id = (WheelId)i, X = x, Y = y, Par = par, Front = i < 2 };
                w.Ideal = s.Straight ? par : Math.Atan((y - yc) / (xc - x));   // wheel perpendicular to its radius
                w.Angle = par + A * (w.Ideal - par);                            // Ackermann % blend
                w.Ax = Math.Cos(w.Angle); w.Ay = -Math.Sin(w.Angle);
                w.EdgeA = new Vec2(x - w.Ax * hw, y - w.Ay * hw);
                w.EdgeB = new Vec2(x + w.Ax * hw, y + w.Ay * hw);
                w.Radius = s.Straight ? double.PositiveInfinity : Hyp(x - xc, y - yc);
                w.Inner = right ? x > 0 : x < 0;
                if (!s.Straight) maxTyre = Math.Max(maxTyre, Math.Max(Hyp(w.EdgeA.X - xc, w.EdgeA.Y - yc), Hyp(w.EdgeB.X - xc, w.EdgeB.Y - yc)));
                s.Wheels[i] = w;
            }
            double B = g.BodyWidth, yMin = -g.OverhangRear, yMax = L + g.OverhangFront;
            s.Corners = new[] { new Vec2(-B / 2, yMax), new Vec2(B / 2, yMax), new Vec2(-B / 2, yMin), new Vec2(B / 2, yMin) };
            if (s.Straight)
            {
                double h = Math.Abs(d) > 1e-9 ? d : 0;                       // crab (all-wheel parallel) or straight
                s.Dir = new Vec2(Math.Sin(h), Math.Cos(h));
                s.SweptWidth = B;
                return s;
            }
            s.OmegaSign = xc > 0 ? -1 : 1;
            s.RRef = Hyp(xc, yc);
            double maxCorner = 0;
            foreach (var c in s.Corners) { double r = Hyp(c.X - xc, c.Y - yc); if (r > maxCorner) { maxCorner = r; s.OuterCorner = c; } }
            s.InnerPoint = new Vec2(Clamp(xc, -B / 2, B / 2), Clamp(yc, yMin, yMax));
            s.KerbToKerb = 2 * maxTyre;
            s.WallToWall = 2 * maxCorner;
            s.SweptWidth = maxCorner - Hyp(xc - s.InnerPoint.X, yc - s.InnerPoint.Y);
            s.OffTracking = Hyp(xc, L - yc) - Hyp(xc, yc);
            return s;
        }

        /// <summary>Where body point p is after the rear-axle centre travels dist mm (negative = reversing).</summary>
        public static Vec2 MovePoint(Solution s, Vec2 p, double dist)
        {
            if (s.Straight) return new Vec2(p.X + s.Dir.X * dist, p.Y + s.Dir.Y * dist);
            double a = s.OmegaSign * dist / s.RRef, c = Math.Cos(a), sn = Math.Sin(a);
            double dx = p.X - s.Xc, dy = p.Y - s.Yc;
            return new Vec2(s.Xc + dx * c - dy * sn, s.Yc + dx * sn + dy * c);
        }

        /// <summary>Heading change (rad, CCW positive) after the rear-axle centre travels dist mm.</summary>
        public static double HeadingChange(Solution s, double dist) => s.Straight ? 0 : s.OmegaSign * dist / s.RRef;

        public static List<Vec2> Trace(Solution s, Vec2 p, double length, int segments = 0)
        {
            int n = segments > 0 ? segments : (s.Straight ? 2 : (int)Clamp(Math.Ceiling(Math.Abs(length) / s.RRef * 60), 24, 720));
            var pts = new List<Vec2>(n + 1);
            for (int i = 0; i <= n; i++) pts.Add(MovePoint(s, p, length * i / n));
            return pts;
        }

        /// <summary>Steering-wheel angle -> centre road-wheel angle (deg, + right). Table X = |SWA|, Y = |delta|, linear between points.</summary>
        public static double SwaToSteer(double swa, SwaSign sign, double steeringRatio, IList<Vec2> table)
        {
            double a = Math.Abs(swa), d;
            if (table == null || table.Count < 2) d = a / steeringRatio;
            else
            {
                var t = new List<Vec2>(table);
                if (!t.Exists(q => q.X == 0)) t.Add(new Vec2(0, 0));
                t.Sort((p, q) => p.X.CompareTo(q.X));
                int i = 1;
                while (i < t.Count - 1 && t[i].X < a) i++;
                Vec2 p0 = t[i - 1], p1 = t[i];
                d = p1.X == p0.X ? p1.Y : p0.Y + (p1.Y - p0.Y) * (a - p0.X) / (p1.X - p0.X);
            }
            return (sign == SwaSign.PlusIsLeftISO8855 ? -1 : 1) * Math.Sign(swa) * d;
        }

        /// <summary>Ackermann % and centre lock angle that reproduce measured inner/outer front-wheel angles at lock.</summary>
        public static bool CalibrateLock(double wheelbase, double trackFront, double innerDeg, double outerDeg, out double ackermannPct, out double lockDeg)
        {
            double L = wheelbase, T = trackFront, inn = Math.Abs(innerDeg) * D2R, outA = Math.Abs(outerDeg) * D2R;
            double bestErr = double.MaxValue; ackermannPct = 100; lockDeg = 0;
            for (int i = 1; i < 89000; i++)
            {
                double d = i / 1000.0 * D2R, xc = L / Math.Tan(d);
                if (xc <= T / 2) break;
                double ii = Math.Atan(L / (xc - T / 2)), oo = Math.Atan(L / (xc + T / 2));
                double A = (inn - outA) / (ii - oo);
                double err = Math.Abs(d + A * ((ii + oo) / 2 - d) - (inn + outA) / 2);
                if (err < bestErr) { bestErr = err; ackermannPct = A * 100; lockDeg = d * R2D; }
            }
            return lockDeg > 0;
        }

        /// <summary>
        /// Driving tube for one direction (+1 forward from the front bumper, -1 backward from the rear bumper).
        /// FromWheels (default): outer edge starts at the front wheel (front axle), inner edge at the rear wheel (rear axle),
        /// both at vehicle width + margin. SweptEnvelope: outer edge = outermost body corner, inner edge = body point nearest
        /// the turn centre. BumperCorners: the two widened bumper corners.
        /// Both edges end exactly at the bumper corners at the final pose (bumper centre has travelled TubeLength), so the
        /// tube end is always AvmVehicleWidth + 2*TubeMargin wide. A point on the bumper rotates with the car; a point behind
        /// the bumper (rear wheel, or front wheel when reversing) follows its own path and eases out to the corner (EdgeToCorner).
        /// </summary>
        public static TubeResult Tube(VehicleGeometry g, AvmSettings a, Solution s, int dir, int segments = 72)
        {
            var t = new TubeResult { Direction = dir };
            double hw = a.VehicleWidth / 2 + a.TubeMargin;
            double yMin = -g.OverhangRear, yMax = g.Wheelbase + g.OverhangFront, yB = dir > 0 ? yMax : yMin;
            var bl = new Vec2(-hw, yB); var br = new Vec2(hw, yB);
            if (s.Straight)
            {
                double dl = dir * a.TubeLength;
                t.Outer = Trace(s, bl, dl, segments); t.Inner = Trace(s, br, dl, segments);
                t.EndA = MovePoint(s, bl, dl); t.EndB = MovePoint(s, br, dl);
                t.ROuter = t.RInner = double.PositiveInfinity;
                return t;
            }
            Func<Vec2, double> R = c => Hyp(c.X - s.Xc, c.Y - s.Yc);
            // the tube ends on the bumper line at the final pose (bumper centre has travelled TubeLength)
            double dEnd = dir * a.TubeLength * s.RRef / Math.Max(1e-6, Hyp(s.Xc, yB - s.Yc));
            double tCar = Math.Abs(dEnd) / s.RRef;                     // rotation of the car (rad)
            double alpha = s.OmegaSign * dEnd / s.RRef;                // signed rotation, CCW positive
            Vec2 b0 = MovePoint(s, new Vec2(0, yB), dEnd);
            Vec2 nrm = new Vec2(-Math.Sin(alpha) * dir, Math.Cos(alpha) * dir);   // normal of the final bumper line, pointing in travel direction
            Vec2 outer, inner;
            if (a.Shape == TubeShape.BumperCorners)
            {
                outer = R(bl) > R(br) ? bl : br; inner = R(bl) > R(br) ? br : bl;
            }
            else if (a.Shape == TubeShape.FromWheels)
            {
                double so = s.Xc > 0 ? -1 : 1;                          // outer side = away from the turn centre
                outer = new Vec2(so * hw, g.Wheelbase);                 // front axle, outer side (vehicle width + margin)
                inner = new Vec2(-so * hw, 0);                          // rear axle, inner side
            }
            else
            {
                var cand = new[] { new Vec2(-hw, yMax), new Vec2(hw, yMax), new Vec2(-hw, yMin), new Vec2(hw, yMin) };
                outer = cand[0];
                foreach (var c in cand) if (R(c) > R(outer)) outer = c;
                inner = new Vec2(Clamp(s.Xc, -hw, hw), Clamp(s.Yc, yMin, yMax));   // body point nearest the turn centre
            }
            // Every edge ends exactly at its own side's bumper corner at the final pose, so the two curve ends are always
            // AvmVehicleWidth + 2*TubeMargin apart. A point on the bumper simply rotates with the car; a point behind it
            // (wheel) follows its own path and eases smoothly out to that corner.
            t.Outer = EdgeToCorner(s, outer, new Vec2(outer.X < 0 ? -hw : hw, yB), dir, dEnd, segments);
            t.Inner = EdgeToCorner(s, inner, new Vec2(inner.X < 0 ? -hw : hw, yB), dir, dEnd, segments);
            Vec2 eo = t.Outer[t.Outer.Count - 1], ei = t.Inner[t.Inner.Count - 1];
            if (eo.X <= ei.X) { t.EndA = eo; t.EndB = ei; } else { t.EndA = ei; t.EndB = eo; }
            t.ROuter = R(outer); t.RInner = R(inner);
            return t;
        }

        /// <summary>
        /// Smooth edge from body point p to the final position of bumper corner `corner` (after the car moved dEnd).
        /// Polar about the turn centre: the angle advances uniformly, the radius eases (smoothstep) from |p| to |corner|,
        /// so the edge starts tangent to p's own path and arrives tangent to the corner's path. If p is the corner itself
        /// this is exactly the corner's arc.
        /// </summary>
        public static List<Vec2> EdgeToCorner(Solution s, Vec2 p, Vec2 corner, int dir, double dEnd, int segments)
        {
            Vec2 e = MovePoint(s, corner, dEnd);
            double r0 = Hyp(p.X - s.Xc, p.Y - s.Yc), r1 = Hyp(e.X - s.Xc, e.Y - s.Yc);
            double phi0 = Math.Atan2(p.Y - s.Yc, p.X - s.Xc), phiE = Math.Atan2(e.Y - s.Yc, e.X - s.Xc), w = s.OmegaSign * dir;
            double sweep = (phiE - phi0) * w;                    // rotation in the travel direction, 0..2pi
            while (sweep < 0) sweep += 2 * Math.PI;
            while (sweep >= 2 * Math.PI) sweep -= 2 * Math.PI;
            int n = Math.Max(2, segments);
            var pts = new List<Vec2>(n + 1);
            for (int i = 0; i <= n; i++)
            {
                double u = (double)i / n, k = u * u * (3 - 2 * u);
                double ang = phi0 + w * sweep * u, r = r0 + (r1 - r0) * k;
                pts.Add(new Vec2(s.Xc + r * Math.Cos(ang), s.Yc + r * Math.Sin(ang)));
            }
            pts[n] = e;
            return pts;
        }

        /// <summary>
        /// Smooth arc of body point p about the turn centre in the travel direction.
        /// tFixed >= 0: rotate exactly that much (points on the bumper rotate with the car).
        /// tFixed &lt; 0: continue until the point reaches the final bumper line (point b0, normal nrm), or stop where the arc turns
        /// away from it, after maxArc mm of travel along its own path, or at rotation tMax (if >= 0) - whichever comes first.
        /// </summary>
        public static List<Vec2> ArcToLine(Solution s, Vec2 p, int dir, double tFixed, Vec2 b0, Vec2 nrm, int segments, double maxArc, double tMax = -1)
        {
            double r = Hyp(p.X - s.Xc, p.Y - s.Yc), phi0 = Math.Atan2(p.Y - s.Yc, p.X - s.Xc), w = s.OmegaSign * dir;
            double tEnd = Math.PI;
            if (tFixed >= 0) tEnd = tFixed;
            else
            {
                Func<double, double> f = t => { double ang = phi0 + w * t; return (s.Xc + r * Math.Cos(ang) - b0.X) * nrm.X + (s.Yc + r * Math.Sin(ang) - b0.Y) * nrm.Y; };
                Func<double, double> df = t => { double ang = phi0 + w * t; return w * r * (-Math.Sin(ang) * nrm.X + Math.Cos(ang) * nrm.Y); };
                double step = Math.PI / 720, prev = f(0);
                int d0s = Math.Sign(df(0));
                for (double t = step; t <= 2 * Math.PI; t += step)
                {
                    double v = f(t);
                    if (v == 0 || Math.Sign(v) != Math.Sign(prev)) { tEnd = t - step + step * prev / (prev - v); break; }   // reached the final bumper line
                    double d = df(t);
                    if (d0s != 0 && Math.Sign(d) != d0s) { double dp = df(t - step); tEnd = t - step + step * dp / (dp - d); break; }   // turns away
                    prev = v;
                }
                if (maxArc > 0 && r > 1e-9) tEnd = Math.Min(tEnd, maxArc / r);
                if (tMax >= 0) tEnd = Math.Min(tEnd, tMax);
            }
            int n = Math.Max(2, segments);
            var pts = new List<Vec2>(n + 1);
            for (int i = 0; i <= n; i++)
            {
                double ang = phi0 + w * tEnd * i / n;
                pts.Add(new Vec2(s.Xc + r * Math.Cos(ang), s.Yc + r * Math.Sin(ang)));
            }
            return pts;
        }

        /// <summary>Static straight guidelines from the bumper: coloured side zones split at the marks, cross lines and inward markers.</summary>
        public static List<StaticSegment> StaticGuides(VehicleGeometry g, AvmSettings a, IList<double> marks, double markerLength, int dir)
        {
            var segs = new List<StaticSegment>();
            double hw = a.VehicleWidth / 2 + a.StaticMargin;
            double yB = dir > 0 ? g.Wheelbase + g.OverhangFront : -g.OverhangRear;
            var m = new List<double>();
            if (marks != null) foreach (var v in marks) if (v > 0 && v <= a.StaticLength + 1e-9) m.Add(v);
            m.Sort();
            var ends = new List<double>(m);
            if (ends.Count == 0 || ends[ends.Count - 1] < a.StaticLength - 1e-9) ends.Add(a.StaticLength);
            double prev = 0;
            for (int i = 0; i < ends.Count; i++)
            {
                segs.Add(new StaticSegment { A = new Vec2(-hw, yB + dir * prev), B = new Vec2(-hw, yB + dir * ends[i]), Zone = i });
                segs.Add(new StaticSegment { A = new Vec2(hw, yB + dir * prev), B = new Vec2(hw, yB + dir * ends[i]), Zone = i });
                prev = ends[i];
            }
            for (int i = 0; i < m.Count; i++)
            {
                double y = yB + dir * m[i];
                segs.Add(new StaticSegment { A = new Vec2(-hw, y), B = new Vec2(hw, y), Zone = i, IsCrossLine = true });
                segs.Add(new StaticSegment { A = new Vec2(-hw, y), B = new Vec2(-hw + markerLength, y), Zone = i, IsMarker = true });
                segs.Add(new StaticSegment { A = new Vec2(hw, y), B = new Vec2(hw - markerLength, y), Zone = i, IsMarker = true });
            }
            return segs;
        }
    }
    // ------------------------------------------------------------------------------------------------ your own trajectories

    /// <summary>Settings for building the AVM driving tube from your own wheel trajectories. Lengths in mm.</summary>
    public sealed class TrajectoryTubeSettings
    {
        public double VehicleWidth = 1850, Margin = 100;           // tube width = VehicleWidth + 2 * Margin
        public double FrontBumperY = 3800, RearBumperY = -1050;    // bumper lines in the vehicle frame (origin = rear-axle centre)
        public double TubeLength = 3000;                           // distance travelled by the bumper centre
        public double Thickness = 80;
        public Rgba Color = new Rgba(0x15, 0x65, 0xc0, 235);
        public bool DrawEndLine = true;
        public int Layer = 5;
        public double StraightThresholdDeg = 0.05;                 // heading change below this = driving straight
    }

    /// <summary>
    /// Build the AVM driving tube from wheel trajectories that YOU compute (any vehicle model, any steering function).
    ///
    /// Input: one polyline per wheel - FL, FR, RL, RR - in the vehicle frame at the current pose
    /// (mm, x = right, y = forward, origin = rear-axle centre). Index i in every list must be the SAME instant
    /// (sample all four wheels together). Start at the current position; make them longer than the tube so the
    /// end can be found. Forward or reverse is read from the points.
    ///
    /// How it works:
    ///  1) car pose at every sample: rear-axle middle + heading (rear-axle middle -> front-axle middle);
    ///  2) the sample where the leading bumper centre has travelled TubeLength -> final bumper corners;
    ///  3) outer line = path of the body point beside the outer front wheel, inner line = path of the body point beside
    ///     the inner rear wheel, both at VehicleWidth/2 + Margin from the centreline (straight: both start at the
    ///     bumper line). Each line follows its point's path and eases smoothly into its final bumper corner,
    ///     so the two lines always end exactly VehicleWidth + 2*Margin apart.
    /// </summary>
    public static class TrajectoryGuidelines
    {
        public static TubeResult BuildFromTrajectories(IList<Vec2> fl, IList<Vec2> fr, IList<Vec2> rl, IList<Vec2> rr,
                                                       TrajectoryTubeSettings s, GuidelineMesh mesh)
        {
            var t = BuildTube(fl, fr, rl, rr, s);
            AddToMesh(t, s, mesh);
            return t;
        }

        struct Pose2 { public Vec2 O, U; }   // O = rear-axle middle, U = unit heading (forward)

        public static TubeResult BuildTube(IList<Vec2> fl, IList<Vec2> fr, IList<Vec2> rl, IList<Vec2> rr, TrajectoryTubeSettings s)
        {
            int n = Math.Min(Math.Min(fl.Count, fr.Count), Math.Min(rl.Count, rr.Count));
            if (n < 2) throw new ArgumentException("each wheel trajectory needs at least 2 points (same count, same instants)");

            // 1) pose at every sample
            var pose = new Pose2[n];
            double wheelbase = 0;
            for (int i = 0; i < n; i++)
            {
                var o = Mid(rl[i], rr[i]); var f = Mid(fl[i], fr[i]);
                double dx = f.X - o.X, dy = f.Y - o.Y, len = Math.Sqrt(dx * dx + dy * dy);
                if (i == 0) wheelbase = len;
                pose[i] = new Pose2 { O = o, U = len < 1e-9 ? new Vec2(0, 1) : new Vec2(dx / len, dy / len) };
            }
            int travel = Dot(Sub(pose[1].O, pose[0].O), pose[0].U) + Dot(Sub(Mid(fl[1], fr[1]), Mid(fl[0], fr[0])), pose[0].U) >= 0 ? 1 : -1;
            double turn = 0;
            for (int i = 1; i < n; i++) turn += Math.Atan2(Cross(pose[i - 1].U, pose[i].U), Dot(pose[i - 1].U, pose[i].U));
            double hw = s.VehicleWidth / 2 + s.Margin;
            double yB = travel > 0 ? s.FrontBumperY : s.RearBumperY;

            // 2) sample (fractional) where the bumper centre has travelled TubeLength -> final pose
            double acc = 0, k = n - 1;
            Vec2 prevB = World(pose[0], 0, yB);
            for (int i = 1; i < n; i++)
            {
                Vec2 bc = World(pose[i], 0, yB);
                double seg = Dist(prevB, bc);
                if (acc + seg >= s.TubeLength && seg > 0) { k = i - 1 + (s.TubeLength - acc) / seg; break; }
                acc += seg; prevB = bc;
            }
            var fin = PoseAt(pose, k);

            // 3) which body points start the two lines
            double outerX, innerX, outerY, innerY;
            if (Math.Abs(turn) < s.StraightThresholdDeg * AckermannMath.D2R)
            {
                outerX = -hw; innerX = hw; outerY = innerY = yB;      // straight: both lines start at the bumper line
            }
            else
            {
                bool centreLeft = turn * travel > 0;                  // CCW forward / CW reversing = turn centre on the left
                outerX = centreLeft ? hw : -hw; innerX = -outerX;
                outerY = wheelbase;                                   // beside the outer front wheel
                innerY = 0;                                           // beside the inner rear wheel
            }
            var t = new TubeResult { Direction = travel, ROuter = double.NaN, RInner = double.NaN };
            t.Outer = Line(pose, outerX, outerY, World(fin, outerX, yB));
            t.Inner = Line(pose, innerX, innerY, World(fin, innerX, yB));
            Vec2 eo = t.Outer[t.Outer.Count - 1], ei = t.Inner[t.Inner.Count - 1];
            if (eo.X <= ei.X) { t.EndA = eo; t.EndB = ei; } else { t.EndA = ei; t.EndB = eo; }
            return t;
        }

        /// <summary>Path of body point (bx, by) over the samples, up to where it first comes closest to `end`, then pushed
        /// sideways (along its own normal, smoothstep over how much it has turned) so it finishes exactly at `end`.</summary>
        static List<Vec2> Line(Pose2[] pose, double bx, double by, Vec2 end)
        {
            var pts = new List<Vec2>(pose.Length);
            int best = 0; double bestD = double.MaxValue;
            for (int i = 0; i < pose.Length; i++)
            {
                var q = World(pose[i], bx, by);
                pts.Add(q);
                double d = Dist(q, end);
                if (d < bestD) { bestD = d; best = i; }
                else if (d > bestD * 1.5 + 50) break;              // first approach only (long paths may loop back)
            }
            if (best < 1) best = Math.Min(1, pose.Length - 1);
            pts.RemoveRange(best + 1, pts.Count - best - 1);
            int m = pts.Count;
            // Sideways ease: at the closest approach the gap to `end` is square to the path, so push every point along its
            // own path normal, from 0 at the start to the full gap at the end (smoothstep over the path's turning).
            // For a circular path this is exactly the built-in tube's radius ease.
            var nrm = new Vec2[m];
            for (int i = 0; i < m; i++)
            {
                Vec2 a = pts[Math.Max(0, i - 1)], b = pts[Math.Min(m - 1, i + 1)];
                double dx = b.X - a.X, dy = b.Y - a.Y, len = Math.Sqrt(dx * dx + dy * dy);
                nrm[i] = len < 1e-12 ? (i > 0 ? nrm[i - 1] : new Vec2(1, 0)) : new Vec2(dy / len, -dx / len);   // right of travel
            }
            double gap = Dot(Sub(end, pts[m - 1]), nrm[m - 1]);
            // progress = how much the path has turned so far (same as arc length on a circle, but no push on straight
            // stretches where the driver has not steered in yet); falls back to arc length when the path barely turns
            double total = 0, turnTotal = 0; var cum = new double[m]; var turnCum = new double[m];
            for (int i = 1; i < m; i++)
            {
                total += Dist(pts[i - 1], pts[i]); cum[i] = total;
                if (i >= 2)
                {
                    Vec2 d0 = Sub(pts[i - 1], pts[i - 2]), d1 = Sub(pts[i], pts[i - 1]);
                    turnTotal += Math.Abs(Math.Atan2(Cross(d0, d1), Dot(d0, d1)));
                }
                turnCum[i] = turnTotal;
            }
            bool byTurn = turnTotal > 1e-3;
            for (int i = 0; i < m; i++)
            {
                double u = byTurn ? turnCum[i] / turnTotal : (total > 0 ? cum[i] / total : 1), w = u * u * (3 - 2 * u);
                pts[i] = new Vec2(pts[i].X + nrm[i].X * gap * w, pts[i].Y + nrm[i].Y * gap * w);
            }
            pts[m - 1] = end;   // removes the tiny along-path residual of the discrete closest sample
            return pts;
        }

        public static void AddToMesh(TubeResult t, TrajectoryTubeSettings s, GuidelineMesh mesh)
        {
            MeshBuilder.Thick(mesh, t.Outer, s.Thickness, s.Color, s.Layer);
            MeshBuilder.Thick(mesh, t.Inner, s.Thickness, s.Color, s.Layer);
            if (s.DrawEndLine)
                foreach (var d in MeshBuilder.Dashes(new List<Vec2> { t.EndA, t.EndB }, 60, 36))
                    MeshBuilder.Thick(mesh, d, Math.Max(10, s.Thickness * 0.25), s.Color.WithAlpha((byte)(s.Color.A / 2)), s.Layer);
        }

        static Pose2 PoseAt(Pose2[] p, double k)
        {
            int i = (int)Math.Floor(k); if (i >= p.Length - 1) return p[p.Length - 1];
            double u = k - i;
            var a = p[i]; var b = p[i + 1];
            double ang = Math.Atan2(a.U.Y, a.U.X), d = Math.Atan2(Cross(a.U, b.U), Dot(a.U, b.U)), g = ang + d * u;
            return new Pose2 { O = new Vec2(a.O.X + (b.O.X - a.O.X) * u, a.O.Y + (b.O.Y - a.O.Y) * u), U = new Vec2(Math.Cos(g), Math.Sin(g)) };
        }

        // body point (bx right, by forward) -> vehicle-frame position at pose p
        static Vec2 World(Pose2 p, double bx, double by) => new Vec2(p.O.X + p.U.Y * bx + p.U.X * by, p.O.Y - p.U.X * bx + p.U.Y * by);
        static Vec2 Mid(Vec2 a, Vec2 b) => new Vec2((a.X + b.X) / 2, (a.Y + b.Y) / 2);
        static Vec2 Sub(Vec2 a, Vec2 b) => new Vec2(a.X - b.X, a.Y - b.Y);
        static double Dot(Vec2 a, Vec2 b) => a.X * b.X + a.Y * b.Y;
        static double Cross(Vec2 a, Vec2 b) => a.X * b.Y - a.Y * b.X;
        static double Dist(Vec2 a, Vec2 b) => Math.Sqrt((b.X - a.X) * (b.X - a.X) + (b.Y - a.Y) * (b.Y - a.Y));
    }
}
