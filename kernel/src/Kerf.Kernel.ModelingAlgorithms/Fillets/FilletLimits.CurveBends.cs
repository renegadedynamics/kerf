// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// The bends of decision 2974 on any curve in a plane, not only a circle or an ellipse (decisions 56101 to 56105): a B-spline
/// or Bézier outline, from a sketch, a DXF or a STEP file, beside a wall swept square to the plane, a cone about its normal, a
/// cylinder at any angle, or any other face. Beside a wall swept square to the plane the contact on the plane is the edge stepped
/// in by r, and closes to a cusp at the edge's own radius of curvature; beside a cone about the normal it closes at ρ/k, as for a
/// circle; beside a cylinder the ball cuts into it past its radius. These are exact. Beside any other wall the ball is found where
/// it touches the wall (<see cref="WallJudge"/>), and what stops a larger one is proved there (the ball cutting into the wall, its
/// path turning back) or is a guard for what Kerf can confirm (its contact on the plane passing the edge's center of curvature).
/// </summary>
internal static partial class FilletLimits
{
    /// <summary>
    /// The bends of an edge on a plane where decision 2974's circles and ellipses don't take it: a curve that bends towards the
    /// plane (a B-spline or Bézier curve by <see cref="PlanarCurvature"/>, a circle or an ellipse by its own form), beside a
    /// wall of any kind, one bend for each limit that holds there (a sphere about the normal has two). None where it doesn't
    /// bend towards the plane, or where the curve's kind isn't one of those (an offset curve, a parabola, a hyperbola: never
    /// made by Kerf's modeling, and left to the algorithm as before).
    /// </summary>
    private static List<FilletBend> CurveBend(Neighbours neighbours, Edge edge, Face plane, Face wall, Direction3D up, int contour)
    {
        if (Tool.Degenerated(edge))
        {
            return [];
        }
        var curve = new EdgeCurveAdaptor(edge);
        double first = curve.FirstParameter(), last = curve.LastParameter();
        if (!(last > first))
        {
            return [];
        }

        // The face lies to the left of its oriented edge, seen from outside: seen from the other side where it's reversed
        bool reversed = neighbours.Oriented(plane, edge).Orientation == Orientation.Reversed;
        Direction3D side = reversed ? up.Reversed() : up;
        List<PlanarCurvature.Peak>? peaks = curve.GetType() switch
        {
            CurveKind.Circle or CurveKind.Ellipse => ConicPeaks(curve, first, last, side),
            _ => PlanarCurvature.Peaks(curve, first, last, side),
        };
        if (peaks is null || peaks.Count == 0 || !InPlane(curve, first, last, plane, up))
        {
            return [];
        }
        PlanarCurvature.Peak tightest = peaks.MaxBy(static p => p.Curvature);
        double tolerance = Math.Max(Tolerance, Math.Max(Tool.Tolerance(plane), Tool.Tolerance(edge)));
        foreach (Vertex vertex in edge.AllVertices())
        {
            tolerance = Math.Max(tolerance, Tool.Tolerance(vertex));
        }
        if (WallNormal(edge, wall, tightest.Parameter) is not { } across)
        {
            return [];
        }
        double theta = up.AngleRadiansTo(across);
        if (theta < 1e-6 || theta > Math.PI - 1e-6)
        {
            return [];
        }
        double radius = 1 / tightest.Curvature;
        var surface = new FaceSurfaceAdaptor(wall);

        // The ball's side of the wall: the material's for a convex edge (the wall's outward normal away from the plane's face)
        Vector3D toWall = new(across);
        Vector3D inward = new(side.Cross(Tangent(curve, tightest.Parameter)));
        int ball = toWall.Dot(inward) < 0 ? 1 : -1;

        // A cylinder at any angle to the plane curves the same everywhere: where its axis is on the ball's side the ball cuts into
        // it past its radius, exactly, and else never (decision 56103). Beside one also swept square to the plane, both limits
        // hold, and the contour is judged by the less
        var bends = new List<FilletBend>();
        double? constant = BallSideRadius(surface, curve.Value(tightest.Parameter), toWall * -ball);
        if (constant is { } r && double.IsFinite(r))
        {
            bends.Add(new FilletBend(edge, radius, Math.Tan(theta / 2), tolerance, false, contour, WallJudge.Constant(r)));
        }
        if (SweptSquare(surface, up))
        {
            bends.Add(new FilletBend(edge, radius, 1.0, tolerance, false, contour));
        }
        else if (ConeAbout(surface, up))
        {
            bends.Add(new FilletBend(edge, radius, Math.Tan(theta / 2), tolerance, false, contour));
        }
        else if (constant is null)
        {
            // Any other wall, a sphere, a torus or a revolved curve included: where the ball touches it
            bends.Add(new FilletBend(edge, radius, Math.Tan(theta / 2), tolerance, false, contour,
                                     new WallJudge(curve, edge, wall, neighbours, up, side, ball, RevolvedAbout(surface, up), peaks, first, last)));
        }
        return bends;
    }

    // A cylinder's radius where its axis lies on the ball's side of the wall at the point (the ball's center is towards it),
    // infinity where it lies on the other side; null for any other wall (a sphere's is the judge's: decision 56105)
    private static double? BallSideRadius(SurfaceAdaptorBase surface, Point3D at, Vector3D towardsBall)
    {
        if (surface.GetType() != SurfaceKind.Cylinder)
        {
            return null;
        }
        Cylinder3D cylinder = surface.Cylinder();
        Vector3D axis = new(cylinder.CoordinateSystem.ZDirection);
        Vector3D off = new(cylinder.Origin, at);
        Vector3D toCentre = (off - axis * off.Dot(axis)) * -1;
        return toCentre.Dot(towardsBall) > 0 ? cylinder.Radius : double.PositiveInfinity;
    }

    // The circle's curvature anywhere, or the ellipse's tightest on the edge, where the center is on the face's side
    private static List<PlanarCurvature.Peak> ConicPeaks(EdgeCurveAdaptor curve, double first, double last, Direction3D side)
    {
        double middle = (first + last) / 2;
        curve.D2(middle, out _, out Vector3D d1, out Vector3D d2);
        double turn = d1.Cross(d2).Dot(new Vector3D(side));
        if (turn <= 0)
        {
            return [];
        }
        if (curve.GetType() == CurveKind.Circle)
        {
            double r = curve.Circle().Radius;
            return [new PlanarCurvature.Peak(middle, 1 / r), new PlanarCurvature.Peak(first, 1 / r), new PlanarCurvature.Peak(last, 1 / r)];
        }
        Ellipse3D ellipse = curve.Ellipse();
        double a = ellipse.MajorRadius, b = ellipse.MinorRadius;
        var peaks = new List<PlanarCurvature.Peak>();
        foreach (double t in new[] { first, last }.Concat(Enumerable.Range((int)Math.Ceiling(first / Math.PI), Math.Max(0, (int)Math.Floor(last / Math.PI) - (int)Math.Ceiling(first / Math.PI) + 1)).Select(k => k * Math.PI)))
        {
            double s = Math.Sin(t), c = Math.Cos(t);
            peaks.Add(new PlanarCurvature.Peak(t, a * b / Math.Pow(a * a * s * s + b * b * c * c, 1.5)));
        }
        return peaks;
    }

    // The edge lies in the plane, within its tolerance, at its ends and middle (its curvature is the plane curve's)
    private static bool InPlane(EdgeCurveAdaptor curve, double first, double last, Face plane, Direction3D up)
    {
        Point3D origin = new FaceSurfaceAdaptor(plane).Plane().Origin;
        double tolerance = Math.Max(Tool.Tolerance(curve.Edge()), Tolerance);
        foreach (double t in new[] { first, (first + last) / 2, last })
        {
            if (Math.Abs(new Vector3D(origin, curve.Value(t)).Dot(new Vector3D(up))) > tolerance)
            {
                return false;
            }
        }
        return true;
    }

    private static Direction3D Tangent(EdgeCurveAdaptor curve, double t)
    {
        curve.D1(t, out _, out Vector3D d1);
        return new Direction3D(d1);
    }

    // The face's outward normal at the edge's point of parameter t, through its curve on the face
    private static Direction3D? WallNormal(Edge edge, Face face, double t)
    {
        if (Tool.CurveOnSurface(edge, face, out _, out _) is not { } pcurve)
        {
            return null;
        }
        Point2D uv = pcurve.EvalD0(t);
        var surface = new FaceSurfaceAdaptor(face);
        surface.D1(uv.X, uv.Y, out _, out Vector3D du, out Vector3D dv);
        Vector3D n = du.Cross(dv);
        if (n.Magnitude <= 1e-12 * (du.Magnitude * dv.Magnitude + 1e-300))
        {
            return null;
        }
        return face.Orientation == Orientation.Reversed ? new Direction3D(n).Reversed() : new Direction3D(n);
    }

    /// <summary>
    /// A wall swept square to the plane, whatever its storage: an extrusion along the normal, a cylinder about it, or a B-spline
    /// or Bézier surface of degree 1 one way whose poles that way differ only along the normal, with the same weights (a STEP
    /// file's or a Boolean's extrusion), which is C(u) + h(u)·n exactly. Its normal is square to the plane's everywhere, and the
    /// ball's contact on the plane is the edge stepped in by the radius: the bend's limit is the edge's own radius of curvature.
    /// </summary>
    private static bool SweptSquare(SurfaceAdaptorBase surface, Direction3D up)
    {
        static bool Along(Direction3D d, Direction3D up) => Math.Abs(Math.Abs(d.Dot(up)) - 1) <= 1e-9;
        switch (surface.GetType())
        {
            case SurfaceKind.SurfaceOfExtrusion:
                return Along(surface.Direction(), up);
            case SurfaceKind.Cylinder:
                return Along(surface.Cylinder().CoordinateSystem.ZDirection, up);
            case SurfaceKind.BSplineSurface:
            {
                BSplineSurface s = surface.BSpline();
                return Ruled(s.ControlPoints, s.Weights, s.UDegree, s.VDegree, up);
            }
            case SurfaceKind.BezierSurface:
            {
                BezierSurface s = surface.Bezier();
                return Ruled(s.ControlPoints, s.Weights, s.UDegree, s.VDegree, up);
            }
            default:
                return false;
        }
    }

    // Degree 1 one way, each step that way along the normal (or nothing), the weights the same along it
    private static bool Ruled(Grid<Point3D> poles, Grid<double> weights, int uDegree, int vDegree, Direction3D up)
    {
        bool Rows(bool alongV)
        {
            int outer = alongV ? poles.RowCount : poles.ColumnCount, inner = alongV ? poles.ColumnCount : poles.RowCount;
            bool moved = false;
            for (int i = 0; i < outer; i++)
            {
                for (int j = 0; j + 1 < inner; j++)
                {
                    (Point3D a, Point3D b) = alongV ? (poles[i, j], poles[i, j + 1]) : (poles[j, i], poles[j + 1, i]);
                    (double wa, double wb) = alongV ? (weights[i, j], weights[i, j + 1]) : (weights[j, i], weights[j + 1, i]);
                    Vector3D step = new(a, b);
                    if (Math.Abs(wa - wb) > 1e-12 * Math.Max(Math.Abs(wa), Math.Abs(wb)) || step.Cross(new Vector3D(up)).Magnitude > 1e-9 * step.Magnitude)
                    {
                        return false;
                    }
                    moved |= step.Magnitude > 0;
                }
            }
            return moved;
        }
        return (vDegree == 1 && Rows(alongV: true)) || (uDegree == 1 && Rows(alongV: false));
    }

    /// <summary>A cone about the plane's normal: the corner is the same all round the circle the plane cuts from it and its
    /// meridian is straight, so ρ/k is exact, as for decision 2974's cones.</summary>
    private static bool ConeAbout(SurfaceAdaptorBase surface, Direction3D up) =>
        surface.GetType() == SurfaceKind.Cone && Math.Abs(Math.Abs(surface.Cone().CoordinateSystem.ZDirection.Dot(up)) - 1) <= 1e-9;

    /// <summary>A wall of revolution about the plane's normal whose meridian may curve: a sphere (about the line through its
    /// center square to the plane), a torus or a revolved curve about it. The contact is the same all round, so the judge's
    /// measured contact is exact there (decision 56105). Round 1 took a sphere's limit as ρ/k and its radius, both past the truth
    /// for a sphere cut off its center: a ball inside a sphere of radius R, under a plane h above its center, touches both only up
    /// to (R + h)/2.</summary>
    private static bool RevolvedAbout(SurfaceAdaptorBase surface, Direction3D up)
    {
        static bool Along(Direction3D d, Direction3D up) => Math.Abs(Math.Abs(d.Dot(up)) - 1) <= 1e-9;
        return surface.GetType() switch
        {
            SurfaceKind.Sphere => true,
            SurfaceKind.Torus => Along(surface.Torus().CoordinateSystem.ZDirection, up),
            SurfaceKind.SurfaceOfRevolution => Along(surface.AxeOfRevolution().Direction, up),
            _ => false,
        };
    }

    /// <summary>Why a <see cref="WallJudge"/> stops a radius: what its binding test found there.</summary>
    internal enum WallReason
    {
        /// <summary>The ball cuts into the wall: the wall curves on the ball's side more tightly than the radius at its contact,
        /// or comes nearer its center than the radius along the section. Proved: no fillet of the radius is there.</summary>
        CutsIn,

        /// <summary>The ball's centers turn back along the edge: the fillet of one radius would fold. Proved.</summary>
        TurnsBack,

        /// <summary>The ball's contact on the plane would pass the edge's center of curvature, measured or as the corner at the
        /// edge puts it: there ChFi3d's sections, square to the edge, cross before they reach it. A guard for what Kerf can
        /// confirm, not a proof: fillets past it do exist, and ChFi3d builds some of them right (decision 56105).</summary>
        Overhang,

        /// <summary>Beside a wall of revolution about the plane's normal, the ball's contact on the plane, the same all round, closes
        /// to the axis: the measured contact against the rim's radius, exact there. Proved.</summary>
        Closes,

        /// <summary>No ball touches both the plane and the wall from some point of the edge: the wall ends at a sharp edge or a
        /// free end first, or lets no ball of the radius in (a half bead's quarter disc takes 1 at most).</summary>
        Unreached,
    }

    /// <summary>
    /// Where a ball of radius r touching the plane beside an edge touches a wall of any kind beside it, and what stops a larger
    /// one (decisions 56103 and 56105). Its center is at depth r from the plane (on the material's side for a convex edge, the other
    /// for a concave one) and at distance r from the wall, the first such point from the edge along the wall's section: its
    /// parameter line that crosses the edge there, carried on across a tangent seam onto the next face of the same smooth wall
    /// (a wall split in two by its storage), and ended at a sharp edge or a free end. The earliest of these binds:
    /// <list type="bullet">
    /// <item>the ball cuts into the wall (proved): r times the wall's principal curvature on the ball's side at the contact past 1,
    /// or the wall nearer the center than r along the section;</item>
    /// <item>the centers turn back along the edge (proved);</item>
    /// <item>a guard, not a proof: the contact on the plane past the edge's center of curvature, measured, and, beside a wall that
    /// isn't one of revolution about the plane's normal, also as the corner at the edge puts it (r·k, decision 2974's ρ/k). Past
    /// it ChFi3d's sections, square to the edge, cross before they reach the contact, and ChFi3d has built valid solids there
    /// that were wrong (a loft pinched below its top, review 1 of this lane), as well as some that were right: Kerf can't confirm
    /// which. Beside a wall of revolution about the normal the contact is the same all round, and the measured one is exact;</item>
    /// <item>no contact on the wall before a sharp edge or a free end (not a proof either: the fillet would run onto another face).</item>
    /// </list>
    /// The edge's points judged are every candidate for its tightest curvature (from <see cref="PlanarCurvature"/>) and four to
    /// each of its spans (to 32 spans), the worst refined by golden section: the wall isn't a polynomial along the contact, so
    /// this is sampled, where the bend's curvature isn't, and the limit is taken short by <see cref="Margin"/>.
    /// </summary>
    internal sealed class WallJudge
    {
        private readonly EdgeCurveAdaptor _curve;
        private readonly Edge _edge;
        private readonly Face _face;
        private readonly FaceSurfaceAdaptor _wall;
        private readonly Curve2D _pcurve;
        private readonly double _left;
        private readonly Neighbours _neighbours;
        private readonly Direction3D _up;
        private readonly Direction3D _side;
        private readonly int _ball;
        private readonly double _outward;
        private readonly bool _revolved;
        private readonly double[] _points;
        private readonly double _first, _last;
        private readonly double _uMin, _uMax, _vMin, _vMax;
        private readonly double? _constant;
        private readonly Dictionary<Shape, FaceSurfaceAdaptor> _surfaces = new(ShapeHasher.Instance);
        private double? _limit;

        // A wall that curves the same everywhere on the ball's side, by 1/radius: Reach is r/radius and the limit the radius
        private WallJudge(double radius)
        {
            _constant = radius;
            _limit = radius;
            (_curve, _wall, _pcurve, _neighbours, _points) = (null!, null!, null!, null!, []);
        }

        /// <summary>A cylinder's, at any angle to the plane, with its axis on the ball's side: the ball cuts into it past its radius,
        /// exactly (the tilted foot of FilletSphereTests, blend/complex C5, where a fillet of the radius itself is a sphere's corner,
        /// and builds).</summary>
        public static WallJudge Constant(double radius) => new(radius);

        /// <summary>The judge of an edge beside a wall. Where <c>revolved</c>, the wall is one of revolution about the plane's normal:
        /// the contact is the same all round, so the measured contact is exact and the corner's r·k guard isn't applied (review 2
        /// of this lane: a vase and a spool, whose meridians overhang at the edge and curve back, built right to twice what r·k
        /// allowed).</summary>
        internal WallJudge(EdgeCurveAdaptor curve, Edge edge, Face wall, Neighbours neighbours, Direction3D up, Direction3D side, int ball, bool revolved,
                         List<PlanarCurvature.Peak> peaks, double first, double last)
        {
            _curve = curve;
            _edge = edge;
            _face = wall;
            _neighbours = neighbours;
            _wall = new FaceSurfaceAdaptor(wall);
            _surfaces[wall] = _wall;
            _pcurve = Tool.CurveOnSurface(edge, wall, out _, out _)!;
            _up = up;
            _side = side;
            _ball = ball;
            _revolved = revolved;
            _outward = wall.Orientation == Orientation.Reversed ? -1 : 1;
            // The face lies to the left of its oriented edge seen from outside: in its parameters, left of the edge's curve there
            // as the face holds it, and to the right where the face is reversed
            Orientation held = neighbours.Oriented(wall, edge).Orientation;
            _left = held == Orientation.Forward ? _outward : held == Orientation.Reversed ? -_outward : 0;
            (_first, _last) = (first, last);
            int spans = Math.Max(1, curve.GetType() == CurveKind.BSplineCurve ? curve.NbIntervals(Continuity.CN) : 1);
            int count = 4 * Math.Min(spans, 32);
            // The edge's ends pulled in by a millionth of its range: at an end, the wall's section can run along the wall's own
            // boundary (a sphere's window, its side cut along a meridian), where whether it is on the face isn't settled
            double inset = 1e-6 * (last - first);
            _points = [.. peaks.Select(static p => p.Parameter).Concat(Enumerable.Range(0, count + 1).Select(i => first + (last - first) * i / count))
                              .Select(t => Math.Clamp(t, first + inset, last - inset)).Distinct().Order()];
            BrepTools.UVBounds(wall, out _uMin, out _uMax, out _vMin, out _vMax);
        }

        /// <summary>What binds at the limit, once <see cref="Limit"/> has found it.</summary>
        public WallReason Reason { get; private set; } = WallReason.CutsIn;

        /// <summary>How near the worst point of the edge comes to failing at radius r: 1 where a test binds. Infinity where no ball
        /// touches both the plane and the wall from some point.</summary>
        public double Reach(double r) => Reach(r, clear: true).Value;

        // As Reach, with or without the clearance along the section (16 samples and golden section a stretch, the costly test)
        private (double Value, WallReason Reason) Reach(double r, bool clear)
        {
            if (_constant is { } radius)
            {
                return (r / radius, WallReason.CutsIn);
            }
            var values = new (double Value, WallReason Reason)[_points.Length];
            var located = new Located[_points.Length];
            for (int i = 0; i < _points.Length; i++)
            {
                located[i] = Locate(r, _points[i], clear);
                values[i] = Judged(r, _points[i], located[i], clear);
                if (double.IsPositiveInfinity(values[i].Value))
                {
                    return values[i];
                }
            }

            // The centers' speed along the edge, from one point to the next, seen in the plane, against the edge's: where it
            // falls to nothing the centers turn back (points closer than a thousandth of the mean step aren't paired: there the
            // centers' difference is their rounding)
            Vector3D up = new(_up);
            double mean = 0;
            for (int i = 0; i + 1 < _points.Length; i++)
            {
                mean += located[i].Edge.DistanceTo(located[i + 1].Edge) / (_points.Length - 1);
            }
            for (int i = 0; i + 1 < _points.Length; i++)
            {
                Vector3D centres = new(located[i].Centre, located[i + 1].Centre), edge = new(located[i].Edge, located[i + 1].Edge);
                centres -= up * centres.Dot(up);
                edge -= up * edge.Dot(up);
                if (edge.Magnitude > 1e-3 * mean)
                {
                    double turned = 1 - centres.Dot(edge) / edge.MagnitudeSquared;
                    values[i] = Worse(values[i], (turned, WallReason.TurnsBack));
                    values[i + 1] = Worse(values[i + 1], (turned, WallReason.TurnsBack));
                }
            }
            (double Value, WallReason Reason) worst = values.MaxBy(static v => v.Value);
            // Far from failing at every point, a peak between them is too: refining it can't bring it to 1
            if (worst.Value < 0.8)
            {
                return worst;
            }
            // The worst refined on the tests local to the contact: the clearance, the costly one, isn't a narrow peak
            foreach (int i in Enumerable.Range(0, values.Length).OrderByDescending(i => values[i].Value).Take(3))
            {
                double a = _points[Math.Max(0, i - 1)], b = _points[Math.Min(_points.Length - 1, i + 1)];
                const double golden = 0.6180339887498949;
                double c = b - golden * (b - a), d = a + golden * (b - a);
                (double Value, WallReason Reason) fc = At(r, c, false), fd = At(r, d, false);
                for (int k = 0; k < 30 && b - a > 1e-12 * (_last - _first); k++)
                {
                    if (fc.Value > fd.Value)
                    {
                        (b, d, fd) = (d, c, fc);
                        c = b - golden * (b - a);
                        fc = At(r, c, false);
                    }
                    else
                    {
                        (a, c, fc) = (c, d, fd);
                        d = a + golden * (b - a);
                        fd = At(r, d, false);
                    }
                }
                worst = Worse(worst, Worse(fc, fd));
            }
            return worst;
        }

        private static (double Value, WallReason Reason) Worse((double Value, WallReason Reason) a, (double Value, WallReason Reason) b) =>
            b.Value > a.Value ? b : a;

        /// <summary>The least radius at which a test binds, or infinity where none does up to a thousand times the first guess:
        /// the largest radius found where none does, its bracket closed to 1e-13, short by <see cref="Margin"/>.</summary>
        public double Limit(double guess)
        {
            if (_limit is { } known)
            {
                return known;
            }

            // Reach is r times a curvature that moves little with r, so r / Reach(r) is nearly the limit: a step to just past it,
            // either way, kept inside the bracket of radii found either side of 1 (else the bracket halved), closes in a few
            // tries where bisection alone took sixty. First without the clearance, the costly test; then with it at the radius
            // found, and only where it binds there, the search again with it
            double lo = Search(guess, clear: false);
            if (double.IsFinite(lo) && lo > 0 && Reach(lo, clear: true).Value >= 1)
            {
                lo = Search(lo, clear: true);
            }
            if (double.IsPositiveInfinity(lo))
            {
                _limit = lo;
                return lo;
            }
            // What binds, for the message: at the limit every test is still defined, and the one that binds is the one within a
            // hair of 1 there; where none is, the limit is where the contact itself goes (no ball touches both faces past it)
            (double Value, WallReason Reason) atLimit = Reach(lo, clear: true);
            Reason = atLimit.Value >= 1 - 1e-3 ? atLimit.Reason : WallReason.Unreached;
            // Short of what's found by Margin, as the wall along the contact is sampled, not bounded
            _limit = lo * (1 - Margin);
            return _limit.Value;
        }

        // The largest radius found whose ball doesn't fail, its bracket closed to 1e-13; infinity past a thousand times the guess
        private double Search(double guess, bool clear)
        {
            double lo = 0, hi = double.PositiveInfinity, r = guess;
            for (int k = 0; k < 100; k++)
            {
                double reach = Reach(r, clear).Value;
                if (reach < 1)
                {
                    lo = Math.Max(lo, r);
                }
                else
                {
                    hi = Math.Min(hi, r);
                }
                if (double.IsFinite(hi) && hi - lo <= 1e-13 * hi)
                {
                    break;
                }
                if (lo > 1000 * guess)
                {
                    return double.PositiveInfinity;
                }
                double next = reach > 0 && double.IsFinite(reach) ? r / reach * (reach < 1 ? 1 + 1e-13 : 1 - 1e-13) : 0.5 * r;
                r = next > lo && next < hi ? next : double.IsFinite(hi) ? 0.5 * (lo + hi) : 2 * Math.Max(r, lo);
            }
            return lo;
        }

        /// <summary>
        /// How far short of the radius found the limit is taken, relatively: two forms of the contact search gave the same taper's
        /// limit 1.4e-6 apart, and ChFi3d can be wrong by whole cubic millimeters just past a limit (review 1 of lane U4: 2.1 mm³
        /// at 1e-7 past), so the found radius is not trusted to its last digits. A radius in the margin is refused, loud.
        /// </summary>
        public const double Margin = 1e-5;

        private (double Value, WallReason Reason) At(double r, double t, bool clear) => Judged(r, t, Locate(r, t, clear), clear);

        // The tests at one point of the edge, its contact found: the worst, 1 where it binds
        private (double Value, WallReason Reason) Judged(double r, double t, Located here, bool clear)
        {
            if (here.Kind != LocatedKind.Found)
            {
                return (double.PositiveInfinity, WallReason.Unreached);
            }
            (double Value, WallReason Reason) value = (here.Value, WallReason.CutsIn);

            // The guard: how far in from the edge the ball touches the plane, against the edge's radius of curvature there. Past
            // it, the planes square to the edge cross before they reach the contact, and a fillet built section by section in
            // them (as ChFi3d builds one) can fold: twisted, or valid and wrong (a loft pinched below its top, overhanging with k
            // 3.37, built 12% off as a rolling ball from 1 while the wall's curvature at the contact was mild; review 1), or right
            // (review 2: the toy truck's cab right to 0.975 where the guard says 0.861). Kerf can't confirm which, so it stops there
            _curve.D2(t, out _, out Vector3D d1, out Vector3D d2);
            double speed = d1.Magnitude;
            if (speed > 0)
            {
                Vector3D side = new(_side), upward = new(_up);
                double bend = d1.Cross(d2).Dot(side) / (speed * speed * speed);
                Vector3D inward = side.Cross(d1) / speed;
                Vector3D reach = new(here.Edge, here.Centre);
                reach -= upward * reach.Dot(upward);
                double depth = reach.Dot(inward);
                if (bend > 0 && depth > 0)
                {
                    value = Worse(value, (depth * bend, _revolved ? WallReason.Closes : WallReason.Overhang));
                }

                // And the same with the contact where the corner at the edge puts it, r·k, k = tan(θ/2) from the faces' normals
                // there: decision 2974's ρ/k, point by point. Beside an overhang the measured contact passed the crossing up to 10%
                // later than the planes' own crossing did (review 1), so this stands too, except beside a wall of revolution
                // about the normal, where the measured contact is the same all round and exact (review 2: a vase and a spool
                // built right to twice what r·k allowed)
                if (!_revolved && bend > 0)
                {
                    _pcurve.D0(t, out Point2D uv);
                    _wall.D1(uv.X, uv.Y, out _, out Vector3D su, out Vector3D sv);
                    Vector3D normal = su.Cross(sv) * _outward;
                    if (normal.Magnitude > 0)
                    {
                        double theta = Math.Acos(Math.Clamp(normal.Dot(upward) / normal.Magnitude, -1, 1));
                        value = Worse(value, (r * Math.Tan(theta / 2) * bend, WallReason.Overhang));
                    }
                }
            }
            if (clear && here.Nearest < r * (1 - 1e-6))
            {
                value = Worse(value, (1 + (r - here.Nearest) / r, WallReason.CutsIn));
            }
            return value;
        }

        private enum LocatedKind { Found, Failed }

        private readonly record struct Located(LocatedKind Kind, Point3D Centre, double Value, Point3D Edge, double Nearest = double.PositiveInfinity)
        {
            public static Located Failed => new(LocatedKind.Failed, default, double.PositiveInfinity, default);
        }

        // One stretch of the wall's section: a face's parameter line, the other parameter fixed, from W0 towards Far
        private sealed record Stretch(Face Face, FaceSurfaceAdaptor Surface, double Outward, bool VariesV, double Fixed, double W0, double Far)
        {
            public (double U, double V) At(double w) => VariesV ? (Fixed, w) : (w, Fixed);
        }

        // The ball for the edge's point t: the first point along the wall's section, from the edge, where the ball's center is at
        // depth r. The depth's residual, of the ball's side's sign at the edge, changes sign there: bracketed in 32 steps a face
        // and closed by regula falsi. Where the section leaves its face without one, it's carried on across the edge it leaves by
        // onto the next face, if the two are tangent there (a smooth wall stored as two faces; review 2: a ruled draft through a
        // collinear section gave 0.333 where whole it gave 1.765), along that face's parameter line nearest its way, up to four
        // faces; at a sharp edge or a free end, not found
        private Located Locate(double r, double t, bool clear = false)
        {
            _curve.D0(t, out Point3D e);
            _pcurve.D1(t, out Point2D uv, out Vector2D duv);
            bool variesV = Math.Abs(duv.X) >= Math.Abs(duv.Y);
            double w0 = variesV ? uv.Y : uv.X;
            (double lo, double hi) = variesV ? (_vMin, _vMax) : (_uMin, _uMax);
            // Into the face: the way from the edge where the face is, not just the farther side of its parameters' box (a sphere
            // with a window through it has its box on both sides of the window's edges)
            // (along a periodic parameter, either way round, as far as a whole turn: the face's end stops it, and an edge on the
            // surface's seam has its face across the seam)
            double? into = null;
            double? period = variesV ? (_wall.IsVPeriodic ? _wall.VPeriod() : null) : (_wall.IsUPeriodic ? _wall.UPeriod() : null);
            double[] bounds = period is { } turn ? [w0 - turn, w0 + turn] : w0 - lo > hi - w0 ? [lo, hi] : [hi, lo];
            // First by the edge's orientation in the face, exact where a classifier near a vertex isn't (review 3: a torus cut at
            // a tilt, its rim ending on the outer equator, classified points 1e-5 past the rim as on the face and walked away
            // from it); by the classifier where the edge's orientation doesn't say
            double inward = _left * (variesV ? duv.X : -duv.Y);
            if (inward != 0)
            {
                into = period is { } whole ? w0 + Math.Sign(inward) * whole : inward > 0 ? hi : lo;
            }
            // (by a step a ten-thousandth of the range, else finer: where an edge ends on a seam the face beside its end is a
            // sliver, 3e-7 wide on a torus cut at a tilt across its outer equator, review 3)
            foreach (double fine in into is null ? (ReadOnlySpan<double>)[1e-4, 1e-6, 1e-8] : [])
            {
                foreach (double bound in bounds)
                {
                    double step = fine * (period ?? hi - lo) * Math.Sign(bound - w0);
                    if (Math.Abs(bound - w0) > 2 * Math.Abs(step) && Inside(_face, variesV ? uv.X : w0 + step, variesV ? w0 + step : uv.Y))
                    {
                        into = bound;
                        break;
                    }
                }
                if (into is not null)
                {
                    break;
                }
            }
            if (into is not { } far0)
            {
                return Located.Failed;
            }
            var stretch = new Stretch(_face, _wall, _outward, variesV, variesV ? uv.X : uv.Y, w0, far0);
            double sr = _ball * r, scale = 1 + r;
            Vector3D up = new(_up);
            double? Residual(Stretch on, double w)
            {
                (double u, double v) = on.At(w);
                return Contact(on, u, v, sr) is { } c ? new Vector3D(e, c.Centre).Dot(up) + sr : null;
            }
            if (Residual(stretch, w0) is not { } previous || previous == 0)
            {
                return Located.Failed;
            }
            var walked = new List<Stretch>();
            for (int hop = 0; hop < 4; hop++)
            {
                walked.Add(stretch);
                double a = stretch.W0;
                const int steps = 32;
                bool leaves = false;
                for (int k = 1; k <= steps && !leaves; k++)
                {
                    double b = stretch.W0 + (stretch.Far - stretch.W0) * k / steps;
                    // Where the section leaves the face before its box's end, the stretch ends there: found by bisection on
                    // which side of the face's boundary the point is
                    if (!Inside(stretch.Face, stretch.At(b)))
                    {
                        double inside = a, outside = b;
                        for (int i = 0; i < 40; i++)
                        {
                            double middle = 0.5 * (inside + outside);
                            if (Inside(stretch.Face, stretch.At(middle)))
                            {
                                inside = middle;
                            }
                            else
                            {
                                outside = middle;
                            }
                        }
                        stretch = stretch with { Far = inside };
                        walked[^1] = stretch;
                        b = inside;
                        leaves = true;
                    }
                    if (Residual(stretch, b) is not { } next)
                    {
                        return Located.Failed;
                    }
                    if ((next <= 0) != (previous <= 0))
                    {
                        // Closed by regula falsi, Illinois's form (the end kept twice running has its residual halved), which keeps
                        // the bracket and converges superlinearly: some ten residuals where bisection took eighty
                        double fa = previous, fb = next, x = b;
                        int kept = 0;
                        for (int i = 0; i < 100 && Math.Abs(b - a) > 1e-13 * Math.Max(1, Math.Abs(a)); i++)
                        {
                            x = fa == fb ? 0.5 * (a + b) : b - fb * (b - a) / (fb - fa);
                            if (!(x > Math.Min(a, b) && x < Math.Max(a, b)))
                            {
                                x = 0.5 * (a + b);
                            }
                            if (Residual(stretch, x) is not { } fx)
                            {
                                return Located.Failed;
                            }
                            if (fx == 0)
                            {
                                break;
                            }
                            if ((fx <= 0) == (fb <= 0))
                            {
                                (b, fb) = (x, fx);
                                fa = kept == -1 ? 0.5 * fa : fa;
                                kept = -1;
                            }
                            else
                            {
                                (a, fa) = (b, fb);
                                (b, fb) = (x, fx);
                                kept = 1;
                            }
                            if (Math.Abs(fx) <= 1e-13 * scale)
                            {
                                break;
                            }
                        }
                        (double u, double v) = stretch.At(x);
                        if (Contact(stretch, u, v, sr) is not { } at)
                        {
                            return Located.Failed;
                        }
                        double nearest = clear ? Nearest(walked, at.Centre) : double.PositiveInfinity;
                        return new Located(LocatedKind.Found, at.Centre, r * at.BallCurvature, e, nearest);
                    }
                    (a, previous) = (b, next);
                }
                if (Across(stretch) is not { } onward)
                {
                    break;
                }
                stretch = onward;
            }
            // No ball touches both the plane and the wall from this point: the wall ends at a sharp edge or a free end first, or
            // lets no ball of r in at all (a half bead's quarter disc takes 1 at most). Not found, so judged as failing (loud)
            return Located.Failed;
        }

        // The ball against the wall along the stretches of its section walked: the least distance from its center, by 16 samples
        // a stretch and golden section about the nearest; where a wall pinched below the contact would meet it again
        private static double Nearest(List<Stretch> walked, Point3D centre)
        {
            double nearest = double.PositiveInfinity;
            foreach (Stretch on in walked)
            {
                double Distance(double w)
                {
                    (double u, double v) = on.At(w);
                    return on.Surface.Value(u, v).DistanceTo(centre);
                }
                const int samples = 16;
                int best = 0;
                double least = double.PositiveInfinity;
                for (int j = 0; j <= samples; j++)
                {
                    double distance = Distance(on.W0 + (on.Far - on.W0) * j / samples);
                    if (distance < least)
                    {
                        (least, best) = (distance, j);
                    }
                }
                double ga = on.W0 + (on.Far - on.W0) * Math.Max(0, best - 1) / samples, gb = on.W0 + (on.Far - on.W0) * Math.Min(samples, best + 1) / samples;
                for (int step = 0; step < 24; step++)
                {
                    double gc = gb - 0.6180339887498949 * (gb - ga), gd = ga + 0.6180339887498949 * (gb - ga);
                    double dc = Distance(gc), dd = Distance(gd);
                    least = Math.Min(least, Math.Min(dc, dd));
                    if (dc < dd)
                    {
                        gb = gd;
                    }
                    else
                    {
                        ga = gc;
                    }
                }
                nearest = Math.Min(nearest, least);
            }
            return nearest;
        }

        // Where a stretch leaves its face at its far end: the edge it leaves by, found among the face's own (but the contour's) by
        // their curves on it, and the face beyond, if the two are tangent there (stored G1 or more, or within 1e-4 radians all
        // along): the stretch on, along that face's parameter line nearest the way it was going. Null at a sharp edge, a free end,
        // a seam of the same face, or where no edge is there
        private Stretch? Across(Stretch from)
        {
            (double u, double v) = from.At(from.Far);
            Point3D exit = from.Surface.Value(u, v);
            from.Surface.D1(u, v, out _, out Vector3D su, out Vector3D sv);
            Vector3D way = (from.VariesV ? sv : su) * Math.Sign(from.Far - from.W0);
            if (way.Magnitude <= 0)
            {
                return null;
            }
            Edge? leaving = null;
            double at = 0, best = double.PositiveInfinity;
            foreach (Edge edge in _neighbours.Edges(from.Face))
            {
                if (edge.IsSame(_edge) || Tool.Degenerated(edge) || Tool.CurveOnSurface(edge, from.Face, out double f, out double l) is not { } pcurve)
                {
                    continue;
                }
                // The edge's parameter nearest the exit, in the face's parameters: 32 samples and golden section
                double Gap(double s)
                {
                    Point2D q = pcurve.EvalD0(s);
                    return (q.X - u) * (q.X - u) + (q.Y - v) * (q.Y - v);
                }
                int near = 0;
                double least = double.PositiveInfinity;
                for (int j = 0; j <= 32; j++)
                {
                    double g = Gap(f + (l - f) * j / 32);
                    if (g < least)
                    {
                        (least, near) = (g, j);
                    }
                }
                double ga = f + (l - f) * Math.Max(0, near - 1) / 32, gb = f + (l - f) * Math.Min(32, near + 1) / 32;
                for (int step = 0; step < 40; step++)
                {
                    double gc = gb - 0.6180339887498949 * (gb - ga), gd = ga + 0.6180339887498949 * (gb - ga);
                    if (Gap(gc) < Gap(gd))
                    {
                        gb = gd;
                    }
                    else
                    {
                        ga = gc;
                    }
                }
                double s = 0.5 * (ga + gb), gap = Gap(s);
                if (gap < best)
                {
                    (best, leaving, at) = (gap, edge, s);
                }
            }
            if (leaving is not { } crossed)
            {
                return null;
            }
            IReadOnlyList<Face> faces = _neighbours.Faces(crossed);
            if (faces.Count != 2 || faces[0].IsSame(faces[1]))
            {
                return null;
            }
            Face next = faces[0].IsSame(from.Face) ? faces[1] : faces[0];
            var curve = new EdgeCurveAdaptor(crossed);
            double reach = 10 * Math.Max(Tool.Tolerance(crossed), Tolerances.Linear) + 1e-9 * (1 + new Vector3D(exit.X, exit.Y, exit.Z).Magnitude);
            if (curve.Value(at).DistanceTo(exit) > reach
                || !(Tool.Continuity(crossed, from.Face, next) >= Continuity.G1 || global::Kerf.Engine.Fillets.ChFi3d.IsTangentFacesWithin(crossed, from.Face, next, 1e-4))
                || Tool.CurveOnSurface(crossed, next, out _, out _) is not { } onNext)
            {
                return null;
            }
            if (!_surfaces.TryGetValue(next, out FaceSurfaceAdaptor? surface))
            {
                surface = new FaceSurfaceAdaptor(next);
                _surfaces[next] = surface;
            }
            Point2D start = onNext.EvalD0(at);
            surface.D1(start.X, start.Y, out _, out Vector3D nu, out Vector3D nv);
            double alongU = nu.Magnitude > 0 ? Math.Abs(nu.Dot(way)) / nu.Magnitude : 0, alongV = nv.Magnitude > 0 ? Math.Abs(nv.Dot(way)) / nv.Magnitude : 0;
            bool variesV = alongV >= alongU;
            double sign = Math.Sign((variesV ? nv : nu).Dot(way));
            BrepTools.UVBounds(next, out double uMin, out double uMax, out double vMin, out double vMax);
            double w0 = variesV ? start.Y : start.X;
            // Along a periodic parameter, the start brought into the face's box by whole turns: two faces of one surface, split at
            // its seam (a torus cut by a plane, its outer equator between them), share the edge's one curve on that surface, which
            // gives the far face's side of the seam a turn away from its box (review 3: the walk then went the wrong way)
            if ((variesV ? surface.IsVPeriodic : surface.IsUPeriodic) && (variesV ? surface.VPeriod() : surface.UPeriod()) is var turn and > 0)
            {
                double lo = variesV ? vMin : uMin, hi = variesV ? vMax : uMax, slack = 1e-9 * Math.Max(1, hi - lo);
                w0 = w0 < lo - slack ? w0 + turn * Math.Ceiling((lo - slack - w0) / turn) : w0 > hi + slack ? w0 - turn * Math.Ceiling((w0 - hi - slack) / turn) : w0;
            }
            double far = variesV ? (sign > 0 ? vMax : vMin) : (sign > 0 ? uMax : uMin);
            double nudge = 1e-4 * (variesV ? vMax - vMin : uMax - uMin) * sign;
            if (sign == 0 || Math.Abs(far - w0) <= 2 * Math.Abs(nudge)
                || !Inside(next, variesV ? start.X : w0 + nudge, variesV ? w0 + nudge : start.Y))
            {
                return null;
            }
            return new Stretch(next, surface, next.Orientation == Orientation.Reversed ? -1 : 1, variesV, variesV ? start.X : start.Y, w0, far);
        }

        private readonly Dictionary<Shape, bool> _natural = new(ShapeHasher.Instance);
        private FaceClassifier? _classifier;
        // What the classifier said, by face (and its orientation) and point, bit for bit: the walk asks the same points at every
        // radius the search tries, as its steps along a section don't depend on the radius (a torus tilted 2°: 149,000 asks of
        // 4,900 points, 95% of FilletLimit's time)
        private readonly Dictionary<Shape, Dictionary<(long U, long V), bool>> _classified = new(ShapeComparer.Equal);

        private bool Inside(Face face, (double U, double V) at) => Inside(face, at.U, at.V);

        // Whether the face's point (u, v) is on the face: anywhere in its parameters' box where every edge of the face runs along
        // that box (a loft's, an extrusion's: no classifying), else by the face classifier (a face trimmed by a hole or a window)
        private bool Inside(Face face, double u, double v)
        {
            BrepTools.UVBounds(face, out double uMin, out double uMax, out double vMin, out double vMax);
            double su = 1e-9 * Math.Max(1, uMax - uMin), sv = 1e-9 * Math.Max(1, vMax - vMin);
            // Along a periodic parameter, the point brought into the box by whole turns
            if (!_surfaces.TryGetValue(face, out FaceSurfaceAdaptor? surface))
            {
                surface = new FaceSurfaceAdaptor(face);
                _surfaces[face] = surface;
            }
            if (surface.IsUPeriodic && surface.UPeriod() is var pu and > 0)
            {
                u = u < uMin - su ? u + pu * Math.Ceiling((uMin - su - u) / pu) : u > uMax + su ? u - pu * Math.Ceiling((u - uMax - su) / pu) : u;
            }
            if (surface.IsVPeriodic && surface.VPeriod() is var pv and > 0)
            {
                v = v < vMin - sv ? v + pv * Math.Ceiling((vMin - sv - v) / pv) : v > vMax + sv ? v - pv * Math.Ceiling((v - vMax - sv) / pv) : v;
            }
            if (u < uMin - su || u > uMax + su || v < vMin - sv || v > vMax + sv)
            {
                return false;
            }
            if (!_natural.TryGetValue(face, out bool natural))
            {
                natural = true;
                foreach (Edge edge in _neighbours.Edges(face))
                {
                    if (Tool.CurveOnSurface(edge, face, out double f, out double l) is not { } pcurve)
                    {
                        natural = false;
                        break;
                    }
                    for (int j = 0; j <= 4 && natural; j++)
                    {
                        Point2D q = pcurve.EvalD0(f + (l - f) * j / 4);
                        natural = Math.Abs(q.X - uMin) <= 1e3 * su || Math.Abs(q.X - uMax) <= 1e3 * su
                                  || Math.Abs(q.Y - vMin) <= 1e3 * sv || Math.Abs(q.Y - vMax) <= 1e3 * sv;
                    }
                    if (!natural)
                    {
                        break;
                    }
                }
                _natural[face] = natural;
            }
            if (natural)
            {
                return true;
            }
            if (!_classified.TryGetValue(face, out Dictionary<(long U, long V), bool>? said))
            {
                said = [];
                _classified[face] = said;
            }
            (long U, long V) key = (BitConverter.DoubleToInt64Bits(u), BitConverter.DoubleToInt64Bits(v));
            if (!said.TryGetValue(key, out bool inside))
            {
                _classifier ??= new FaceClassifier();
                _classifier.Perform(face, new Point2D(u, v), Tool.Tolerance(face));
                inside = _classifier.State() is Containment.In or Containment.On;
                said[key] = inside;
            }
            return inside;
        }

        private readonly record struct ContactPoint(Point3D Centre, double BallCurvature);

        // The ball's center for the wall's point (u, v), and the wall's largest principal curvature on the ball's side there. Null
        // where the wall's normal isn't defined
        private ContactPoint? Contact(Stretch on, double u, double v, double sr)
        {
            on.Surface.D2(u, v, out Point3D p, out Vector3D su, out Vector3D sv, out Vector3D suu, out Vector3D svv, out Vector3D suv);
            Vector3D cross = su.Cross(sv);
            double length = cross.Magnitude;
            if (length <= 1e-14 * (su.Magnitude * sv.Magnitude) || length == 0)
            {
                return null;
            }
            Vector3D n = cross * (on.Outward / length);
            // The center: the material's side for a convex edge, the other for a concave one
            Point3D centre = p.Translated(n * -sr);

            // Principal curvatures against the outward normal, from the fundamental forms
            double e = su.Dot(su), f = su.Dot(sv), g = sv.Dot(sv);
            double l = suu.Dot(n), m = suv.Dot(n), nn = svv.Dot(n);
            double metric = e * g - f * f;
            double gauss = (l * nn - m * m) / metric, mean = (e * nn - 2 * f * m + g * l) / (2 * metric);
            double root = Math.Sqrt(Math.Max(0, mean * mean - gauss));
            // On the ball's side, a wall bending away from the outward normal for a convex edge, towards it for a concave one
            double ball = -_ball * (_ball > 0 ? mean - root : mean + root);
            return new ContactPoint(centre, ball);
        }
    }
}
