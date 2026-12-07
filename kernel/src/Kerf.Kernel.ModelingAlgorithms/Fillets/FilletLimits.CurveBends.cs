// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// The bends of decision 5804 on any curve in a plane, not only a circle or an ellipse (decisions 6101 to 6104): a B-spline
/// or Bézier outline, from a sketch, a DXF or a STEP file, beside a wall swept square to the plane, a wall of revolution
/// about its normal, or any other face. A rolling ball of radius r touching the plane and the wall has its centre on the
/// wall's offset by r; that offset is singular where r reaches the wall's radius of curvature on the ball's side at the
/// ball's contact, and there the contact on the plane comes to a cusp and the ball cuts into the wall: no fillet of that
/// radius is there. Beside a wall swept square to the plane that radius is the edge's own (the contact on the plane is the
/// edge stepped in by r), beside a wall of revolution about the plane's normal it's ρ/k as for a circle, and beside any other
/// wall it's found where the ball touches it.
/// </summary>
internal static partial class FilletLimits
{
    /// <summary>
    /// The bends of an edge on a plane where decision 5804's circles and ellipses don't take it: a curve that bends towards the
    /// plane (a B-spline or Bézier curve by <see cref="PlanarCurvature"/>, a circle or an ellipse by its own form), beside a
    /// wall of any kind, one bend for each limit that holds there (a sphere about the normal has two). None where it doesn't
    /// bend towards the plane, or where the curve's kind isn't one of those (an offset curve, a parabola, a hyperbola: never
    /// made by Kerf's modelling, and left to the algorithm as before).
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
        double theta = up.AngleTo(across);
        if (theta < 1e-6 || theta > Math.PI - 1e-6)
        {
            return [];
        }
        double radius = 1 / tightest.Curvature;
        var surface = new FaceSurfaceAdaptor(wall);

        // The ball's side of the wall: the material's for a convex edge (the wall's outward normal away from the plane's face)
        Vector3D toWall = new(across);
        Vector3D inward = new(side.Crossed(Tangent(curve, tightest.Parameter)));
        int ball = toWall.Dot(inward) < 0 ? 1 : -1;

        // A cylinder or a sphere at any angle to the plane curves the same everywhere: where its axis or centre is on the ball's
        // side the ball cuts into it past its radius, exactly, and else never (decision 6103). Beside one also swept square or
        // revolved about the normal, both limits hold, and the contour is judged by the less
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
        else if (RevolvedAbout(surface, up))
        {
            bends.Add(new FilletBend(edge, radius, Math.Tan(theta / 2), tolerance, false, contour));
        }
        else if (constant is null)
        {
            // Any other wall: where the ball touches it
            bends.Add(new FilletBend(edge, radius, Math.Tan(theta / 2), tolerance, false, contour, new WallJudge(curve, edge, wall, up, side, ball, peaks, first, last)));
        }
        return bends;
    }

    // A cylinder's or a sphere's radius where its axis or centre lies on the ball's side of the wall at the point (the ball's
    // centre is towards it), infinity where it lies on the other side; null for any other wall
    private static double? BallSideRadius(SurfaceAdaptorBase surface, Point3D at, Vector3D towardsBall)
    {
        Vector3D toCentre;
        double radius;
        switch (surface.GetType())
        {
            case SurfaceKind.Cylinder:
            {
                Cylinder3D cylinder = surface.Cylinder();
                Vector3D axis = new(cylinder.Position.Direction);
                Vector3D off = new(cylinder.Location, at);
                toCentre = (off - axis * off.Dot(axis)) * -1;
                radius = cylinder.Radius;
                break;
            }
            case SurfaceKind.Sphere:
            {
                Sphere3D sphere = surface.Sphere();
                toCentre = new Vector3D(at, sphere.Location);
                radius = sphere.Radius;
                break;
            }
            default:
                return null;
        }
        return toCentre.Dot(towardsBall) > 0 ? radius : double.PositiveInfinity;
    }

    // The circle's curvature anywhere, or the ellipse's tightest on the edge, where the centre is on the face's side
    private static List<PlanarCurvature.Peak> ConicPeaks(EdgeCurveAdaptor curve, double first, double last, Direction3D side)
    {
        double middle = (first + last) / 2;
        curve.D2(middle, out _, out Vector3D d1, out Vector3D d2);
        double turn = d1.Crossed(d2).Dot(new Vector3D(side));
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
        Point3D origin = new FaceSurfaceAdaptor(plane).Plane().Location;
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
        Vector3D n = du.Crossed(dv);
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
                return Along(surface.Cylinder().Position.Direction, up);
            case SurfaceKind.BSplineSurface:
            {
                BSplineSurface s = surface.BSpline();
                return Ruled(s.Poles, s.Weights, s.UDegree, s.VDegree, up);
            }
            case SurfaceKind.BezierSurface:
            {
                BezierSurface s = surface.Bezier();
                return Ruled(s.Poles, s.Weights, s.UDegree, s.VDegree, up);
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
                    if (Math.Abs(wa - wb) > 1e-12 * Math.Max(Math.Abs(wa), Math.Abs(wb)) || step.Crossed(new Vector3D(up)).Magnitude > 1e-9 * step.Magnitude)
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

    /// <summary>A cone about the plane's normal, or a sphere: the corner is the same all round the circle the plane cuts from
    /// it, so its rate is constant, as for decision 5804's cones, and its meridian is straight (a cone's) or judged by its
    /// radius (a sphere's, <see cref="BallSideRadius"/>). A torus or a revolved curve has a meridian that curves, and the ball
    /// can cut into it there before the contact closes (review 1 of this lane: a half bead's rim, whose top runs through the
    /// tube's centre circle, takes a ball of 1 at most, where ρ/k said 10), so those go to <see cref="WallJudge"/>.</summary>
    private static bool RevolvedAbout(SurfaceAdaptorBase surface, Direction3D up)
    {
        static bool Along(Direction3D d, Direction3D up) => Math.Abs(Math.Abs(d.Dot(up)) - 1) <= 1e-9;
        return surface.GetType() switch
        {
            SurfaceKind.Cone => Along(surface.Cone().Position.Direction, up),
            SurfaceKind.Sphere => true,
            _ => false,
        };
    }

    /// <summary>
    /// Where a ball of radius r touching the plane beside an edge touches a wall of any kind beside it, and how tightly the wall
    /// curves there on the ball's side (decision 6103). Its centre is at depth r from the plane (on the material's side for a
    /// convex edge, the other for a concave one) and at distance r from the wall, along the wall's parameter line that crosses
    /// the edge at the point the ball stands for; it's the first such point from the edge, bracketed and bisected. A search
    /// confined to the plane square to the edge, by Newton's method, found none on a cylinder cut on a slant as r neared the
    /// cylinder's radius, and counted that as cutting in: a false refusal of the sphere corner. The ball cuts into the wall where
    /// r times the wall's principal curvature on the ball's side passes 1, as the wall's offset by r is singular there: past
    /// the least such r there is no fillet. The edge's points it judges are every candidate for its tightest curvature (all
    /// of them, from <see cref="PlanarCurvature"/>) and four to each of its spans (to 32 spans), the worst refined by golden section: the
    /// wall's curvature isn't a polynomial along the contact, so this is sampled, where the bend's curvature isn't.
    /// </summary>
    internal sealed class WallJudge
    {
        private readonly EdgeCurveAdaptor _curve;
        private readonly FaceSurfaceAdaptor _wall;
        private readonly Curve2D _pcurve;
        private readonly Direction3D _up;
        private readonly Direction3D _side;
        private readonly int _ball;
        private readonly double _outward;
        private readonly double[] _points;
        private readonly double _first, _last;
        private readonly double _uMin, _uMax, _vMin, _vMax;
        private readonly double? _constant;

        // A wall that curves the same everywhere on the ball's side, by 1/radius: Reach is r/radius and the limit the radius
        private WallJudge(double radius)
        {
            _constant = radius;
            _limit = radius;
            (_curve, _wall, _pcurve, _points) = (null!, null!, null!, []);
        }

        /// <summary>A cylinder's or a sphere's, at any angle to the plane, with its axis or centre on the ball's side: the ball cuts
        /// into it past its radius, exactly (the tilted foot of FilletSphereTests, blend/complex C5, where a fillet of the
        /// radius itself is a sphere's corner, and builds).</summary>
        public static WallJudge Constant(double radius) => new(radius);
        private double? _limit;

        public WallJudge(EdgeCurveAdaptor curve, Edge edge, Face wall, Direction3D up, Direction3D side, int ball, List<PlanarCurvature.Peak> peaks, double first, double last)
        {
            _side = side;
            _curve = curve;
            _wall = new FaceSurfaceAdaptor(wall);
            _pcurve = Tool.CurveOnSurface(edge, wall, out _, out _)!;
            _up = up;
            _ball = ball;
            _outward = wall.Orientation == Orientation.Reversed ? -1 : 1;
            (_first, _last) = (first, last);
            int spans = Math.Max(1, curve.GetType() == CurveKind.BSplineCurve ? curve.NbIntervals(Continuity.CN) : 1);
            int count = 4 * Math.Min(spans, 32);
            _points = [.. peaks.Select(static p => p.Parameter).Concat(Enumerable.Range(0, count + 1).Select(i => first + (last - first) * i / count)).Distinct().Order()];
            BrepTools.UVBounds(wall, out _uMin, out _uMax, out _vMin, out _vMax);
        }

        /// <summary>The worst of r times the wall's curvature on the ball's side where the ball touches it, over the edge: past 1,
        /// the ball cuts into the wall. Infinity where a ball that should touch the wall there can't be found.</summary>
        public double Reach(double r) => Reach(r, clear: true);

        // As Reach, with or without the clearance test, the costly one (a face's extrema for each point)
        private double Reach(double r, bool clear)
        {
            if (_constant is { } radius)
            {
                return r / radius;
            }
            var values = new double[_points.Length];
            var located = new Located[_points.Length];
            for (int i = 0; i < _points.Length; i++)
            {
                located[i] = Locate(r, _points[i], clear);
                values[i] = Judged(r, _points[i], located[i], clear);
                if (double.IsPositiveInfinity(values[i]))
                {
                    return values[i];
                }
            }

            // The centres' speed along the edge, from one point to the next, seen in the plane, against the edge's: where it
            // falls to nothing the centres turn back
            // (points closer than a thousandth of the mean step aren't paired: there the centres' difference is their rounding)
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
                    double turned = 1 - centres.Dot(edge) / edge.SquareMagnitude;
                    values[i] = Math.Max(values[i], turned);
                    values[i + 1] = Math.Max(values[i + 1], turned);
                }
            }
            double worst = values.Max();
            // Far from cutting in at every point, a peak between them is too: refining it can't bring it to 1
            if (worst < 0.8)
            {
                return worst;
            }
            // The worst refined on the tests local to the contact: the clearance, the costly one, isn't a narrow peak
            foreach (int i in Enumerable.Range(0, values.Length).OrderByDescending(i => values[i]).Take(3))
            {
                double a = _points[Math.Max(0, i - 1)], b = _points[Math.Min(_points.Length - 1, i + 1)];
                const double golden = 0.6180339887498949;
                double c = b - golden * (b - a), d = a + golden * (b - a);
                double fc = At(r, c, false), fd = At(r, d, false);
                for (int k = 0; k < 30 && b - a > 1e-12 * (_last - _first); k++)
                {
                    if (fc > fd)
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
                worst = Math.Max(worst, Math.Max(fc, fd));
            }
            return worst;
        }

        /// <summary>The least radius at which the ball cuts into the wall, or infinity where none does up to a thousand times
        /// the edge's tightest radius: the largest radius found whose ball doesn't, its bracket closed to 1e-13.</summary>
        public double Limit(double guess)
        {
            if (_limit is { } known)
            {
                return known;
            }

            // Reach is r times a curvature that moves little with r, so r / Reach(r) is nearly the limit: a step to just past it,
            // either way, kept inside the bracket of radii found either side of 1 (else the bracket halved), closes in a few
            // tries where bisection alone took sixty
            // First on the tests local to the contact; then the clearance, the costly test, at the radius found, and only where the
            // ball cuts in there, the search again with it
            double lo = Search(guess, clear: false);
            if (double.IsFinite(lo) && lo > 0 && Reach(lo, clear: true) >= 1)
            {
                lo = Search(lo, clear: true);
            }
            if (double.IsPositiveInfinity(lo))
            {
                _limit = lo;
                return lo;
            }
            // Short of what's found by Margin, as the wall's curvature along the contact is sampled, not bounded
            _limit = lo * (1 - Margin);
            return _limit.Value;
        }

        // The largest radius found whose ball doesn't fail, its bracket closed to 1e-13; infinity past a thousand times the guess
        private double Search(double guess, bool clear)
        {
            double lo = 0, hi = double.PositiveInfinity, r = guess;
            for (int k = 0; k < 100; k++)
            {
                double reach = Reach(r, clear);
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
        /// How far short of the radius found the limit is taken, relatively: the same taper's limit found twice by different
        /// searches differed by 1.4e-6, and ChFi3d can be wrong by whole cubic millimetres just past a limit (review 1 of lane U4:
        /// 2.1 mm³ at 1e-7 past), so the found radius is not trusted to its last digits. A radius in the margin is refused, loud.
        /// </summary>
        public const double Margin = 1e-5;

        // r times the wall's curvature on the ball's side where the ball for the edge's point t touches it, or 0 where the ball's
        // contact lies past the wall's face (another face takes it there). The wall is cut along its parameter line that crosses
        // the edge there (u fixed where the edge runs along u, else v), and the contact is the first point along it, from the edge
        // into the face, where the ball's centre is at depth r: the depth's residual, of the ball's side's sign at the edge,
        // changes sign there, bracketed in 32 steps and closed by regula falsi. Every contact on the face is on such a line, so the
        // search can't miss one for want of a starting point, as a search confined to the plane square to the edge could (a
        // cylinder cut on a slant: its centres' ellipse shrinks off those planes as r nears its radius)
        // How near the ball for the edge's point t comes to failing, where 1 is the end (decision 6103, review 1 of this lane):
        // the most of how far in the ball touches the plane against the edge's radius of curvature there (below); r times the wall's curvature on the ball's side at its contact (the ball cutting into the wall there); one
        // less the speed of its centre along the edge, as a share of the edge's, seen in the plane (the contact's cusp, where the
        // centres stop running on and turn back: what ends a fillet of one radius, and what a wall that curves back under the
        // plane brings on while its curvature at the contact is still mild, as a loft pinched below the top); and, where the ball
        // comes nearer the wall than its radius anywhere along the section its contact is on, one and the share it reaches in
        // (the ball cutting into the wall away from its contact: other faces aren't searched, the wall's own section is). Infinity where no contact is found on the wall's face
        private double At(double r, double t, bool clear) => Judged(r, t, Locate(r, t, clear), clear);

        // The tests at one point, its contact found
        private double Judged(double r, double t, Located here, bool clear)
        {
            if (here.Kind != LocatedKind.Found)
            {
                return double.PositiveInfinity;
            }
            double value = here.Value;

            // How far in from the edge the ball touches the plane, against the edge's radius of curvature there: past it, the
            // planes square to the edge cross before they reach the contact, and a fillet built section by section in them (as
            // ChFi3d builds one) folds: twisted, or valid and wrong. Beside a wall of constant rate it's r·k/ρ, decision 5804's
            // limit; a loft pinched below the top, overhanging (k 3.37), reached it at 0.52 while the wall's curvature at the
            // contact was mild, and ChFi3d built it 12% off as a rolling ball up to the 1.971 the wall alone allowed (review 1)
            _curve.D2(t, out _, out Vector3D d1, out Vector3D d2);
            double speed = d1.Magnitude;
            if (speed > 0)
            {
                Vector3D side = new(_side), upward = new(_up);
                double bend = d1.Crossed(d2).Dot(side) / (speed * speed * speed);
                Vector3D inward = side.Crossed(d1) / speed;
                Vector3D reach = new(here.Edge, here.Centre);
                reach -= upward * reach.Dot(upward);
                double depth = reach.Dot(inward);
                if (bend > 0 && depth > 0)
                {
                    value = Math.Max(value, depth * bend);
                }

                // And the same with the contact where the corner at the edge puts it, r·k, k = tan(θ/2) from the faces' normals
                // there: decision 5804's ρ/k, point by point. Beside an overhang the measured contact passed the crossing up to 10%
                // later than the planes' own crossing (review 1: the pinched lofts, whose sections cross from 0.9 to 1 times the
                // limit the measured contact gave), and where the two differ nothing proves the later one, so the earlier stands
                _pcurve.D0(t, out Point2D uv);
                _wall.D1(uv.X, uv.Y, out _, out Vector3D su, out Vector3D sv);
                Vector3D normal = su.Crossed(sv) * _outward;
                if (bend > 0 && normal.Magnitude > 0)
                {
                    double theta = Math.Acos(Math.Clamp(normal.Dot(upward) / normal.Magnitude, -1, 1));
                    value = Math.Max(value, r * Math.Tan(theta / 2) * bend);
                }
            }
            if (clear && here.Nearest < r * (1 - 1e-6))
            {
                value = Math.Max(value, 1 + (r - here.Nearest) / r);
            }
            return value;
        }

        private enum LocatedKind { Found, Failed }

        private readonly record struct Located(LocatedKind Kind, Point3D Centre, double Value, Point3D Edge, double Nearest = double.PositiveInfinity)
        {
            public static Located Failed => new(LocatedKind.Failed, default, double.PositiveInfinity, default);
        }

        private Located Locate(double r, double t, bool clear = false)
        {
            _curve.D0(t, out Point3D e);
            _pcurve.D1(t, out Point2D uv, out Vector2D duv);
            bool alongU = Math.Abs(duv.X) >= Math.Abs(duv.Y);
            double w0 = alongU ? uv.Y : uv.X;
            (double lo, double hi) = alongU ? (_vMin, _vMax) : (_uMin, _uMax);
            double far = w0 - lo > hi - w0 ? lo : hi;
            double sr = _ball * r, scale = 1 + r;
            Vector3D up = new(_up);
            (double U, double V) At(double w) => alongU ? (uv.X, w) : (w, uv.Y);
            double? Residual(double w)
            {
                (double u, double v) = At(w);
                return Contact(u, v, sr) is { } c ? new Vector3D(e, c.Centre).Dot(up) + sr : null;
            }
            if (Residual(w0) is not { } previous || previous == 0)
            {
                return Located.Failed;
            }
            double a = w0;
            const int steps = 32;
            for (int k = 1; k <= steps; k++)
            {
                double b = w0 + (far - w0) * k / steps;
                if (Residual(b) is not { } next)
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
                        if (Residual(x) is not { } fx)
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
                    (double u, double v) = At(x);
                    if (Contact(u, v, sr) is not { } at)
                    {
                        return Located.Failed;
                    }

                    // The ball against the wall along the same section, edge to far side, where a wall pinched below the contact
                    // would meet it again
                    double nearest = double.PositiveInfinity;
                    if (clear)
                    {
                        double Distance(double w)
                        {
                            (double su, double sv) = At(w);
                            return _wall.Value(su, sv).DistanceTo(at.Centre);
                        }
                        const int samples = 16;
                        int best = 0;
                        for (int j = 0; j <= samples; j++)
                        {
                            double distance = Distance(w0 + (far - w0) * j / samples);
                            if (distance < nearest)
                            {
                                (nearest, best) = (distance, j);
                            }
                        }
                        // The nearest refined by golden section between its neighbours
                        double ga = w0 + (far - w0) * Math.Max(0, best - 1) / samples, gb = w0 + (far - w0) * Math.Min(samples, best + 1) / samples;
                        for (int step = 0; step < 24; step++)
                        {
                            double gc = gb - 0.6180339887498949 * (gb - ga), gd = ga + 0.6180339887498949 * (gb - ga);
                            double dc = Distance(gc), dd = Distance(gd);
                            nearest = Math.Min(nearest, Math.Min(dc, dd));
                            if (dc < dd)
                            {
                                gb = gd;
                            }
                            else
                            {
                                ga = gc;
                            }
                        }
                    }
                    return new Located(LocatedKind.Found, at.Centre, r * at.BallCurvature, e, nearest);
                }
                (a, previous) = (b, next);
            }
            // No ball touches both the plane and the face from this point: past the face's end, or past where the wall lets a
            // ball of r in at all (a half bead's quarter disc takes 1 at most). Not found, so judged as failing (loud): a wall too
            // short for the ball is refused, where it had been passed as another face's business
            return Located.Failed;
        }

        private readonly record struct ContactPoint(Point3D Centre, double BallCurvature);

        // The ball's centre for the wall's point (u, v), and the wall's largest principal curvature on the ball's side there. Null
        // where the wall's normal isn't defined
        private ContactPoint? Contact(double u, double v, double sr)
        {
            _wall.D2(u, v, out Point3D p, out Vector3D su, out Vector3D sv, out Vector3D suu, out Vector3D svv, out Vector3D suv);
            Vector3D cross = su.Crossed(sv);
            double length = cross.Magnitude;
            if (length <= 1e-14 * (su.Magnitude * sv.Magnitude) || length == 0)
            {
                return null;
            }
            Vector3D n = cross * (_outward / length);
            // The centre: the material's side for a convex edge, the other for a concave one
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
