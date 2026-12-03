// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Library;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// K-40b: every kind of surface a valid face may lie on, with every wrapper, against the face sampled. A list of the kinds
/// that continue past their bounds missed a wrapper four times (decisions 12501, 12602, and this lane's), each leaving a
/// box short without a word; a sweep over every kind and wrapper finds such a gap where a probe of one case doesn't.
/// </summary>
/// <remarks>
/// <para>
/// The kinds: the analytic surfaces, B-spline (open, rational, periodic in u) and Bézier (plain, rational) patches, each
/// bare, trimmed, offset, a trim of an offset and an offset of a trim; revolutions and extrusions of lines (a turned line
/// meeting the axis outside the faces, and a skew one), conics, a spline, a rational spline and a Bézier curve, each curve
/// bare, trimmed, offset and a trim of an offset, each sweep bare or offset; and the special cases below. Each kind's faces:
/// one inside its bounds, and one past each finite end of each direction that isn't periodic (a trim, a curve's trim or
/// knots, a spline's knots, a sphere's pole), arched out past it. Every face is valid: each edge has its pcurve, its 3D
/// curve interpolated through the pcurve's image, its tolerance half as much again as their distance apart.
/// </para>
/// <para>
/// Both boxes (<c>Bounds.Box</c>, the loose, and <c>Bounds.BoxOptimal</c>) must hold the face's sampled points, within 1e-9
/// of its size (at least 1), and its edges' 3D curves (the loose box within each edge's tolerance of them, as decision 12505
/// has it); and a box query must return a box: a throw is a failure. The sampled points are real points of the face (up to
/// its evaluation's rounding, far below that), found in its region as the case builds it, not by the classifier under test,
/// so a box short of them is short of the face: the comparison can't fail a box that holds. What the sampling may miss, so
/// how short a box could be unseen, is its own error bound, worked for each case and reported (the most of each, and with
/// KERF_BOX_LOG each case's): along each edge, 20,001 points of its pcurve's image and of its 3D curve, every local extreme
/// among them (not inside a plateau) refined by golden section to rounding, so an extreme is missed only where the
/// coordinate turns twice between two samples, by at most an eighth of its largest second difference; inside, an 81 × 81
/// grid of the region, each local extreme refined five times by a finer grid about it, every cell wholly inside bounded by
/// bilinear interpolation's error (an eighth of each of the cell's widths squared times that second partial, read at its
/// middle and doubled), and every cell whose bound passes the best point found halved, breadth first, until it doesn't
/// (twelve halvings and 3,000 cells at most), what is left reported. Cells across the face's boundary are left to the edges'
/// samples and to the refinement of every grid point that is a local extreme.
/// </para>
/// <para>
/// By default every fourth case runs (the same ones on every machine); KERF_BOX_SWEEP=1 runs them all. KERF_BOX_DUMP=path
/// writes every case's two boxes to the bit (with the valid twins of <see cref="MissingPcurveBoxTests"/>), so a change can
/// be shown to leave a face's boxes as they were; KERF_BOX_ONLY=a|b runs only the cases whose names hold one of those.
/// </para>
/// </remarks>
public class ValidFaceBoxSweepTests(ITestOutputHelper output)
{
    /// <summary>A face of the sweep: its surface, the rectangle of parameters it starts from, which side (0 v low, 1 u high,
    /// 2 v high, 3 u low, as <see cref="FaceBoundaryBoxTests.Side"/>) is arched out and by what share of the span across it.</summary>
    internal sealed record SweepCase(string Name, Func<Surface> Make, (double U1, double U2, double V1, double V2) Rect, int Arched, double Share);

    /// <summary>
    /// Cases short or throwing today, by name and box: each fix takes its own off (decision 12701), so a case closed or a new
    /// one short fails.
    /// </summary>
    internal static readonly HashSet<string> KnownShort = new(StringComparer.Ordinal)
    {
        "extrusion of offset bezier curve, past u high: loose",
        "extrusion of offset bezier curve, past u low: loose",
        "extrusion of offset rational spline, past u high: loose",
        "extrusion of offset rational spline, past u low: loose",
        "extrusion of offset spline, past u low: loose",
        "extrusion of trimmed bezier curve, past u high: loose",
        "extrusion of trimmed bezier curve, past u low: loose",
        "extrusion of trimmed circle, past u high: loose",
        "extrusion of trimmed circle, past u low: loose",
        "extrusion of trimmed ellipse, past u high: loose",
        "extrusion of trimmed ellipse, past u low: loose",
        "extrusion of trimmed hyperbola, past u high: loose",
        "extrusion of trimmed hyperbola, past u low: loose",
        "extrusion of trimmed line, past u high: loose",
        "extrusion of trimmed line, past u low: loose",
        "extrusion of trimmed offset bezier curve, past u high: loose",
        "extrusion of trimmed offset bezier curve, past u low: loose",
        "extrusion of trimmed offset circle, past u high: loose",
        "extrusion of trimmed offset circle, past u low: loose",
        "extrusion of trimmed offset line, past u high: loose",
        "extrusion of trimmed offset line, past u low: loose",
        "extrusion of trimmed offset rational spline, past u low: loose",
        "extrusion of trimmed offset skew line, past u high: loose",
        "extrusion of trimmed offset skew line, past u low: loose",
        "extrusion of trimmed offset spline, past u low: loose",
        "extrusion of trimmed parabola, past u high: loose",
        "extrusion of trimmed parabola, past u low: loose",
        "extrusion of trimmed rational spline, past u high: loose",
        "extrusion of trimmed rational spline, past u low: loose",
        "extrusion of trimmed skew line, past u high: loose",
        "extrusion of trimmed skew line, past u low: loose",
        "extrusion of trimmed spline, past u high: loose",
        "extrusion of trimmed spline, past u low: loose",
        "item 1: offset bspline cut: optimal",
        "offset -0.3 of a turned line of slope -1 across the axis: optimal",
        "offset -0.3 of a turned line of slope 1 across the axis: optimal",
        "offset -1 of a turned line of slope -1 across the axis: optimal",
        "offset -1 of a turned line of slope 1 across the axis: optimal",
        "offset 0.3 of a turned line of slope -1 across the axis: optimal",
        "offset 0.3 of a turned line of slope 1 across the axis: optimal",
        "offset 1 of a turned line of slope -1 across the axis: optimal",
        "offset 1 of a turned line of slope 1 across the axis: optimal",
        "offset extrusion of offset bezier curve, past u high: loose",
        "offset extrusion of offset bezier curve, past u low: loose",
        "offset extrusion of offset rational spline, past u low: loose",
        "offset extrusion of offset spline, past u low: loose",
        "offset extrusion of trimmed bezier curve, past u high: loose",
        "offset extrusion of trimmed bezier curve, past u low: loose",
        "offset extrusion of trimmed circle, past u high: loose",
        "offset extrusion of trimmed ellipse, past u high: loose",
        "offset extrusion of trimmed hyperbola, past u high: loose",
        "offset extrusion of trimmed hyperbola, past u low: loose",
        "offset extrusion of trimmed offset bezier curve, past u high: loose",
        "offset extrusion of trimmed offset bezier curve, past u low: loose",
        "offset extrusion of trimmed offset rational spline, past u low: loose",
        "offset extrusion of trimmed offset spline, past u low: loose",
        "offset extrusion of trimmed rational spline, past u high: loose",
        "offset extrusion of trimmed rational spline, past u low: loose",
        "offset extrusion of trimmed spline, past u low: loose",
        "offset revolution of hyperbola, inside: optimal",
        "offset revolution of offset hyperbola, inside: optimal",
        "offset revolution of offset parabola, inside: optimal",
        "offset revolution of offset rational spline, past v high: loose",
        "offset revolution of offset rational spline, past v low: loose",
        "offset revolution of parabola, inside: optimal",
        "offset revolution of trimmed bezier curve, past v high: loose",
        "offset revolution of trimmed bezier curve, past v low: loose",
        "offset revolution of trimmed circle, past v high: loose",
        "offset revolution of trimmed ellipse, past v high: loose",
        "offset revolution of trimmed line, past v low: loose",
        "offset revolution of trimmed offset circle, past v high: loose",
        "offset revolution of trimmed offset line, past v low: loose",
        "offset revolution of trimmed offset skew line, past v low: loose",
        "offset revolution of trimmed rational spline, past v high: loose",
        "offset revolution of trimmed rational spline, past v low: loose",
        "offset revolution of trimmed skew line, past v low: loose",
        "offset revolution of trimmed spline, past v low: loose",
        "offset sphere, past v high: loose",
        "offset sphere, past v low: loose",
        "offset trimmed cone, past u high: loose",
        "offset trimmed cone, past u low: loose",
        "offset trimmed cone, past v high: loose",
        "offset trimmed cone, past v low: loose",
        "offset trimmed cylinder, past u high: loose",
        "offset trimmed cylinder, past u low: loose",
        "offset trimmed cylinder, past v high: loose",
        "offset trimmed cylinder, past v low: loose",
        "offset trimmed plane, past u high: loose",
        "offset trimmed plane, past u low: loose",
        "offset trimmed plane, past v high: loose",
        "offset trimmed plane, past v low: loose",
        "offset trimmed sphere, past u high: loose",
        "offset trimmed sphere, past u low: loose",
        "offset trimmed sphere, past v high: loose",
        "offset trimmed sphere, past v low: loose",
        "offset trimmed torus, past u high: loose",
        "offset trimmed torus, past u low: loose",
        "offset trimmed torus, past v high: loose",
        "offset trimmed torus, past v low: loose",
        "revolution of offset rational spline, past v high: loose",
        "revolution of offset rational spline, past v low: loose",
        "revolution of offset spline, past v high: loose",
        "revolution of trimmed bezier curve, past v high: loose",
        "revolution of trimmed bezier curve, past v low: loose",
        "revolution of trimmed circle, past v high: loose",
        "revolution of trimmed circle, past v low: loose",
        "revolution of trimmed ellipse, past v high: loose",
        "revolution of trimmed ellipse, past v low: loose",
        "revolution of trimmed hyperbola, past v high: loose",
        "revolution of trimmed hyperbola, past v low: loose",
        "revolution of trimmed line, past v high: loose",
        "revolution of trimmed line, past v low: loose",
        "revolution of trimmed offset circle, past v high: loose",
        "revolution of trimmed offset circle, past v low: loose",
        "revolution of trimmed offset hyperbola, past v high: loose",
        "revolution of trimmed offset hyperbola, past v low: loose",
        "revolution of trimmed offset line, past v high: loose",
        "revolution of trimmed offset line, past v low: loose",
        "revolution of trimmed offset rational spline, past v high: loose",
        "revolution of trimmed offset skew line, past v high: loose",
        "revolution of trimmed offset skew line, past v low: loose",
        "revolution of trimmed offset spline, past v high: loose",
        "revolution of trimmed parabola, past v high: loose",
        "revolution of trimmed parabola, past v low: loose",
        "revolution of trimmed rational spline, past v high: loose",
        "revolution of trimmed rational spline, past v low: loose",
        "revolution of trimmed skew line, past v high: loose",
        "revolution of trimmed skew line, past v low: loose",
        "revolution of trimmed spline, past v high: loose",
        "revolution of trimmed spline, past v low: loose",
        "trimmed cone, past v high: loose",
        "trimmed cone, past v low: loose",
        "trimmed cylinder, past v high: loose",
        "trimmed cylinder, past v low: loose",
        "trimmed offset cone, past u high: loose",
        "trimmed offset cone, past u low: loose",
        "trimmed offset cone, past v high: loose",
        "trimmed offset cone, past v low: loose",
        "trimmed offset cylinder, past u high: loose",
        "trimmed offset cylinder, past u low: loose",
        "trimmed offset cylinder, past v high: loose",
        "trimmed offset cylinder, past v low: loose",
        "trimmed offset plane, past u high: loose",
        "trimmed offset plane, past u low: loose",
        "trimmed offset plane, past v high: loose",
        "trimmed offset plane, past v low: loose",
        "trimmed offset sphere, past u high: loose",
        "trimmed offset sphere, past u low: loose",
        "trimmed offset sphere, past v high: loose",
        "trimmed offset sphere, past v low: loose",
        "trimmed offset torus, past u high: loose",
        "trimmed offset torus, past u low: loose",
        "trimmed offset torus, past v high: loose",
        "trimmed offset torus, past v low: loose",
    };

    private static readonly CoordinateSystem Frame = new(new Point3D(1, 2, 3), new Direction3D(0.2, 0.1, 1), new Direction3D(1, 0, -0.2));
    private static readonly Axis3D AxisZ = new(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
    private static readonly Direction3D InPlane = new(0, 1, 0);

    // The analytic and spline surfaces
    private static readonly (string Name, Func<Surface> Make)[] Bases =
    [
        ("plane", () => new PlaneSurface(Frame)),
        ("cylinder", () => new CylindricalSurface(Frame, 5)),
        ("cone", () => new ConicalSurface(Frame, 0.3, 5)),
        ("sphere", () => new SphericalSurface(Frame, 5)),
        ("torus", () => FaceBoundaryBoxTests.TiltedTorus()),
        ("bspline", () => KnotOverhangBoxTests.Make(KnotOverhangBoxTests.Kind.Open)),
        ("rational bspline", () => KnotOverhangBoxTests.Make(KnotOverhangBoxTests.Kind.Rational)),
        ("periodic bspline", () => KnotOverhangBoxTests.Make(KnotOverhangBoxTests.Kind.PeriodicInU)),
        ("bezier", () => KnotOverhangBoxTests.Make(KnotOverhangBoxTests.Kind.Bezier)),
        ("rational bezier", () => KnotOverhangBoxTests.Make(KnotOverhangBoxTests.Kind.RationalBezier)),
    ];

    // Curves in the xz plane, away from the z axis but for the turned line, which meets it at z = -30, below every face
    private static readonly (string Name, Func<Curve3D> Make)[] Curves =
    [
        ("line", () => new LineCurve3D(new Point3D(10, 0, 0), new Direction3D(1, 0, 3))),
        ("skew line", () => new LineCurve3D(new Point3D(10, 0, 0), new Direction3D(0.3, 1, 3))),
        ("circle", () => new CircleCurve3D(new Frame3D(new Point3D(10, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 3)),
        ("ellipse", () => new EllipseCurve3D(new Frame3D(new Point3D(10, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 4, 2)),
        ("parabola", () => new ParabolaCurve3D(new Frame3D(new Point3D(10, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 1)),
        ("hyperbola", () => new HyperbolaCurve3D(new Frame3D(new Point3D(12, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 2, 1)),
        ("spline", () => PeakedMeridian()),
        ("rational spline", () => new BSplineCurve3D([new Point3D(6.775, 0, 0), new Point3D(18.275, 0, 2), new Point3D(19.775, 0, 4)], [0, 1], [3, 3], 2, weights: [0.7, 2.5, 1.2])),
        ("bezier curve", () => new BezierCurve3D([new Point3D(6.775, 0, 0), new Point3D(18.275, 0, 2), new Point3D(19.775, 0, 4), new Point3D(12, 0, 7)])),
    ];

    // The meridian of decision 12602's review: x = 20 - 10 (v - 1.15)², greatest past its knots
    internal static BSplineCurve3D PeakedMeridian() =>
        new([new Point3D(6.775, 0, 0), new Point3D(18.275, 0, 2), new Point3D(19.775, 0, 4)], [0, 1], [3, 3], 2);

    // Whether a range's ends are finite: an unbounded direction's ends are ±2e100 (Precision::Infinite), not ∞
    private static bool Finite(double a, double b) => Math.Abs(a) < 1e99 && Math.Abs(b) < 1e99;

    private static Surface TrimOf(Surface s)
    {
        s.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        (double, double) Part(double a, double b, bool periodic, double period) =>
            periodic ? (a + 0.2 * period, a + 0.8 * period) : Finite(a, b) ? (a + 0.1 * (b - a), b - 0.1 * (b - a)) : (-3, 3);
        var (a1, a2) = Part(u1, u2, s.IsUPeriodic, s.IsUPeriodic ? s.UPeriod : 0);
        var (b1, b2) = Part(v1, v2, s.IsVPeriodic, s.IsVPeriodic ? s.VPeriod : 0);
        return new TrimmedSurface(s, a1, a2, b1, b2);
    }

    private static Curve3D TrimOf(Curve3D c)
    {
        double a = c.FirstParameter, b = c.LastParameter;
        var (t1, t2) = c.IsPeriodic ? (0.3, 1.0) : Finite(a, b) ? (a + 0.1 * (b - a), b - 0.1 * (b - a)) : (-1.0, 1.0);
        return new TrimmedCurve3D(c, t1, t2);
    }

    /// <summary>Every kind, with its wrappers, by name.</summary>
    internal static IEnumerable<(string Name, Func<Surface> Make)> Kinds()
    {
        foreach (var (name, make) in Bases)
        {
            yield return (name, make);
            yield return ($"trimmed {name}", () => TrimOf(make()));
            yield return ($"offset {name}", () => new OffsetSurface(make(), 0.5));
            yield return ($"trimmed offset {name}", () => TrimOf(new OffsetSurface(make(), 0.5)));
            yield return ($"offset trimmed {name}", () => new OffsetSurface(TrimOf(make()), 0.5));
        }
        foreach (var (name, make) in Curves)
        {
            (string, Func<Curve3D>)[] wrapped =
            [
                (name, make),
                ($"trimmed {name}", () => TrimOf(make())),
                ($"offset {name}", () => new OffsetCurve3D(make(), 0.5, InPlane)),
                ($"trimmed offset {name}", () => TrimOf(new OffsetCurve3D(make(), 0.5, InPlane))),
            ];
            foreach (var (curveName, curve) in wrapped)
            {
                Func<Surface> rev = () => new RevolutionSurface(curve(), AxisZ);
                Func<Surface> ext = () => new ExtrusionSurface(curve(), new Direction3D(0, 0.3, 1));
                yield return ($"revolution of {curveName}", rev);
                yield return ($"offset revolution of {curveName}", () => new OffsetSurface(rev(), 0.2));
                yield return ($"extrusion of {curveName}", ext);
                yield return ($"offset extrusion of {curveName}", () => new OffsetSurface(ext(), 0.2));
            }
        }
    }

    /// <summary>Every case: each kind's faces, then the special cases.</summary>
    internal static IEnumerable<SweepCase> Cases()
    {
        foreach (var (name, make) in Kinds())
        {
            Surface s = make();
            s.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
            (double, double) Inside(double a, double b, bool periodic) =>
                periodic ? (0.3, 1.5) : Finite(a, b) ? (a + 0.3 * (b - a), a + 0.7 * (b - a)) : (-1, 1);
            var (iu1, iu2) = Inside(u1, u2, s.IsUPeriodic);
            var (iv1, iv2) = Inside(v1, v2, s.IsVPeriodic);
            // Arched out by 0.3 of the span: its peak, 0.75 of that, stays inside a finite range's middle
            yield return new SweepCase($"{name}, inside", make, (iu1, iu2, iv1, iv2), 2, 0.3);
            // Past each finite end that isn't periodic: the rectangle 0.1 to 0.4 of the range in from it, arched 0.9 of its width
            // out, so it reaches 0.1 of the range past the end
            foreach (bool alongU in new[] { true, false })
            {
                (double a, double b, bool periodic) = alongU ? (u1, u2, s.IsUPeriodic) : (v1, v2, s.IsVPeriodic);
                if (periodic || !Finite(a, b))
                {
                    continue;
                }
                double w = b - a;
                foreach (bool high in new[] { false, true })
                {
                    var (t1, t2) = high ? (b - 0.4 * w, b - 0.1 * w) : (a + 0.1 * w, a + 0.4 * w);
                    var rect = alongU ? (t1, t2, iv1, iv2) : (iu1, iu2, t1, t2);
                    int side = alongU ? (high ? 1 : 3) : (high ? 2 : 0);
                    yield return new SweepCase($"{name}, past {(alongU ? "u" : "v")} {(high ? "high" : "low")}", make, rect, side, 0.9);
                }
            }
        }
        foreach (SweepCase special in Specials())
        {
            yield return special;
        }
    }

    // The special cases: the lane's item 1 (an offset spline whose optimal box AdjustFaceBox cut 0.118 short); offsets of
    // turned lines that cross the axis (a double cone, the offset two pieces moved opposite ways), outward and inward; and
    // offsets of extrusions whose normal flips (a curve with a cusp, a circle extruded in its own plane)
    private static IEnumerable<SweepCase> Specials()
    {
        yield return new SweepCase("item 1: offset bspline cut", () => new OffsetSurface(KnotOverhangBoxTests.Make(KnotOverhangBoxTests.Kind.Open), 0.5),
                                   (0.6, 2.2, 0.6, 2.2), 2, 0.3);
        foreach (double slope in new[] { 1.0, -1.0 })
        {
            foreach (double offset in new[] { 0.3, -0.3, 1.0, -1.0 })
            {
                Func<Surface> make = () => new OffsetSurface(new RevolutionSurface(new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, slope)), AxisZ), offset);
                string name = FormattableString.Invariant($"offset {offset} of a turned line of slope {slope} across the axis");
                yield return new SweepCase(name, make, (-0.5, 0.5, -0.5877, 0.4123), -1, 0);
                yield return new SweepCase(name + ", off it", make, (0.3, 1.2, 0.4123, 1.4123), -1, 0);
            }
        }
        // A cubic with a cusp at t = 1/2 (its derivative vanishes there), extruded across its plane
        Func<Curve3D> cusp = () => new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(1, 0, 1), new Point3D(0, 0, 1), new Point3D(1, 0, 0)]);
        foreach (double offset in new[] { 0.1, -0.1 })
        {
            yield return new SweepCase(FormattableString.Invariant($"offset {offset} of an extrusion of a cusp"),
                                       () => new OffsetSurface(new ExtrusionSurface(cusp(), InPlane), offset), (0.3, 0.7, -0.3, 0.3), -1, 0);
            yield return new SweepCase(FormattableString.Invariant($"offset {offset} of an extrusion of a cusp, off it"),
                                       () => new OffsetSurface(new ExtrusionSurface(cusp(), InPlane), offset), (0.05, 0.4, -0.3, 0.3), -1, 0);
            // A circle extruded along a direction in its plane: its tangent runs along the extrusion at the top and bottom
            yield return new SweepCase(FormattableString.Invariant($"offset {offset} of a circle extruded in its plane"),
                                       () => new OffsetSurface(new ExtrusionSurface(new CircleCurve3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 2), new Direction3D(1, 0, 0)), offset),
                                       (1.2, 2.0, -0.3, 0.3), -1, 0);
        }
    }

    /// <summary>
    /// The face over the rectangle, the side given arched out of it by the share of the span across it (a cubic out and back,
    /// its peak 0.75 of the share). Each side's 3D curve is interpolated through 201 points of its pcurve's image (a point
    /// where the surface can't be evaluated left out), its tolerance half as much again as their largest distance apart.
    /// </summary>
    internal static Face Make(Surface surface, (double U1, double U2, double V1, double V2) r, int arched, double share)
    {
        var builder = new BrepBuilder();
        Point2D[] corners = [new(r.U1, r.V1), new(r.U2, r.V1), new(r.U2, r.V2), new(r.U1, r.V2)];
        Vertex[] vertices = [.. corners.Select(c => TestShapes.Vertex(Value(surface, c) ?? throw new InvalidOperationException("A corner can't be evaluated")))];
        Face face = new();
        builder.MakeFace(ref face, surface, 1e-7);
        Wire wire = new();
        builder.MakeWire(ref wire);
        (int From, int To, bool AlongU, Vector2D Out)[] sides =
        [
            (0, 1, true, new Vector2D(0, -(r.V2 - r.V1))), (1, 2, false, new Vector2D(r.U2 - r.U1, 0)),
            (3, 2, true, new Vector2D(0, r.V2 - r.V1)), (0, 3, false, new Vector2D(-(r.U2 - r.U1), 0)),
        ];
        for (int k = 0; k < 4; k++)
        {
            var (from, to, alongU, outward) = sides[k];
            Point2D a = corners[from], b = corners[to];
            double t1 = alongU ? a.X : a.Y, t2 = alongU ? b.X : b.Y;
            Curve2D pcurve = new LineCurve2D(new Point2D(alongU ? 0 : a.X, alongU ? a.Y : 0), alongU ? new Direction2D(1, 0) : new Direction2D(0, 1));
            if (arched == k && share != 0)
            {
                Point2D At(double s, double off) => new(a.X + (b.X - a.X) * s + outward.X * share * off, a.Y + (b.Y - a.Y) * s + outward.Y * share * off);
                pcurve = new BSplineCurve2D([At(0, 0), At(1.0 / 3, 1), At(2.0 / 3, 1), At(1, 0)], [t1, t2], [4, 4], 3);
            }
            var parameters = new List<double>();
            var points = new List<Point3D>();
            for (int i = 0; i <= 200; i++)
            {
                double t = t1 + (t2 - t1) * i / 200;
                if (Value(surface, pcurve.Value(t)) is { } p)
                {
                    parameters.Add(t);
                    points.Add(p);
                }
            }
            var pa = new NCollection_Array1<Point3D>(1, points.Count);
            var ta = new NCollection_Array1<double>(1, points.Count);
            for (int i = 0; i < points.Count; i++)
            {
                pa[i + 1] = points[i];
                ta[i + 1] = parameters[i];
            }
            Curve3D curve = new Interpolate(3, points.Count, pa, ta).Curve()!;
            double gap = 0;
            for (int i = 0; i <= 2000; i++)
            {
                double t = t1 + (t2 - t1) * i / 2000;
                if (Value(surface, pcurve.Value(t)) is { } p)
                {
                    gap = Math.Max(gap, curve.Value(t).DistanceTo(p));
                }
            }
            double tolerance = Math.Max(1e-7, 1.5 * gap);
            Edge edge = TestShapes.Edge(curve, t1, t2, vertices[from], vertices[to]);
            builder.UpdateEdge(edge, pcurve, face, tolerance);
            builder.UpdateVertex(vertices[from], Value(surface, a)!.Value, tolerance);
            builder.UpdateVertex(vertices[to], Value(surface, b)!.Value, tolerance);
            builder.Add(wire, k < 2 ? edge : edge.Reversed());
        }
        wire.Closed(true);
        builder.Add(face, wire);
        return TestShapes.Frozen(face);
    }

    // The surface's point, or null where it isn't defined (an offset at a point whose normal isn't)
    private static Point3D? Value(Surface s, Point2D q)
    {
        try
        {
            return s.Value(q.X, q.Y);
        }
        catch (Exception ex) when (ex is DomainErrorException or InvalidOperationException)
        {
            return null;
        }
    }

    /// <summary>
    /// Whether the parameters lie strictly inside the face, as the case builds it: the rectangle, and on the arched side the
    /// cubic out and back (its offset across the side 3·s·(1 − s) times the share of the span, s along the side). The face's
    /// own classifier isn't asked: the region is known exactly, and the truth mustn't lean on the code it checks.
    /// </summary>
    internal static Func<double, double, bool> Region(SweepCase c)
    {
        var (u1, u2, v1, v2) = c.Rect;
        double mu = 1e-12 * Math.Max(1, Math.Max(Math.Abs(u1), Math.Abs(u2))), mv = 1e-12 * Math.Max(1, Math.Max(Math.Abs(v1), Math.Abs(v2)));
        return (u, v) =>
        {
            bool inU = u > u1 + mu && u < u2 - mu, inV = v > v1 + mv && v < v2 - mv;
            if (inU && inV)
            {
                return true;
            }
            if (c.Arched < 0 || c.Share == 0)
            {
                return false;
            }
            bool alongU = c.Arched is 0 or 2;
            double s = alongU ? (u - u1) / (u2 - u1) : (v - v1) / (v2 - v1);
            if (!(s > 0 && s < 1) || !(alongU ? inU : inV))
            {
                return false;
            }
            double bulge = 3 * s * (1 - s) * c.Share * (alongU ? v2 - v1 : u2 - u1);
            return c.Arched switch
            {
                0 => v <= v1 + mv && v > v1 - bulge + mv,
                2 => v >= v2 - mv && v < v2 + bulge - mv,
                1 => u >= u2 - mu && u < u2 + bulge - mu,
                _ => u <= u1 + mu && u > u1 - bulge + mu,
            };
        };
    }

    /// <summary>
    /// The face's points, refined, as six signed extremes (−x, −y, −z, x, y, z): the surface's (along each pcurve and over the
    /// inside), and the edges' 3D curves', as they are and less each edge's tolerance (a loose box holds a curved face's 3D
    /// curves only within their tolerance, decision 12505); and the sampling's error bound (the most it may miss by, as
    /// worked in the remarks above), for the edges and for the inside apart.
    /// </summary>
    internal static (double[] Reach, double[] Curves, double[] CurvesWithin, double EdgeBound, double InsideBound) Truth(Face face, Func<double, double, bool> region)
    {
        Surface surface = Tool.Surface(face, out _)!;
        double[] Empty() => [double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity];
        double[] reach = Empty(), curves = Empty(), within = Empty();
        Action<Point3D> Into(double[] into, double less) => p =>
        {
            double[] signed = [-p.X, -p.Y, -p.Z, p.X, p.Y, p.Z];
            for (int k = 0; k < 6; k++)
            {
                into[k] = Math.Max(into[k], signed[k] - less);
            }
        };
        Action<Point3D> add = Into(reach, 0);
        double edgeBound = 0;
        double u1 = double.MaxValue, u2 = double.MinValue, v1 = double.MaxValue, v2 = double.MinValue;
        foreach (Edge edge in face.AllEdges())
        {
            Curve2D pcurve = Tool.CurveOnSurface(edge, face, out double f, out double l)!;
            Curve3D curve = Tool.Curve(edge, out _, out double cf, out double cl)!;
            double tolerance = Tool.Tolerance(edge);
            edgeBound = Math.Max(edgeBound, AlongCurve(t => Value(surface, pcurve.Value(t)), f, l, add));
            Action<Point3D> exact = Into(curves, 0), less = Into(within, tolerance);
            edgeBound = Math.Max(edgeBound, AlongCurve(t => curve.Value(t), cf, cl, p => { exact(p); less(p); }));
            for (int i = 0; i <= 200; i++)
            {
                Point2D q = pcurve.Value(f + (l - f) * i / 200);
                (u1, u2, v1, v2) = (Math.Min(u1, q.X), Math.Max(u2, q.X), Math.Min(v1, q.Y), Math.Max(v2, q.Y));
            }
        }
        double insideBound = Inside(surface, region, u1, u2, v1, v2, reach, add);
        return (reach, curves, within, edgeBound, insideBound);
    }

    // 20,001 points along a curve, every local extreme of each coordinate among them refined by golden section; the bound is
    // an eighth of the largest second difference (a coordinate turning twice between samples rises above them by at most that)
    private static double AlongCurve(Func<double, Point3D?> eval, double a, double b, Action<Point3D> add)
    {
        const int n = 20000;
        var c = new double[n + 1][];
        for (int i = 0; i <= n; i++)
        {
            if (eval(a + (b - a) * i / n) is { } p)
            {
                c[i] = [p.X, p.Y, p.Z];
                add(p);
            }
        }
        double bound = 0;
        for (int i = 1; i < n; i++)
        {
            if (c[i - 1] is null || c[i] is null || c[i + 1] is null)
            {
                continue;
            }
            for (int k = 0; k < 3; k++)
            {
                double d2 = c[i - 1][k] - 2 * c[i][k] + c[i + 1][k];
                bound = Math.Max(bound, Math.Abs(d2) / 8);
                foreach (int sign in new[] { -1, 1 })
                {
                    // A local extreme among the samples, not inside a plateau (a coordinate constant along the curve has
                    // nothing between its samples to find)
                    double here = sign * c[i][k], before = sign * c[i - 1][k], after = sign * c[i + 1][k];
                    if (here >= before && here >= after && (here > before || here > after))
                    {
                        Golden(t => eval(t) is { } q ? sign * Coordinate(q, k) : double.NegativeInfinity, a + (b - a) * (i - 1) / n, a + (b - a) * (i + 1) / n, eval, add);
                    }
                }
            }
        }
        return bound;
    }

    private static double Coordinate(Point3D p, int k) => k == 0 ? p.X : k == 1 ? p.Y : p.Z;

    // Golden-section search for the greatest of f over [lo, hi], each point tried added
    private static void Golden(Func<double, double> f, double lo, double hi, Func<double, Point3D?> eval, Action<Point3D> add)
    {
        double g = (Math.Sqrt(5) - 1) / 2;
        double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo), f1 = f(x1), f2 = f(x2);
        for (int i = 0; i < 80 && hi - lo > 1e-15 * Math.Max(1, Math.Abs(lo)); i++)
        {
            if (f1 >= f2)
            {
                (hi, x2, f2) = (x2, x1, f1);
                x1 = hi - g * (hi - lo);
                f1 = f(x1);
            }
            else
            {
                (lo, x1, f1) = (x1, x2, f2);
                x2 = lo + g * (hi - lo);
                f2 = f(x2);
            }
        }
        foreach (double t in new[] { lo, x1, x2, hi })
        {
            if (eval(t) is { } p)
            {
                add(p);
            }
        }
    }

    // The inside: an 81 × 81 grid of the range the pcurves reach, in the face's region; each grid point that is a local
    // extreme of a coordinate refined five times by a finer grid about it (11 × 11 over two cells each way, then over the best of those); each cell wholly inside bounded by bilinear
    // interpolation's error and halved where that bound passes the best point found, eight times at most. Returns the most any
    // cell wholly inside may still pass the best point by
    private static double Inside(Surface surface, Func<double, double, bool> region, double u1, double u2, double v1, double v2, double[] reach, Action<Point3D> add)
    {
        const int n = 80;
        double du = (u2 - u1) / n, dv = (v2 - v1) / n;
        var grid = new double[n + 1, n + 1][];
        bool In(double u, double v) => region(u, v);
        double[]? At(double u, double v)
        {
            if (!In(u, v) || Value(surface, new Point2D(u, v)) is not { } p)
            {
                return null;
            }
            add(p);
            return [p.X, p.Y, p.Z];
        }
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= n; j++)
            {
                grid[i, j] = At(u1 + du * i, v1 + dv * j)!;
            }
        }
        // Local extremes of the grid, refined
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= n; j++)
            {
                if (grid[i, j] is not { } c)
                {
                    continue;
                }
                for (int k = 0; k < 3; k++)
                {
                    foreach (int sign in new[] { -1, 1 })
                    {
                        bool extreme = true, above = false;
                        for (int a = -1; a <= 1 && extreme; a++)
                        {
                            for (int b = -1; b <= 1 && extreme; b++)
                            {
                                int ii = i + a, jj = j + b;
                                if (ii >= 0 && ii <= n && jj >= 0 && jj <= n && grid[ii, jj] is { } o)
                                {
                                    extreme &= !(sign * o[k] > sign * c[k]);
                                    above |= sign * c[k] > sign * o[k];
                                }
                            }
                        }
                        // Not inside a plateau: a coordinate constant over the face has nothing between the grid's points
                        if (extreme && above)
                        {
                            Refine(surface, In, u1 + du * i, v1 + dv * j, du, dv, k, sign, add);
                        }
                    }
                }
            }
        }
        // Cells wholly inside, bounded, and the ones whose bound passes the best point found halved, breadth first, up to a
        // budget of cells; the residual is the most any cell left may pass it by
        var cells = new List<(double A0, double A1, double B0, double B1, int Depth)>();
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                if (grid[i, j] is not null && grid[i + 1, j] is not null && grid[i, j + 1] is not null && grid[i + 1, j + 1] is not null)
                {
                    cells.Add((u1 + du * i, u1 + du * (i + 1), v1 + dv * j, v1 + dv * (j + 1), 0));
                }
            }
        }
        double size = Math.Sqrt(Enumerable.Range(0, 3).Sum(k => (reach[3 + k] + reach[k]) * (reach[3 + k] + reach[k])));
        double target = 1e-10 * Math.Max(1, size), residual = 0;
        int budget = 3000;
        var queue = new Queue<(double A0, double A1, double B0, double B1, int Depth)>(cells);
        while (queue.Count > 0)
        {
            var c = queue.Dequeue();
            double over = Over(surface, c.A0, c.A1, c.B0, c.B1, reach);
            if (over <= target)
            {
                continue;
            }
            if (c.Depth >= 12 || budget <= 0)
            {
                residual = Math.Max(residual, over);
                continue;
            }
            double am = 0.5 * (c.A0 + c.A1), bm = 0.5 * (c.B0 + c.B1);
            foreach (var (u, v) in new[] { (am, bm), (am, c.B0), (am, c.B1), (c.A0, bm), (c.A1, bm) })
            {
                if (In(u, v) && Value(surface, new Point2D(u, v)) is { } p)
                {
                    add(p);
                }
            }
            budget -= 4;
            queue.Enqueue((c.A0, am, c.B0, bm, c.Depth + 1));
            queue.Enqueue((am, c.A1, c.B0, bm, c.Depth + 1));
            queue.Enqueue((c.A0, am, bm, c.B1, c.Depth + 1));
            queue.Enqueue((am, c.A1, bm, c.B1, c.Depth + 1));
        }
        return residual;
    }

    // How far a cell's bound passes the best point found, over the six signed coordinates: the greatest corner plus bilinear
    // interpolation's error, an eighth of each width squared times that second partial, read at the cell's middle and doubled
    private static double Over(Surface surface, double a0, double a1, double b0, double b1, double[] reach)
    {
        Point3D?[] corners = [Value(surface, new(a0, b0)), Value(surface, new(a1, b0)), Value(surface, new(a0, b1)), Value(surface, new(a1, b1))];
        if (corners.Any(c => c is null))
        {
            return 0;
        }
        try
        {
            surface.D2(0.5 * (a0 + a1), 0.5 * (b0 + b1), out _, out _, out _, out Vector3D uu, out Vector3D vv, out _);
            double[] fuu = [uu.X, uu.Y, uu.Z], fvv = [vv.X, vv.Y, vv.Z];
            double worst = double.NegativeInfinity;
            for (int k = 0; k < 3; k++)
            {
                double err = 2 * ((a1 - a0) * (a1 - a0) * Math.Abs(fuu[k]) + (b1 - b0) * (b1 - b0) * Math.Abs(fvv[k])) / 8;
                foreach (int sign in new[] { -1, 1 })
                {
                    double top = corners.Max(c => sign * Coordinate(c!.Value, k)) + err;
                    worst = Math.Max(worst, top - reach[sign > 0 ? 3 + k : k]);
                }
            }
            return worst;
        }
        catch (Exception ex) when (ex is DomainErrorException or InvalidOperationException)
        {
            return 0;
        }
    }

    // A finer grid about a grid point, five times over, each time about the best point of the coordinate it found
    private static void Refine(Surface surface, Func<double, double, bool> inside, double u, double v, double du, double dv, int k, int sign, Action<Point3D> add)
    {
        double bu = u, bv = v, best = double.NegativeInfinity;
        for (int level = 0; level < 5; level++)
        {
            double cu = bu, cv = bv;
            for (int i = -5; i <= 5; i++)
            {
                for (int j = -5; j <= 5; j++)
                {
                    double pu = cu + du * i / 2.5, pv = cv + dv * j / 2.5;
                    if (!inside(pu, pv) || Value(surface, new Point2D(pu, pv)) is not { } p)
                    {
                        continue;
                    }
                    add(p);
                    if (sign * Coordinate(p, k) > best)
                    {
                        (best, bu, bv) = (sign * Coordinate(p, k), pu, pv);
                    }
                }
            }
            (du, dv) = (du / 5, dv / 5);
        }
    }

    // How far the box falls short of the reach on its worst side (positive), or holds it (zero or less)
    private static double Short(Box box, double[] reach)
    {
        if (box.IsWhole)
        {
            return double.NegativeInfinity;
        }
        box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        double[] signed = [-x0, -y0, -z0, x1, y1, z1];
        double worst = double.NegativeInfinity;
        for (int k = 0; k < 6; k++)
        {
            worst = Math.Max(worst, reach[k] - signed[k]);
        }
        return worst;
    }

    // Which side of the box falls furthest short: -x, -y, -z, +x, +y or +z
    private static string Side(Box box, double[] reach)
    {
        box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        double[] signed = [-x0, -y0, -z0, x1, y1, z1];
        int worst = Enumerable.Range(0, 6).MaxBy(k => reach[k] - signed[k]);
        return (worst < 3 ? "-" : "+") + "xyz"[worst % 3];
    }

    private static string Bits(Box box)
    {
        if (box.IsVoid)
        {
            return "void";
        }
        if (box.IsWhole)
        {
            return "whole";
        }
        box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        return string.Join(' ', new[] { x0, y0, z0, x1, y1, z1 }.Select(d => d.ToString("R", CultureInfo.InvariantCulture)));
    }

    /// <summary>
    /// Every valid face's loose and optimal boxes hold its sampled points, or a box query fails; the cases short today are
    /// listed by name (<see cref="KnownShort"/>), and one closed or newly short fails.
    /// </summary>
    [Fact]
    public void Every_valid_faces_boxes_hold_it()
    {
        int stride = Environment.GetEnvironmentVariable("KERF_BOX_SWEEP") == "1" ? 1 : 4, index = 0;
        string? dumpPath = Environment.GetEnvironmentVariable("KERF_BOX_DUMP");
        var dump = new List<string>();
        var shortNow = new SortedSet<string>(StringComparer.Ordinal);
        var ran = new HashSet<string>(StringComparer.Ordinal);
        var unexpected = new List<string>();
        double worstEdgeBound = 0, worstInsideBound = 0;
        string worstEdgeCase = "", worstInsideCase = "";
        foreach (SweepCase c in Cases())
        {
            if (index++ % stride != 0 || (Environment.GetEnvironmentVariable("KERF_BOX_ONLY") is { Length: > 0 } only && !only.Split('|').Any(o => c.Name.Contains(o, StringComparison.Ordinal))))
            {
                continue;
            }
            ran.Add(c.Name);
            var clock = System.Diagnostics.Stopwatch.StartNew();
            Face face;
            try
            {
                face = Make(c.Make(), c.Rect, c.Arched, c.Share);
            }
            catch (Exception ex)
            {
                unexpected.Add($"{c.Name}: the face couldn't be made ({ex.GetType().Name}: {ex.Message})");
                continue;
            }
            Assert.False(BrepTools.HasUnreadEdge(face), $"{c.Name}: the sweep's faces are all valid");
            long made = clock.ElapsedMilliseconds;
            var (surfaceReach, curves, within, edgeBound, insideBound) = Truth(face, Region(c));
            double[] reach = [.. surfaceReach.Zip(curves, Math.Max)], looseReach = [.. surfaceReach.Zip(within, Math.Max)];
            long truthAt = clock.ElapsedMilliseconds;
            if (edgeBound > worstEdgeBound)
            {
                (worstEdgeBound, worstEdgeCase) = (edgeBound, c.Name);
            }
            if (insideBound > worstInsideBound)
            {
                (worstInsideBound, worstInsideCase) = (insideBound, c.Name);
            }
            double size = Math.Sqrt(Enumerable.Range(0, 3).Sum(k => (reach[3 + k] + reach[k]) * (reach[3 + k] + reach[k])));
            double slack = 1e-9 * Math.Max(1, size);
            foreach (bool optimal in new[] { false, true })
            {
                string which = optimal ? "optimal" : "loose";
                Box box = Box(face, optimal, out string? error);
                string key = $"{c.Name}: {which}";
                if (error is not null)
                {
                    shortNow.Add(key);
                    output.WriteLine($"{key} threw {error}");
                    dump.Add($"{key}|threw");
                    continue;
                }
                dump.Add($"{key}|{Bits(box)}");
                double shortBy = Short(box, optimal ? reach : looseReach);
                if (shortBy > slack)
                {
                    shortNow.Add(key);
                    output.WriteLine(FormattableString.Invariant($"{key} short by {shortBy:G4} ({Side(box, optimal ? reach : looseReach)}; box {Bits(box)})"));
                }
            }
            if (Environment.GetEnvironmentVariable("KERF_BOX_LOG") is { } log)
            {
                File.AppendAllText(log, FormattableString.Invariant($"{clock.ElapsedMilliseconds,6} ms (made {made}, truth {truthAt - made}; bounds {edgeBound:G2} {insideBound:G2})  {c.Name}\n"));
            }
        }
        if (dumpPath is not null)
        {
            foreach (var (name, twin) in Twins())
            {
                dump.Add($"twin {name}: loose|{Bits(Kerf.Engine.Measurement.Bounds.Box(twin, false))}");
                dump.Add($"twin {name}: optimal|{Bits(Kerf.Engine.Measurement.Bounds.BoxOptimal(twin, false))}");
            }
            File.WriteAllLines(dumpPath, dump);
        }
        output.WriteLine(FormattableString.Invariant($"{ran.Count} cases; the sampling's bound along the edges at most {worstEdgeBound:G3} ({worstEdgeCase}), inside {worstInsideBound:G3} ({worstInsideCase})"));
        foreach (string key in KnownShort.Where(k => ran.Contains(k[..k.LastIndexOf(':')]) && !shortNow.Contains(k)))
        {
            unexpected.Add($"{key}: listed as short, but holds now (take it off the list)");
        }
        foreach (string key in shortNow.Where(k => !KnownShort.Contains(k)))
        {
            unexpected.Add($"{key}: short or threw, and not listed");
        }
        Assert.True(unexpected.Count == 0, string.Join("\n", unexpected));
    }

    // A box of the face, or why there is none
    private static Box Box(Face face, bool optimal, out string? error)
    {
        try
        {
            error = null;
            return optimal ? Kerf.Engine.Measurement.Bounds.BoxOptimal(face, false) : Kerf.Engine.Measurement.Bounds.Box(face, false);
        }
        catch (Exception ex)
        {
            error = $"{ex.GetType().Name}: {ex.InnerException?.Message ?? ex.Message}";
            return new Box();
        }
    }

    // Decision 12602's valid twins, whose boxes the dump keeps too
    private static IEnumerable<(string, Face)> Twins()
    {
        foreach (object[] row in MissingPcurveBoxTests.Cases())
        {
            var (kind, side, share, none, hole) = ((MissingPcurveBoxTests.Kind)row[0], (FaceBoundaryBoxTests.Side)row[1], (double)row[2], (bool)row[3], (bool)row[4]);
            if (none)
            {
                continue;
            }
            yield return (FormattableString.Invariant($"{kind} {side} {share}{(hole ? " hole" : "")}"),
                          MissingPcurveBoxTests.ArchedFace(MissingPcurveBoxTests.Make(kind), MissingPcurveBoxTests.Rectangle(kind), side, share, damaged: false, hole: hole));
        }
    }
}
