using System.Globalization;
using static Kerf.Modeling.DenseMeasure;

namespace Kerf.Modeling;

/// <summary>
/// Curvature continuity (G2) for <see cref="Patch"/> (decisions 93101 to 93104): a surface's bending at a point as a
/// tensor on space, the faces' read along their edges, the corners checked for curvature no surface can have, and the
/// patch measured against its faces by <see cref="ContinuityRule"/>.
/// </summary>
internal static partial class PatchBuilder
{
    /// <summary>
    /// A surface's second fundamental form at a point, as a symmetric tensor on space: <c>Form(w, w)</c> is the normal
    /// curvature times |w|² for w in the tangent plane (the part of w in it otherwise), against the normal it was made with.
    /// </summary>
    internal readonly record struct Bend(double Xx, double Xy, double Xz, double Yy, double Yz, double Zz)
    {
        public Vector3D Apply(Vector3D w) => new(Xx * w.X + Xy * w.Y + Xz * w.Z, Xy * w.X + Yy * w.Y + Yz * w.Z, Xz * w.X + Yz * w.Y + Zz * w.Z);

        public double Form(Vector3D a, Vector3D b) => a.Dot(Apply(b));

        public Bend Negated() => new(-Xx, -Xy, -Xz, -Yy, -Yz, -Zz);

        /// <summary>From a surface's derivatives and its unit normal: Jᵀ G⁻¹ II G⁻¹ J, J the rows su, sv; null where the
        /// metric is singular.</summary>
        public static Bend? Of(Vector3D su, Vector3D sv, Vector3D suu, Vector3D suv, Vector3D svv, Vector3D normal)
        {
            double e = su.Dot(su), f = su.Dot(sv), g = sv.Dot(sv), det = e * g - f * f;
            if (!(det > 1e-300 * Math.Max(1, e * g)) || !double.IsFinite(det))
                return null;
            double l = suu.Dot(normal), m = suv.Dot(normal), n = svv.Dot(normal);
            // G⁻¹ = [g -f; -f e] / det; A = G⁻¹ II G⁻¹
            double i00 = g / det, i01 = -f / det, i11 = e / det;
            double b00 = i00 * l + i01 * m, b01 = i00 * m + i01 * n, b10 = i01 * l + i11 * m, b11 = i01 * m + i11 * n;
            double a00 = b00 * i00 + b01 * i01, a01 = b00 * i01 + b01 * i11, a11 = b10 * i01 + b11 * i11;
            return new Bend(
                a00 * su.X * su.X + 2 * a01 * su.X * sv.X + a11 * sv.X * sv.X,
                a00 * su.X * su.Y + a01 * (su.X * sv.Y + sv.X * su.Y) + a11 * sv.X * sv.Y,
                a00 * su.X * su.Z + a01 * (su.X * sv.Z + sv.X * su.Z) + a11 * sv.X * sv.Z,
                a00 * su.Y * su.Y + 2 * a01 * su.Y * sv.Y + a11 * sv.Y * sv.Y,
                a00 * su.Y * su.Z + a01 * (su.Y * sv.Z + sv.Y * su.Z) + a11 * sv.Y * sv.Z,
                a00 * su.Z * su.Z + 2 * a01 * su.Z * sv.Z + a11 * sv.Z * sv.Z);
        }

        public static Bend? Of(SurfaceDerivatives d, Vector3D normal) => Of(d.DerivativeU, d.DerivativeV, d.DerivativeUU, d.DerivativeUV, d.DerivativeVV, normal);
    }

    // An orthonormal pair square to n
    private static (Vector3D E1, Vector3D E2) Plane(Vector3D n)
    {
        var helper = Math.Abs(n.X) < 0.6 ? new Vector3D(1, 0, 0) : Math.Abs(n.Y) < 0.6 ? new Vector3D(0, 1, 0) : new Vector3D(0, 0, 1);
        var e1 = n.Cross(helper).Normalized();
        return (e1, n.Cross(e1).Normalized());
    }

    // The largest size of a symmetric 2 x 2 matrix's eigenvalues
    private static double LargestEigen(double a, double b, double c) =>
        Math.Abs(0.5 * (a + c)) + Math.Sqrt(0.25 * (a - c) * (a - c) + b * b);

    /// <summary>
    /// Two surfaces' bending compared on the plane square to <paramref name="normal"/>: the largest difference of their
    /// normal curvatures over every direction, relative by <see cref="ContinuityRule"/>, and each one's largest curvature.
    /// </summary>
    internal static (double Error, double Difference, double K1, double K2) Compared(Bend one, Bend two, Vector3D normal, double size)
    {
        var (e1, e2) = Plane(normal);
        double p00 = one.Form(e1, e1), p01 = one.Form(e1, e2), p11 = one.Form(e2, e2);
        double f00 = two.Form(e1, e1), f01 = two.Form(e1, e2), f11 = two.Form(e2, e2);
        double difference = LargestEigen(p00 - f00, p01 - f01, p11 - f11), k1 = LargestEigen(p00, p01, p11), k2 = LargestEigen(f00, f01, f11);
        return (ContinuityRule.CurvatureError(difference, k1, k2, size), difference, k1, k2);
    }

    // The face's unit normal and bending where its edge passes nearest to p (through the edge's curve on the face), the
    // normal as NormalNear gives it
    private static (Vector3D Normal, Bend Bend)? BendNear(Face face, Edge edge, Point3D p, Near? near = null)
    {
        if (!edge.TryGetCurve(out var curve, out var range) || curve is null)
            return null;
        if (!edge.CurveOnFace(face).TryGetValue(out var onFace) || onFace is not { } pcurve)
            return null;
        if (!face.ToSurface().TryGetValue(out var surface))
            return null;
        var t = near?.Parameter(p) ?? ParameterNear(curve, range, p);
        var t2 = pcurve.Range.Minimum + (t - range.Minimum) / (range.Maximum - range.Minimum) * (pcurve.Range.Maximum - pcurve.Range.Minimum);
        var uv = pcurve.Curve.Evaluate(t2);
        var d = surface.Derivatives(uv.X, uv.Y, 2);
        var normal = d.DerivativeU.Cross(d.DerivativeV);
        if (!(normal.Magnitude > 1e-14 * Math.Max(1, d.DerivativeU.Magnitude * d.DerivativeV.Magnitude)))
            return null;
        normal = normal.Normalized();
        return Bend.Of(d, normal) is { } bend ? (normal, bend) : null;
    }

    // The run's curvature vector at s of the way along it (the same either way along it), or null where its speed vanishes
    private static Vector3D? CurvatureVector(Run run, double s)
    {
        double t = run.ParameterAt(s);
        var d1 = run.Curve.Derivative(t, 1);
        var d2 = run.Curve.Derivative(t, 2);
        double speed2 = d1.Dot(d1);
        if (!(speed2 > 1e-24))
            return null;
        return (d2 - d1 * (d2.Dot(d1) / speed2)) * (1 / speed2);
    }

    // Corners no surface can be curvature continuous at as asked (decision 93103): reason 3, two edges asked curvature
    // continuous to two faces meet and the faces bend differently there (the patch's bending there is each face's);
    // reason 4, an edge asked curvature continuous meets one that isn't (or is tangent only, or to another face's G1), and
    // that edge's curve bends out of the face's plane differently from the face along its way (the patch holds the curve,
    // so bends along it as the curve does); or that edge is asked tangent to another face, which twists along its way
    // (the geodesic torsion, II(way, way⊥)) differently from the face: a surface tangent to a face along an edge turns its
    // normal along it as the face does, so twists there as that face does (review 1 of G2P). Each with the relative
    // difference by ContinuityRule. Where a face's bending or the edge's curvature can't be read at the corner, that
    // corner isn't checked here: the measure samples every edge asked curvature continuous to its ends, and an
    // unreadable bending there measures as an infinite error, refused (loud, only later)
    private static List<(int Corner, Run A, Run B, double Error, int Reason, bool Twist)> CurvatureCorners(List<Run> loop, double size, double tolerance)
    {
        int n = loop.Count;
        var over = new List<(int, Run, Run, double, int, bool)>();
        if (n < 2)
            return over;
        for (int i = 0; i < n; i++)
        {
            Run a = loop[i], b = loop[(i + 1) % n];
            if (!a.Curved && !b.Curved)
                continue;
            var corner = a.End;
            if (a.Curved && b.Curved && a.Support is { } fa && b.Support is { } fb)
            {
                if (fa.IsSame(fb))
                    continue;
                if (BendNear(fa, a.SupportEdge, corner) is not var (na, ba) || BendNear(fb, b.SupportEdge, corner) is not var (nb, bb))
                    continue;
                if (na.Dot(nb) < 0)
                    bb = bb.Negated();
                var (error, _, _, _) = Compared(ba, bb, na, size);
                if (error > tolerance)
                    over.Add((i + 1, a, b, error, 3, false));
                continue;
            }
            // One curved, the other not: the other's curve's normal curvature against the face's along its way
            var (asked, other, s) = a.Curved ? (a, b, 0.0) : (b, a, 1.0);
            if (asked.Support is not { } face || BendNear(face, asked.SupportEdge, corner) is not var (normal, bend) || CurvatureVector(other, s) is not { } k)
                continue;
            var way = other.DirectionAt(s);
            double along = k.Dot(normal), faces = bend.Form(way, way);
            var (_, _, k1, k2) = Compared(bend, bend, normal, size);
            double error2 = ContinuityRule.CurvatureError(along - faces, along, k1, size);
            if (error2 > tolerance)
            {
                over.Add((i + 1, a, b, error2, 4, false));
                continue;
            }
            // The other asked tangent to another face: that face's twist along the way against this one's
            if (other.Support is not { } tangentTo || tangentTo.IsSame(face) || BendNear(tangentTo, other.SupportEdge, corner) is not var (nt, bt))
                continue;
            if (nt.Dot(normal) < 0)
                bt = bt.Negated();
            var across = normal.Cross(way);
            if (!(across.Magnitude > 0))
                continue;
            across = across.Normalized();
            var (_, _, _, kt) = Compared(bt, bt, normal, size);
            double twist = bend.Form(way, across), theirs = bt.Form(way, across);
            double error3 = ContinuityRule.CurvatureError(twist - theirs, k1, kt, size);
            if (error3 > tolerance)
                over.Add((i + 1, a, b, error3, 4, true));
        }
        return over;
    }

    // The largest curvature error between the patch and the face along the run, by ContinuityRule over every direction,
    // sampled densely and refined about each local largest (decision 3318's measure), with the worst point and the two
    // surfaces' normal curvatures across the run there. The patch's bending at a point of the run is taken on the nearest
    // of its edges along the run, its normal turned to the face's
    private static (double Error, Point3D At, double Patch, double Face) CurvatureError(Run run, Face support, FaceSurface surface, List<PatchEdge> along, double size, double[] sites, double accept)
    {
        var nears = along.Select(e => new Near(e.Curve, e.Range, accept)).ToList();
        var supportNear = SupportNear(run.SupportEdge, accept);
        (double Error, double S) worst = (0, 0.5);
        (double Error, double Patch, double Face) At(double s)
        {
            var p = run.At(s);
            int nearest = along.Count == 1 ? 0 : Enumerable.Range(0, along.Count).MinBy(k => nears[k].Distance(p));
            var (_, curve, range, onFace, onRange) = along[nearest];
            var t = nears[nearest].Parameter(p);
            var uv = onFace.Evaluate(onRange.Minimum + (t - range.Minimum) / (range.Maximum - range.Minimum) * (onRange.Maximum - onRange.Minimum));
            var d = surface.Derivatives(uv.X, uv.Y, 2);
            var np = d.DerivativeU.Cross(d.DerivativeV);
            if (!(np.Magnitude > 1e-14 * Math.Max(1, d.DerivativeU.Magnitude * d.DerivativeV.Magnitude))
                || Bend.Of(d, np.Normalized()) is not { } patch || BendNear(support, run.SupportEdge, p, supportNear) is not var (nf, face))
                return (double.PositiveInfinity, double.NaN, double.NaN);
            if (np.Dot(nf) < 0)
                patch = patch.Negated();
            var across = nf.Cross(run.DirectionAt(s));
            across = across.Magnitude > 0 ? across.Normalized() : across;
            return (Compared(patch, face, nf, size).Error, patch.Form(across, across), face.Form(across, across));
        }
        double largest = Largest(s =>
        {
            double e = At(s).Error;
            if (!(e <= worst.Error))
                worst = (e, s);
            return e;
        }, sites);
        var (_, kp, kf) = At(worst.S);
        return (largest, run.At(worst.S), kp, kf);
    }

    private static ModelingException NotCurved(Run run, double error, Point3D at, double patch, double face, PatchConstruction construction, double tolerance, string said = "")
    {
        var diagnostic = Diagnostic.Error(ModelingDiagnostics.PatchNotCurvatureContinuous, string.Create(CultureInfo.InvariantCulture,
                $"The patch's {Name(construction)} doesn't bend as the face it is asked curvature continuous to along edge {run.Index + 1}: at {Formatting.Point(at)} their curvatures differ by {error:G3} of the larger (across the edge, {patch:G6} /mm against the face's {face:G6} /mm), more than its curvature tolerance of {tolerance:G3}.{said}"))
            .WithValue("tolerance", tolerance).WithValue("edge", run.Index + 1);
        foreach (var (name, value) in (ReadOnlySpan<(string, double)>)[("error", error), ("x", at.X), ("y", at.Y), ("z", at.Z), ("patch", patch), ("face", face)])
            if (double.IsFinite(value))
                diagnostic = diagnostic.WithValue(name, value);
        return Failures.Failed([diagnostic.WithShapes(run.Support is { } f ? (Shape[])[run.Given, f] : (Shape[])[run.Given])]);
    }
}
