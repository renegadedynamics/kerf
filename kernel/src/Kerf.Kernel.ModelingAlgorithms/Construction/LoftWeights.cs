// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// Kerf (decision 7902): a loft's weights that are all the same but for the fit's noise, dropped. OCCT's smooth loft fits its
/// surface's weights as one more coordinate (<c>AppBlend_AppSurf</c>), so a loft of sections that have no weights can come
/// back rational, its weights 1 ± 1e-11, its edges along the sections and across them too; such a surface costs about a
/// third more to evaluate, and everything done with the loft pays it. The ported <c>ThruSections</c> stays OCCT's (its
/// replays, decision 1343, follow it call by call); <see cref="Sweeps.Loft"/> drops the weights from the shape it made,
/// before the shape is frozen, where every weight of a B-spline surface or curve lies within <see cref="Spread"/> of their
/// mean and the move that dropping them makes is proved under <see cref="Move"/>.
/// </summary>
/// <remarks>
/// <para>The surface without weights has the same poles, knots, degrees and periodicity, so the same parametrization: the
/// edges' curves on it stand as they are, and are put on it in place of the old surface (their ranges, end points and
/// continuities too), as UnifySameDomain puts a surface in place of another.</para>
/// <para>The move: with the weights scaled to a mean of 1, each <c>a</c> within <c>δ</c> of 1, and <c>W = Σ N a</c> (in
/// [1 − δ, 1 + δ], as the basis <c>N</c> sums to 1), the rational point less the polynomial one is
/// <c>Σ N (a / W − 1) (P − c)</c> for any point <c>c</c>, as <c>Σ N (a / W − 1)</c> is 0; so it is at most
/// <c>2δ / (1 − δ)</c> times the poles' furthest distance from <c>c</c>, the middle of their box.</para>
/// <para>The tolerances: an edge's curve on a face is now at most its 3D curve's move plus the surface's further from the
/// 3D curve than it was, and its curves' ends that much further from its vertices. The validity check allows the first the
/// edge's tolerance (plus the curves' precision, 1e-16 or so for B-splines: no room), and the second the larger of the
/// vertex's and the edge's. So the edge's tolerance becomes the larger of its own and its vertices', grown by the sum of
/// the moves (rounded up): whatever passed the check before passes it after, proved, whether the loft is checked or not.
/// The vertices are the sections' own, frozen, and keep theirs.</para>
/// </remarks>
internal static class LoftWeights
{
    /// <summary>The spread of the weights, relative to their mean, under which they are the fit's noise: 1e-9. The jacket's
    /// 28 sections lofted to 2.0e-11; weights meant to differ (a circle's, √2 / 2 and 1) differ by tenths.</summary>
    internal const double Spread = 1e-9;

    /// <summary>The most dropping the weights may move a surface or curve, proved: a tenth of <c>Precision.Confusion</c>
    /// (1e-8). An edge on a surface or with a curve so moved has its tolerance grown by the moves, so the validity check,
    /// which allows a curve on a face no more than the edge's tolerance from its 3D curve, passes it wherever it passed it
    /// before.</summary>
    internal const double Move = 1e-8;

    /// <summary>
    /// Drops the noise weights of <paramref name="made"/>'s faces' surfaces and edges' curves, which aren't frozen: what the
    /// loft has just made. A surface or curve of a frozen face or edge (a section's own) is left as it is, as is every
    /// other a frozen edge or vertex refers to.
    /// </summary>
    /// <returns>The number of surfaces and curves whose weights were dropped.</returns>
    internal static int DropNoise(in Shape made)
    {
        var surfaces = new Dictionary<Surface, Surface>(ReferenceEqualityComparer.Instance);
        var curves = new Dictionary<Curve3D, Curve3D>(ReferenceEqualityComparer.Instance);
        // How far each replacement may be from what it replaces, proved
        var moves = new Dictionary<object, double>(ReferenceEqualityComparer.Instance);
        var faces = new List<BrepTFace>();
        var edges = new List<Edge>();
        var seen = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        var held = new HashSet<object>(ReferenceEqualityComparer.Instance);
        for (var explorer = new Explorer(made, ShapeType.Face); explorer.More(); explorer.Next())
        {
            if (explorer.Current().TShape() is not BrepTFace tFace || !seen.Add(tFace))
            {
                continue;
            }
            if (tFace.IsFrozen)
            {
                Hold(held, tFace.Surface());
                continue;
            }
            faces.Add(tFace);
            if (tFace.Surface() is BSplineSurface surface && !surfaces.ContainsKey(surface) && Polynomial(surface, out double move) is { } twin)
            {
                surfaces.Add(surface, twin);
                moves[twin] = move;
            }
        }
        for (var explorer = new Explorer(made, ShapeType.Edge); explorer.More(); explorer.Next())
        {
            if (explorer.Current().TShape() is not BrepTEdge tEdge || !seen.Add(tEdge))
            {
                continue;
            }
            if (tEdge.IsFrozen)
            {
                foreach (CurveRepresentation representation in tEdge.Curves())
                {
                    HoldAll(held, representation);
                }
                continue;
            }
            edges.Add((Edge)explorer.Current());
            foreach (CurveRepresentation representation in tEdge.Curves())
            {
                if (representation is Curve3DRepresentation { } c3d && c3d.Curve3D() is BSplineCurve3D curve && !curves.ContainsKey(curve)
                    && Polynomial(curve, out double move) is { } twin)
                {
                    curves.Add(curve, twin);
                    moves[twin] = move;
                }
                else if (representation is not (Curve3DRepresentation or CurveOnSurfaceRepresentation or CurveOn2Surfaces))
                {
                    // A polygon on a surface would be left on the old one: that surface keeps its weights
                    HoldAll(held, representation);
                }
            }
        }
        // A vertex's points on curves and surfaces refer to them too: the loft's vertices are its sections', frozen
        for (var explorer = new Explorer(made, ShapeType.Vertex); explorer.More(); explorer.Next())
        {
            if (explorer.Current().TShape() is BrepTVertex tVertex && seen.Add(tVertex))
            {
                foreach (PointRepresentation point in tVertex.Points())
                {
                    switch (point)
                    {
                        case PointOnCurve onCurve:
                            Hold(held, onCurve.Curve());
                            break;
                        case PointsOnSurface onSurface:
                            Hold(held, onSurface.Surface());
                            break;
                    }
                }
            }
        }
        foreach (object kept in held)
        {
            if (kept is Surface s)
            {
                surfaces.Remove(s);
            }
            else if (kept is Curve3D c)
            {
                curves.Remove(c);
            }
        }
        if (surfaces.Count == 0 && curves.Count == 0)
        {
            return 0;
        }

        foreach (BrepTFace tFace in faces)
        {
            if (tFace.Surface() is { } old && surfaces.TryGetValue(old, out Surface? twin))
            {
                tFace.Surface(twin);
            }
        }
        foreach (Edge edge in edges)
        {
            var tEdge = (BrepTEdge)edge.TShape()!;
            double curveMove = 0, surfaceMove = 0;
            var it = new NCollection_List<CurveRepresentation>.Iterator(tEdge.ChangeCurves());
            for (; it.More(); it.Next())
            {
                if (Replaced(it.Value(), surfaces, curves) is { } replacement)
                {
                    it.ChangeValue() = replacement;
                    switch (replacement)
                    {
                        case Curve3DRepresentation c3d:
                            curveMove = moves[c3d.Curve3D()!];
                            break;
                        case CurveOnSurfaceRepresentation cos:
                            surfaceMove = Math.Max(surfaceMove, moves[cos.Surface()!]);
                            break;
                    }
                }
            }
            if (curveMove + surfaceMove > 0)
            {
                // Each of its curves on a face is now at most curveMove + surfaceMove further from its 3D curve than it was,
                // and its curves' ends at most that further from its vertices, which the check measures against the larger
                // of the vertex's tolerance and the edge's: the edge's tolerance grows by that much over both (decision 7902)
                double tolerance = tEdge.Tolerance();
                for (var vertices = new Explorer(edge, ShapeType.Vertex); vertices.More(); vertices.Next())
                {
                    tolerance = Math.Max(tolerance, Tool.Tolerance((Vertex)vertices.Current()));
                }
                tEdge.UpdateTolerance(Grown(tolerance, curveMove + surfaceMove));
            }
        }
        return surfaces.Count + curves.Count;
    }

    // A tolerance grown by a move, rounded up: the sum's rounding is at most an ulp of it
    private static double Grown(double tolerance, double move)
    {
        return Math.BitIncrement(tolerance + move);
    }

    private static void Hold(HashSet<object> held, object? geometry)
    {
        if (geometry is not null)
        {
            held.Add(geometry);
        }
    }

    // The geometry a representation refers to, by its kind (the others' accessors throw)
    private static void HoldAll(HashSet<object> held, CurveRepresentation representation)
    {
        switch (representation)
        {
            case Curve3DRepresentation c3d:
                Hold(held, c3d.Curve3D());
                break;
            case CurveOnSurfaceRepresentation cos:
                Hold(held, cos.Surface());
                break;
            case CurveOn2Surfaces co2s:
                Hold(held, co2s.Surface());
                Hold(held, co2s.Surface2());
                break;
            case PolygonOnSurface pos:
                Hold(held, pos.Surface());
                break;
        }
    }

    // The representation on the surfaces and curve without weights, keeping its range, end points and continuity; null if it
    // refers to none of them
    private static CurveRepresentation? Replaced(CurveRepresentation representation, Dictionary<Surface, Surface> surfaces,
                                                 Dictionary<Curve3D, Curve3D> curves)
    {
        Surface? On(Surface? s) => s is not null && surfaces.TryGetValue(s, out Surface? twin) ? twin : null;
        switch (representation)
        {
            case Curve3DRepresentation c3d when c3d.Curve3D() is { } c && curves.TryGetValue(c, out Curve3D? twin):
            {
                var made = new Curve3DRepresentation(twin, c3d.Location());
                made.SetRange(c3d.First(), c3d.Last());
                return made;
            }
            case CurveOnClosedSurface cocs when On(cocs.Surface()) is { } twin:
            {
                var made = new CurveOnClosedSurface(cocs.PCurve()!, cocs.PCurve2(), twin, cocs.Location(), cocs.Continuity());
                made.SetRange(cocs.First(), cocs.Last());
                cocs.UVPoints(out Point2D p1, out Point2D p2);
                made.SetUVPoints(p1, p2);
                cocs.UVPoints2(out p1, out p2);
                made.SetUVPoints2(p1, p2);
                return made;
            }
            case CurveOnSurfaceRepresentation cos when On(cos.Surface()) is { } twin:
            {
                var made = new CurveOnSurfaceRepresentation(cos.PCurve()!, twin, cos.Location());
                made.SetRange(cos.First(), cos.Last());
                cos.UVPoints(out Point2D p1, out Point2D p2);
                made.SetUVPoints(p1, p2);
                return made;
            }
            case CurveOn2Surfaces co2s when On(co2s.Surface()) is not null || On(co2s.Surface2()) is not null:
                return new CurveOn2Surfaces(On(co2s.Surface()) ?? co2s.Surface(), On(co2s.Surface2()) ?? co2s.Surface2(),
                                            co2s.Location(), co2s.Location2(), co2s.Continuity());
            default:
                // Another kind (a polygon on a surface) held its surface's weights above
                return null;
        }
    }

    /// <summary>The surface without its weights, or null if it has none, or they aren't all its mean's to
    /// <see cref="Spread"/>, or dropping them could move it by <see cref="Move"/> or more; <paramref name="move"/> is the
    /// proved bound on how far it moves.</summary>
    internal static BSplineSurface? Polynomial(BSplineSurface surface, out double move)
    {
        move = 0;
        if (!surface.IsURational && !surface.IsVRational)
        {
            return null;
        }
        NCollection_Array2<double> weights = surface.InternalWeightsArray();
        double delta = Delta(Values(weights));
        if (!(delta <= Spread))
        {
            return null;
        }
        NCollection_Array2<Point3D> poles = surface.InternalPoles();
        var points = new List<Point3D>(poles.Size());
        for (int i = poles.LowerRow(); i <= poles.UpperRow(); i++)
        {
            for (int j = poles.LowerCol(); j <= poles.UpperCol(); j++)
            {
                points.Add(poles[i, j]);
            }
        }
        move = 2 * delta / (1 - delta) * Reach(points);
        if (!(move < Move))
        {
            return null;
        }
        return new BSplineSurface(poles, surface.InternalUKnots(), surface.InternalVKnots(), surface.InternalUMultiplicities(),
                                  surface.InternalVMultiplicities(), surface.UDegree, surface.VDegree, surface.IsUPeriodic,
                                  surface.IsVPeriodic);
    }

    /// <inheritdoc cref="Polynomial(BSplineSurface, out double)"/>
    internal static BSplineCurve3D? Polynomial(BSplineCurve3D curve, out double move)
    {
        move = 0;
        if (!curve.IsRational)
        {
            return null;
        }
        NCollection_Array1<double> weights = curve.InternalWeightsArray();
        var values = new List<double>(weights.Length());
        for (int i = weights.Lower(); i <= weights.Upper(); i++)
        {
            values.Add(weights[i]);
        }
        double delta = Delta(values);
        if (!(delta <= Spread))
        {
            return null;
        }
        NCollection_Array1<Point3D> poles = curve.InternalPoles();
        var points = new List<Point3D>(poles.Length());
        for (int i = poles.Lower(); i <= poles.Upper(); i++)
        {
            points.Add(poles[i]);
        }
        move = 2 * delta / (1 - delta) * Reach(points);
        if (!(move < Move))
        {
            return null;
        }
        return new BSplineCurve3D(poles, curve.InternalKnots(), curve.InternalMultiplicities(), curve.Degree, curve.IsPeriodic);
    }

    private static List<double> Values(NCollection_Array2<double> weights)
    {
        var values = new List<double>(weights.Size());
        for (int i = weights.LowerRow(); i <= weights.UpperRow(); i++)
        {
            for (int j = weights.LowerCol(); j <= weights.UpperCol(); j++)
            {
                values.Add(weights[i, j]);
            }
        }
        return values;
    }

    // The largest |w / mean - 1|; NaN for weights that aren't finite and positive
    private static double Delta(List<double> weights)
    {
        double mean = 0;
        foreach (double w in weights)
        {
            if (!(w > 0) || double.IsInfinity(w))
            {
                return double.NaN;
            }
            mean += w;
        }
        mean /= weights.Count;
        double delta = 0;
        foreach (double w in weights)
        {
            delta = Math.Max(delta, Math.Abs(w / mean - 1));
        }
        // the division and the mean round: a few ulps more, generously
        return delta + 1e-15;
    }

    // The furthest a point is from the middle of their box
    private static double Reach(List<Point3D> points)
    {
        double x0 = double.MaxValue, y0 = double.MaxValue, z0 = double.MaxValue;
        double x1 = double.MinValue, y1 = double.MinValue, z1 = double.MinValue;
        foreach (Point3D p in points)
        {
            x0 = Math.Min(x0, p.X); y0 = Math.Min(y0, p.Y); z0 = Math.Min(z0, p.Z);
            x1 = Math.Max(x1, p.X); y1 = Math.Max(y1, p.Y); z1 = Math.Max(z1, p.Z);
        }
        double cx = 0.5 * (x0 + x1), cy = 0.5 * (y0 + y1), cz = 0.5 * (z0 + z1);
        double reach = 0;
        foreach (Point3D p in points)
        {
            double dx = p.X - cx, dy = p.Y - cy, dz = p.Z - cz;
            reach = Math.Max(reach, Math.Sqrt(dx * dx + dy * dy + dz * dz));
        }
        // the middle and the distances round, relative to the coordinates' size
        return reach * (1 + 1e-12) + 1e-15 * Math.Max(Math.Max(Math.Abs(x0), Math.Abs(x1)), Math.Max(Math.Max(Math.Abs(y0), Math.Abs(y1)), Math.Max(Math.Abs(z0), Math.Abs(z1))));
    }
}
