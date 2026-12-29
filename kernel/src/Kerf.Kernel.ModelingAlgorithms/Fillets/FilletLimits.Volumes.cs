// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Fillets;

// The fillet's and the chamfer's result check by volume (decision 3085): rounding or cutting an edge changes the
// solid only near the edge, between it and where the ball or the chamfer meets its faces. However a result was built, by ChFi3d
// or beside it, a volume that changed by far more than a loose estimate of what lies within that reach of the edges is wrong,
// whatever the validity check says (the hollow sphere's floor rim, review 3 of lane splinebends: valid, and a fifth of the body).
// The edges are those ChFi3d takes, each asked edge's whole tangent chain (its contour), not only those asked (review 1)
internal static partial class FilletLimits
{
    // Where the faces at an edge are this close to folding flat on one another, or a chamfer's legs to parallel, the reach is
    // unbounded: no check
    private const double FoldedShut = 1e-3;

    /// <summary>The reach of a fillet of these specs along every edge ChFi3d rounds for them: how far from an edge its ball's
    /// contacts can be, estimated loosely. A contour takes the largest radius asked on it.</summary>
    internal static IReadOnlyList<(Edge Edge, double Reach)> FilletReaches(Shape solid, IEnumerable<EdgeFillet> specs, FilletOptions options)
    {
        EdgeFillet[] given = [.. specs];
        IReadOnlyList<(Edge Edge, int[] Asked)> chains;
        try
        {
            // With the caller's tolerances, which decide how far a chain runs (review 2)
            var fillet = new MakeFillet(solid, options.SurfaceForm);
            FilletTolerances t = options.Tolerances;
            fillet.SetParams(t.Angular.Radians, t.EdgeChain, t.Parametric, t.Approximation3D, t.Approximation2D, t.Deflection);
            fillet.SetContinuity(options.InternalContinuity, options.AngularTolerance.Radians);
            foreach (EdgeFillet spec in given)
            {
                fillet.Add(1, spec.Edge);
            }
            chains = Chains(given.Select(static s => s.Edge).ToArray(), fillet.ContourCount, e => fillet.Contour(e), fillet.NbEdges, (i, j) => fillet.Edge(i, j));
        }
        catch (Exception e) when (ModelAlgo.IsCaughtFailure(e))
        {
            // No contours, no check: ChFi3d can't find the chains, so what it rounds isn't known, and an unbounded reach skips
            // the check (it fails open; the fillet itself then fails, or is built beside ChFi3d and checked otherwise)
            return [(given[0].Edge, double.PositiveInfinity)];
        }
        var neighbours = new Neighbours(solid);
        var reaches = new List<(Edge, double)>();
        foreach ((Edge edge, int[] asked) in chains)
        {
            double radius = asked.Max(i => given[i].Largest);
            double sinHalf = Openings(neighbours, edge).Select(static c => Math.Sqrt((1 + c) / 2)).DefaultIfEmpty(1).Min();

            // On planes the ball's center is r / sin(α/2) from the edge, α the angle the faces make where the ball is, and its
            // contacts nearer; a radius more as an allowance for curved faces (an estimate, not a proof)
            reaches.Add((edge, sinHalf < FoldedShut ? double.PositiveInfinity : radius / sinHalf + radius));
        }
        return reaches;
    }

    /// <summary>The reach of a chamfer of these specs along every edge ChFi3d cuts for them: how far from an edge its faces can
    /// meet the faces beside it, estimated loosely. A contour takes the largest of the specs asked on it.</summary>
    internal static IReadOnlyList<(Edge Edge, double Reach)> ChamferReaches(Shape solid, IEnumerable<EdgeChamfer> specs, ChamferOptions options)
    {
        EdgeChamfer[] given = [.. specs];
        IReadOnlyList<(Edge Edge, int[] Asked)> chains;
        try
        {
            var chamfer = new MakeChamfer(solid);
            chamfer.SetMode(options.Mode switch
            {
                ChamferMode.ConstantThroat => ChamfMode.ConstThroatChamfer,
                ChamferMode.ConstantThroatWithPenetration => ChamfMode.ConstThroatWithPenetrationChamfer,
                _ => ChamfMode.ClassicChamfer,
            });
            foreach (EdgeChamfer spec in given)
            {
                chamfer.Add(1, spec.Edge);
            }
            chains = Chains(given.Select(static s => s.Edge).ToArray(), chamfer.ContourCount, e => chamfer.Contour(e), chamfer.NbEdges, (i, j) => chamfer.Edge(i, j));
        }
        catch (Exception e) when (ModelAlgo.IsCaughtFailure(e))
        {
            return [(given[0].Edge, double.PositiveInfinity)]; // no contours, no check, as for a fillet
        }
        var neighbours = new Neighbours(solid);
        var reaches = new List<(Edge, double)>();
        foreach ((Edge edge, int[] asked) in chains)
        {
            // The cosine of the faces' outward normals at points along the edge: the opening α where the chamfer cuts has
            // cos α = −c, so sin α = √(1 − c²), and the worst point is taken
            double[] openings = [.. Openings(neighbours, edge)];
            if (openings.Length == 0)
            {
                openings = [0];
            }
            double reach = 0;
            foreach (EdgeChamfer spec in asked.Select(i => given[i]))
            {
                double leg = openings.Max(c => Leg(spec, Math.Acos(-c)));
                reach = Math.Max(reach, leg);
            }

            // On planes the chamfer's corners are that far from the edge, and the region it cuts within that of it; half as much
            // again as an allowance for curved faces (an estimate, not a proof)
            reaches.Add((edge, 1.5 * reach));
        }
        return reaches;

        // The longer leg of the triangle the chamfer cuts, at an opening α
        double Leg(EdgeChamfer spec, double opening) => options.Mode switch
        {
            // A throat t: the chamfer's plane that far from the edge, square to the opening's bisector: legs t / cos(α/2)
            ChamferMode.ConstantThroat => Math.Cos(opening / 2) < FoldedShut ? double.PositiveInfinity : spec.Distance / Math.Cos(opening / 2),
            // A throat with penetration: the chamfer square to one face, the throat t on it: legs t / sin α and t·|cot α|
            ChamferMode.ConstantThroatWithPenetration => Math.Sin(opening) < FoldedShut ? double.PositiveInfinity
                : Math.Max(spec.Distance / Math.Sin(opening), spec.Distance * Math.Abs(Math.Cos(opening) / Math.Sin(opening))),
            // A length d on the reference face and an angle θ from it: the triangle's corners are α at the edge and θ at the
            // reference face's, so the other leg is d·sin θ / sin(α + θ), unbounded as α + θ nears π
            _ when spec.Angle?.Radians is { } angle => Math.Sin(opening + angle) < FoldedShut || opening + angle >= Math.PI ? double.PositiveInfinity
                : Math.Max(spec.Distance, spec.Distance * Math.Sin(angle) / Math.Sin(opening + angle)),
            _ => Math.Max(spec.Distance, spec.SecondDistance ?? spec.Distance),
        };
    }

    // Every edge of the contours ChFi3d made for the edges asked, with which of them (by index) brought it in; an asked edge in no
    // contour (one passed over as smooth) is its own
    private static List<(Edge Edge, int[] Asked)> Chains(Edge[] asked, int contours, Func<Edge, int> contourOf,
                                                         Func<int, int> edgesOf, Func<int, int, Edge> edgeOf)
    {
        int[] contour = [.. asked.Select(e => contourOf(e))];
        var chains = new List<(Edge, int[])>();
        for (int ic = 1; ic <= contours; ic++)
        {
            int[] own = [.. Enumerable.Range(0, asked.Length).Where(i => contour[i] == ic)];
            if (own.Length == 0)
            {
                continue;
            }
            for (int j = 1; j <= edgesOf(ic); j++)
            {
                chains.Add((edgeOf(ic, j), own));
            }
        }
        for (int i = 0; i < asked.Length; i++)
        {
            if (contour[i] < 1 || contour[i] > contours)
            {
                chains.Add((asked[i], [i]));
            }
        }
        return chains;
    }

    /// <summary>
    /// A failure if <paramref name="made"/>'s volume differs from <paramref name="solid"/>'s by more than the points within each
    /// edge's reach of it can hold (a tube of that radius along it, and a ball's worth at its ends), or the wrong way: a loss
    /// is held to the tubes of the edges that aren't concave, a gain to those that aren't convex; null if not, or if there's no
    /// volume to compare: an open shell, or a volume that couldn't be confirmed. One edge whose reach is unbounded (its faces
    /// folded shut) skips the whole check: what changes near it can't be bounded, and leaving it out of the sum would refuse right
    /// results, not let wrong ones through. With <paramref name="flatFacesOnly"/> (a chamfer) an edge has a way only where
    /// both its faces are planes: a chamfer's cut is straight from face to face, and between faces that curve away from it
    /// it takes material on a concave edge and adds it on a convex one.
    /// </summary>
    internal static Diagnostic? VolumeChangeProblem(Shape solid, Shape made, IReadOnlyList<(Edge Edge, double Reach)> reaches, string what, string size,
                                                    bool flatFacesOnly = false, double? before = null)
    {
        if (solid.AllSolids().Length == 0 || made.AllSolids().Length == 0)
        {
            return null;
        }
        // Which way the volume may go (decision 3579): rounding a convex edge only takes material, a concave edge's only
        // adds it, so each edge's tube bounds the loss or the gain, not both. An edge whose bend isn't one way at every
        // point asked bounds both, as before; and so does a chamfer's edge unless both its faces are planes: the ball of a
        // round lies wholly on one side of both faces however they curve, but a chamfer's straight cut doesn't (two
        // cylinders of radius 10 fused with their axes 2 apart: a chamfer of 2 on the concave crease takes 2.67)
        double mostLost = 0, mostGained = 0;
        Neighbours? neighbours = null;
        foreach ((Edge edge, double reach) in reaches)
        {
            if (!double.IsFinite(reach))
            {
                return null;
            }
            double tube = Math.PI * reach * reach * MeasureOperations.IntegrateLengthOrThrow(edge) + 4.0 / 3.0 * Math.PI * reach * reach * reach;
            neighbours ??= new Neighbours(solid);
            int bend = flatFacesOnly && !BetweenPlanes(neighbours, edge) ? 0 : Turn(neighbours, edge);
            if (bend <= 0)
            {
                mostLost += tube;
            }
            if (bend >= 0)
            {
                mostGained += tube;
            }
        }
        // A part made here of one already measured, without a feature: its own volume is known, and the change is the faces' that differ
        // (decision 86109)
        if (before is { } known)
        {
            double change;
            try
            {
                change = Apart(made, solid);
            }
            catch (ArithmeticException)
            {
                return null;
            }
            return ResultVolumes.ChangeProblem(known, known + change, mostLost, mostGained, what, $"{size} on these edges");
        }

        // The comparison every local operation's check shares (decision 3139)
        return ResultVolumes.ChangeProblem(solid, made, mostLost, mostGained, what, $"{size} on these edges");
    }

    // An edge's faces closer to flat than this (the sine of the angle the surface turns by across the edge) have no bend
    // to speak of
    private const double NoBend = 1e-3;

    // An edge that would be asked for its bend at more points than this isn't read: it bounds both ways
    private const int MostPointsRead = 4096;

    // True if the edge lies between two faces and both are planes
    private static bool BetweenPlanes(Neighbours neighbours, Edge edge)
    {
        IReadOnlyList<Face> faces = neighbours.Faces(edge);
        return faces.Count == 2 && !faces[0].IsSame(faces[1])
            && new FaceSurfaceAdaptor(faces[0]).GetType() == SurfaceKind.Plane && new FaceSurfaceAdaptor(faces[1]).GetType() == SurfaceKind.Plane;
    }

    /// <summary>Which way an edge between two faces bends: 1 concave at every point asked (a round on it adds material),
    /// −1 convex at every one (it takes material), 0 otherwise: the bend changes along it, is under <see cref="NoBend"/>
    /// somewhere, or the edge isn't between two faces. It is asked at four points or more on every knot span of the
    /// edge's curve, sixteen or more in all, and four for every such span of its two faces' surfaces, so that a bend
    /// that changes and changes back between the five points of <see cref="Openings"/> is less likely to be passed over.
    /// The spans are the splines' own, however smooth they are at their knots (decision 3508).
    /// Sampling, not a proof: but a misreading can only narrow a bound (a right result refused, aloud), and 0 is always
    /// the safe answer (the edge then bounds both ways, as before decision 3579).</summary>
    internal static int Turn(Neighbours neighbours, Edge edge) => neighbours.Turn(edge);

    private static int TurnOf(Neighbours neighbours, Edge edge)
    {
        IReadOnlyList<Face> faces = neighbours.Faces(edge);
        if (faces.Count != 2 || faces[0].IsSame(faces[1]) || Tool.Degenerated(edge))
        {
            return 0;
        }
        Tool.Range(edge, out double first, out double last);
        Curve2D? c1 = Tool.CurveOnSurface(edge, faces[0], out _, out _);
        Curve2D? c2 = Tool.CurveOnSurface(edge, faces[1], out _, out _);
        if (c1 is null || c2 is null || !(last > first))
        {
            return 0;
        }
        var s1 = new FaceSurfaceAdaptor(faces[0]);
        var s2 = new FaceSurfaceAdaptor(faces[1]);
        var curve = new EdgeCurveAdaptor(edge);
        int spans = curve.GetType() == CurveKind.BSplineCurve ? Math.Max(1, curve.NbIntervals(KnotSpans.EveryKnot)) : 1;
        // The spans of the faces' surfaces the edge may cross, beyond one each way
        int across = s1.NbUIntervals(KnotSpans.EveryKnot) + s1.NbVIntervals(KnotSpans.EveryKnot)
            + s2.NbUIntervals(KnotSpans.EveryKnot) + s2.NbVIntervals(KnotSpans.EveryKnot) - 4;
        int points = Math.Max(16, 4 * (1 + Math.Max(0, across)));
        if (points > MostPointsRead || 4 * spans > MostPointsRead)
        {
            return 0;
        }
        var bounds = new global::Kerf.Engine.NCollection_Array1<double>(1, spans + 1);
        if (spans > 1)
        {
            curve.Intervals(bounds, KnotSpans.EveryKnot);
        }
        else
        {
            bounds[1] = first;
            bounds[2] = last;
        }
        int each = Math.Max(4, (points + spans - 1) / spans);

        // Into the first face, square to the edge: the edge as the face holds it runs with the face on its left (IsConcave)
        bool reversed = neighbours.Oriented(faces[0], edge).Orientation == Orientation.Reversed;
        int bend = 0;
        for (int span = 1; span <= spans; span++)
        {
            double from = Math.Max(first, bounds[span]), to = Math.Min(last, bounds[span + 1]);
            if (!(to > from))
            {
                continue;
            }
            for (int i = 0; i < each; i++)
            {
                double t = from + (to - from) * (i + 0.5) / each;
                curve.D1(t, out _, out Vector3D tangent);
                Vector3D n1 = OutwardAt(faces[0], c1, s1, t), n2 = OutwardAt(faces[1], c2, s2, t);
                Vector3D inward = n1.Cross(reversed ? tangent.Reversed() : tangent);
                double size = inward.Magnitude * n2.Magnitude;
                if (!(size > 0))
                {
                    return 0;
                }
                double sine = inward.Dot(n2) / size;
                int here = sine > NoBend ? 1 : sine < -NoBend ? -1 : 0;
                if (here == 0 || (bend != 0 && here != bend))
                {
                    return 0;
                }
                bend = here;
            }
        }
        return bend;
    }

    // The cosines of the angle between an edge's faces' outward normals at five points along it (−1 folded shut, 1 flat); none
    // if the edge isn't between two faces
    private static IEnumerable<double> Openings(Neighbours neighbours, Edge edge)
    {
        IReadOnlyList<Face> faces = neighbours.Faces(edge);
        if (faces.Count != 2 || faces[0].IsSame(faces[1]) || Tool.Degenerated(edge))
        {
            yield break;
        }
        Tool.Range(edge, out double first, out double last);
        // Each face's pcurve and adaptor once for the five points: making an adaptor projects all the face's edges
        // (decision 3140)
        Curve2D? c1 = Tool.CurveOnSurface(edge, faces[0], out _, out _);
        Curve2D? c2 = Tool.CurveOnSurface(edge, faces[1], out _, out _);
        FaceSurfaceAdaptor? s1 = c1 is null ? null : new FaceSurfaceAdaptor(faces[0]);
        FaceSurfaceAdaptor? s2 = c2 is null ? null : new FaceSurfaceAdaptor(faces[1]);
        for (int i = 0; i <= 4; i++)
        {
            double t = first + (last - first) * (0.05 + 0.9 * i / 4);
            Vector3D n1 = OutwardAt(faces[0], c1, s1, t), n2 = OutwardAt(faces[1], c2, s2, t);
            if (n1.Magnitude > 1e-12 && n2.Magnitude > 1e-12)
            {
                yield return Math.Clamp(n1.Dot(n2) / (n1.Magnitude * n2.Magnitude), -1, 1);
            }
        }
    }
}
