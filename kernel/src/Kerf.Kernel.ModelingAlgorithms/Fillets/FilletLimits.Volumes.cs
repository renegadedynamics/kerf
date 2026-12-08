// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Booleans;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Fillets;

// The fillet's and the chamfer's result check by volume (decision 50001, placeholder): rounding or cutting an edge changes the
// solid only near the edge, between it and where the ball or the chamfer meets its faces. However a result was built, by ChFi3d
// or beside it, a volume that changed by far more than a loose estimate of what lies within that reach of the edges is wrong,
// whatever the validity check says (the hollow sphere's floor rim, review 3 of lane splinebends: valid, and a fifth of the body).
// The edges are those ChFi3d takes, each asked edge's whole tangent chain (its contour), not only those asked (review 1)
internal static partial class FilletLimits
{
    // Volumes as Booleans measure them (BooleanVolumes.VolumeOf); the margin is theirs, of the larger volume, for the
    // integration on B-spline faces (decision 1861)
    private const double VolumeMargin = 1e-4;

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
            double radius = asked.Max(i => Math.Max(given[i].Radius, given[i].EndRadius ?? 0.0));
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
    /// edge's reach of it can hold (a tube of that radius along it, and a ball's worth at its ends); null if not, or if there's no
    /// volume to compare: an open shell, or a volume that couldn't be confirmed. One edge whose reach is unbounded (its faces
    /// folded shut) skips the whole check: what changes near it can't be bounded, and leaving it out of the sum would refuse right
    /// results, not let wrong ones through.
    /// </summary>
    internal static Diagnostic? VolumeChangeProblem(Shape solid, Shape made, IReadOnlyList<(Edge Edge, double Reach)> reaches, string what, string size)
    {
        if (solid.AllSolids().Length == 0 || made.AllSolids().Length == 0)
        {
            return null;
        }
        double most = 0;
        foreach ((Edge edge, double reach) in reaches)
        {
            if (!double.IsFinite(reach))
            {
                return null;
            }
            most += Math.PI * reach * reach * MeasureOperations.IntegrateLengthOrThrow(edge) + 4.0 / 3.0 * Math.PI * reach * reach * reach;
        }
        double before, after;
        try
        {
            before = BooleanVolumes.VolumeOf(solid);
            after = BooleanVolumes.VolumeOf(made);
        }
        catch (ArithmeticException)
        {
            return null; // not confirmed: nothing is proved either way (decision 2460)
        }
        double changed = Math.Abs(after - before);
        if (!double.IsFinite(changed) || changed <= most + VolumeMargin * Math.Max(Math.Abs(before), Math.Abs(after)))
        {
            return null;
        }
        return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
            $"{what} is wrong: its volume is {after:G6} where the shape's was {before:G6}, a change of {changed:G4}, and {size} on these edges can change it by at most {most:G4}."));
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
        for (int i = 0; i <= 4; i++)
        {
            double t = first + (last - first) * (0.05 + 0.9 * i / 4);
            Vector3D n1 = OutwardAt(faces[0], edge, t), n2 = OutwardAt(faces[1], edge, t);
            if (n1.Magnitude > 1e-12 && n2.Magnitude > 1e-12)
            {
                yield return Math.Clamp(n1.Dot(n2) / (n1.Magnitude * n2.Magnitude), -1, 1);
            }
        }
    }
}
