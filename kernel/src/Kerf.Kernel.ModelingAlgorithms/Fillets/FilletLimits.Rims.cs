// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Topology;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;
using EngineFuse = Kerf.Engine.Booleans.Api.Fuse;

namespace Kerf.Fillets;

/// <summary>
/// Chamfers on whole circles between surfaces turned about one axis, by a turned tool and Pappus, as fillets there are (decision 1905), and
/// convex edges mixed with concave ones, each kind one Boolean (unit 18E). A rim's chamfer at its limit, where it uses up the wall between
/// two rims or a disc to its centre, is what ChFi3d can't build: a cylinder of 5 by 4 with its top rim chamfered 4, or both at 2.
/// </summary>
internal static partial class FilletLimits
{
    /// <summary>The chamfer on whole circles between a plane, cylinder or cone about their axis, each by one length on both faces or two
    /// lengths, convex or concave: a tool made by turning the triangle cut or added, checked by Pappus. Asked once ChFi3d has failed.</summary>
    private static EngineOutcome? BuildChamferRims(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces)
    {
        if (shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound))
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        var cuts = new Cutter[specs.Length];
        for (int i = 0; i < specs.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            if (ReadRim(neighbours, specs[i].Edge) is not { } corner)
            {
                return null;
            }
            bool referenceIsOne = corner.One.Face.IsSame(referenceFaces[i]);
            double other = specs[i].SecondDistance ?? specs[i].Distance;
            double on1 = referenceIsOne ? specs[i].Distance : other, on2 = referenceIsOne ? other : specs[i].Distance;
            cuts[i] = new Cutter(corner, on1, on2, null, new EdgeCurveAdaptor(specs[i].Edge).Circle());
        }

        // Two edges the same, or sharing a face but not as a width, would need the tools to meet: not here
        for (int i = 0; i < cuts.Length; i++)
        {
            for (int j = i + 1; j < cuts.Length; j++)
            {
                if (cuts[i].Corner.Edge.IsSame(cuts[j].Corner.Edge))
                {
                    return null;
                }
            }
        }
        return RimsToLimit(cuts) ? Finish(shape, cuts) : null;
    }

    /// <summary>Whole circles mixed with other edges, where the fillet as one has failed: the rims first, by their turned tool and checked
    /// by Pappus, then the rest on what that leaves by <paramref name="rest"/>, the whole fillet with its own checks. Each step is proved
    /// apart; together they're the fillet asked where the rims' sections don't reach what the rest takes, which the rims' check proves of
    /// the rims, as their tool would take less than its section where the rest had.</summary>
    // overlap: the failure to give where it failed because two of the rounds overlap and couldn't be joined
    public static EngineOutcome? RimsFirst(Shape shape, EdgeFillet[] specs, FilletOptions options, Func<Shape, EdgeFillet[], Result<ShapeWithHistory<Shape>>> rest, out Diagnostic? overlap)
    {
        bool crossed = false;
        EngineOutcome? staged = Safely(() => StagedRims(shape, specs, options, (middle, others) =>
        {
            Result<ShapeWithHistory<Shape>> done = rest(middle, others);
            crossed |= done.IsFailure && done.Diagnostics.Any(static d => d.Message.Contains(Overlapping, StringComparison.Ordinal));
            return done;
        }));
        overlap = staged is null && crossed
            ? Diagnostic.Error(FilletDiagnostics.Failed, $"The fillets on {Edges([.. specs.Select(static s => s.Edge)])} {Overlapping}. {Joins}")
                .WithShapes(specs.Select(static s => (Shape)s.Edge)) : null;
        return staged;
    }

    private static EngineOutcome? StagedRims(Shape shape, EdgeFillet[] specs, FilletOptions options, Func<Shape, EdgeFillet[], Result<ShapeWithHistory<Shape>>> rest)
    {
        if (options.SurfaceForm != FilletSurfaceForm.Rational || specs.Any(static s => s.Varies)
            || shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound))
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        EdgeFillet[] rims = [.. specs.Where(s => ReadRim(neighbours, s.Edge) is not null)];
        EdgeFillet[] others = [.. specs.Where(s => !rims.Contains(s) && !IsSeam(neighbours, s.Edge))]; // a seam ChFi3d passes over
        // Rounds that leave a strip between them too narrow to keep are the limit, one at a time as together: the second would run beside the first (decision 95854)
        rims = others.Length == 0 ? ToLimit(neighbours, rims) : rims;
        if (others.Length == 0 && SmallestRim(neighbours, rims) is { } smallest)
        {
            others = [.. rims.Where(r => !r.Edge.IsSame(smallest.Edge))];
            if (BuildRims(shape, [smallest]) is { IsDone: true } one && ThenTheRest(one, others, rest) is { } joined)
            {
                return joined;
            }
            // Or the largest first, where it covers none of another's edge: the Boolean can join two rounds in the one order and not in the other
            EdgeFillet largest = others.MaxBy(static r => r.Radius);
            return BuildRims(shape, [largest]) is { IsDone: true } large
                ? ThenTheRest(large, [.. rims.Where(r => !r.Edge.IsSame(largest.Edge))], rest, whole: true) : null;
        }
        // Feet, or mouths, that aren't all circles, as slots': each whole, the smallest radius first too
        else if (others.Length > 0 && Feet(neighbours, specs) is { } feet && rest(shape, feet[0]) is { IsSuccess: true } foot
            && ThenTheRest(new EngineOutcome(true, () => foot.Value.Shape, foot.Value.History.ToEngine(), Valid: true, Warnings: MixedCorners.Said(foot)), [.. feet.Skip(1).SelectMany(static f => f)], rest) is { } all)
        {
            return all;
        }
        if (rims.Length == 0 || others.Length == 0)
        {
            return null;
        }
        // The smaller rounds before the larger: beside a larger one there already that covers part of its foot, a smaller isn't the round of the edge asked
        bool smaller = others.Max(static o => o.Radius) < rims.Min(static r => r.Radius);
        if (smaller && rest(shape, others) is { IsSuccess: true } small
            && ThenTheRest(new EngineOutcome(true, () => small.Value.Shape, small.Value.History.ToEngine(), Valid: true, Warnings: MixedCorners.Said(small)), rims, rest) is { } both)
        {
            return both;
        }
        return BuildRims(shape, rims) is { IsDone: true } first ? ThenTheRest(first, others, rest, whole: smaller) : null;
    }

    // The rims' radii as BuildRims takes them together; as they are where it doesn't
    private static EdgeFillet[] ToLimit(Neighbours neighbours, EdgeFillet[] rims)
    {
        var cuts = new Cutter[rims.Length];
        for (int i = 0; i < rims.Length; i++)
        {
            if (ReadRim(neighbours, rims[i].Edge) is not { } corner)
            {
                return rims;
            }
            double on = rims[i].Radius * corner.ContactPerRadius;
            cuts[i] = new Cutter(corner, on, on, rims[i].Radius);
        }
        return RimsToLimit(cuts) ? [.. rims.Select((r, i) => r with { Radius = cuts[i].Radius!.Value })] : rims;
    }

    // What a first step built, then the rest of the edges on it, as it left them, by the whole public fillet with its own checks: null if
    // the first step took all of an edge, or any where it has to be whole, or left it not of what it made, or the rest fails
    private static EngineOutcome? ThenTheRest(EngineOutcome first, EdgeFillet[] others, Func<Shape, EdgeFillet[], Result<ShapeWithHistory<Shape>>> rest, bool whole = false)
    {
        Shape middle = first.Shape();
        History history = first.History is { } made ? new History(made) : new History();
        var own = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Edge edge in middle.AllEdges())
        {
            own.Add(edge);
        }
        var next = new List<EdgeFillet>();
        foreach (EdgeFillet spec in others)
        {
            IReadOnlyList<Shape> images = history.Modified(spec.Edge);
            if (images.Count == 0 && history.IsRemoved(spec.Edge))
            {
                return null;
            }
            foreach (Shape image in images.Count > 0 ? images : [spec.Edge])
            {
                if (!own.Contains(image) || (whole && !image.IsSame(spec.Edge)))
                {
                    return null;
                }
                next.Add(spec with { Edge = ShapeCasts.Edge(image) });
            }
        }
        Result<ShapeWithHistory<Shape>> done = rest(middle, [.. next]);
        if (!done.IsSuccess)
        {
            return null;
        }
        history.Merge(done.Value.History.ToEngine(), keepsMakers: true);
        Shape result = done.Value.Shape;

        // What either step said of its corners is said of the whole (decision 95101)
        return new EngineOutcome(true, () => result, history, Valid: true, Warnings: [.. first.Warnings.IsDefault ? [] : first.Warnings, .. MixedCorners.Said(done)]);
    }

    // Convex and concave edges together: the concave ones' tools added, then the convex ones' cut from that, one Boolean each, and the
    // check against both. Their edges are apart and their sections don't overlap below the limit, so neither tool reaches what the other
    // makes, which is what the check proves: a tool that did would change the volume or the area from what the sections give
    private static EngineOutcome? FinishMixed(Shape shape, Cutter[] cuts)
    {
        Cutter[] added = [.. cuts.Where(static c => !c.Corner.IsConvex)], cut = [.. cuts.Where(static c => c.Corner.IsConvex)];
        Shape? filled = Boolean(new EngineFuse(), shape, [.. added.Select(static c => c.Tool())], out History? fusing, simplify: true, keepSplits: true);
        if (filled is null || filled.Value.AllSolids().Length != 1)
        {
            return null;
        }
        Shape? result = Boolean(new EngineCut(), filled.Value.AllSolids()[0], [.. cut.Select(static c => c.Tool())], out History? cutting);
        if (result is null || result.Value.AllSolids().Length != 1)
        {
            return null;
        }
        History history = fusing ?? new History();
        history.Merge(cutting, keepsMakers: true);
        return Checked(shape, result.Value.AllSolids()[0], history, cuts);
    }

    private readonly partial record struct Cutter
    {
        // The first moment about the axis of a chamfer's section, the triangle of edge and contacts: its area by its centroid's distance
        private double ChamferMoment(in Circle3D rim) =>
            Section * (rim.Radius + Across(rim, Contact1(Corner.Start)) + Across(rim, Contact2(Corner.Start))) / 3;

        // The new face, the line between the contacts turned, less the strips of the two faces it stands on, each turned: by Pappus, each
        // line's length by its middle's distance from the axis
        private double ChamferAreaChange(in Circle3D rim)
        {
            Point3D p1 = Contact1(Corner.Start), p2 = Contact2(Corner.Start);
            double e = rim.Radius, c1 = Across(rim, p1), c2 = Across(rim, p2);
            return 2 * Math.PI * (p1.DistanceTo(p2) * (c1 + c2) / 2 - On1 * (e + c1) / 2 - On2 * (e + c2) / 2);
        }

        // Whether it's the turned line: a cone about the axis through both contacts, a plane square to the axis, or a cylinder about it
        private bool IsOnRimChamfer(FaceSurfaceAdaptor surface, in Circle3D rim)
        {
            Point3D p1 = Contact1(Corner.Start), p2 = Contact2(Corner.Start);
            Line3D axis = new(rim.Axis);
            switch (surface.GetType())
            {
                case SurfaceKind.Plane:
                    Plane3D plane = surface.Plane();
                    return Math.Abs(plane.CoordinateSystem.ZDirection.Dot(rim.Axis.Direction)) >= 1 - 1e-9 && plane.DistanceTo(p1) <= Tolerance && plane.DistanceTo(p2) <= Tolerance;
                case SurfaceKind.Cylinder:
                    Cylinder3D cylinder = surface.Cylinder();
                    return Math.Abs(cylinder.Axis.Direction.Dot(rim.Axis.Direction)) >= 1 - 1e-9 && axis.DistanceTo(cylinder.Origin) <= Tolerance
                           && Math.Abs(axis.DistanceTo(p1) - cylinder.Radius) <= Tolerance && Math.Abs(axis.DistanceTo(p2) - cylinder.Radius) <= Tolerance;
                case SurfaceKind.Cone:
                    Cone3D cone = surface.Cone();
                    return Math.Abs(cone.Axis.Direction.Dot(rim.Axis.Direction)) >= 1 - 1e-9 && axis.DistanceTo(cone.Origin) <= Tolerance
                           && OffCone(cone, p1) <= Tolerance && OffCone(cone, p2) <= Tolerance;
                default:
                    return false;
            }
        }

        // How far a point is from a cone, square to its surface
        private static double OffCone(in Cone3D cone, in Point3D point)
        {
            Vector3D from = new(cone.Origin, point);
            Vector3D axis = new(cone.Axis.Direction);
            double along = from.Dot(axis);
            double across = (from - axis * along).Magnitude;
            return Math.Abs(across - (cone.ReferenceRadius + along * Math.Tan(cone.SemiAngle.Radians))) * Math.Cos(cone.SemiAngle.Radians);
        }
    }
}
