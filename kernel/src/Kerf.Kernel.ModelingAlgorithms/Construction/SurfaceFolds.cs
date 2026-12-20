// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// Kerf: whether a loft's or a sweep's surface folds back on itself or crosses itself, which the validity check doesn't look
/// for (decisions 1742, 2862 and 2866): such a solid crosses itself and holds the wrong volume, yet every edge lies on its
/// faces. On each face whose parameter box is the face (a loft's and a sweep's sides), and each plane's face of straight
/// sides that is convex (a ruled loft's between parallel sides):
/// <list type="bullet">
/// <item>A torus whose tube is wider than its radius about the axis, where the face reaches the part of it that passes
/// through the axis: a sweep of a circle round a bend tighter than the circle.</item>
/// <item>A fold: a smooth surface's normal turns smoothly; where the surface folds, the cross product of its derivatives
/// passes through zero and comes back the other way, so the normal turns over at once. Each face is sampled on a grid,
/// four samples to each span of a B-spline's knots (fewer where there are more than six spans, at most 25 a side), eight to
/// each span of a single span's poles (16 to 24), 25 across a surface of another kind; two neighbouring samples whose normals turn by
/// more than 60° are halved, the half that turns more kept, fifteen times: a surface that only bends hard turns by less and
/// less as the samples close in, one that folds turns over at the last. A point between them where the
/// derivatives vanish is a pinch. A plane, a cylinder, a cone, a sphere and a torus don't fold.</item>
/// <item>A crossing: the grids' cells two samples each way as triangles, and the planes' faces as triangles, each tested against the others' for
/// an edge passing through. A cell's neighbours are left out, and between faces that meet (a face and itself among them, at
/// a closed face's seam) the cells along their boundaries, where their chords touch without the surfaces crossing. A crossing found is confirmed on both cells sampled six times finer, so a crossing
/// of chords that the surfaces don't make (two walls closer than a cell's sag) isn't taken, and then on the surfaces
/// themselves (decision 98401, placeholder): they must meet near it inside both faces, off the edges the faces share, or
/// one must pass from one side of the other to the other there, or along the band where the two nearly touch, by more than
/// the tolerance policy's value for the shape and the faces' and those edges' tolerances.</item>
/// <item>For a ruled loft, whose planes and ruled patches mesh cheaply, a coarse mesh of it (2% of its size, an angle of 1)
/// tested for triangles that cross and share no point: a ruled ring of five hexagons crossed itself where no grid saw.</item>
/// <item>After these and the loft's other checks, for a loft they all pass, its sections as it matched them
/// (<see cref="MirroredProblem"/>, decision 2989): two consecutive ones matched mirror-wise turn the surface between them
/// inside out. The tests above sample the result, and the ring of hexagons' crossing fell exactly on their samples'
/// edges, seen on one platform and not on another; this one samples nothing of the result. It comes last so that a loft
/// the others refuse keeps the reason they give (sections in one plane enclose no volume, say).</item>
/// </list>
/// </summary>
/// <remarks>
/// Evidence, not proof: a fold or a crossing smaller than a grid cell, or right beside a face's boundary, isn't seen.
/// A side passing through a planar cap inside its outline is <see cref="CapProblem"/>'s (decision 93802). Folds across a sample
/// with no normal are <see cref="PinchProblem"/>'s (decision 93801), asked after the other checks.
/// </remarks>
internal static class SurfaceFolds
{
    // Samples across each direction of a face of a kind other than a B-spline or a Bézier
    private const int Grid = 25;

    // The most samples across each direction of a B-spline face
    private const int MostSamples = 25;

    // The crossing test's cells: every second sample each way, a crossing found confirmed finer
    private const int Stride = 2;

    // Samples to each span of a B-spline's knots
    private const int PerSpan = 4;

    // Neighbouring normals turning by more than this (the cosine of 60°) are searched between for a fold: a fold between
    // two samples can leave them less than a right angle apart
    private const double Turning = 0.5;

    // How many times a pair whose normals turn over is halved
    private const int Halvings = 15;

    // The share of each side of a face's parameter box left out at each end: a face's parameters run to its edges'
    // tolerance past them, and past a cone's apex the surface's other nappe faces the other way, where the face has no area
    private const double Inset = 1e-4;

    // How much finer a cell is sampled to confirm a crossing
    private const int Finer = 6;

    /// <summary>What was found: on which face (from 1), where, and what it does, for the words.</summary>
    internal readonly record struct Finding(int Face, Point3D At, string What, string? Advice = null);

    /// <summary>The first fold or crossing found on <paramref name="shape"/>'s faces, or null.</summary>
    public static Finding? Find(in Shape shape)
    {
        var sampled = new List<Sampled>();
        var flat = new List<(int Face, Point3D A, Point3D B, Point3D C)>();
        var edgesOf = new List<List<Edge>>();
        int index = 0;
        for (Explorer faces = new(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            index++;
            Face face = ShapeCasts.Face(faces.Current());
            var own = new List<Edge>();
            for (Explorer edges = new(face, ShapeKind.Edge); edges.More(); edges.Next())
            {
                own.Add(ShapeCasts.Edge(edges.Current()));
            }

            edgesOf.Add(own);
            // Unplaced: a placement turns the normals alike, and moves the points alike
            Surface? surface = Tool.Surface(face, out Placement placement);
            if (surface is null)
            {
                continue;
            }

            Surface basis = surface is TrimmedSurface trimmed ? trimmed.BasisSurface : surface;
            if (basis is PlaneSurface)
            {
                // A plane's face of straight sides, convex, as a ruled loft makes between parallel sides, is its triangles
                // for the crossing test: it can't fold, but another face can cross it
                Flat(face, index, flat);
                continue;
            }

            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            if (!(u1 > u0) || !(v1 > v0) || double.IsInfinity(u1 - u0) || double.IsInfinity(v1 - v0) || !Natural(face, u0, u1, v0, v1))
            {
                continue;
            }

            if (basis is ToroidalSurface torus && Spindle(torus, v0, v1) is { } through)
            {
                Point3D on = surface.Value(0.5 * (u0 + u1), through);
                return new Finding(index, placement.IsIdentity ? on : on.Transformed(placement.Transform),
                                   "is a torus whose tube is wider than its radius about the axis, so it passes through the axis");
            }

            var grid = new Sampled(index, surface, placement, Parameters(basis, true, u0, u1), Parameters(basis, false, v0, v1)) { Tolerance = Tool.Tolerance(face) };
            if (basis is not ElementarySurface && grid.Fold() is { } fold)
            {
                return new Finding(index, grid.Placed(fold), "turns over");
            }

            sampled.Add(grid);
        }

        // Faces that share an edge: their grids' chords can touch along it without the surfaces crossing; and a face's
        // seams, along which it meets itself
        var adjacent = new Dictionary<(int, int), List<Edge>>();
        for (int a = 0; a < edgesOf.Count; a++)
        {
            var seams = edgesOf[a].Where((e, i) => edgesOf[a].Skip(i + 1).Any(f => f.IsSame(e))).ToList();
            if (seams.Count > 0)
            {
                adjacent[(a + 1, a + 1)] = seams;
            }

            for (int b = a + 1; b < edgesOf.Count; b++)
            {
                var shared = edgesOf[a].Where(e => edgesOf[b].Any(f => f.IsSame(e))).ToList();
                if (shared.Count > 0)
                {
                    adjacent[(a + 1, b + 1)] = shared;
                }
            }
        }

        return Crossing(sampled, flat, adjacent, Policy(shape));
    }

    // Kerf (decision 98401, placeholder; the owner's ruling on review 3): the tolerance policy's value for the shape, the
    // size rule of decision 97801 for a query on it: 1e-9 of its box's diagonal, at least the kernel's confusion (1e-7) and
    // the numeric floor, 50 ε of its largest coordinate
    private static double Policy(in Shape shape)
    {
        const double share = 1e-9, numeric = 50 * 2.220446049250313e-16;
        double policy = global::Kerf.Engine.Foundation.Precision.Confusion();
        try
        {
            if (Kerf.Measurement.MeasureOperations.BoundsOrThrow(shape, optimal: false) is { IsEmpty: false } box)
            {
                double extent = Math.Max(
                    Math.Max(Math.Max(Math.Abs(box.Minimum.X), Math.Abs(box.Maximum.X)), Math.Max(Math.Abs(box.Minimum.Y), Math.Abs(box.Maximum.Y))),
                    Math.Max(Math.Abs(box.Minimum.Z), Math.Abs(box.Maximum.Z)));
                double size = box.Minimum.DistanceTo(box.Maximum);
                policy = Math.Max(policy, Math.Max(double.IsFinite(size) ? share * size : 0, double.IsFinite(extent) ? numeric * extent : 0));
            }
        }
        catch (Exception e) when (Kerf.Engine.Foundation.Refusal.IsFailure(e))
        {
            // No box: the confusion alone
        }

        return policy;
    }

    // The face's triangles, a fan from its first corner, where it's one wire of straight edges bounding a convex polygon;
    // nothing otherwise
    private static void Flat(in Face face, int index, List<(int Face, Point3D A, Point3D B, Point3D C)> into)
    {
        var corners = new List<Point3D>();
        int wires = 0;
        for (Explorer ws = new(face, ShapeKind.Wire); ws.More(); ws.Next())
        {
            if (++wires > 1)
            {
                return;
            }

            for (WireExplorer edges = new(ShapeCasts.Wire(ws.Current()), face); edges.More(); edges.Next())
            {
                Edge edge = edges.Current();
                if (!Straight(edge))
                {
                    return;
                }

                corners.Add(Tool.Pnt(edges.CurrentVertex()));
            }
        }

        if (corners.Count < 3)
        {
            return;
        }

        // Convex: every turn the same way about the polygon's normal
        Vector3D normal = default;
        for (int i = 0; i < corners.Count; i++)
        {
            normal += new Vector3D(corners[i], corners[(i + 1) % corners.Count]).Cross(new Vector3D(corners[i], corners[(i + 2) % corners.Count]));
        }

        for (int i = 0; i < corners.Count; i++)
        {
            Vector3D turn = new Vector3D(corners[i], corners[(i + 1) % corners.Count]).Cross(new Vector3D(corners[(i + 1) % corners.Count], corners[(i + 2) % corners.Count]));
            if (turn.Dot(normal) < 0)
            {
                return;
            }
        }

        for (int i = 1; i + 1 < corners.Count; i++)
        {
            into.Add((index, corners[0], corners[i], corners[i + 1]));
        }
    }

    /// <summary>
    /// The error for a loft or a sweep whose surface folds or crosses itself, with <paramref name="code"/>, or null.
    /// <paramref name="what"/> names it ("loft", "sweep"); <paramref name="advice"/> follows. With <paramref name="meshed"/>
    /// (a ruled loft, whose planes and ruled patches mesh cheaply and exactly), a coarse mesh of it is tested for crossing
    /// triangles too, its points shared along edges so faces that meet don't count.
    /// </summary>
    public static Diagnostic? Problem(in Shape shape, DiagnosticCode code, string what, string advice, bool meshed = false)
        => shape.IsDefault || (Find(shape) ?? (meshed ? MeshCrossing(shape) : null)) is not { } found ? null : Folds(found, code, what, advice);

    /// <summary>
    /// The error for a loft or a sweep whose surface pinches or folds across a sample with no normal, with
    /// <paramref name="code"/>, or null (decision 93801): each sample compared with the next one along its row and column
    /// that has a normal, past those that have none, as <see cref="Problem"/> compares only neighbours that both have one.
    /// Asked last, after the other checks, so that a result they refuse (sections in one plane enclosing nothing, a path in
    /// the section's plane) keeps their reason.
    /// </summary>
    public static Diagnostic? PinchProblem(in Shape shape, DiagnosticCode code, string what, string advice)
        => shape.IsDefault || Pinch(shape) is not { } found ? null : Folds(found, code, what, advice);

    /// <summary>
    /// Kerf (decision 93802): the first place a B-spline side passes through a planar face of the shape strictly inside its
    /// outline, or null. Faces of a solid meet only along their edges, so a side crossing a cap's plane where the crossing
    /// lies inside the cap, clear of its boundary, crosses the cap: the solid passes through itself there. The side's grid
    /// of samples is read along each row and column for a change of side of the plane (both samples clear of it by 1e-7 of
    /// the shape's size, and ten of the side's and the cap's tolerances), the crossing found on the surface by halving to the
    /// last bit, and its foot classified in the cap with the clearance a thousandth of the size (or ten of those
    /// tolerances): In there is inside, clear of every edge. A pierce nearer the rim than that isn't told from the side's
    /// approximation meeting it, and isn't refused.
    /// </summary>
    // What to do where a side passes through its cap (review 3, N2): near-flat flanges, sections close together near an end
    private const string PierceAdvice =
        "The side overshoots the section at that face and comes back through it, as a smooth loft does where its sections near an "
        + "end are close together or change size sharply: space those sections further apart, use fewer of them, or join them "
        + "with straight (ruled) sides. ";

    private static Finding? Pierced(in Shape shape)
    {
        var caps = new List<(int Index, Face Face, PlaneSurface Plane, Placement Placement, Point3D At, Vector3D Normal, Point3D Min, Point3D Max)>();
        double capTolerance = 0;
        int index = 0;
        for (Explorer faces = new(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            index++;
            Face face = ShapeCasts.Face(faces.Current());
            Surface? surface = Tool.Surface(face, out Placement placement);
            if ((surface is TrimmedSurface t ? t.BasisSurface : surface) is PlaneSurface plane)
            {
                Point3D origin = plane.Plane.Origin, tip = origin.Translated(new Vector3D(plane.Plane.Axis.Direction.X, plane.Plane.Axis.Direction.Y, plane.Plane.Axis.Direction.Z));
                if (!placement.IsIdentity)
                {
                    (origin, tip) = (origin.Transformed(placement.Transform), tip.Transformed(placement.Transform));
                }
                Vector3D normal = new(origin, tip);
                BoundingBox box = Kerf.Measurement.MeasureOperations.BoundsOrThrow(face, optimal: false);
                caps.Add((index, face, plane, placement, origin, normal / normal.Magnitude, box.Minimum, box.Maximum));
                capTolerance = Math.Max(capTolerance, Tool.Tolerance(face));
                for (Explorer edges = new(face, ShapeKind.Edge); edges.More(); edges.Next())
                {
                    capTolerance = Math.Max(capTolerance, Tool.Tolerance(ShapeCasts.Edge(edges.Current())));
                }
            }
        }

        if (caps.Count == 0)
        {
            return null;
        }

        double size = Kerf.Measurement.MeasureOperations.BoundsOrThrow(shape, optimal: false).Size.Magnitude;
        double floor = 1e-7 * size, clearFloor = 1e-3 * size;
        index = 0;
        for (Explorer faces = new(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            index++;
            Face face = ShapeCasts.Face(faces.Current());
            Surface? surface = Tool.Surface(face, out Placement placement);
            Surface? basis = surface is TrimmedSurface trimmed ? trimmed.BasisSurface : surface;
            if (surface is null || basis is not (BSplineSurface or BezierSurface))
            {
                continue;
            }

            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            if (!(u1 > u0) || !(v1 > v0) || double.IsInfinity(u1 - u0) || double.IsInfinity(v1 - v0) || !Natural(face, u0, u1, v0, v1))
            {
                continue;
            }

            // Clear of the plane by 1e-7 of the size, and of the cap's boundary by a thousandth of the size, or ten of the
            // tolerances the side and the cap are made to: a swept or lofted side is an approximation, and where it meets the
            // cap's rim it strays across the plane (SolidTests.SweepMulti's right sweep crosses it 4e-4 inside a rim of radius
            // 1, the shape 12 across). The overshoots this is for pierce 0.25 to 0.71 inside rims of 10
            double slack = 10 * Math.Max(Tool.Tolerance(face), capTolerance);
            double apart = Math.Max(floor, slack), clear = Math.Max(clearFloor, slack);
            double[] us = Parameters(basis, true, u0, u1), vs = Parameters(basis, false, v0, v1);
            Point3D At(double u, double v) => placement.IsIdentity ? surface.Value(u, v) : surface.Value(u, v).Transformed(placement.Transform);
            var points = new Point3D[us.Length, vs.Length];
            for (int i = 0; i < us.Length; i++)
            {
                for (int j = 0; j < vs.Length; j++)
                {
                    points[i, j] = At(us[i], vs[j]);
                }
            }

            foreach (var cap in caps)
            {
                double Side(Point3D p) => new Vector3D(cap.At, p).Dot(cap.Normal);
                Point3D? Through(double ua, double va, double ub, double vb)
                {
                    double a = 0, b = 1, sa = Side(At(ua, va));
                    for (int k = 0; k < 60; k++)
                    {
                        if (k == 10)
                        {
                            // Ten halvings in, the bracket is 1/1024 of the grid's step, and the side between its ends strays
                            // from their chord by its sag, L²κ/8, under the chord's length L but where the side bends on a
                            // radius under L/8. A bracket whose ends' feet lie outside the cap's box grown by the clearance
                            // and that length, on the same side of it, can't hold a crossing inside the cap: the side
                            // crossing a cap's plane far from the cap (a disc swept along a helix, once a turn) stops here
                            // (review 3, N1)
                            Point3D pa = At(ua + a * (ub - ua), va + a * (vb - va)), pb = At(ua + b * (ub - ua), va + b * (vb - va));
                            double grow = clear + pa.DistanceTo(pb);
                            Point3D fa = pa.Translated(cap.Normal * -Side(pa)), fb = pb.Translated(cap.Normal * -Side(pb));
                            if (fa.X < cap.Min.X - grow && fb.X < cap.Min.X - grow || fa.X > cap.Max.X + grow && fb.X > cap.Max.X + grow
                                || fa.Y < cap.Min.Y - grow && fb.Y < cap.Min.Y - grow || fa.Y > cap.Max.Y + grow && fb.Y > cap.Max.Y + grow
                                || fa.Z < cap.Min.Z - grow && fb.Z < cap.Min.Z - grow || fa.Z > cap.Max.Z + grow && fb.Z > cap.Max.Z + grow)
                            {
                                return null;
                            }
                        }

                        double m = 0.5 * (a + b), sm = Side(At(ua + m * (ub - ua), va + m * (vb - va)));
                        if (sm == 0)
                        {
                            a = b = m;
                            break;
                        }
                        if ((sm > 0) == (sa > 0))
                        {
                            (a, sa) = (m, sm);
                        }
                        else
                        {
                            b = m;
                        }
                    }
                    double t = 0.5 * (a + b);
                    Point3D on = At(ua + t * (ub - ua), va + t * (vb - va));
                    // The foot on the cap's plane, in the cap's own parameters
                    Point3D foot = on.Translated(cap.Normal * -Side(on));
                    // A foot outside the cap's box, grown by the clearance, can't be inside the cap: the box holds the face.
                    // Asked before the projection and the classification, which a side crossing the cap's plane far from
                    // it (a disc swept along a helix, once a turn) would otherwise pay for each time (review 3, N1)
                    if (foot.X < cap.Min.X - clear || foot.X > cap.Max.X + clear || foot.Y < cap.Min.Y - clear
                        || foot.Y > cap.Max.Y + clear || foot.Z < cap.Min.Z - clear || foot.Z > cap.Max.Z + clear)
                    {
                        return null;
                    }
                    Point3D local = cap.Placement.IsIdentity ? foot : foot.Transformed(cap.Placement.Transform.Inverted());
                    var projection = new Kerf.Engine.Geometry.Api.ProjectPointOnSurface(local, cap.Plane);
                    if (projection.NbPoints() == 0)
                    {
                        return null;
                    }
                    projection.LowerDistanceParameters(out double pu, out double pv);
                    var classifier = new Kerf.Engine.Classification.FaceClassifier();
                    classifier.Perform(cap.Face, new Point2D(pu, pv), clear);
                    return classifier.State() == Containment.In ? on : null;
                }

                for (int i = 0; i < us.Length; i++)
                {
                    for (int j = 0; j < vs.Length; j++)
                    {
                        double here = Side(points[i, j]);
                        if (Math.Abs(here) <= apart)
                        {
                            continue;
                        }
                        foreach (var (a, b) in (ReadOnlySpan<(int, int)>)[(i + 1, j), (i, j + 1)])
                        {
                            if (a >= us.Length || b >= vs.Length)
                            {
                                continue;
                            }
                            double there = Side(points[a, b]);
                            if (Math.Abs(there) > apart && (there > 0) != (here > 0)
                                && Through(us[i], vs[j], us[a], vs[b]) is { } through)
                            {
                                return new Finding(index, through, $"passes through face {cap.Index}, a plane it meets, inside its outline", PierceAdvice);
                            }
                        }
                    }
                }
            }
        }

        return null;
    }

    /// <summary>
    /// The error for a loft or a sweep a side of which passes through a planar face of it (a cap) inside the cap's outline,
    /// with <paramref name="code"/>, or null (decision 93802; <see cref="Pierced"/>). Asked last, after the other checks.
    /// </summary>
    public static Diagnostic? CapProblem(in Shape shape, DiagnosticCode code, string what, string advice)
        => shape.IsDefault || Pierced(shape) is not { } found ? null : Folds(found, code, what, advice);

    // The first fold across a sample with no normal, on the faces the fold test reads, or null
    private static Finding? Pinch(in Shape shape)
    {
        int index = 0;
        for (Explorer faces = new(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            index++;
            Face face = ShapeCasts.Face(faces.Current());
            Surface? surface = Tool.Surface(face, out Placement placement);
            Surface? basis = surface is TrimmedSurface trimmed ? trimmed.BasisSurface : surface;
            if (surface is null || basis is PlaneSurface or ElementarySurface)
            {
                continue;
            }

            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            if (!(u1 > u0) || !(v1 > v0) || double.IsInfinity(u1 - u0) || double.IsInfinity(v1 - v0) || !Natural(face, u0, u1, v0, v1))
            {
                continue;
            }

            var grid = new Sampled(index, surface, placement, Parameters(basis!, true, u0, u1), Parameters(basis!, false, v0, v1));
            if (grid.Fold(pastVanished: true) is { } fold)
            {
                return new Finding(index, grid.Placed(fold), "turns over");
            }
        }

        return null;
    }

    /// <summary>
    /// The error for a loft whose sections, as it matched them (<paramref name="matched"/>), turn it inside out
    /// (<see cref="Mirrored"/>, decision 2989), with <paramref name="code"/>, or null. It reads no sample of the result, so no
    /// rounding can make it pass; the loft runs it after its other checks, so one they refuse keeps their reason.
    /// </summary>
    public static Diagnostic? MirroredProblem(in Shape shape, IReadOnlyList<Shape>? matched, DiagnosticCode code, string what, string advice)
        => shape.IsDefault || matched is null || Mirrored(matched) is not { } found ? null : Folds(found, code, what, advice);

    private static Diagnostic Folds(Finding found, DiagnosticCode code, string what, string advice)
    {
        string where = string.Create(CultureInfo.InvariantCulture, $"({found.At.X:G6}, {found.At.Y:G6}, {found.At.Z:G6})");
        string which = found.Face > 0 ? $"face {found.Face} {found.What}" : found.What;
        return Diagnostic.Error(code,
            $"The {what}'s surface folds back on itself or crosses itself: {which} near {where}, so the {what} crosses itself and "
            + $"its volume is wrong. {found.Advice}{advice}");
    }

    // Points along each edge of a section, in the wire's order, from each edge's start as the wire runs
    private const int PerEdge = 16;

    // Steps across the loft between two sections at which the section in between is formed
    private const int Across = 32;

    /// <summary>
    /// The first two consecutive sections, as the loft matched them, between which the loft turns inside out, or null
    /// (decision 2989). The loft joins each point of a section to the point in the same place on the next one; where the
    /// sections are matched mirror-wise (a ring's section matched to the next one turned over, which
    /// BRepFill_CompatibleWires can choose), the sections in between, formed point by point, face one way at the first
    /// section and the other way at the next, so between them they pass through nothing and the surface passes through
    /// itself. Each closed section is taken as a polygon of <see cref="PerEdge"/> points an edge, and the polygons in
    /// between at <see cref="Across"/> steps; each one's area as a vector, measured along the line from the first
    /// section's centre to the next one's, keeps its sign in a loft that doesn't turn over, and changes it in one that
    /// does. The measure is of whole areas, far from nothing at both sections where it turns over, so the verdict
    /// doesn't hang on the last bits of any point. Sections that are a point, open, or of different numbers of edges are
    /// passed over.
    /// </summary>
    internal static Finding? Mirrored(IReadOnlyList<Shape> matched)
    {
        var polygons = new List<Point3D[]?>(matched.Count);
        foreach (Shape section in matched)
        {
            polygons.Add(section.Type == ShapeKind.Wire ? Polygon(ShapeCasts.Wire(section)) : null);
        }

        for (int k = 0; k + 1 < polygons.Count; k++)
        {
            if (polygons[k] is not { } a || polygons[k + 1] is not { } b || a.Length != b.Length)
            {
                continue;
            }

            Vector3D along = new(Centre(a), Centre(b));
            Vector3D first = Area(a), last = Area(b);
            double size = Math.Sqrt(Math.Max(first.Magnitude, last.Magnitude));
            if (!(along.Magnitude > 1e-9 * size) || !(first.Magnitude > 1e-12 * size * size) || !(last.Magnitude > 1e-12 * size * size))
            {
                // Sections in one place, or a section of no area: no direction to read the areas along
                continue;
            }

            var between = new Point3D[a.Length];
            var measures = new double[Across + 1];
            double largest = 0;
            for (int j = 0; j <= Across; j++)
            {
                double t = (double)j / Across;
                for (int i = 0; i < a.Length; i++)
                {
                    between[i] = new Point3D(a[i].X + t * (b[i].X - a[i].X), a[i].Y + t * (b[i].Y - a[i].Y), a[i].Z + t * (b[i].Z - a[i].Z));
                }

                measures[j] = Area(between).Dot(along);
                largest = Math.Max(largest, Math.Abs(measures[j]));
            }

            // Turned over: clearly one way somewhere and clearly the other somewhere else, a thousandth of the largest
            double clear = 1e-3 * largest;
            int forward = Array.FindIndex(measures, m => m > clear), backward = Array.FindIndex(measures, m => m < -clear);
            if (forward >= 0 && backward >= 0)
            {
                double t = 0.5 * (forward + backward) / Across;
                Point3D at = Centre([.. a.Select((p, i) => new Point3D(p.X + t * (b[i].X - p.X), p.Y + t * (b[i].Y - p.Y), p.Z + t * (b[i].Z - p.Z)))]);
                return new Finding(0, at, string.Create(CultureInfo.InvariantCulture,
                    $"sections {k + 1} and {k + 2} are matched mirror-wise, one turned over against the other, so the surface between them turns inside out"));
            }
        }

        return null;
    }

    // A closed section's points, PerEdge an edge in the wire's order; null for one that is open or a point
    private static Point3D[]? Polygon(in Wire wire)
    {
        var points = new List<Point3D>();
        Point3D? start = null, end = null;
        for (WireExplorer edges = new(wire); edges.More(); edges.Next())
        {
            Edge edge = edges.Current();
            if (Tool.Degenerated(edge))
            {
                continue;
            }

            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), last = curve.LastParameter();
            bool reversed = edge.Orientation == Orientation.Reversed;
            for (int k = 0; k < PerEdge; k++)
            {
                double s = (double)k / PerEdge;
                points.Add(curve.Value(reversed ? last - (last - first) * s : first + (last - first) * s));
            }

            start ??= points[^PerEdge];
            end = curve.Value(reversed ? first : last);
        }

        if (start is not { } from || end is not { } to || points.Count < 3)
        {
            return null;
        }

        double size = points.Max(p => p.DistanceTo(from));
        return from.DistanceTo(to) <= 1e-6 * size ? [.. points] : null;
    }

    private static Point3D Centre(Point3D[] points) =>
        new(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));

    // A closed polygon's area as a vector: half the sum of its sides' cross products about its first point
    private static Vector3D Area(Point3D[] points)
    {
        Vector3D sum = default;
        for (int i = 1; i + 1 < points.Length; i++)
        {
            sum += new Vector3D(points[0], points[i]).Cross(new Vector3D(points[0], points[i + 1]));
        }

        return sum * 0.5;
    }

    // The first crossing of two triangles of a coarse mesh of the shape that share no point (2% of its size, an angle of
    // 1), or null; the face named is the first triangle's
    private static Finding? MeshCrossing(in Shape shape)
    {
        try
        {
            double size = Kerf.Measurement.MeasureOperations.BoundsOrThrow(shape, optimal: false).Size.Magnitude;
            if (!(size > 0) || !Kerf.Meshing.Mesher.MeshUnchecked(shape, new Kerf.Meshing.MeshOptions { LinearDeflection = 0.02 * size, AngularDeflection = Angle.FromRadians(1.0), IsRelative = false, Parallel = false })
                                   .TryGetValue(out Kerf.Meshing.ShapeMesh? mesh) || mesh.ToTriangleMesh() is not { } triangles)
            {
                return null;
            }

            ReadOnlySpan<double> p = triangles.PointPositions.Span;
            ReadOnlySpan<int> c = triangles.Triangles.Span;
            int count = triangles.TriangleCount;
            var corners = new Point3D[3 * count];
            double longest = 0;
            for (int t = 0; t < count; t++)
            {
                for (int k = 0; k < 3; k++)
                {
                    int i = c[3 * t + k];
                    corners[3 * t + k] = new Point3D(p[3 * i], p[3 * i + 1], p[3 * i + 2]);
                }

                longest = Math.Max(longest, Math.Max(corners[3 * t].DistanceTo(corners[3 * t + 1]), Math.Max(corners[3 * t + 1].DistanceTo(corners[3 * t + 2]), corners[3 * t + 2].DistanceTo(corners[3 * t]))));
            }

            int[] faceOf = new int[count];
            for (int f = 0; f < mesh.Faces.Count; f++)
            {
                for (int t = mesh.Faces[f].FirstTriangle; t < mesh.Faces[f].FirstTriangle + mesh.Faces[f].TriangleCount && t < count; t++)
                {
                    faceOf[t] = f + 1;
                }
            }

            var hash = new Dictionary<(long, long, long), List<int>>();
            (long, long, long) Key(double x, double y, double z) => ((long)Math.Floor(x / longest), (long)Math.Floor(y / longest), (long)Math.Floor(z / longest));
            for (int t = 0; t < count; t++)
            {
                Point3D a = corners[3 * t], b = corners[3 * t + 1], d = corners[3 * t + 2];
                var lo = Key(Math.Min(a.X, Math.Min(b.X, d.X)), Math.Min(a.Y, Math.Min(b.Y, d.Y)), Math.Min(a.Z, Math.Min(b.Z, d.Z)));
                var hi = Key(Math.Max(a.X, Math.Max(b.X, d.X)), Math.Max(a.Y, Math.Max(b.Y, d.Y)), Math.Max(a.Z, Math.Max(b.Z, d.Z)));
                for (long x = lo.Item1; x <= hi.Item1; x++)
                {
                    for (long y = lo.Item2; y <= hi.Item2; y++)
                    {
                        for (long z = lo.Item3; z <= hi.Item3; z++)
                        {
                            if (!hash.TryGetValue((x, y, z), out var list))
                            {
                                hash[(x, y, z)] = list = [];
                            }

                            list.Add(t);
                        }
                    }
                }
            }

            foreach (List<int> list in hash.Values)
            {
                for (int a = 0; a < list.Count; a++)
                {
                    for (int b = a + 1; b < list.Count; b++)
                    {
                        int s = list[a], t = list[b];
                        bool share = false;
                        for (int i = 0; i < 3 && !share; i++)
                        {
                            for (int j = 0; j < 3 && !share; j++)
                            {
                                share = c[3 * s + i] == c[3 * t + j];
                            }
                        }

                        if (!share && Cross(corners[3 * s], corners[3 * s + 1], corners[3 * s + 2], corners[3 * t], corners[3 * t + 1], corners[3 * t + 2]) is { } at)
                        {
                            return new Finding(faceOf[s], at, faceOf[s] == faceOf[t] ? "crosses itself" : $"crosses face {faceOf[t]}");
                        }
                    }
                }
            }

            return null;
        }
        catch (Exception e) when (Kerf.Engine.Foundation.Refusal.IsFailure(e))
        {
            return null;
        }
    }

    // Whether the edge is straight: its points at the quarters on the chord between its ends (a loft's straight sides can
    // be B-splines of degree 1)
    private static bool Straight(in Edge edge)
    {
        if (Tool.Degenerated(edge))
        {
            return false;
        }

        var curve = new EdgeCurveAdaptor(edge);
        double first = curve.FirstParameter(), last = curve.LastParameter();
        Point3D a = curve.Value(first), b = curve.Value(last);
        var chord = new Vector3D(a, b);
        double length = chord.Magnitude;
        if (!(length > 0))
        {
            return false;
        }

        for (int k = 1; k <= 3; k++)
        {
            var off = new Vector3D(a, curve.Value(first + (last - first) * k / 4));
            if (off.Cross(chord).Magnitude / length > 1e-9 * length)
            {
                return false;
            }
        }

        return true;
    }

    // Whether the face's boundary runs round its parameter box, every edge's curve on the face lying along a side of it: a
    // loft's and a sweep's sides; a face trimmed inside its box isn't
    private static bool Natural(in Face face, double u0, double u1, double v0, double v1)
    {
        double tu = 1e-7 * (u1 - u0), tv = 1e-7 * (v1 - v0);
        for (Explorer edges = new(face, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (Tool.CurveOnSurface(edge, face, out double first, out double last) is not { } pcurve)
            {
                return false;
            }

            for (int k = 0; k <= 2; k++)
            {
                Point2D p = pcurve.Value(first + (last - first) * k / 2);
                if (!(Math.Abs(p.X - u0) <= tu || Math.Abs(p.X - u1) <= tu || Math.Abs(p.Y - v0) <= tv || Math.Abs(p.Y - v1) <= tv))
                {
                    return false;
                }
            }
        }

        return true;
    }

    // Where in v a torus face passes through its axis, a parameter of it there, or null: where the tube is wider than the
    // radius, the points of angle v with R + r cos v < 0 are past the axis
    private static double? Spindle(ToroidalSurface torus, double v0, double v1)
    {
        double major = torus.MajorRadius, minor = torus.MinorRadius;
        // Kerf (decision 92701): a horn torus, its tube reaching the axis to within the tolerance (a section round a bend of
        // its own radius, the arc's radius off it by rounding), touches the axis and doesn't pass it
        if (!(minor - major > Kerf.Engine.Foundation.Precision.Confusion()))
        {
            return null;
        }

        double inner = Math.Acos(-major / minor);
        for (int k = -1; k <= 1; k++)
        {
            double a = inner + 2 * Math.PI * k, b = 2 * Math.PI - inner + 2 * Math.PI * k;
            double lo = Math.Max(a, v0), hi = Math.Min(b, v1);
            if (hi > lo)
            {
                return 0.5 * (lo + hi);
            }
        }

        return null;
    }

    // The parameters sampled along one direction: four to each knot span of a B-spline (fewer where there are many spans),
    // three to a span of a single-span B-spline's or a Bézier's poles, evenly for another surface, inset from the ends
    private static double[] Parameters(Surface basis, bool alongU, double lo, double hi)
    {
        var knots = new List<double> { lo };
        if (basis is BSplineSurface spline)
        {
            int count = alongU ? spline.UKnotCount : spline.VKnotCount;
            for (int i = 1; i <= count; i++)
            {
                double k = alongU ? spline.UKnot(i) : spline.VKnot(i);
                if (k > lo + 1e-9 * (hi - lo) && k < hi - 1e-9 * (hi - lo))
                {
                    knots.Add(k);
                }
            }
        }

        knots.Add(hi);
        int spans = knots.Count - 1;
        int per = spans > 1 ? Math.Max(1, Math.Min(PerSpan, (MostSamples - 1) / spans))
            : basis switch
            {
                BSplineSurface s => Math.Clamp(8 * ((alongU ? s.UControlPointCount : s.VControlPointCount) - 1), 16, MostSamples - 1),
                BezierSurface b => Math.Clamp(8 * ((alongU ? b.UControlPointCount : b.VControlPointCount) - 1), 16, MostSamples - 1),
                _ => Grid - 1,
            };
        var parameters = new List<double>();
        for (int s = 0; s < spans; s++)
        {
            for (int k = 0; k < per; k++)
            {
                parameters.Add(knots[s] + (knots[s + 1] - knots[s]) * k / per);
            }
        }

        parameters.Add(hi);
        double inset = Inset * (hi - lo);
        parameters[0] = lo + inset;
        parameters[^1] = hi - inset;
        return [.. parameters];
    }

    // A face's surface sampled on a grid of parameters: points (unplaced) and unit normals, where defined
    private sealed class Sampled
    {
        public Sampled(int face, Surface surface, Placement placement, double[] u, double[] v)
        {
            Face = face;
            Surface = surface;
            Placement = placement;
            U = u;
            V = v;
            Points = new Point3D[u.Length, v.Length];
            Normals = new Vector3D[u.Length, v.Length];
            Defined = new bool[u.Length, v.Length];
            for (int i = 0; i < u.Length; i++)
            {
                for (int j = 0; j < v.Length; j++)
                {
                    Defined[i, j] = Normal(surface, u[i], v[j], out Points[i, j], out Normals[i, j]);
                }
            }
        }

        public int Face { get; }

        // The face's tolerance, for what the crossing test can tell apart
        public double Tolerance { get; init; }

        public Surface Surface { get; }
        public Placement Placement { get; }
        public double[] U { get; }
        public double[] V { get; }
        public Point3D[,] Points { get; }
        public Vector3D[,] Normals { get; }
        public bool[,] Defined { get; }

        public Point3D Placed(Point3D p) => Placement.IsIdentity ? p : p.Transformed(Placement.Transform);

        // The first fold between neighbouring samples that both have a normal, or null; with pastVanished, only between a sample
        // and the next one along its row or column that has a normal, past one or more that have none (Kerf, decision
        // 93801): a fold whose vanishing row falls exactly on a row of samples (a smooth loft pinched at mid-height, a flat
        // bow-tie) leaves those samples with no normal, and the rows either side, facing opposite ways, were never compared;
        // halved between them, the vanishing normal between opposite ones is the pinch
        public Point3D? Fold(bool pastVanished = false)
        {
            for (int i = 0; i < U.Length; i++)
            {
                for (int j = 0; j < V.Length; j++)
                {
                    if (!Defined[i, j])
                    {
                        continue;
                    }

                    int a = i + 1;
                    while (a < U.Length && !Defined[a, j])
                    {
                        a++;
                    }

                    if (a < U.Length && (a > i + 1) == pastVanished && Normals[i, j].Dot(Normals[a, j]) < Turning
                        && Confirmed(Surface, U[i], V[j], U[a], V[j], Normals[i, j], Normals[a, j]) is { } across)
                    {
                        return across;
                    }

                    int b = j + 1;
                    while (b < V.Length && !Defined[i, b])
                    {
                        b++;
                    }

                    if (b < V.Length && (b > j + 1) == pastVanished && Normals[i, j].Dot(Normals[i, b]) < Turning
                        && Confirmed(Surface, U[i], V[j], U[i], V[b], Normals[i, j], Normals[i, b]) is { } along)
                    {
                        return along;
                    }
                }
            }

            return null;
        }
    }

    // A triangle of a grid cell, placed: its grid and cell, and whether the cell is along the face's boundary; or of a
    // plane's face, with no grid, which is all boundary
    private readonly record struct Cell(Sampled? Grid, int Face, int I, int J, bool Edge, Point3D A, Point3D B, Point3D C);

    // The first crossing of the grids' inner cells, confirmed finer, or null
    private static Finding? Crossing(List<Sampled> grids, List<(int Face, Point3D A, Point3D B, Point3D C)> flat,
                                     Dictionary<(int, int), List<Edge>> adjacent, double policy)
    {
        var cells = new List<Cell>();
        double longest = 0;
        foreach (Sampled g in grids)
        {
            for (int i = 0; i + 1 < g.U.Length; i += Stride)
            {
                for (int j = 0; j + 1 < g.V.Length; j += Stride)
                {
                    int i1 = Math.Min(i + Stride, g.U.Length - 1), j1 = Math.Min(j + Stride, g.V.Length - 1);
                    bool edge = i == 0 || j == 0 || i1 == g.U.Length - 1 || j1 == g.V.Length - 1;
                    Point3D p00 = g.Placed(g.Points[i, j]), p10 = g.Placed(g.Points[i1, j]), p01 = g.Placed(g.Points[i, j1]), p11 = g.Placed(g.Points[i1, j1]);
                    cells.Add(new Cell(g, g.Face, i / Stride, j / Stride, edge, p00, p10, p11));
                    cells.Add(new Cell(g, g.Face, i / Stride, j / Stride, edge, p00, p11, p01));
                    longest = Math.Max(longest, Math.Max(p00.DistanceTo(p11), Math.Max(p00.DistanceTo(p10), p00.DistanceTo(p01))));
                }
            }
        }

        if (cells.Count == 0)
        {
            // Planes alone don't cross one another in a loft or a sweep: nothing to test them against
            return null;
        }

        foreach (var (face, a, b, c) in flat)
        {
            cells.Add(new Cell(null, face, 0, 0, true, a, b, c));
        }

        if (cells.Count < 2 || !(longest > 0))
        {
            return null;
        }

        var hash = new Dictionary<(long, long, long), List<int>>();
        (long, long, long) Key(double x, double y, double z) => ((long)Math.Floor(x / longest), (long)Math.Floor(y / longest), (long)Math.Floor(z / longest));
        for (int t = 0; t < cells.Count; t++)
        {
            Cell c = cells[t];
            var lo = Key(Math.Min(c.A.X, Math.Min(c.B.X, c.C.X)), Math.Min(c.A.Y, Math.Min(c.B.Y, c.C.Y)), Math.Min(c.A.Z, Math.Min(c.B.Z, c.C.Z)));
            var hi = Key(Math.Max(c.A.X, Math.Max(c.B.X, c.C.X)), Math.Max(c.A.Y, Math.Max(c.B.Y, c.C.Y)), Math.Max(c.A.Z, Math.Max(c.B.Z, c.C.Z)));
            for (long x = lo.Item1; x <= hi.Item1; x++)
            {
                for (long y = lo.Item2; y <= hi.Item2; y++)
                {
                    for (long z = lo.Item3; z <= hi.Item3; z++)
                    {
                        if (!hash.TryGetValue((x, y, z), out var list))
                        {
                            hash[(x, y, z)] = list = [];
                        }

                        list.Add(t);
                    }
                }
            }
        }

        var tried = new HashSet<long>();
        foreach (List<int> list in hash.Values)
        {
            for (int a = 0; a < list.Count; a++)
            {
                // Kerf (decision 98401, placeholder): a thin section's many faces along a long path make many cells, and
                // the pairs took minutes; stopped when asked
                Cancellation.ThrowIfRequested();
                for (int b = a + 1; b < list.Count; b++)
                {
                    Cell s = cells[list[a]], t = cells[list[b]];
                    // Not a cell and its neighbours, nor along a boundary within a face (a closed face's seam) or between faces
                    // that meet there; not two planes' faces
                    bool sameFace = s.Face == t.Face;
                    adjacent.TryGetValue(s.Face < t.Face ? (s.Face, t.Face) : (t.Face, s.Face), out List<Edge>? shared);
                    bool meet = sameFace || shared is not null;
                    if (s.Grid is null && t.Grid is null
                        || sameFace && Math.Abs(s.I - t.I) <= 1 && Math.Abs(s.J - t.J) <= 1
                        || meet && (s.Edge || t.Edge))
                    {
                        continue;
                    }

                    if (!Overlap(s, t))
                    {
                        continue;
                    }

                    long pair = list[a] < list[b] ? ((long)list[a] << 32) | (uint)list[b] : ((long)list[b] << 32) | (uint)list[a];
                    if (!tried.Add(pair))
                    {
                        continue;
                    }

                    // Confirmed on the surfaces themselves (review 1, S2): a thin section twisting along a path crossed its
                    // neighbour's cells in triangles where the surfaces don't meet. Kerf (decision 98401, placeholder): every
                    // pair, not only faces that meet elsewhere; the long cells of a coarse fit along a bent path stray from
                    // their surface by more than a thin section is thick, and opposite sides 0.1 apart were found crossing
                    if (Cross(s.A, s.B, s.C, t.A, t.B, t.C) is not null && ConfirmedCrossing(s, t) is { } found && OnBoth(s, t, ref found, shared, policy))
                    {
                        return new Finding(s.Face, found, s.Face == t.Face ? "crosses itself" : $"crosses face {t.Face}");
                    }
                }
            }
        }

        return null;
    }

    // Whether the two cells' surfaces cross near the point: points projected onto each in turn, over the cells and their
    // neighbours, until they meet (within a millionth of the cells' size) or stop closing. Meeting inside both faces, off the
    // edges they share (`shared`, or null), they cross. Kerf (decision 98401, placeholder): anywhere else the projections
    // stop (apart, closing too slowly, on a face's bounds, or on a shared edge within its tolerance) is no answer, as two
    // walls a depth apart and two surfaces overlapping by that depth look alike from their nearest points: the projections
    // stall halfway across an overlap, where the surfaces face each other (a tube along a helix reaching 1.9e-3 into its next
    // coil stalled 1.6e-3 apart and was taken as apart); there they cross where one passes to the other side of the other,
    // which `Straddles` looks for. True where it can't be told, as the crossing found stands then
    private static bool OnBoth(Cell s, Cell t, ref Point3D at, List<Edge>? shared, double policy)
    {
        if (s.Grid is not { } a || t.Grid is not { } b)
        {
            return true;
        }

        double size = Math.Max(s.A.DistanceTo(s.B) + s.B.DistanceTo(s.C), t.A.DistanceTo(t.B) + t.B.DistanceTo(t.C));
        double meetWithin = Math.Max(1e-9, 1e-6 * size);
        // What the sides are told apart by (the owner's ruling, review 3): the tolerance policy's value for the shape, and the
        // faces' and their shared edges' tolerances
        double tolerance = Math.Max(policy, Math.Max(a.Tolerance, b.Tolerance));
        foreach (Edge edge in shared ?? [])
        {
            tolerance = Math.Max(tolerance, Tool.Tolerance(edge));
        }

        Point3D x = at;
        double previous = double.PositiveInfinity, step = double.PositiveInfinity;
        for (int k = 0; k < 500; k++)
        {
            Cancellation.ThrowIfRequested();
            if (Nearest(a, s, x) is not { } pa || Nearest(b, t, x) is not { } pb)
            {
                return true;
            }

            double gap = pa.Point.DistanceTo(pb.Point);
            bool closing = gap < previous;
            double closed = previous - gap;
            bool slow = closing && closed < 1e-3 * gap && double.IsFinite(step);
            if (gap <= meetWithin || !closing || slow)
            {
                bool met = gap <= meetWithin;
                if (slow)
                {
                    // Closing slowly, by a ratio r a step: the gap tends to gap − closed·r/(1 − r); met if that is within
                    // what meeting allows (nearly tangent surfaces meeting)
                    double r = closed / step;
                    met = !((r < 1 ? gap - closed * r / (1 - r) : 0) > 10 * meetWithin);
                }

                return met && pa.Inside && pb.Inside && !Joined(pa.Point, shared)
                       || Straddles(a, s, pa.U, pa.V, b, t, pb.U, pb.V, Math.Max(gap, tolerance), tolerance)
                       || Straddles(b, t, pb.U, pb.V, a, s, pa.U, pa.V, Math.Max(gap, tolerance), tolerance)
                       || gap < NearContact * size && AlongBand(a, pa.U, pa.V, b, pb.U, pb.V, size, tolerance, out at);
            }

            (previous, step) = (gap, closed);
            x = new Point3D(0.5 * (pa.Point.X + pb.Point.X), 0.5 * (pa.Point.Y + pb.Point.Y), 0.5 * (pa.Point.Z + pb.Point.Z));
        }

        return true;
    }

    // Directions about the start in which Straddles walks, and how much further each step goes
    private const int Directions = 16;
    private const double Stride3D = 1.5;

    /// <summary>
    /// Kerf (decision 98401, placeholder): whether the first cell's surface, over the cell and its neighbours, passes from
    /// one side of the second's (over its cell and neighbours) to the other, by more than <paramref name="tolerance"/> each
    /// way: walked from (<paramref name="u"/>, <paramref name="v"/>) in <see cref="Directions"/> directions, by steps from
    /// <paramref name="first"/> growing by half each time, to the first cell's neighbourhood's bounds. Each point's height
    /// is its distance from its foot on the second surface (the point there square below it, followed from the walk's
    /// last foot, from (<paramref name="ou"/>, <paramref name="ov"/>) at the start) along that surface's normal; a point
    /// whose foot doesn't settle inside the second neighbourhood says nothing, as it may be past it. Surfaces that
    /// overlap pass to the other side where the overlap ends, about √(ρδ) from its middle for a depth δ and a radius of
    /// curvature ρ, and stay there: the steps, growing from the depth, reach it.
    /// </summary>
    private static bool Straddles(Sampled g, Cell c, double u, double v, Sampled other, Cell near, double ou, double ov,
                                  double first, double tolerance)
    {
        var (u0, u1, v0, v1) = Neighbourhood(g, c);
        var box = Neighbourhood(other, near);
        g.Surface.D1(u, v, out _, out Vector3D su, out Vector3D sv);
        double lu = su.Magnitude, lv = sv.Magnitude;
        if (!(lu > 0) || !(lv > 0))
        {
            return false;
        }

        bool above = false, below = false;
        for (int d = 0; d < Directions; d++)
        {
            Cancellation.ThrowIfRequested();
            double angle = 2 * Math.PI * d / Directions, cu = Math.Cos(angle) / lu, cv = Math.Sin(angle) / lv;
            double fu = ou, fv = ov;
            for (double reach = first; ; reach *= Stride3D)
            {
                double pu = u + reach * cu, pv = v + reach * cv;
                bool last = pu < u0 || pu > u1 || pv < v0 || pv > v1;
                pu = Math.Clamp(pu, u0, u1);
                pv = Math.Clamp(pv, v0, v1);
                // The point, placed, then in the other surface's own frame
                Point3D q = g.Placed(g.Surface.Value(pu, pv));
                Point3D local = other.Placement.IsIdentity ? q : q.Transformed(other.Placement.Transform.Inverted());
                if (Foot(other.Surface, local, box, ref fu, ref fv, out Point3D foot, out Vector3D normal))
                {
                    double height = new Vector3D(foot, local).Dot(normal);
                    above |= height > tolerance;
                    below |= height < -tolerance;
                    if (above && below)
                    {
                        return true;
                    }
                }

                if (last)
                {
                    break;
                }
            }
        }

        return false;
    }

    // The foot of q on the surface inside the box: where q − S(u, v) is square to both derivatives, by Newton's method from
    // (u, v), which it returns; with the surface's point there and its unit normal. False where the steps leave the box,
    // the surface curves too much for them (q past its centre of curvature) or they don't settle in 30, and (u, v) is kept
    private static bool Foot(Surface surface, Point3D q, (double U0, double U1, double V0, double V1) box, ref double u, ref double v,
                             out Point3D point, out Vector3D normal)
    {
        double su = 1e-12 * (box.U1 - box.U0), sv = 1e-12 * (box.V1 - box.V0);
        double wu = u, wv = v;
        for (int k = 0; k < 30; k++)
        {
            var d = surface.EvalD2(wu, wv);
            Vector3D r = new(q, d.Point);
            double gu = r.Dot(d.D1U), gv = r.Dot(d.D1V);
            double a = d.D1U.Dot(d.D1U) + r.Dot(d.D2U), b = d.D1U.Dot(d.D1V) + r.Dot(d.D2UV), c = d.D1V.Dot(d.D1V) + r.Dot(d.D2V);
            double det = a * c - b * b;
            if (!(a > 0) || !(det > 0))
            {
                break;
            }

            double du = (c * gu - b * gv) / det, dv = (a * gv - b * gu) / det;
            wu -= du;
            wv -= dv;
            if (!(wu > box.U0 && wu < box.U1 && wv > box.V0 && wv < box.V1))
            {
                break;
            }

            if (Math.Abs(du) <= su && Math.Abs(dv) <= sv)
            {
                if (Normal(surface, wu, wv, out point, out normal))
                {
                    (u, v) = (wu, wv);
                    return true;
                }

                break;
            }
        }

        point = default;
        normal = default;
        return false;
    }

    // Apart by less than this share of the cells' size, two surfaces are in near contact, and the band between them is
    // followed (AlongBand)
    private const double NearContact = 1e-3;

    // The most steps AlongBand takes each way, and its step as a share of the cells' size
    private const int BandSteps = 4096;
    private const double BandStep = 1.0 / 64;

    /// <summary>
    /// Kerf (decision 98401, placeholder; review 3): whether, along the band where the first surface comes nearest the
    /// second, it passes to the other side of it by more than <paramref name="tolerance"/>. Two surfaces in near contact
    /// (apart by less than a thousandth of the cells' size where the projections stopped) can overlap elsewhere along
    /// their band, out of the cells' reach: a loft through circles along a helix, clear of the next coil by 1e-4 where its
    /// grids' triangles crossed, bulges 2.4e-4 towards it between its sections, 15 away, where no triangles crossed.
    /// From the stop, both ways, the band is followed on the first surface: steps of a 64th of the cells' size along the
    /// level of the height (the height's gradient by differences, turned square), each brought back to the band's floor
    /// (the least height across it, from three heights), the heights from feet on the second surface followed by Newton's
    /// method over its face. It ends where the band opens (a height four times the start's, or a ten-thousandth of the
    /// cells' size), a foot or a step leaves a face, or after <see cref="BandSteps"/> steps.
    /// </summary>
    private static bool AlongBand(Sampled g, double u, double v, Sampled other, double ou, double ov, double size, double tolerance,
                                  out Point3D crossing)
    {
        crossing = default;
        var faceBox = (g.U[0], g.U[^1], g.V[0], g.V[^1]);
        var otherBox = (other.U[0], other.U[^1], other.V[0], other.V[^1]);

        // The height of the first surface's point at (pu, pv) above the second, its foot followed from (qu, qv)
        double? Height(double pu, double pv, ref double qu, ref double qv)
        {
            if (!(pu > faceBox.Item1 && pu < faceBox.Item2 && pv > faceBox.Item3 && pv < faceBox.Item4))
            {
                return null;
            }

            Point3D q = g.Placed(g.Surface.Value(pu, pv));
            Point3D local = other.Placement.IsIdentity ? q : q.Transformed(other.Placement.Transform.Inverted());
            return Foot(other.Surface, local, otherBox, ref qu, ref qv, out Point3D foot, out Vector3D normal)
                ? new Vector3D(foot, local).Dot(normal)
                : null;
        }

        double fu = ou, fv = ov;
        if (Height(u, v, ref fu, ref fv) is not { } start || !(Math.Abs(start) > tolerance))
        {
            return false;
        }

        double sign = Math.Sign(start), step = BandStep * size, open = Math.Max(4 * Math.Abs(start), 1e-4 * size);
        for (int way = -1; way <= 1; way += 2)
        {
            double cu = u, cv = v, qu = fu, qv = fv, tx = 0, ty = 0;
            for (int k = 0; k < BandSteps; k++)
            {
                if ((k & 63) == 0)
                {
                    Cancellation.ThrowIfRequested();
                }

                // The height and its derivatives here, per unit length along u and v on the surface, by differences over
                // a 3 × 3 stencil a 16th of a step across
                g.Surface.D1(cu, cv, out _, out Vector3D su, out Vector3D sv);
                double lu = su.Magnitude, lv = sv.Magnitude, e = step / 16;
                if (!(lu > 0) || !(lv > 0) || Stencil(cu, cv, e / lu, e / lv, qu, qv) is not { } h)
                {
                    break;
                }

                double gx = sign * (h[2, 1] - h[0, 1]) / (2 * e), gy = sign * (h[1, 2] - h[1, 0]) / (2 * e);
                double hxx = sign * (h[2, 1] - 2 * h[1, 1] + h[0, 1]) / (e * e), hyy = sign * (h[1, 2] - 2 * h[1, 1] + h[1, 0]) / (e * e);
                double hxy = sign * (h[2, 2] - h[2, 0] - h[0, 2] + h[0, 0]) / (4 * e * e);
                // The band runs along the Hessian's flatter axis; across it, along the steeper, the height has its floor
                double mean = 0.5 * (hxx + hyy), spread = Math.Sqrt(0.25 * (hxx - hyy) * (hxx - hyy) + hxy * hxy);
                double steep = mean + spread;
                double ax, ay;
                if (Math.Abs(hxy) > 1e-300 || Math.Abs(hxx - hyy) > 1e-300)
                {
                    (ax, ay) = Math.Abs(hxx - steep) > Math.Abs(hyy - steep) ? (hxy, steep - hxx) : (steep - hyy, hxy);
                    double an = Math.Sqrt(ax * ax + ay * ay);
                    (ax, ay) = an > 0 ? (ax / an, ay / an) : (1.0, 0.0);
                }
                else
                {
                    (ax, ay) = (1.0, 0.0);
                }

                // To the floor across the band (a Newton step on the height along the steep axis, within a step), then a
                // step along it, the same way as the last
                double slope = gx * ax + gy * ay, shift = steep > 0 ? Math.Clamp(-slope / steep, -step, step) : 0;
                double nx = -ay, ny = ax;
                if (k == 0 ? way < 0 : nx * tx + ny * ty < 0)
                {
                    (nx, ny) = (-nx, -ny);
                }

                (tx, ty) = (nx, ny);
                cu += (shift * ax + step * nx) / lu;
                cv += (shift * ay + step * ny) / lv;
                if (Height(cu, cv, ref qu, ref qv) is not { } height)
                {
                    break;
                }

                if (sign * height < -tolerance)
                {
                    crossing = g.Placed(g.Surface.Value(cu, cv));
                    return true;
                }

                if (sign * height > open)
                {
                    break;
                }
            }
        }

        return false;

        // The heights on a 3 × 3 stencil about (cu, cv), du and dv apart, the feet followed from (qu, qv)
        double[,]? Stencil(double cu, double cv, double du, double dv, double qu, double qv)
        {
            var heights = new double[3, 3];
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                {
                    double pu = qu, pv = qv;
                    if (Height(cu + (i - 1) * du, cv + (j - 1) * dv, ref pu, ref pv) is not { } value)
                    {
                        return null;
                    }

                    heights[i, j] = value;
                }
            }

            return heights;
        }
    }

    // The parameter box of a cell and its neighbours
    private static (double U0, double U1, double V0, double V1) Neighbourhood(Sampled g, Cell c)
    {
        int i0 = Math.Max(0, (c.I - 1) * Stride), j0 = Math.Max(0, (c.J - 1) * Stride);
        int i1 = Math.Min(g.U.Length - 1, (c.I + 2) * Stride), j1 = Math.Min(g.V.Length - 1, (c.J + 2) * Stride);
        return (g.U[i0], g.U[i1], g.V[j0], g.V[j1]);
    }

    // Kerf (decision 98401, placeholder): whether the point is within an edge's tolerance of one of the edges, where the
    // faces sharing it are joined by the shape's own measure. Two fitted surfaces square to each other at their shared edge
    // cross along a line beside it, as far off as their fits' errors: an offset square 2e-4 across, swept along the loop
    // spline at a thousandth of its size, had its sides meet 7e-8 from their edge, whose tolerance is 1.1e-6
    private static bool Joined(Point3D point, List<Edge>? edges)
    {
        if (edges is null)
        {
            return false;
        }

        foreach (Edge edge in edges)
        {
            if (Tool.Curve(edge, out Placement placement, out double first, out double last) is not { } curve)
            {
                continue;
            }

            Point3D local = placement.IsIdentity ? point : point.Transformed(placement.Transform.Inverted());
            double tolerance = Tool.Tolerance(edge);
            double nearest = Math.Min(local.DistanceTo(curve.Value(first)), local.DistanceTo(curve.Value(last)));
            var projection = new Kerf.Engine.Geometry.Api.ProjectPointOnCurve(local, curve, first, last);
            if (projection.NbPoints() > 0)
            {
                nearest = Math.Min(nearest, projection.LowerDistance());
            }

            if (nearest <= tolerance)
            {
                return true;
            }
        }

        return false;
    }

    // The cell's surface's nearest point to x, over the cell and its neighbours, placed, and whether it is inside the face
    // (off its parameter bounds)
    private static (Point3D Point, bool Inside, double U, double V)? Nearest(Sampled g, Cell c, Point3D x)
    {
        var (u0, u1, v0, v1) = Neighbourhood(g, c);
        Point3D local = g.Placement.IsIdentity ? x : x.Transformed(g.Placement.Transform.Inverted());
        var projection = new Kerf.Engine.Geometry.Api.ProjectPointOnSurface(local, new TrimmedSurface(g.Surface, u0, u1, v0, v1));
        if (projection.NbPoints() == 0)
        {
            return null;
        }

        projection.LowerDistanceParameters(out double u, out double v);
        double du = 1e-9 * (g.U[^1] - g.U[0]), dv = 1e-9 * (g.V[^1] - g.V[0]);
        bool inside = u > g.U[0] + du && u < g.U[^1] - du && v > g.V[0] + dv && v < g.V[^1] - dv;
        return (g.Placed(g.Surface.Value(u, v)), inside, u, v);
    }

    // Whether two triangles' boxes overlap: most pairs in a bucket don't, and this is cheaper than the test
    private static bool Overlap(in Cell s, in Cell t) =>
        Math.Max(s.A.X, Math.Max(s.B.X, s.C.X)) >= Math.Min(t.A.X, Math.Min(t.B.X, t.C.X)) && Math.Max(t.A.X, Math.Max(t.B.X, t.C.X)) >= Math.Min(s.A.X, Math.Min(s.B.X, s.C.X))
        && Math.Max(s.A.Y, Math.Max(s.B.Y, s.C.Y)) >= Math.Min(t.A.Y, Math.Min(t.B.Y, t.C.Y)) && Math.Max(t.A.Y, Math.Max(t.B.Y, t.C.Y)) >= Math.Min(s.A.Y, Math.Min(s.B.Y, s.C.Y))
        && Math.Max(s.A.Z, Math.Max(s.B.Z, s.C.Z)) >= Math.Min(t.A.Z, Math.Min(t.B.Z, t.C.Z)) && Math.Max(t.A.Z, Math.Max(t.B.Z, t.C.Z)) >= Math.Min(s.A.Z, Math.Min(s.B.Z, s.C.Z));

    // The two cells sampled Finer times finer each way, their triangles tested against each other's: the crossing, or null
    private static Point3D? ConfirmedCrossing(Cell s, Cell t)
    {
        List<(Point3D A, Point3D B, Point3D C)> first = Fine(s), second = Fine(t);
        foreach (var x in first)
        {
            foreach (var y in second)
            {
                if (Cross(x.A, x.B, x.C, y.A, y.B, y.C) is { } at)
                {
                    return at;
                }
            }
        }

        return null;
    }

    // The cell's surface as triangles of a grid Finer times finer each way, placed
    private static List<(Point3D A, Point3D B, Point3D C)> Fine(Cell c)
    {
        if (c.Grid is not { } g)
        {
            // A plane's triangle is exact
            return [(c.A, c.B, c.C)];
        }

        int i0 = c.I * Stride, j0 = c.J * Stride;
        double u0 = g.U[i0], u1 = g.U[Math.Min(i0 + Stride, g.U.Length - 1)], v0 = g.V[j0], v1 = g.V[Math.Min(j0 + Stride, g.V.Length - 1)];
        var points = new Point3D[Finer + 1, Finer + 1];
        for (int i = 0; i <= Finer; i++)
        {
            for (int j = 0; j <= Finer; j++)
            {
                points[i, j] = g.Placed(g.Surface.Value(u0 + (u1 - u0) * i / Finer, v0 + (v1 - v0) * j / Finer));
            }
        }

        var triangles = new List<(Point3D, Point3D, Point3D)>(2 * Finer * Finer);
        for (int i = 0; i < Finer; i++)
        {
            for (int j = 0; j < Finer; j++)
            {
                triangles.Add((points[i, j], points[i + 1, j], points[i + 1, j + 1]));
                triangles.Add((points[i, j], points[i + 1, j + 1], points[i, j + 1]));
            }
        }

        return triangles;
    }

    // Where an edge of either triangle passes through the other, strictly inside both, or null
    private static Point3D? Cross(Point3D a, Point3D b, Point3D c, Point3D p, Point3D q, Point3D r) =>
        Through(a, b, p, q, r) ?? Through(b, c, p, q, r) ?? Through(c, a, p, q, r)
        ?? Through(p, q, a, b, c) ?? Through(q, r, a, b, c) ?? Through(r, p, a, b, c);

    // Möller–Trumbore: where the segment from s to e passes through the triangle, well inside the segment and the triangle
    private static Point3D? Through(Point3D s, Point3D e, Point3D a, Point3D b, Point3D c)
    {
        var dir = new Vector3D(s, e);
        var e1 = new Vector3D(a, b);
        var e2 = new Vector3D(a, c);
        Vector3D h = dir.Cross(e2);
        double det = e1.Dot(h);
        if (!(Math.Abs(det) > 1e-12 * e1.Magnitude * e2.Magnitude * dir.Magnitude))
        {
            return null;
        }

        double inv = 1 / det;
        var sv = new Vector3D(a, s);
        double u = inv * sv.Dot(h);
        if (u <= 1e-6 || u >= 1 - 1e-6)
        {
            return null;
        }

        Vector3D qv = sv.Cross(e1);
        double w = inv * dir.Dot(qv);
        if (w <= 1e-6 || u + w >= 1 - 1e-6)
        {
            return null;
        }

        double k = inv * e2.Dot(qv);
        return k > 1e-6 && k < 1 - 1e-6 ? s.Translated(dir * k) : null;
    }

    // Halves the pair (a, b), whose normals turn hard, keeping the half that turns more: the point where it folds, where the
    // last pair's normals still turn over (or the derivatives vanish between them), or null where the turn spreads out as
    // the samples close in (a hard bend, not a fold)
    private static Point3D? Confirmed(Surface surface, double ua, double va, double ub, double vb, Vector3D na, Vector3D nb)
    {
        for (int k = 0; k < Halvings; k++)
        {
            double um = 0.5 * (ua + ub), vm = 0.5 * (va + vb);
            if (!Normal(surface, um, vm, out Point3D at, out Vector3D nm))
            {
                // The derivatives vanish between normals turned hard: the surface pinches there, or comes back the other way
                return na.Dot(nb) < 0 ? at : null;
            }

            if (na.Dot(nm) <= nm.Dot(nb))
            {
                (ub, vb, nb) = (um, vm, nm);
            }
            else
            {
                (ua, va, na) = (um, vm, nm);
            }

            if (na.Dot(nb) > Turning && k > 2)
            {
                return null;
            }
        }

        return na.Dot(nb) < 0 ? surface.Value(0.5 * (ua + ub), 0.5 * (va + vb)) : null;
    }

    // The surface's point and unit normal at (u, v); false where the derivatives vanish or are parallel, where it has none
    private static bool Normal(Surface surface, double u, double v, out Point3D point, out Vector3D normal)
    {
        surface.D1(u, v, out point, out Vector3D du, out Vector3D dv);
        Vector3D cross = du.Cross(dv);
        double size = du.Magnitude * dv.Magnitude;
        if (!(size > 0) || !(cross.Magnitude > 1e-12 * size))
        {
            normal = default;
            return false;
        }

        normal = cross / cross.Magnitude;
        return true;
    }
}
