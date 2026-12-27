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
/// <item>A crossing: a grid of each face spread by its shape (decision 3610: by its normal's turning, not its
/// knots, so that a face is sampled alike at every size and place), its cells two samples each way as triangles, and the
/// planes' faces as triangles, each tested against the others' for
/// an edge passing through. A cell's neighbours are left out, and between faces that meet (a face and itself among them, at
/// a closed face's seam) the cells along their boundaries, where their chords touch without the surfaces crossing. A crossing found is confirmed on both cells sampled six times finer, so a crossing
/// of chords that the surfaces don't make (two walls closer than a cell's sag) isn't taken, and then on the surfaces
/// themselves (decision 3688): they must meet near it inside both faces, off the edges the faces share, or
/// one must pass from one side of the other to the other there, or along the band where the two nearly touch, by more than
/// the tolerance policy's value for the shape and the faces' and those edges' tolerances. Cells whose triangles come within
/// their sags of each other without crossing, facing, are asked too, by the least height of one surface above the other
/// (decision 3610): triangles of tubes overlapping by less than their sag don't cross.</item>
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
/// A side passing through a planar cap inside its outline is <see cref="CapProblem"/>'s (decision 3648). Folds across a sample
/// with no normal are <see cref="PinchProblem"/>'s (decision 3647), asked after the other checks.
/// </remarks>
internal static partial class SurfaceFolds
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

    // How far apart two triangles' boxes may be in the mesh test, in the mesh's longest edges, and still be compared
    private const double MeshPad = 1e-3;

    /// <summary>What was found: on which face (from 1), where, and what it does, for the words.</summary>
    // Whole: the finding's advice is all of it, and the caller's general advice is left off
    internal readonly record struct Finding(int Face, Point3D At, string What, string? Advice = null, bool Whole = false)
    {
        // Kerf (decision 84703, placeholder): nothing found, but the search stopped at a limit of this before its end
        public Work? Unfinished { get; init; }
    }

    /// <summary>
    /// The first fold or crossing found on <paramref name="shape"/>'s faces, or that the search was stopped by its limits
    /// (<see cref="Finding.Unfinished"/>), or null: searched to the end and nothing found.
    /// </summary>
    public static Finding? Find(in Shape shape, bool atEdges = false, Work? work = null)
    {
        work ??= new Work();
        var sampled = new List<Sampled>();
        var faceList = new List<Face>();
        var flat = new List<(int Face, Point3D A, Point3D B, Point3D C)>();
        var edgesOf = new List<List<Edge>>();
        int index = 0;
        for (Explorer faces = new(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            index++;
            Face face = ShapeCasts.Face(faces.Current());
            faceList.Add(face);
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

            var (closedU, closedV) = Seams(face, own, u0, u1, v0, v1);
            var grid = new Sampled(index, surface, placement, Parameters(basis, true, u0, u1), Parameters(basis, false, v0, v1))
            {
                Work = work,
                Tolerance = Tool.Tolerance(face),
                Outward = face.Orientation == Orientation.Reversed ? -1 : 1,
                U0 = u0,
                U1 = u1,
                V0 = v0,
                V1 = v1,
                ClosedU = closedU,
                ClosedV = closedV,
                FirstU = u0,
                FirstV = v0,
                AroundU = closedU ? u1 - u0 : 0,
                AroundV = closedV ? v1 - v0 : 0,
            };
            if (basis is not ElementarySurface && grid.Fold() is { } fold)
            {
                return new Finding(index, grid.Placed(fold), "turns over");
            }

            if (basis is BSplineSurface or BezierSurface)
            {
                grid = new Sampled(index, surface, placement, Spread(surface, basis, true, u0, u1, v0, v1), Spread(surface, basis, false, v0, v1, u0, u1))
                {
                    Work = work,
                    Tolerance = grid.Tolerance,
                    Outward = grid.Outward,
                    U0 = u0,
                    U1 = u1,
                    V0 = v0,
                    V1 = v1,
                    ClosedU = closedU,
                    ClosedV = closedV,
                    FirstU = u0,
                    FirstV = v0,
                    AroundU = closedU ? u1 - u0 : 0,
                    AroundV = closedV ? v1 - v0 : 0,
                };
            }

            grid.FindCreases(basis);
            sampled.Add(grid);
        }

        // Faces that share an edge: their grids' chords can touch along it without the surfaces crossing; and a face's
        // seams, along which it meets itself
        var adjacent = new Dictionary<(int, int), List<Edge>>();
        // Kerf (decision 84703, placeholder): only the faces an edge is on are asked, not every pair of faces
        var facesOf = new Dictionary<Shape, List<int>>(ShapeHasher.Instance);
        for (int a = 0; a < edgesOf.Count; a++)
        {
            foreach (Edge edge in edgesOf[a])
            {
                if (!facesOf.TryGetValue(edge, out List<int>? on))
                {
                    facesOf[edge] = on = [];
                }

                if (on.Count == 0 || on[^1] != a)
                {
                    on.Add(a);
                }
            }
        }

        for (int a = 0; a < edgesOf.Count; a++)
        {
            Cancellation.ThrowIfRequested();
            var seams = edgesOf[a].Where((e, i) => edgesOf[a].Skip(i + 1).Any(f => f.IsSame(e))).ToList();
            if (seams.Count > 0)
            {
                adjacent[(a + 1, a + 1)] = seams;
            }

            foreach (int b in edgesOf[a].SelectMany(e => facesOf[e]).Where(b => b > a).Distinct().Order())
            {
                var shared = edgesOf[a].Where(e => edgesOf[b].Any(f => f.IsSame(e))).ToList();
                if (shared.Count > 0)
                {
                    adjacent[(a + 1, b + 1)] = shared;
                }
            }
        }

        double policy = Policy(shape);
        var cells = new CellSet();
        if (Crossing(sampled, flat, adjacent, policy, cells, work) is { } crossing)
        {
            return crossing;
        }

        if (!atEdges)
        {
            return null;
        }

        // Kerf (decision 82401, placeholder): where parts of the result meet at an edge or a crease
        Join(sampled, faceList, edgesOf, facesOf);
        return EdgeContact(sampled, cells, policy, work) ?? (work.Spent ? work.Stopped : null);
    }

    /// <summary>For tests: whether the face closes on itself along u and v, and the crossing grid's samples each way.</summary>
    internal static (bool ClosedU, bool ClosedV, int SamplesU, int SamplesV) CrossingGrid(in Face face)
    {
        var edges = new List<Edge>();
        for (Explorer it = new(face, ShapeKind.Edge); it.More(); it.Next())
        {
            edges.Add(ShapeCasts.Edge(it.Current()));
        }

        Surface surface = Tool.Surface(face, out _)!;
        Surface basis = surface is TrimmedSurface trimmed ? trimmed.BasisSurface : surface;
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        var (closedU, closedV) = Seams(face, edges, u0, u1, v0, v1);
        return (closedU, closedV, Spread(surface, basis, true, u0, u1, v0, v1).Length, Spread(surface, basis, false, v0, v1, u0, u1).Length);
    }

    // Kerf (decision 3610): along which of its parameters the face closes on itself: where it has a seam (an
    // edge it has twice, closed on it), whose curve on the face runs along the first or the last u (closed across u) or v.
    // Review 1 (L1): the grids' first and last columns, inset by 1e-4 of the box each, were taken as meeting only within a
    // hundredth of a step, which 51 samples or more never are
    private static (bool U, bool V) Seams(in Face face, List<Edge> edges, double u0, double u1, double v0, double v1)
    {
        bool closedU = false, closedV = false;
        foreach (Edge edge in edges)
        {
            if (!Tool.IsClosed(edge, face) || Tool.CurveOnSurface(edge, face, out double first, out double last) is not { } curve)
            {
                continue;
            }

            var at = curve.Value(0.5 * (first + last));
            closedU |= Math.Min(Math.Abs(at.X - u0), Math.Abs(at.X - u1)) <= 1e-6 * (u1 - u0);
            closedV |= Math.Min(Math.Abs(at.Y - v0), Math.Abs(at.Y - v1)) <= 1e-6 * (v1 - v0);
        }

        return (closedU, closedV);
    }

    // Kerf (decision 3688; the owner's ruling on review 3): the tolerance policy's value for the shape, the
    // size rule of decision 3700 for a query on it: 1e-9 of its box's diagonal, at least the kernel's confusion (1e-7) and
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
    /// triangles too, its points shared along edges so faces that meet don't count. A search stopped by the limits of
    /// <paramref name="work"/> is an error too: the shape isn't known to be sound (decision 84703, placeholder).
    /// </summary>
    public static Diagnostic? Problem(in Shape shape, DiagnosticCode code, string what, string advice, bool meshed = false, bool edges = false, Work? work = null)
    {
        work ??= new Work();
        return shape.IsDefault || (Find(shape, edges, work) ?? (meshed ? MeshCrossing(shape, work) : null)) is not { } found ? null : Folds(found, code, what, advice);
    }

    /// <summary>
    /// The error for a loft or a sweep whose surface pinches or folds across a sample with no normal, with
    /// <paramref name="code"/>, or null (decision 3647): each sample compared with the next one along its row and column
    /// that has a normal, past those that have none, as <see cref="Problem"/> compares only neighbours that both have one.
    /// Asked last, after the other checks, so that a result they refuse (sections in one plane enclosing nothing, a path in
    /// the section's plane) keeps their reason.
    /// </summary>
    public static Diagnostic? PinchProblem(in Shape shape, DiagnosticCode code, string what, string advice)
        => shape.IsDefault || Pinch(shape) is not { } found ? null : Folds(found, code, what, advice);

    /// <summary>
    /// Kerf (decision 3648): the first place a B-spline side passes through a planar face of the shape strictly inside its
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
    /// with <paramref name="code"/>, or null (decision 3648; <see cref="Pierced"/>). Asked last, after the other checks.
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
        if (found.Unfinished is { } work)
        {
            // The limit that was reached, and how far it got: the pairs kept, or the steps
            bool full = work.Kept > work.MostKept;
            var (done, most, unit) = full ? (work.Kept, (long)work.MostKept, "pairs kept") : (work.Done, work.Most, "steps");
            return Diagnostic.Error(code, string.Create(CultureInfo.InvariantCulture,
                    $"The {what} may cross itself: the search for a crossing wasn't finished, as too many pieces of its surface lie close to one another for its work budget ({most} {unit}), so it isn't kept as a success. {advice}"))
                .WithValue(full ? "pairs" : "steps", done).WithValue(full ? "pairs-limit" : "work-limit", most);
        }

        string where = string.Create(CultureInfo.InvariantCulture, $"({found.At.X:G6}, {found.At.Y:G6}, {found.At.Z:G6})");
        string which = found.Face > 0 ? $"face {found.Face} {found.What}" : found.What;
        return Diagnostic.Error(code,
            $"The {what}'s surface folds back on itself or crosses itself: {which} near {where}, so the {what} crosses itself and "
            + $"its volume is wrong. {found.Advice}{(found.Whole ? "" : advice)}");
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
    private static Finding? MeshCrossing(in Shape shape, Work work)
    {
        try
        {
            double size = Kerf.Measurement.MeasureOperations.BoundsOrThrow(shape, optimal: false).Size.Magnitude;
            if (!(size > 0) || !Kerf.Meshing.Mesher.MeshUnchecked(shape, new Kerf.Meshing.MeshOptions { LinearDeflection = 0.02 * size, AngularDeflection = Angle.FromRadians(1.0), IsRelative = false, Parallel = false, LooseFacesToAsked = false })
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

            // Kerf (decisions 84701 and 84702, placeholders): the pairs come from a tree, and the crossing the cubes came to
            // first is the one given. They compared every pair in a cube, their boxes apart or not; so far apart, a pair's
            // edge test has nothing to find even by its rounding
            var boxes = new Box[count];
            for (int t = 0; t < count; t++)
            {
                boxes[t] = Box.Of(corners[3 * t], corners[3 * t + 1], corners[3 * t + 2]);
            }

            var tree = new BoxTree(boxes, longest, MeshPad * longest);
            var close = new List<int>();
            Place? first = null;
            Point3D where = default;
            foreach (var (s, from) in tree.InTurn())
            {
                Cancellation.ThrowIfRequested();
                if (first is { } least && least.CompareTo(from) < 0)
                {
                    break;
                }

                tree.After(s, close);
                if (!work.Spend(1 + close.Count))
                {
                    break;
                }

                foreach (int t in close)
                {
                    bool share = false;
                    for (int i = 0; i < 3 && !share; i++)
                    {
                        for (int j = 0; j < 3 && !share; j++)
                        {
                            share = c[3 * s + i] == c[3 * t + j];
                        }
                    }

                    if (!share && Cross(corners[3 * s], corners[3 * s + 1], corners[3 * s + 2], corners[3 * t], corners[3 * t + 1], corners[3 * t + 2]) is { } at
                        && tree.Turn(s, t) is { } place && (first is not { } before || place.CompareTo(before) < 0))
                    {
                        (first, where) = (place, at);
                    }
                }
            }

            if (first is { } found)
            {
                return new Finding(faceOf[found.S], where, faceOf[found.S] == faceOf[found.T] ? "crosses itself" : $"crosses face {faceOf[found.T]}");
            }

            return work.Spent ? work.Stopped : null;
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
        // Kerf (decision 3684): a horn torus, its tube reaching the axis to within the tolerance (a section round a bend of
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
        InsetEnds(parameters, lo, hi);
        return [.. parameters];
    }

    // Moves the first and last samples, at lo and hi, in by the inset, by no more than half way to their neighbours. Kerf
    // (decision 3505): a fit can end in knot spans far narrower than the inset (1.5e-9 of a sweep's range where
    // its frame turns hard at the path's end), and the whole inset then put the first sample past the ones after it: the box
    // of the cells there came out inverted, which Straddles threw on
    private static void InsetEnds(List<double> parameters, double lo, double hi)
    {
        double inset = Inset * (hi - lo);
        double first = lo + Math.Min(inset, 0.5 * (parameters[1] - lo)), last = hi - Math.Min(inset, 0.5 * (hi - parameters[^2]));
        parameters[0] = first;
        parameters[^1] = last;
    }

    // The pilot's intervals along a direction, and the isolines across it it is measured on
    private const int Pilot = 256;
    private const int Isolines = 5;

    // The turning between the crossing test's samples, in radians (15°)
    private const double Turn = Math.PI / 12;

    // The fewest and the most samples across a direction of the crossing test's grid, by its turning
    private const int FewestSamples = 17;
    private const int MostSpread = 97;

    // Kerf (decision 3748, placeholder): the most two neighbouring samples wind apart, in radians (60°: a cell of the
    // crossing test is `Stride` of them wide, so it holds 120° at most, and with its neighbours a turn at most), and the
    // most each piece winds where an interval that winds further is split (22.5°: with pieces of 60° a ridge of 12 turns
    // took four times as long, each cell lying near many others); the most samples that may give (96 turns); how far an
    // interval may wind before it is halved to measure it, and the most intervals of a cell
    private const double Bend = Math.PI / 3;
    private const double Piece = Math.PI / 8;
    private const int MostBent = 1537;
    private const double PilotBend = 0.5;
    private const int MostHalved = 256;

    // Kerf (decision 3610): the parameters the crossing test samples along one direction of a B-spline's or a
    // Bézier's face, by its shape, not by its knots: one more than the number of times its normal turns by 15° along the
    // isolines across it (17 to 97), or as many as the knots' rule gives where that is more (a loft through many sections),
    // spread evenly over half the turning and half the length. A loft through the same 33 circles along a helix came out
    // with one span around (25 samples, a cell 30° of the circle), two (9 samples, 90°) or three (13, 60°) by its place
    // and its size, and its grid's triangles crossed where it reached its next coil in the first only. The fold check keeps
    // the knots' grid (Parameters)
    private static double[] Spread(Surface surface, Surface basis, bool alongU, double lo, double hi, double olo, double ohi)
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
        int spans = knots.Count - 1, per = Math.Max(2, Pilot / spans);
        var pilot = new List<double>();
        for (int s = 0; s < spans; s++)
        {
            for (int k = 0; k < per; k++)
            {
                pilot.Add(knots[s] + (knots[s + 1] - knots[s]) * k / per);
            }
        }

        pilot.Add(hi);
        InsetEnds(pilot, lo, hi);

        // Per pilot interval, the most the normal turns and the longest chord over the isolines; the most total turning
        int n = pilot.Count - 1;
        var turning = new double[n];
        var length = new double[n];
        double most = 0;
        for (int l = 0; l < Isolines; l++)
        {
            double across = olo + (ohi - olo) * (Inset + (1 - 2 * Inset) * l / (Isolines - 1));
            double total = 0;
            bool had = false;
            Point3D last = default;
            Vector3D lastNormal = default;
            for (int k = 0; k <= n; k++)
            {
                double u = alongU ? pilot[k] : across, v = alongU ? across : pilot[k];
                bool defined = Normal(surface, u, v, out Point3D point, out Vector3D normal);
                if (k > 0)
                {
                    length[k - 1] = Math.Max(length[k - 1], last.DistanceTo(point));
                    if (defined && had)
                    {
                        double angle = Math.Acos(Math.Clamp(lastNormal.Dot(normal), -1, 1));
                        turning[k - 1] = Math.Max(turning[k - 1], angle);
                        total += angle;
                    }
                }

                (last, lastNormal, had) = (point, normal, defined);
            }

            most = Math.Max(most, total);
        }

        // As many as by the knots, where that is more (a loft through many sections)
        int samples = Math.Max(Math.Clamp((int)Math.Ceiling(most / Turn) + 1, FewestSamples, MostSpread), Parameters(basis, alongU, lo, hi).Length);
        double turned = turning.Sum(), extent = length.Sum();
        var measure = new double[n + 1];
        for (int k = 0; k < n; k++)
        {
            double share = (turned > 0 ? 0.5 * turning[k] / turned : 0) + (extent > 0 ? (turned > 0 ? 0.5 : 1) * length[k] / extent : 0);
            measure[k + 1] = measure[k] + (turned > 0 || extent > 0 ? share : 1.0 / n);
        }

        var parameters = new double[samples];
        parameters[0] = pilot[0];
        parameters[^1] = pilot[^1];
        int at = 0;
        for (int i = 1; i < samples - 1; i++)
        {
            double target = measure[n] * i / (samples - 1);
            while (at < n - 1 && measure[at + 1] < target)
            {
                at++;
            }

            double width = measure[at + 1] - measure[at];
            double t = width > 0 ? Math.Clamp((target - measure[at]) / width, 0, 1) : 0;
            parameters[i] = pilot[at] + t * (pilot[at + 1] - pilot[at]);
        }

        return Wound(surface, alongU, parameters, olo, ohi);
    }

    // Kerf (decision 3748, placeholder): the samples, with more put into each cell along which the isolines' own direction
    // turns by more than `Bend`, `Piece` apart at most by that turning; the others stay as they are. The level side of a thread's
    // ridge winds round the axis with its normal nearly still, so six turns had 17 samples, a cell and its neighbours held
    // two turns and more, and the ridge's other side, above one turn and below the next, was taken to pass through it. A
    // corner of the isolines (still a jump in the smallest interval) isn't winding
    private static double[] Wound(Surface surface, bool alongU, double[] parameters, double olo, double ohi)
    {
        var cells = new double[parameters.Length - 1][];
        double all = 0;
        for (int i = 0; i < cells.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            cells[i] = Winding(surface, alongU, parameters[i], parameters[i + 1], olo, ohi);
            all += cells[i].Sum();
        }

        double step = Math.Max(Piece, all / MostBent);
        var result = new List<double> { parameters[0] };
        for (int i = 0; i < cells.Length; i++)
        {
            double[] winding = cells[i];
            double total = winding.Sum(), lo = parameters[i], width = parameters[i + 1] - lo;
            int pieces = total > Bend ? (int)Math.Ceiling(total / step) : 1, at = 0;
            double before = 0;
            for (int k = 1; k < pieces; k++)
            {
                double target = total * k / pieces;
                while (at < winding.Length - 1 && before + winding[at] < target)
                {
                    before += winding[at++];
                }

                double t = winding[at] > 0 ? Math.Clamp((target - before) / winding[at], 0, 1) : 0;
                double next = lo + width * (at + t) / winding.Length;
                if (next > result[^1] && next < parameters[i + 1])
                {
                    result.Add(next);
                }
            }

            result.Add(parameters[i + 1]);
        }

        return [.. result];
    }

    // How far the isolines' direction turns, at most, in each of a cell's intervals, halved until each turns little and its
    // chord is near its length (whole turns in an interval would leave the direction as it was)
    private static double[] Winding(Surface surface, bool alongU, double lo, double hi, double olo, double ohi)
    {
        for (int n = 4; ; n *= 2)
        {
            var turns = new double[n];
            bool coarse = false;
            for (int l = 0; l < Isolines; l++)
            {
                double across = olo + (ohi - olo) * (Inset + (1 - 2 * Inset) * l / (Isolines - 1));
                Point3D last = default;
                Vector3D before = default;
                for (int k = 0; k <= n; k++)
                {
                    double along = lo + (hi - lo) * k / n;
                    surface.D1(alongU ? along : across, alongU ? across : along, out Point3D point, out Vector3D du, out Vector3D dv);
                    Vector3D way = alongU ? du : dv;
                    if (k > 0 && way.Magnitude > 0 && before.Magnitude > 0)
                    {
                        double angle = Math.Atan2(before.Cross(way).Magnitude, before.Dot(way));
                        double run = 0.5 * (before.Magnitude + way.Magnitude) * (hi - lo) / n;
                        if (angle > PilotBend && n >= MostHalved)
                        {
                            angle = 0;
                        }

                        turns[k - 1] = Math.Max(turns[k - 1], angle);
                        coarse |= angle > PilotBend || last.DistanceTo(point) < 0.9 * run;
                    }

                    (last, before) = (point, way);
                }
            }

            if (!coarse || n >= MostHalved)
            {
                return turns;
            }
        }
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
                Cancellation.ThrowIfRequested();
                for (int j = 0; j < v.Length; j++)
                {
                    Defined[i, j] = Normal(surface, u[i], v[j], out Points[i, j], out Normals[i, j]);
                }
            }
        }

        public int Face { get; }

        // The face's tolerance, for what the crossing test can tell apart
        public double Tolerance { get; init; }

        // 1 where the surface's normal points out of the solid (the face is forward), -1 where it points in
        public double Outward { get; init; } = 1;

        // Kerf (decision 82401, placeholder): the face's own bounds, which the grid's first and last samples are inset
        // from, and what lies across each of its four sides (SideU0 to SideV1): the edges along it and the faces past them
        public double U0 { get; init; }
        public double U1 { get; init; }
        public double V0 { get; init; }
        public double V1 { get; init; }
        public List<Beyond>[] Joins { get; } = [[], [], [], []];

        // Kerf (decision 84703, placeholder): what the points asked of the surface are charged to
        public Work? Work { get; init; }

        public Surface Surface { get; }
        public Placement Placement { get; }
        public double[] U { get; }
        public double[] V { get; }
        public Point3D[,] Points { get; }
        public Vector3D[,] Normals { get; }
        public bool[,] Defined { get; }

        // Kerf (decision 3610): the cells each way, and whether the face closes on itself across its first and
        // last columns (rows), at a seam (an edge it has twice): there the first and last cells are neighbours
        public int CellsU => (U.Length - 1 + Stride - 1) / Stride;
        public int CellsV => (V.Length - 1 + Stride - 1) / Stride;
        public bool ClosedU { get; init; }
        public bool ClosedV { get; init; }

        // Kerf (decision 3622): where the face closes on itself across u (v), its first u (v) and how far
        // on it comes round to the same point; 0 where it doesn't close. The heights of one cell's surface above another's
        // are taken across the seam by these: a cell's neighbourhood beside a seam goes on past it, and the parameters
        // there are brought back within the face before the surface is asked
        public double FirstU { get; init; }
        public double FirstV { get; init; }
        public double AroundU { get; init; }
        public double AroundV { get; init; }

        // Kerf (decision 3622; review 1, F1): for each cell along the seam the face closes across u (v) at,
        // whether the surface runs on across it there, its normals on the two sides within 60 degrees (Turning). Heights
        // go on across a seam only there: a loft whose last section is its first can close in a crease, and past a crease
        // turning by more than a right angle a point's foot falls back on the other side's own sheet, beside the edge
        // where the two sheets only meet, and tells the solid's thickness there as an overlap
        private bool[] _runsOnU = [], _runsOnV = [];

        // Whether the face runs on across u (v) all along its seam
        public bool RunsOnU { get; private set; }
        public bool RunsOnV { get; private set; }

        // Whether the face runs on across u (v) beside the cell: along the cell and the next one each way
        public bool RunsOnUAt(in Cell c) => RunsOn(_runsOnU, c.J, ClosedV);
        public bool RunsOnVAt(in Cell c) => RunsOn(_runsOnV, c.I, ClosedU);

        private static bool RunsOn(bool[] cells, int k, bool closed)
        {
            int n = cells.Length;
            return n > 0 && cells[k]
                   && (k > 0 ? cells[k - 1] : !closed || cells[n - 1])
                   && (k < n - 1 ? cells[k + 1] : !closed || cells[0]);
        }

        // Compares the normals either side of the seams, along each cell: at every knot, at three points between each two and
        // at the grid's samples. A point where a side has no normal (a loft's end in a point) says nothing; a cell with no
        // normals to compare isn't run across
        public void FindCreases(Surface basis)
        {
            var spline = basis as BSplineSurface;
            if (AroundU > 0)
            {
                _runsOnU = Along(V, CellsV, spline?.VKnotCount ?? 0, i => spline!.VKnot(i), v => (FirstU, v), v => (FirstU + AroundU, v));
                RunsOnU = Array.TrueForAll(_runsOnU, runs => runs);
            }

            if (AroundV > 0)
            {
                _runsOnV = Along(U, CellsU, spline?.UKnotCount ?? 0, i => spline!.UKnot(i), u => (u, FirstV), u => (u, FirstV + AroundV));
                RunsOnV = Array.TrueForAll(_runsOnV, runs => runs);
            }
        }

        private bool[] Along(double[] samples, int cells, int knots, Func<int, double> knot, Func<double, (double U, double V)> first, Func<double, (double U, double V)> last)
        {
            var at = new List<double>(samples);
            double lo = samples[0], hi = samples[^1];
            for (int i = 1; i < knots; i++)
            {
                double from = knot(i), span = knot(i + 1) - from;
                for (int k = 0; k < 4; k++)
                {
                    at.Add(from + span * k / 4);
                }
            }

            at.Sort();
            var compared = new bool[cells];
            var creased = new bool[cells];
            int cell = 0;
            foreach (double t in at)
            {
                if (t < lo || t > hi)
                {
                    continue;
                }

                while (cell < cells - 1 && t > samples[(cell + 1) * Stride])
                {
                    cell++;
                }

                var (ua, va) = first(t);
                var (ub, vb) = last(t);
                if (Normal(Surface, ua, va, out _, out Vector3D na) && Normal(Surface, ub, vb, out _, out Vector3D nb))
                {
                    compared[cell] = true;
                    creased[cell] |= na.Dot(nb) < Turning;
                }
            }

            return [.. compared.Select((had, k) => had && !creased[k])];
        }


        // The parameters brought back within the face, round the seam it closes across; untouched within it
        public (double U, double V) Within(double u, double v)
        {
            if (AroundU > 0 && (u < FirstU || u > FirstU + AroundU))
            {
                u -= AroundU * Math.Floor((u - FirstU) / AroundU);
            }

            if (AroundV > 0 && (v < FirstV || v > FirstV + AroundV))
            {
                v -= AroundV * Math.Floor((v - FirstV) / AroundV);
            }

            return (u, v);
        }

        // The surface's point, and its derivatives, at parameters that may lie past a seam
        public Point3D Value(double u, double v)
        {
            Work?.Charge(PointCost);
            (u, v) = Within(u, v);
            return Surface.Value(u, v);
        }

        public void D1(double u, double v, out Point3D point, out Vector3D du, out Vector3D dv)
        {
            Work?.Charge(PointCost);
            (u, v) = Within(u, v);
            Surface.D1(u, v, out point, out du, out dv);
        }

        public Point3D Placed(Point3D p) => Placement.IsIdentity ? p : p.Transformed(Placement.Transform);

        // The first fold between neighbouring samples that both have a normal, or null; with pastVanished, only between a sample
        // and the next one along its row or column that has a normal, past one or more that have none (Kerf, decision
        // 3647): a fold whose vanishing row falls exactly on a row of samples (a smooth loft pinched at mid-height, a flat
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
    private readonly record struct Cell(Sampled? Grid, int Face, int I, int J, bool Edge, Point3D A, Point3D B, Point3D C)
    {
        // How far the cell's surface strays from its triangles, about (none for a plane's)
        public double Sag { get; init; }

        // Whether the triangle is the cell's second, (i, j), (i1, j1), (i, j1), not its first, (i, j), (i1, j), (i1, j1)
        public bool Second { get; init; }
    }

    // The first crossing of the grids' inner cells, confirmed finer, or null
    private static Finding? Crossing(List<Sampled> grids, List<(int Face, Point3D A, Point3D B, Point3D C)> flat,
                                     Dictionary<(int, int), List<Edge>> adjacent, double policy, CellSet kept, Work work)
    {
        var cells = new List<Cell>();
        double longest = 0;
        foreach (Sampled g in grids)
        {
            kept.First[g] = cells.Count;
            for (int i = 0; i + 1 < g.U.Length; i += Stride)
            {
                Cancellation.ThrowIfRequested();
                for (int j = 0; j + 1 < g.V.Length; j += Stride)
                {
                    int i1 = Math.Min(i + Stride, g.U.Length - 1), j1 = Math.Min(j + Stride, g.V.Length - 1);
                    bool edge = i == 0 || j == 0 || i1 == g.U.Length - 1 || j1 == g.V.Length - 1;
                    Point3D p00 = g.Placed(g.Points[i, j]), p10 = g.Placed(g.Points[i1, j]), p01 = g.Placed(g.Points[i, j1]), p11 = g.Placed(g.Points[i1, j1]);
                    double sag = Sag(g, i, j, i1, j1);
                    cells.Add(new Cell(g, g.Face, i / Stride, j / Stride, edge, p00, p10, p11) { Sag = sag });
                    cells.Add(new Cell(g, g.Face, i / Stride, j / Stride, edge, p00, p11, p01) { Sag = sag, Second = true });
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

        // Kerf (decision 3623): each triangle's box taken once, not at every pair that asks for it
        // Kerf (decision 84701, placeholder): and grown by the cell's sag and the policy's tolerance, in a tree
        Cell[] all = [.. cells];
        var boxes = new Box[all.Length];
        var grown = new Box[all.Length];
        for (int t = 0; t < all.Length; t++)
        {
            boxes[t] = Box.Of(all[t].A, all[t].B, all[t].C);
            grown[t] = boxes[t].Grown(all[t].Sag + policy);
        }

        var tree = new BoxTree(grown, longest);
        (kept.All, kept.Boxes, kept.Tree) = (all, boxes, tree);

        // Kerf (decision 3623): a cell's finer triangles made once (FineOf), for every pair it is confirmed
        // in; a cell's two triangles have the same, and a thin section's cell crosses many others' triangles
        var finer = new Dictionary<int, Facets>();
        Facets FineOf(int index)
        {
            // The grids' triangles come first, two a cell; a plane's has its own
            int key = all[index].Grid is null ? -1 - index : index >> 1;
            if (!finer.TryGetValue(key, out Facets? facets))
            {
                if (finer.Count >= MostFine)
                {
                    finer.Clear();
                }

                finer[key] = facets = Fine(all[index]);
            }

            return facets;
        }

        // Confirmed on the surfaces themselves (review 1, S2): a thin section twisting along a path crossed its
        // neighbour's cells in triangles where the surfaces don't meet. Kerf (decision 3688): every
        // pair, not only faces that meet elsewhere; the long cells of a coarse fit along a bent path stray from
        // their surface by more than a thin section is thick, and opposite sides 0.1 apart were found crossing. In the
        // order the cubes gave them (decision 84702, placeholder), as the first confirmed is the one given: the triangles are
        // come to in that order, and a pair waits until none before it can come
        var pairs = new Pairs(all, boxes, adjacent, policy, work.MostKept);
        var close = new List<int>();
        var waiting = new PriorityQueue<(int S, int T), Place>();
        int charged = 0;
        foreach (var (t, from) in tree.InTurn())
        {
            // Kerf (decision 3688): a thin section's many faces along a long path make many cells, and
            // the pairs took minutes; stopped when asked
            Cancellation.ThrowIfRequested();
            if (Confirmed(from) is { } early)
            {
                return early;
            }

            tree.After(t, close);
            if (!work.Spend(1 + close.Count))
            {
                break;
            }

            pairs.Crossing.Clear();
            pairs.Take(t, close);
            foreach (var pair in pairs.Crossing)
            {
                if (!work.Keep(pairs.Kept + WaitingSize * (waiting.Count + 1)))
                {
                    break;
                }

                waiting.Enqueue(pair, tree.Turn(pair.S, pair.T)!.Value);
            }

            work.Charge(KeptCost * ((long)pairs.Crossing.Count + pairs.Kept - charged));
            charged = pairs.Kept;
            if (!work.Keep(pairs.Kept + WaitingSize * waiting.Count))
            {
                break;
            }
        }

        if (Confirmed(null) is { } crossing)
        {
            return crossing;
        }

        if (work.Spent)
        {
            return work.Stopped;
        }

        // The first confirmed of the waiting pairs before a place, or of them all
        Finding? Confirmed(Place? before)
        {
            while (!work.Spent && waiting.TryPeek(out var pair, out Place place) && (before is not { } end || place.CompareTo(end) < 0))
            {
                Cancellation.ThrowIfRequested();
                waiting.Dequeue();
                Cell s = all[pair.S], t = all[pair.T];
                adjacent.TryGetValue(s.Face < t.Face ? (s.Face, t.Face) : (t.Face, s.Face), out List<Edge>? shared);
                if (ConfirmedCrossing(FineOf(pair.S), FineOf(pair.T)) is { } found && Confirms(s, t, ref found, shared, policy))
                {
                    return new Finding(s.Face, found, s.Face == t.Face ? "crosses itself" : $"crosses face {t.Face}");
                }

                work.Spend(ConfirmCost);
            }

            return null;
        }

        // The nearest first, those as far apart as each other in the cubes' order (decision 84702, placeholder): of those the
        // first that crosses is given, and which that is is asked only once one does, with nothing kept beside the pairs
        List<(int S, int T, double Apart)> near = pairs.Near;
        OnceEach(near, tree);
        Sort(near, static (a, b) => a.Apart != b.Apart ? a.Apart.CompareTo(b.Apart) : a.S != b.S ? a.S.CompareTo(b.S) : a.T.CompareTo(b.T));
        Place? first = null;
        double within = 0;
        Finding nearest = default;
        foreach (var (si, ti, apart) in near)
        {
            Cancellation.ThrowIfRequested();
            if (first is not null && apart != within)
            {
                break;
            }

            if (first is { } before && tree.Turn(si, ti)!.Value.CompareTo(before) >= 0)
            {
                continue;
            }

            if (!work.Spend(ApproachCost))
            {
                break;
            }

            Cell s = all[si], t = all[ti];
            Closest(s, t, out Point3D ps, out Point3D pt);
            adjacent.TryGetValue(s.Face < t.Face ? (s.Face, t.Face) : (t.Face, s.Face), out List<Edge>? shared);
            if (Approaches(s, ps, t, pt, shared, policy, out Point3D found))
            {
                (first, within) = (tree.Turn(si, ti), apart);
                nearest = new Finding(s.Face, found, s.Face == t.Face ? "crosses itself" : $"crosses face {t.Face}");
            }
        }

        return first is not null ? nearest : work.Spent ? work.Stopped : null;
    }

    // Of the near pairs, the first to be asked of each two cells': the nearest, then the cubes' first. A grid's triangles come
    // first, two a cell. In place, as there can be many
    private static void OnceEach(List<(int S, int T, double Apart)> near, BoxTree tree)
    {
        Sort(near, (a, b) =>
        {
            int by = (a.S >> 1).CompareTo(b.S >> 1);
            by = by != 0 ? by : (a.T >> 1).CompareTo(b.T >> 1);
            by = by != 0 ? by : a.Apart.CompareTo(b.Apart);
            return by != 0 || a == b ? by : tree.Turn(a.S, a.T)!.Value.CompareTo(tree.Turn(b.S, b.T)!.Value);
        });
        int kept = 0;
        for (int i = 0; i < near.Count; i++)
        {
            if (i % SortBlock == 0)
            {
                Cancellation.ThrowIfRequested();
            }

            if (kept == 0 || near[i].S >> 1 != near[kept - 1].S >> 1 || near[i].T >> 1 != near[kept - 1].T >> 1)
            {
                near[kept++] = near[i];
            }
        }

        near.RemoveRange(kept, near.Count - kept);
    }

    // The pairs of triangles the search has come to that are to be asked further. A method of its own a triangle, as the
    // runtime compiles well what is called often: the search is one call a shape, and its loop stayed as first compiled
    private sealed class Pairs(Cell[] all, Box[] boxes, Dictionary<(int, int), List<Edge>> adjacent, double policy, int most)
    {
        // The edges the last two faces asked share: a triangle's pairs come in runs of the same two faces
        private (int, int) _faces = (-1, -1);
        private bool _share;

        /// <summary>The pairs whose triangles cross, until cleared.</summary>
        public List<(int S, int T)> Crossing { get; } = [];

        /// <summary>The pairs within reach that don't cross and face each other, and how far apart they are.</summary>
        public List<(int S, int T, double Apart)> Near { get; } = [];

        /// <summary>How many near pairs there were, up to one more than are kept.</summary>
        public int Kept { get; private set; }

        /// <summary>Takes the pairs of a triangle and those after it that are close to it.</summary>
        public void Take(int ia, List<int> close)
        {
            foreach (int ib in close)
            {
                Take(ia, ib);
            }
        }

        private void Take(int ia, int ib)
        {
            ref readonly Cell s = ref all[ia];
            ref readonly Cell t = ref all[ib];
            double reach = s.Sag + t.Sag + policy;
            if (!Box.Within(boxes[ia], boxes[ib], reach))
            {
                return;
            }

            // Not a cell and its neighbours, nor along a boundary within a face (a closed face's seam) or between faces
            // that meet there; not two planes' faces
            bool sameFace = s.Face == t.Face;
            var faces = s.Face < t.Face ? (s.Face, t.Face) : (t.Face, s.Face);
            if (faces != _faces)
            {
                _share = adjacent.ContainsKey(faces);
                _faces = faces;
            }

            if (s.Grid is null && t.Grid is null
                || sameFace && Neighbours(s, t)
                || !sameFace && _share && (s.Edge || t.Edge))
            {
                return;
            }

            if (Box.Within(boxes[ia], boxes[ib], 0) && Cross(s.A, s.B, s.C, t.A, t.B, t.C) is not null)
            {
                Crossing.Add((ia, ib));
            }
            else if (s.Grid is not null && t.Grid is not null
                     && Closest(s, t, out Point3D ps, out Point3D pt) is var apart && apart <= reach && Facing(s, t, ps, pt))
            {
                if (Near.Count < most)
                {
                    Near.Add((ia, ib, apart));
                }

                Kept = Math.Min(Kept, most) + 1;
            }
        }
    }

    // Kerf (decision 3610): whether a crossing of the cells' triangles is one of their surfaces: first by the
    // least height of one above the other (Approaches), which settles a crossing in a few steps of Newton's method; failing
    // that, by the projections and the walks of OnBoth (decision 3688), which also take two surfaces meeting
    private static bool Confirms(Cell s, Cell t, ref Point3D at, List<Edge>? shared, double policy)
    {
        if (s.Grid is not null && t.Grid is not null && Approaches(s, at, t, at, shared, policy, out Point3D deepest))
        {
            at = deepest;
            return true;
        }

        return OnBoth(s, t, ref at, shared, policy);
    }

    // Kerf (decision 3610): whether two cells of one face are neighbours, across its seam too, or lie along the
    // same side of its boundary, where its chords touch without the surface crossing itself (a loft to a point). The cells
    // along a seam were left out against every other cell of the face: a loft through circles along a helix 1e6 from the
    // origin had its seam along the top of its coils, where they reached the next coil
    private static bool Neighbours(in Cell s, in Cell t)
    {
        Sampled g = s.Grid!;
        int du = Math.Abs(s.I - t.I), dv = Math.Abs(s.J - t.J);
        if (g.ClosedU)
        {
            du = Math.Min(du, g.CellsU - du);
        }

        if (g.ClosedV)
        {
            dv = Math.Min(dv, g.CellsV - dv);
        }

        if (du <= 1 && dv <= 1)
        {
            return true;
        }

        // Along the same open side
        int lastI = g.CellsU - 1, lastJ = g.CellsV - 1;
        return !g.ClosedU && (s.I == 0 && t.I == 0 || s.I == lastI && t.I == lastI)
               || !g.ClosedV && (s.J == 0 && t.J == 0 || s.J == lastJ && t.J == lastJ);
    }

    // Whether the triangles face each other across the gap between their nearest points, each in front of the other (out
    // of the solid): two overlapping tubes' inscribed triangles that don't cross face so, where a thin wall's two sides,
    // the solid between them, face away
    private static bool Facing(in Cell s, in Cell t, Point3D ps, Point3D pt)
    {
        var d = new Vector3D(ps, pt);
        double length = d.Magnitude;
        Vector3D ns = new Vector3D(s.A, s.B).Cross(new Vector3D(s.A, s.C)) * s.Grid!.Outward;
        Vector3D nt = new Vector3D(t.A, t.B).Cross(new Vector3D(t.A, t.C)) * t.Grid!.Outward;
        double ls = ns.Magnitude, lt = nt.Magnitude;
        if (!(length > 0) || !(ls > 0) || !(lt > 0))
        {
            return true;
        }

        return ns.Dot(d) > -0.5 * ls * length && nt.Dot(d) < 0.5 * lt * length;
    }

    // Kerf (decision 3610): whether two cells whose triangles come within their sags of each other, facing,
    // without crossing, have surfaces that cross: the triangles stray from the surfaces by their sags, and two tubes
    // overlapping by less than that have inscribed triangles that don't cross. From the triangles' nearest points, taken to
    // the first surface at the same share of the cell, the first surface's height above the second (out of the solid) is
    // brought to its least nearby (Deepest); below the second by more than the tolerance, the crossing stands where the
    // first surface also passes above it (Straddles, each way round)
    private static bool Approaches(Cell s, Point3D ps, Cell t, Point3D pt, List<Edge>? shared, double policy, out Point3D at)
    {
        at = ps;
        Sampled a = s.Grid!, b = t.Grid!;
        double tolerance = Math.Max(policy, Math.Max(a.Tolerance, b.Tolerance));
        foreach (Edge edge in shared ?? [])
        {
            tolerance = Math.Max(tolerance, Tool.Tolerance(edge));
        }

        var (us, vs) = OnCell(s, ps);
        var (ut, vt) = OnCell(t, pt);
        for (int side = 0; side < 2; side++)
        {
            bool swap = side == 1;
            Sampled g = swap ? b : a, other = swap ? a : b;
            Cell c = swap ? t : s, near = swap ? s : t;
            double u = swap ? ut : us, v = swap ? vt : vs, fu = swap ? us : ut, fv = swap ? vs : vt;
            if (Deepest(g, c, ref u, ref v, other, near, ref fu, ref fv) is not { } height)
            {
                // No foot settled from this side: from the other
                continue;
            }

            if (height < -tolerance
                && (Straddles(g, c, u, v, other, near, fu, fv, Math.Max(-height, tolerance), tolerance)
                    || Straddles(other, near, fu, fv, g, c, u, v, Math.Max(-height, tolerance), tolerance)))
            {
                at = g.Placed(g.Value(u, v));
                return true;
            }

            // One side's least height decides: the other's is the same place seen from there
            break;
        }

        return false;
    }

    // The least height of the first surface above the second (along the second's outward normal) about (u, v), over the
    // first cell's neighbourhood, by Newton's method on the height: its gradient is the first surface's derivatives along
    // the second's normal at the foot, its Hessian from the gradient a little way off each way; steps kept within a fifth of
    // the cell. (u, v) and the foot (fu, fv) end at the least height found; null where no foot settles
    private static double? Deepest(Sampled g, Cell c, ref double u, ref double v, Sampled other, Cell near, ref double fu, ref double fv)
    {
        // Over the cells' neighbourhoods: a foot followed further on one face can come round to the point itself
        var box = Neighbourhood(g, c);
        var otherBox = Neighbourhood(other, near);
        double spanU = box.U1 - box.U0, spanV = box.V1 - box.V0;
        double e = 1e-5;

        // The height at (pu, pv) and its gradient, the foot followed from (qu, qv)
        bool Height(double pu, double pv, ref double qu, ref double qv, out double h, out double hu, out double hv)
        {
            g.D1(pu, pv, out Point3D p, out Vector3D su, out Vector3D sv);
            Point3D q = g.Placed(p);
            Point3D local = other.Placement.IsIdentity ? q : q.Transformed(other.Placement.Transform.Inverted());
            h = hu = hv = 0;
            if (!Foot(other, local, otherBox, ref qu, ref qv, out Point3D foot, out Vector3D normal))
            {
                return false;
            }

            // The first surface's derivatives placed, in the second's frame
            if (!g.Placement.IsIdentity)
            {
                su = su.Transformed(g.Placement.Transform);
                sv = sv.Transformed(g.Placement.Transform);
            }

            if (!other.Placement.IsIdentity)
            {
                su = su.Transformed(other.Placement.Transform.Inverted());
                sv = sv.Transformed(other.Placement.Transform.Inverted());
            }

            normal *= other.Outward;
            h = new Vector3D(foot, local).Dot(normal);
            hu = su.Dot(normal);
            hv = sv.Dot(normal);
            return true;
        }

        double cu = u, cv = v, qu = fu, qv = fv;
        if (!Height(cu, cv, ref qu, ref qv, out double best, out double gu, out double gv))
        {
            return null;
        }

        for (int k = 0; k < 40; k++)
        {
            Cancellation.ThrowIfRequested();
            double du = e * spanU, dv = e * spanV;
            double qu1 = qu, qv1 = qv, qu2 = qu, qv2 = qv;
            if (!Height(cu + du, cv, ref qu1, ref qv1, out _, out double guu, out double gvu)
                || !Height(cu, cv + dv, ref qu2, ref qv2, out _, out double guv, out double gvv))
            {
                break;
            }

            double huu = (guu - gu) / du, hvv = (gvv - gv) / dv, huv = 0.5 * ((guv - gu) / dv + (gvu - gv) / du);
            double det = huu * hvv - huv * huv;
            double su, sv;
            if (huu > 0 && det > 0)
            {
                su = -(hvv * gu - huv * gv) / det;
                sv = -(huu * gv - huv * gu) / det;
            }
            else
            {
                // Not convex here: down the gradient, as far as the step limit
                (su, sv) = (-gu, -gv);
            }

            // Within a fifth of the cell's span each way
            double scale = Math.Max(Math.Abs(su) / (0.2 * spanU / 3), Math.Abs(sv) / (0.2 * spanV / 3));
            if (scale > 1)
            {
                su /= scale;
                sv /= scale;
            }

            double nu = Math.Clamp(cu + su, box.U0, box.U1), nv = Math.Clamp(cv + sv, box.V0, box.V1);
            double tqu = qu, tqv = qv;
            if (!Height(nu, nv, ref tqu, ref tqv, out double h, out double hu, out double hv))
            {
                break;
            }

            if (h >= best)
            {
                // No better: halve the step, or stop when it is a step no longer
                if (Math.Abs(nu - cu) < 1e-12 * spanU && Math.Abs(nv - cv) < 1e-12 * spanV)
                {
                    break;
                }

                double mu = cu + 0.5 * (nu - cu), mv = cv + 0.5 * (nv - cv);
                tqu = qu;
                tqv = qv;
                if (!Height(mu, mv, ref tqu, ref tqv, out h, out hu, out hv) || h >= best)
                {
                    break;
                }

                (nu, nv) = (mu, mv);
            }

            bool settled = Math.Abs(nu - cu) < 1e-10 * spanU && Math.Abs(nv - cv) < 1e-10 * spanV;
            (cu, cv, qu, qv, best, gu, gv) = (nu, nv, tqu, tqv, h, hu, hv);
            if (settled)
            {
                break;
            }
        }

        (u, v, fu, fv) = (cu, cv, qu, qv);
        return best;
    }

    // The parameters of the cell's surface at the share of the cell where the point is on its triangle
    private static (double U, double V) OnCell(Cell c, Point3D x)
    {
        Sampled g = c.Grid!;
        int i0 = c.I * Stride, j0 = c.J * Stride;
        int i1 = Math.Min(i0 + Stride, g.U.Length - 1), j1 = Math.Min(j0 + Stride, g.V.Length - 1);
        // barycentric coordinates of x on (A, B, C)
        var e1 = new Vector3D(c.A, c.B);
        var e2 = new Vector3D(c.A, c.C);
        var w = new Vector3D(c.A, x);
        double d11 = e1.Dot(e1), d12 = e1.Dot(e2), d22 = e2.Dot(e2), w1 = w.Dot(e1), w2 = w.Dot(e2);
        double det = d11 * d22 - d12 * d12;
        double l1 = det > 0 ? (d22 * w1 - d12 * w2) / det : 0, l2 = det > 0 ? (d11 * w2 - d12 * w1) / det : 0;
        // A = (i0, j0); first: B = (i1, j0), C = (i1, j1); second: B = (i1, j1), C = (i0, j1)
        double su = c.Second ? l1 : l1 + l2, sv = c.Second ? l1 + l2 : l2;
        su = Math.Clamp(su, 0, 1);
        sv = Math.Clamp(sv, 0, 1);
        return (g.U[i0] + su * (g.U[i1] - g.U[i0]), g.V[j0] + sv * (g.V[j1] - g.V[j0]));
    }

    // How far the cell's surface strays from its triangles, about: the most its points on a lattice of quarters of the cell
    // stray from the triangles' points at the same shares, half as much again. A loft through circles along a helix 1e6
    // from the origin strayed by 1.2 between its grid's points where its middles strayed by 0.5
    private static double Sag(Sampled g, int i, int j, int i1, int j1)
    {
        Point3D p00 = g.Points[i, j], p10 = g.Points[i1, j], p01 = g.Points[i, j1], p11 = g.Points[i1, j1];
        double most = 0;
        for (int a = 0; a <= 4; a++)
        {
            for (int b = 0; b <= 4; b++)
            {
                if ((a == 0 || a == 4) && (b == 0 || b == 4))
                {
                    continue;
                }

                double su = a / 4.0, sv = b / 4.0;
                // The first triangle (p00, p10, p11) below the diagonal (su >= sv), the second (p00, p11, p01) above it
                Point3D chord = su >= sv
                    ? Mix(p00, p10, p11, 1 - su, su - sv, sv)
                    : Mix(p00, p11, p01, 1 - sv, su, sv - su);
                double u = g.U[i] + su * (g.U[i1] - g.U[i]), v = g.V[j] + sv * (g.V[j1] - g.V[j]);
                most = Math.Max(most, g.Surface.Value(u, v).DistanceTo(chord));
            }
        }

        return 1.5 * most;

        static Point3D Mix(Point3D x, Point3D y, Point3D z, double wx, double wy, double wz) =>
            new(wx * x.X + wy * y.X + wz * z.X, wx * x.Y + wy * y.Y + wz * z.Y, wx * x.Z + wy * y.Z + wz * z.Z);
    }

    // The least distance between two triangles that don't cross, and the nearest points
    private static double Closest(Cell s, Cell t, out Point3D ps, out Point3D pt)
    {
        double best = double.PositiveInfinity;
        ps = s.A;
        pt = t.A;
        ReadOnlySpan<Point3D> x = [s.A, s.B, s.C], y = [t.A, t.B, t.C];
        for (int k = 0; k < 3; k++)
        {
            Point3D q = OnTriangle(x[k], t.A, t.B, t.C);
            double d = x[k].DistanceTo(q);
            if (d < best)
            {
                (best, ps, pt) = (d, x[k], q);
            }

            q = OnTriangle(y[k], s.A, s.B, s.C);
            d = y[k].DistanceTo(q);
            if (d < best)
            {
                (best, ps, pt) = (d, q, y[k]);
            }
        }

        for (int k = 0; k < 3; k++)
        {
            for (int m = 0; m < 3; m++)
            {
                Segments(x[k], x[(k + 1) % 3], y[m], y[(m + 1) % 3], out Point3D c1, out Point3D c2);
                double d = c1.DistanceTo(c2);
                if (d < best)
                {
                    (best, ps, pt) = (d, c1, c2);
                }
            }
        }

        return best;
    }

    // The point of the triangle nearest p (Ericson, Real-Time Collision Detection, 5.1.5)
    private static Point3D OnTriangle(Point3D p, Point3D a, Point3D b, Point3D c)
    {
        var ab = new Vector3D(a, b);
        var ac = new Vector3D(a, c);
        var ap = new Vector3D(a, p);
        double d1 = ab.Dot(ap), d2 = ac.Dot(ap);
        if (d1 <= 0 && d2 <= 0)
        {
            return a;
        }

        var bp = new Vector3D(b, p);
        double d3 = ab.Dot(bp), d4 = ac.Dot(bp);
        if (d3 >= 0 && d4 <= d3)
        {
            return b;
        }

        double vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0)
        {
            return a.Translated(ab * (d1 / (d1 - d3)));
        }

        var cp = new Vector3D(c, p);
        double d5 = ab.Dot(cp), d6 = ac.Dot(cp);
        if (d6 >= 0 && d5 <= d6)
        {
            return c;
        }

        double vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0)
        {
            return a.Translated(ac * (d2 / (d2 - d6)));
        }

        double va = d3 * d6 - d5 * d4;
        if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
        {
            return b.Translated(new Vector3D(b, c) * ((d4 - d3) / (d4 - d3 + (d5 - d6))));
        }

        double denom = 1 / (va + vb + vc);
        return a.Translated(ab * (vb * denom) + ac * (vc * denom));
    }

    // The nearest points of the segments p1q1 and p2q2 (Ericson, 5.1.9)
    private static void Segments(Point3D p1, Point3D q1, Point3D p2, Point3D q2, out Point3D c1, out Point3D c2)
    {
        var d1 = new Vector3D(p1, q1);
        var d2 = new Vector3D(p2, q2);
        var r = new Vector3D(p2, p1);
        double a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r);
        double s, t;
        if (a <= 0 && e <= 0)
        {
            (s, t) = (0, 0);
        }
        else if (a <= 0)
        {
            (s, t) = (0, Math.Clamp(f / e, 0, 1));
        }
        else
        {
            double c = d1.Dot(r);
            if (e <= 0)
            {
                (s, t) = (Math.Clamp(-c / a, 0, 1), 0);
            }
            else
            {
                double b = d1.Dot(d2), denom = a * e - b * b;
                s = denom > 0 ? Math.Clamp((b * f - c * e) / denom, 0, 1) : 0;
                t = (b * s + f) / e;
                if (t < 0)
                {
                    (s, t) = (Math.Clamp(-c / a, 0, 1), 0);
                }
                else if (t > 1)
                {
                    (s, t) = (Math.Clamp((b - c) / a, 0, 1), 1);
                }
            }
        }

        c1 = p1.Translated(d1 * s);
        c2 = p2.Translated(d2 * t);
    }

    // Whether the two cells' surfaces cross near the point: points projected onto each in turn, over the cells and their
    // neighbours, until they meet (within a millionth of the cells' size, and 1e-7) or stop closing. Meeting inside both faces, off the
    // edges they share (`shared`, or null), they cross. Kerf (decision 3688): anywhere else the projections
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
        // Kerf (decision 3748, placeholder): and never by more than the kernel's own tolerance, or the shape's policy where
        // that is more: two turns of a thread 1.4e-5 apart all along were taken for meeting, within a hundred-thousandth of
        // their cells' size
        double meetWithin = Math.Max(1e-9, Math.Min(1e-6 * size, Math.Max(policy, global::Kerf.Engine.Foundation.Precision.Confusion())));
        // What the sides are told apart by (the owner's ruling, review 3): the tolerance policy's value for the shape, and the
        // faces' and their shared edges' tolerances
        double tolerance = Math.Max(policy, Math.Max(a.Tolerance, b.Tolerance));
        foreach (Edge edge in shared ?? [])
        {
            tolerance = Math.Max(tolerance, Tool.Tolerance(edge));
        }

        Point3D x = at;
        double previous = double.PositiveInfinity, step = double.PositiveInfinity;
        for (int k = 0; ; k++)
        {
            Cancellation.ThrowIfRequested();
            if (Nearest(a, s, x) is not { } pa || Nearest(b, t, x) is not { } pb)
            {
                return true;
            }

            double gap = pa.Point.DistanceTo(pb.Point);
            // Kerf (decision 3748, placeholder): by more than rounding, and a millionth of the gap: between two flanks side by
            // side the gap stays, and its last digits, taken for a rate of closing, said that it closes to nothing
            double closed = previous - gap;
            double rounding = 64 * 2.220446049250313e-16 * Math.Max(Math.Abs(x.X), Math.Max(Math.Abs(x.Y), Math.Abs(x.Z)));
            bool closing = closed > Math.Max(rounding, 1e-6 * gap);
            // Kerf (decision 3748, placeholder): the last step is judged as a slow one is: between two coils a hair apart the
            // point creeps along the gap for more steps than that, and running out of them was taken for a crossing
            bool slow = closing && (closed < 1e-3 * gap || k >= MostSteps) && double.IsFinite(step);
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
    }

    // The most steps OnBoth takes
    private const int MostSteps = 500;

    // Directions about the start in which Straddles walks, and how much further each step goes
    private const int Directions = 16;
    private const double Stride3D = 1.5;

    /// <summary>
    /// Kerf (decision 3688): whether the first cell's surface, over the cell and its neighbours, passes from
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
        g.D1(u, v, out _, out Vector3D su, out Vector3D sv);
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
                Point3D q = g.Placed(g.Value(pu, pv));
                Point3D local = other.Placement.IsIdentity ? q : q.Transformed(other.Placement.Transform.Inverted());
                if (Foot(other, local, box, ref fu, ref fv, out Point3D foot, out Vector3D normal))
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
    private static bool Foot(Sampled on, Point3D q, (double U0, double U1, double V0, double V1) box, ref double u, ref double v,
                             out Point3D point, out Vector3D normal)
    {
        // Kerf (decision 3622): the box may go on past a seam the face closes across (Neighbourhood); the
        // surface is asked at the parameters brought back within the face
        Surface surface = on.Surface;
        double su = 1e-12 * (box.U1 - box.U0), sv = 1e-12 * (box.V1 - box.V0);
        double noise = 64 * 2.220446049250313e-16 * Math.Max(Math.Abs(q.X), Math.Max(Math.Abs(q.Y), Math.Abs(q.Z)));
        double wu = u, wv = v;
        for (int k = 0; k < 30; k++)
        {
            on.Work?.Charge(PointCost);
            var (eu, ev) = on.Within(wu, wv);
            var d = surface.EvalD2(eu, ev);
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

            // Kerf (decision 3610): or a step within the rounding of the coordinates, which a step of a
            // millionth of a millionth of the box can't reach 1e6 from the origin; there no foot settled, and every height
            // said nothing
            if (Math.Abs(du) <= su && Math.Abs(dv) <= sv || (d.D1U * du + d.D1V * dv).Magnitude <= noise)
            {
                (eu, ev) = on.Within(wu, wv);
                if (Normal(surface, eu, ev, out point, out normal))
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
    /// Kerf (decision 3688; review 3): whether, along the band where the first surface comes nearest the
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
        // Kerf (decision 3622): a turn on past a seam the face closes across, either way (Sampled.Within
        // brings the parameters back), where it runs on across it all along: the band was followed to the seam only
        static (double, double, double, double) Whole(Sampled s)
        {
            double du = s.RunsOnU ? s.AroundU : 0, dv = s.RunsOnV ? s.AroundV : 0;
            return (s.U[0] - du, s.U[^1] + du, s.V[0] - dv, s.V[^1] + dv);
        }

        var faceBox = Whole(g);
        var otherBox = Whole(other);

        // The height of the first surface's point at (pu, pv) above the second, its foot followed from (qu, qv)
        double? Height(double pu, double pv, ref double qu, ref double qv)
        {
            if (!(pu > faceBox.Item1 && pu < faceBox.Item2 && pv > faceBox.Item3 && pv < faceBox.Item4))
            {
                return null;
            }

            Point3D q = g.Placed(g.Value(pu, pv));
            Point3D local = other.Placement.IsIdentity ? q : q.Transformed(other.Placement.Transform.Inverted());
            return Foot(other, local, otherBox, ref qu, ref qv, out Point3D foot, out Vector3D normal)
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
                g.D1(cu, cv, out _, out Vector3D su, out Vector3D sv);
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
                    crossing = g.Placed(g.Value(cu, cv));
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

    // The parameter box of a cell and its neighbours. Kerf (decision 3622): with round, across a seam the
    // face closes over too, where the cell is beside it: the box then goes on past the face's first or last parameter by
    // the cell on the seam's other side, a turn on (Sampled.Within brings such parameters back). The boxes stopped at
    // the seam: a loft through circles along a hairpin has its seam along the line where its two legs touch, no foot
    // settled within boxes ending there, and legs overlapping by 1.5e-4 of the size built
    private static (double U0, double U1, double V0, double V1) Neighbourhood(Sampled g, Cell c, bool round = true)
    {
        int i0 = Math.Max(0, (c.I - 1) * Stride), j0 = Math.Max(0, (c.J - 1) * Stride);
        int i1 = Math.Min(g.U.Length - 1, (c.I + 2) * Stride), j1 = Math.Min(g.V.Length - 1, (c.J + 2) * Stride);
        double u0 = g.U[i0], u1 = g.U[i1], v0 = g.V[j0], v1 = g.V[j1];
        if (round && g.CellsU > 3 && (c.I == 0 || c.I == g.CellsU - 1) && g.RunsOnUAt(c))
        {
            u0 = c.I == 0 ? g.U[(g.CellsU - 1) * Stride] - g.AroundU : u0;
            u1 = c.I == g.CellsU - 1 ? g.U[Math.Min(Stride, g.U.Length - 1)] + g.AroundU : u1;
        }

        if (round && g.CellsV > 3 && (c.J == 0 || c.J == g.CellsV - 1) && g.RunsOnVAt(c))
        {
            v0 = c.J == 0 ? g.V[(g.CellsV - 1) * Stride] - g.AroundV : v0;
            v1 = c.J == g.CellsV - 1 ? g.V[Math.Min(Stride, g.V.Length - 1)] + g.AroundV : v1;
        }

        return (u0, u1, v0, v1);
    }

    // Kerf (decision 3688): whether the point is within an edge's tolerance of one of the edges, where the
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
        // Within the face: the projection is on the surface trimmed to the box
        var (u0, u1, v0, v1) = Neighbourhood(g, c, round: false);
        Point3D local = g.Placement.IsIdentity ? x : x.Transformed(g.Placement.Transform.Inverted());
        g.Work?.Charge(ProjectionCost);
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

    // A triangle's box
    internal readonly record struct Box(double X0, double Y0, double Z0, double X1, double Y1, double Z1)
    {
        public static Box Of(Point3D a, Point3D b, Point3D c) =>
            new(Math.Min(a.X, Math.Min(b.X, c.X)), Math.Min(a.Y, Math.Min(b.Y, c.Y)), Math.Min(a.Z, Math.Min(b.Z, c.Z)),
                Math.Max(a.X, Math.Max(b.X, c.X)), Math.Max(a.Y, Math.Max(b.Y, c.Y)), Math.Max(a.Z, Math.Max(b.Z, c.Z)));

        // Whether two boxes come within reach of each other: most pairs in a bucket don't, and this is cheaper than the test
        public static bool Within(in Box s, in Box t, double reach) =>
            s.X1 + reach >= t.X0 && t.X1 + reach >= s.X0
            && s.Y1 + reach >= t.Y0 && t.Y1 + reach >= s.Y0
            && s.Z1 + reach >= t.Z0 && t.Z1 + reach >= s.Z0;

        public Box Grown(double by) => new(X0 - by, Y0 - by, Z0 - by, X1 + by, Y1 + by, Z1 + by);

        public Box With(in Box o) =>
            new(Math.Min(X0, o.X0), Math.Min(Y0, o.Y0), Math.Min(Z0, o.Z0), Math.Max(X1, o.X1), Math.Max(Y1, o.Y1), Math.Max(Z1, o.Z1));
    }

    // A cell's surface as finer triangles (Fine), each with its box, and the box of them all
    private sealed class Facets((Point3D A, Point3D B, Point3D C)[] triangles)
    {
        public (Point3D A, Point3D B, Point3D C)[] Triangles { get; } = triangles;
        public Box[] Boxes { get; } = [.. triangles.Select(t => Box.Of(t.A, t.B, t.C))];
        public Box All { get; } = triangles.Select(t => Box.Of(t.A, t.B, t.C)).Aggregate((x, y) => x.With(y));
    }

    // The two cells sampled Finer times finer each way, their triangles tested against each other's: the crossing, or null.
    // Kerf (decision 3623): only the pairs of triangles whose boxes touch are tested, in the same order: an
    // edge of one passes through the other inside both their boxes, so the others have no crossing to find. The test of
    // all 72 by 72 at every crossing pair of cells was near half the check's time on a thin section's sweep
    private static Point3D? ConfirmedCrossing(Facets first, Facets second)
    {
        if (!Box.Within(first.All, second.All, 0))
        {
            return null;
        }

        for (int i = 0; i < first.Triangles.Length; i++)
        {
            Box box = first.Boxes[i];
            if (!Box.Within(box, second.All, 0))
            {
                continue;
            }

            var x = first.Triangles[i];
            for (int j = 0; j < second.Triangles.Length; j++)
            {
                if (Box.Within(box, second.Boxes[j], 0)
                    && Cross(x.A, x.B, x.C, second.Triangles[j].A, second.Triangles[j].B, second.Triangles[j].C) is { } at)
                {
                    return at;
                }
            }
        }

        return null;
    }

    // The cell's surface as triangles of a grid Finer times finer each way, placed
    private static Facets Fine(Cell c)
    {
        if (c.Grid is not { } g)
        {
            // A plane's triangle is exact
            return new Facets([(c.A, c.B, c.C)]);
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

        var triangles = new (Point3D, Point3D, Point3D)[2 * Finer * Finer];
        int at = 0;
        for (int i = 0; i < Finer; i++)
        {
            for (int j = 0; j < Finer; j++)
            {
                triangles[at++] = (points[i, j], points[i + 1, j], points[i + 1, j + 1]);
                triangles[at++] = (points[i, j], points[i + 1, j + 1], points[i, j + 1]);
            }
        }

        return new Facets(triangles);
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
