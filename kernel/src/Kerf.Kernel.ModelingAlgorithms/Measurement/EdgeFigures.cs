// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Engine.Approximation;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Measurement;

/// <summary>
/// How far an edge's 3D curve lies from its faces at the same parameter, the distance its tolerance claims
/// (|C(t) − S(c(t))| over the edge's range, for each curve on a face, a seam's two), and how that figure was obtained
/// (decision 98601): proved, densely measured, or, where the tolerance understates, the distance proved reached.
/// </summary>
/// <param name="Edge">The edge.</param>
/// <param name="Distance">The largest distance between the edge's 3D curve and its curves on its faces (a default figure,
/// stating nothing, where the edge has nothing to audit: <paramref name="Reason"/> says why):
/// <see cref="FigureBasis.Proved"/> where every curve on a face was proved within the edge's tolerance (decision 98301; the
/// bound, at most the tolerance); <see cref="FigureBasis.AtLeast"/> where a point was proved beyond the tolerance (the
/// distance proved reached there: the tolerance understates), or where a curve on one of its faces is missing and the others
/// were measured (the largest they reach: decision 99304); otherwise <see cref="FigureBasis.Measured"/>, the largest
/// found on every knot span of both curves and at the surface's knot lines, every peak refined (decision 97001), which may
/// itself pass the tolerance; <see cref="FigureBasis.Estimate"/> at the tolerance for an edge not flagged same parameter,
/// whose curves are not meant to agree at one parameter and so were not measured.</param>
/// <param name="Tolerance">The edge's stated tolerance.</param>
/// <param name="Reason">Why the distance wasn't proved (a curve or surface the proof doesn't model, its budget of pieces
/// spent, a margin under rounding), or null where it was proved or refuted.</param>
public sealed record EdgeFigure(Edge Edge, Figure Distance, double Tolerance, string? Reason = null)
{
    /// <summary>
    /// Whether the edge's tolerance understates its distance from its faces: the figure passes it, so a point of the edge
    /// lies further from a face than the tolerance claims (proved where the basis is <see cref="FigureBasis.AtLeast"/>,
    /// measured where it is <see cref="FigureBasis.Measured"/>).
    /// </summary>
    /// <remarks>Strict: any excess counts. A caller judging whether a tolerance lies usually allows its own margin for the
    /// measure's rounding (Kerf.Modeling's audit allows a millionth of the tolerance and 1e-9 of the part's size).</remarks>
    public bool IsUnderstated => Distance.IsStated && (Distance.Basis is FigureBasis.AtLeast or FigureBasis.Measured)
                                 && Distance.Value > Tolerance;
}

/// <summary>
/// The figures of edges' distances from their faces (decision 98601): proved where it can be, otherwise measured densely.
/// Computed only when asked; each costs about as much as the operation that made the edge.
/// </summary>
public static class EdgeFigures
{
    /// <summary>The most pieces the proof cuts one curve on a face into before it gives up and the edge is measured instead.</summary>
    public const int DefaultBudget = CurveOnSurfaceProof.DefaultBudget;

    /// <summary>
    /// The figure of <paramref name="edge"/>'s distance from <paramref name="faces"/> (the faces it bounds): proved against
    /// its tolerance by Taylor models (decision 98301) where the curves and surfaces are ones the proof models (lines,
    /// conics, non-periodic B-spline and Bézier curves; planes, quadrics, tori, non-periodic B-spline and Bézier
    /// surfaces); refuted, with the distance proved reached, where a point lies beyond the tolerance; otherwise measured on
    /// every knot span with every peak refined (decision 97001). An edge with nothing to audit (a degenerated edge, one with
    /// no 3D curve, none of whose faces has a surface, or with no face among <paramref name="faces"/>), or nothing that can be
    /// measured (a range at the kernel's infinity, a curve on a face not there, a point that can't be evaluated), gives a figure
    /// that states nothing (<see cref="Figure.IsStated"/> false) with the reason: never counted as proved, nor as understated
    /// (decision 99304). Hears the cancellation in force (<c>Cancellation.Use</c>) at every face and piece, and once more before
    /// it returns: no figure is returned once a cancel has fallen.
    /// </summary>
    /// <param name="edge">The edge.</param>
    /// <param name="faces">The faces it bounds.</param>
    /// <param name="budget">The most pieces the proof cuts one curve on a face into (<see cref="DefaultBudget"/>); past it
    /// the edge is measured.</param>
    /// <returns>The figure; a failure only where a fit met on the way couldn't be kept (an expected failure, never thrown).</returns>
    /// <exception cref="ArgumentNullException"><paramref name="faces"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="budget"/> is under 1.</exception>
    public static Result<EdgeFigure> Of(Edge edge, IEnumerable<Face> faces, int budget = DefaultBudget)
    {
        KernelArgumentNullException.ThrowIfNull(faces);
        if (budget < 1)
        {
            throw new KernelArgumentOutOfRangeException(nameof(budget), budget, "The budget is at least one piece.");
        }

        var list = faces.ToList();
        return InexactFits.Watched(() =>
        {
            EdgeFigure figure = Watched(edge, list, budget);
            // A cancel that fell while the figure was made is heard here whatever caught it on the way: a figure made under a
            // cancel may be what a step cut short left (decision 99304), so none is returned
            Cancellation.ThrowIfRequested();
            return Result<EdgeFigure>.Success(figure);
        });
    }

    /// <summary>
    /// The figures of many edges, the edge <paramref name="edges"/>[i] against the faces
    /// <paramref name="faces"/>[i], each exactly as <see cref="Of(Edge, IEnumerable{Face}, int)"/> gives it: worked out side
    /// by side on the machine's threads (on one in a runtime without threads), each into its own place, so the figures,
    /// in the edges' order, are the same on any number of threads. An audit of a large import spends most of its time
    /// proving its edges (an edge whose tolerance is its own largest distance takes up to a second, its proof down to
    /// rounding), and each edge's proof is independent of the others'. Hears the cancellation in force at every edge, face
    /// and piece; cancelled, it throws and gives no figures.
    /// </summary>
    /// <param name="edges">The edges.</param>
    /// <param name="faces">For each edge, the faces it bounds.</param>
    /// <param name="budget">The most pieces the proof cuts one curve on a face into (<see cref="DefaultBudget"/>).</param>
    /// <returns>Each edge's figure, or its failure (an expected failure: a fit met on the way that couldn't be kept), in the
    /// edges' order.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="edges"/>, <paramref name="faces"/> or one of its lists is
    /// null.</exception>
    /// <exception cref="ArgumentException">The two lists' counts differ.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="budget"/> is under 1.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled, before it began or part way.</exception>
    public static ImmutableArray<Result<EdgeFigure>> Of(IReadOnlyList<Edge> edges, IReadOnlyList<IReadOnlyList<Face>> faces,
                                                        int budget = DefaultBudget)
    {
        KernelArgumentNullException.ThrowIfNull(edges);
        KernelArgumentNullException.ThrowIfNull(faces);
        if (edges.Count != faces.Count)
        {
            throw new KernelArgumentException("There is one list of faces for each edge.", nameof(faces));
        }

        if (budget < 1)
        {
            throw new KernelArgumentOutOfRangeException(nameof(budget), budget, "The budget is at least one piece.");
        }

        for (int i = 0; i < faces.Count; i++)
        {
            if (faces[i] is null)
            {
                throw new KernelArgumentNullException(nameof(faces), "Each edge has a list of faces (an empty one for none).");
            }
        }

        var figures = new Result<EdgeFigure>[edges.Count];
        OsdParallel.For(0, edges.Count, i =>
        {
            Cancellation.ThrowIfRequested();
            figures[i] = Of(edges[i], faces[i], budget);
        }, edges.Count < EdgesInParallel);
        return ImmutableArray.Create(figures);
    }

    // Fewer edges than this are worked out on the calling thread: a loop's start costs more than a few small edges' proofs
    private const int EdgesInParallel = 8;

    private static EdgeFigure Watched(Edge edge, List<Face> list, int budget)
    {
        if (edge.IsDefault)
        {
            return new EdgeFigure(edge, default, 0, "no edge");
        }

        double tolerance = Tool.Tolerance(edge);
        if (list.Count == 0)
        {
            return new EdgeFigure(edge, default, tolerance, "no face");
        }

        if (Tool.Degenerated(edge))
        {
            return new EdgeFigure(edge, default, tolerance, "degenerated: no 3D curve");
        }

        // A range at the kernel's infinity (an infinite prism's edge): nothing finite to audit, where the measure would read the
        // curves at 2e100 (decision 99304)
        if (Tool.Curve(edge, out double first, out double last) is not null && !(Math.Abs(first) < InfiniteRange && Math.Abs(last) < InfiniteRange))
        {
            return new EdgeFigure(edge, default, tolerance, "an infinite range: nothing finite to audit");
        }

        EdgeDistance? proved = EdgeDistances.Prove(edge, list, budget);
        if (proved is null)
        {
            return new EdgeFigure(edge, default, tolerance, "no 3D curve");
        }

        if (proved.CurvesOnFaces == 0)
        {
            return new EdgeFigure(edge, default, tolerance, "no face with a surface");
        }

        if (proved.Distance.Basis is FigureBasis.Proved or FigureBasis.AtLeast)
        {
            return new EdgeFigure(edge, proved.Distance, proved.Tolerance);
        }

        if (!Tool.SameParameter(edge))
        {
            return new EdgeFigure(edge, new Figure(proved.Tolerance, FigureBasis.Estimate), proved.Tolerance, proved.Reason);
        }

        double measured = Measured(edge, list, out string? missing, out bool measuredAny);
        if (missing is not null && measuredAny)
        {
            // Some curves on faces measured, one missing (or not evaluable): the others' largest is a distance the edge reaches,
            // so at least that (an understatement where it passes the tolerance), never a figure of the whole edge
            return new EdgeFigure(edge, new Figure(measured, FigureBasis.AtLeast), proved.Tolerance, missing + "; the others measured");
        }

        if (missing is not null)
        {
            // Nothing measured (a curve on a face not there, a point that can't be evaluated): no figure, with why, never an
            // infinite one that would read as understated (decision 99304)
            return new EdgeFigure(edge, default, proved.Tolerance, missing);
        }

        // Measured on every knot span, raised by its rounding (decision 98701): the edge's points' magnitude
        return new EdgeFigure(edge, Figure.Measured(measured, Magnitude(edge)), proved.Tolerance, proved.Reason);
    }

    // What an edge's measure rounds with (decision 98701): its placed points' magnitude at its ends and middle
    private static double Magnitude(in Edge edge)
    {
        Curve3D? curve = Tool.Curve(edge, out Placement placement, out double first, out double last);
        return curve is null ? 0 : EdgeDistances.Magnitude(curve, placement, first, last);
    }

    // Past this a parameter is at the kernel's infinity (Precision.Infinite, 2e100), a half of it for rounding
    private const double InfiniteRange = 1e100;

    // The largest |C(t) − S(c(t))| over every curve on a face (a seam's two), measured on every knot span (decision 97001)
    private static double Measured(in Edge edge, List<Face> faces, out string? missing, out bool measuredAny)
    {
        missing = null;
        measuredAny = false;
        // Each placed point by point (BRepAdaptor's reading), at its own parameter: a placed copy of a line or a plane runs at
        // another parameter under a placement that scales (lane KMU)
        Curve3D? curve = Tool.Curve(edge, out Placement curvePlacement, out double first, out double last);
        if (curve is null)
        {
            missing = "no 3D curve";
            return 0;
        }

        CurveAdaptorBase onCurve = global::Kerf.Engine.Healing.Analysis.EdgeAnalysis.Placed(curve, first, last, curvePlacement);
        double largest = 0;
        bool any = false;
        foreach (Face face in faces)
        {
            Cancellation.ThrowIfRequested();
            Surface? surface = Tool.Surface(face, out Placement surfacePlacement);
            if (surface is null)
            {
                continue;
            }

            SurfaceAdaptorBase onSurface = global::Kerf.Engine.Healing.Analysis.EdgeAnalysis.Placed(surface, surfacePlacement);
            bool closed = Tool.IsClosed(edge, face);
            for (int side = 0; side < (closed ? 2 : 1); side++)
            {
                Curve2D? pcurve = Tool.CurveOnSurface(side == 0 ? edge : edge.Reversed(), face, out double f2, out double l2);
                if (pcurve is null)
                {
                    missing = "no curve on a face to measure";
                    continue;
                }

                double measured = SameParameterDeviation.Of(onCurve, new CurveAdaptor2D(pcurve, f2, l2), onSurface, first, last, out _, out bool pastBound);
                if (!(measured < InfiniteRange))
                {
                    // Kerf (decision 99801): the bound of the measure's work has its own reason
                    missing = pastBound ? "a curve on a face crosses more knot lines of the surface, or has more kinks, than are measured"
                                        : "a point of a curve on a face couldn't be evaluated";
                    continue;
                }

                largest = Math.Max(largest, measured);
                any = true;
            }
        }

        // Every curve on a face measured but where one is missing: the largest of those measured, the caller told what was
        // missing; nothing measured at all: nothing to state
        measuredAny = any;
        return largest;
    }
}
