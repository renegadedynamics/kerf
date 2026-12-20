// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Approximation;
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
/// <param name="Distance">The largest distance between the edge's 3D curve and its curves on its faces:
/// <see cref="FigureBasis.Proved"/> where every curve on a face was proved within the edge's tolerance (decision 98301; the
/// bound, at most the tolerance); <see cref="FigureBasis.AtLeast"/> where a point was proved beyond the tolerance (the
/// distance proved reached there: the tolerance understates); otherwise <see cref="FigureBasis.Measured"/>, the largest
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
    /// every knot span with every peak refined (decision 97001). Null for an edge with no 3D curve (a degenerated edge) or
    /// with no face among <paramref name="faces"/>. Hears the cancellation in force (<c>Cancellation.Use</c>) at every face
    /// and piece.
    /// </summary>
    /// <param name="edge">The edge.</param>
    /// <param name="faces">The faces it bounds.</param>
    /// <param name="budget">The most pieces the proof cuts one curve on a face into (<see cref="DefaultBudget"/>); past it
    /// the edge is measured.</param>
    /// <returns>The figure, or null.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="faces"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="budget"/> is under 1.</exception>
    public static EdgeFigure? Of(Edge edge, IEnumerable<Face> faces, int budget = DefaultBudget)
    {
        KernelArgumentNullException.ThrowIfNull(faces);
        if (budget < 1)
        {
            throw new KernelArgumentOutOfRangeException(nameof(budget), budget, "The budget is at least one piece.");
        }
        var list = faces.ToList();
        if (list.Count == 0 || edge.IsDefault)
        {
            return null;
        }

        EdgeDistance? proved = EdgeDistances.Prove(edge, list, budget);
        if (proved is null || proved.CurvesOnFaces == 0 && proved.Reason == "no face")
        {
            return null;
        }

        if (proved.Distance.Basis is FigureBasis.Proved or FigureBasis.AtLeast)
        {
            return new EdgeFigure(edge, proved.Distance, proved.Tolerance);
        }

        if (!Tool.SameParameter(edge))
        {
            return new EdgeFigure(edge, new Figure(proved.Tolerance, FigureBasis.Estimate), proved.Tolerance, proved.Reason);
        }

        return new EdgeFigure(edge, new Figure(Measured(edge, list), FigureBasis.Measured), proved.Tolerance, proved.Reason);
    }

    // The largest |C(t) − S(c(t))| over every curve on a face (a seam's two), measured on every knot span (decision 97001)
    private static double Measured(in Edge edge, List<Face> faces)
    {
        Curve3D? curve = Tool.Curve(edge, out double first, out double last);
        if (curve is null)
        {
            return 0;
        }

        var onCurve = new CurveAdaptor(curve, first, last);
        double largest = 0;
        foreach (Face face in faces)
        {
            Cancellation.ThrowIfRequested();
            Surface? surface = Tool.Surface(face);
            if (surface is null)
            {
                continue;
            }

            var onSurface = new SurfaceAdaptor(surface);
            bool closed = Tool.IsClosed(edge, face);
            for (int side = 0; side < (closed ? 2 : 1); side++)
            {
                Curve2D? pcurve = Tool.CurveOnSurface(side == 0 ? edge : edge.Reversed(), face, out double f2, out double l2);
                if (pcurve is null)
                {
                    return double.PositiveInfinity;
                }

                double measured = SameParameterDeviation.Of(onCurve, new CurveAdaptor2D(pcurve, f2, l2), onSurface, first, last);
                largest = Math.Max(largest, measured);
            }
        }

        return largest;
    }
}
