// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Approximation;

/// <summary>
/// How far an edge's 3D curve lies from its faces at the same parameter, the distance its tolerance claims (decision
/// 98302): the figure the assurance layer reads for the edge.
/// </summary>
/// <param name="Edge">The edge.</param>
/// <param name="Distance">The largest |C(t) − S(c(t))| over the edge's curves on its faces: <see cref="FigureBasis.Proved"/>
/// at the proved bound where every curve on a face was proved within the edge's tolerance (decision 98301);
/// <see cref="FigureBasis.AtLeast"/> at the distance proved reached where a point was proved beyond the tolerance (the
/// tolerance understates); otherwise the tolerance itself, <see cref="FigureBasis.Measured"/>, as the operation that made
/// the edge measured it, raised by its rounding (<see cref="Figure.Measured"/>, decision 98701).</param>
/// <param name="Tolerance">The edge's stated tolerance.</param>
/// <param name="Verdict">The weakest of the curves on faces' verdicts: Refuted over Unsupported over Unproved over Proved.</param>
/// <param name="CurvesOnFaces">How many curves on faces were checked (a seam counts twice).</param>
/// <param name="Pieces">The pieces modelled over all of them.</param>
/// <param name="Reason">Why not proved, or null.</param>
/// <param name="Witness">The largest distance proved reached at a point (a lower bound on the largest), 0 where none was
/// evaluated.</param>
internal sealed record EdgeDistance(Edge Edge, Figure Distance, double Tolerance, CurveOnSurfaceVerdict Verdict,
                                    int CurvesOnFaces, int Pieces, string? Reason, double Witness);

/// <summary>Proves edges' distances from their faces (decision 98302), computed only when asked.</summary>
internal static class EdgeDistances
{
    // The largest coordinate magnitude of the placed curve's points at its ends and middle; 0 where it can't be evaluated
    internal static double Magnitude(Curve3D curve, in Placement placement, double first, double last)
    {
        double most = 0;
        foreach (double t in new[] { first, 0.5 * (first + last), last })
        {
            try
            {
                Point3D p = curve.Value(t);
                if (!placement.IsIdentity)
                {
                    p = p.Transformed(placement.Transform);
                }

                most = Math.Max(most, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
            }
            catch (Exception caught) when (Refusal.IsFailure(caught))
            {
            }
        }

        return double.IsFinite(most) ? most : 0;
    }

    /// <summary>
    /// The edge's distance from each of <paramref name="faces"/> (the faces it bounds), proved against its tolerance
    /// where it can be (<see cref="CurveOnSurfaceProof"/>); null for an edge without a 3D curve (a degenerated edge).
    /// </summary>
    public static EdgeDistance? Prove(in Edge edge, IEnumerable<Face> faces, int budget = CurveOnSurfaceProof.DefaultBudget)
    {
        if (Tool.Degenerated(edge))
        {
            return null;
        }

        Curve3D? curve = Tool.Curve(edge, out Placement curvePlacement, out double first, out double last);
        if (curve is null)
        {
            return null;
        }

        double tolerance = Tool.Tolerance(edge);
        // The tolerance as the operation that made the edge measured it, raised by its rounding (decision 98701): the
        // edge's points' magnitude, at its ends and middle
        var measured = Figure.Measured(tolerance, Magnitude(curve, curvePlacement, first, last));
        if (!Tool.SameParameter(edge))
        {
            return new EdgeDistance(edge, measured, tolerance, CurveOnSurfaceVerdict.Unproved, 0, 0, "not same parameter", 0);
        }

        double bound = 0, witness = 0;
        int count = 0, pieces = 0;
        CurveOnSurfaceVerdict verdict = CurveOnSurfaceVerdict.Proved;
        string? reason = null;
        foreach (Face face in faces)
        {
            Cancellation.ThrowIfRequested();
            Surface? surface = Tool.Surface(face, out Placement surfacePlacement);
            if (surface is null)
            {
                continue;
            }

            bool closed = Tool.IsClosed(edge, face);
            for (int side = 0; side < (closed ? 2 : 1); side++)
            {
                Edge oriented = side == 0 ? edge : edge.Reversed();
                Curve2D? onSurface = Tool.CurveOnSurface(oriented, face, out _, out _);
                count++;
                CurveOnSurfaceBound result = onSurface is null
                    ? new CurveOnSurfaceBound(CurveOnSurfaceVerdict.Unsupported, double.PositiveInfinity, 0, first, 0, "no curve on a face")
                    : CurveOnSurfaceProof.Of(curve, curvePlacement, onSurface, surface, surfacePlacement, first, last, tolerance, budget);
                pieces += result.Pieces;
                witness = Math.Max(witness, result.Witness);
                if (result.Verdict == CurveOnSurfaceVerdict.Proved)
                {
                    bound = Math.Max(bound, result.Bound);
                }
                else if (Weaker(result.Verdict, verdict))
                {
                    verdict = result.Verdict;
                    reason = result.Reason;
                }

                if (verdict == CurveOnSurfaceVerdict.Refuted)
                {
                    break;
                }
            }

            if (verdict == CurveOnSurfaceVerdict.Refuted)
            {
                break;
            }
        }

        // Proof: CurveOnSurfaceProof.Of (Taylor models of |C(t) − S(c(t))| on every curve on a face, their rounding bounded:
        // decisions 98301 and 3207)
        Figure distance = verdict switch
        {
            CurveOnSurfaceVerdict.Proved when count > 0 => new Figure(bound, FigureBasis.Proved),
            CurveOnSurfaceVerdict.Refuted => new Figure(witness, FigureBasis.AtLeast),
            _ => measured,
        };
        if (count == 0)
        {
            verdict = CurveOnSurfaceVerdict.Unsupported;
            reason = "no face";
        }

        return new EdgeDistance(edge, distance, tolerance, verdict, count, pieces, reason, witness);
    }

    // Refuted over Unsupported over Unproved over Proved
    private static bool Weaker(CurveOnSurfaceVerdict candidate, CurveOnSurfaceVerdict current) =>
        Rank(candidate) > Rank(current);

    private static int Rank(CurveOnSurfaceVerdict verdict) => verdict switch
    {
        CurveOnSurfaceVerdict.Proved => 0,
        CurveOnSurfaceVerdict.Unproved => 1,
        CurveOnSurfaceVerdict.Unsupported => 2,
        _ => 3,
    };
}
