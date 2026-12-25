// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Numerics.Polynomials;
using Kerf.Geometry;

namespace Kerf.Engine.Approximation.Advanced;

// Kerf (decision 83001): the fit made again where OCCT's runs out of segments. OCCT cuts from the start of the range on, so
// the range left when the segments run out is one piece, however long: the finer the tolerance the more of the range that
// is, and the result is worse than a coarser tolerance's
internal partial class ApproxAFunction
{
    // A piece of the range: its curve as the approximation kept it, or its two halves
    private sealed class Piece(double first, double last, int since)
    {
        public readonly double First = first, Last = last;

        /// <summary>How many pieces the range was in when this one was made, and when it was cut (never: the largest int).</summary>
        public readonly int Since = since;
        public int Until = int.MaxValue;

        /// <summary>The largest of its errors, each over its tolerance: within them all where it is at most 1.</summary>
        public double Worst;

        public int Degree;
        public double[] Coefficients = [];
        public double[] MaxErrors = [];
        public double[] AverageErrors = [];
    }

    // The largest of the pieces' errors, each over its tolerance
    private static double WorstOf(int pieces, int totalNumSS, NCollection_Array1<double> errors, NCollection_Array1<double> tolerances)
    {
        double worst = 0;
        for (int i = 0; i < pieces * totalNumSS; i++)
        {
            double error = errors[i + 1] / tolerances[i % totalNumSS + 1];
            if (error > worst)
            {
                worst = error;
            }
        }
        return worst;
    }

    /// <summary>
    /// As <see cref="Approximation"/>, but always cutting the piece furthest past its tolerance, with room for
    /// <paramref name="maxSegments"/> pieces. A piece is cut where <see cref="Approximation"/> would cut it, so where every
    /// tolerance is met the pieces are the same; where one can't be, the errors left are the least any number of pieces
    /// reached, and never more than a looser tolerance gives that this many pieces meet.
    /// </summary>
    /// <remarks>
    /// Cutting stops short of <paramref name="maxSegments"/> where it gains nothing: where the worst error hasn't halved while
    /// the pieces became four times as many (at least four times <paramref name="settled"/>), which is the function's own
    /// noise. False where the function can't be evaluated, or jumps: a piece past its tolerance too short to cut, or
    /// cutting stops with the worst a hundred times shorter than the pieces' mean, and its error more than a millionth of the
    /// whole range's in one piece (less is rounding). The first
    /// approximation then stands: a guided sweep whose frame jumps, refused with it, was built 1.3 off without this rule.
    /// </remarks>
    private static bool WorstFirst(int totalDimension, int totalNumSS, NCollection_Array1<int> localDimension,
                                   double first, double last, EvaluatorFunction evaluator, Cutting cutTool,
                                   int continuityOrder, int numMaxCoeffs, int settled, int maxSegments,
                                   NCollection_Array1<double> tolerancesArray, int code_precis, out List<Piece> kept)
    {
        kept = [];
        Continuity continuity = continuityOrder switch { 0 => Continuity.C0, 1 => Continuity.C1, _ => Continuity.C2 };
        PLib.JacobiParameters(continuity, numMaxCoeffs - 1, code_precis, out int nbGaussPoints, out int workDegree);
        JacobiPolynomial jacobiBase = new(workDegree, continuity);
        SimpleApprox approx = new(totalDimension, totalNumSS, continuity, workDegree, nbGaussPoints, jacobiBase, evaluator);

        bool Fit(Piece piece)
        {
            approx.Perform(localDimension, tolerancesArray, piece.First, piece.Last, numMaxCoeffs - 1);
            if (!approx.IsDone)
            {
                return false;
            }

            piece.MaxErrors = new double[totalNumSS];
            piece.AverageErrors = new double[totalNumSS];
            piece.Worst = 0;
            for (int i = 0; i < totalNumSS; i++)
            {
                piece.MaxErrors[i] = approx.MaxError(i + 1);
                piece.AverageErrors[i] = approx.AverageError(i + 1);
                double worst = piece.MaxErrors[i] / tolerancesArray[i + 1];
                if (worst > piece.Worst)
                {
                    piece.Worst = worst;
                }
            }

            // As Approximation: at least the degree its constraints need, and here every piece is one of several
            int degree = piece.Degree = Math.Max(approx.Degree(), 2 * continuityOrder + 1);
            NCollection_Array1<double> coefficients = new(0, (degree + 1) * totalDimension - 1);
            jacobiBase.ToCoefficients(totalDimension, degree, approx.Coefficients().Array1(), coefficients);
            piece.Coefficients = coefficients.AsSpan(0).ToArray();
            return true;
        }

        Piece whole = new(first, last, 1);
        if (!Fit(whole))
        {
            return false;
        }

        // What is left of a jump however short the piece; rounding, on short pieces too, is far less of the whole's error
        bool Jumps(Piece piece) => piece.Worst > 1e-6 * whole.Worst;

        List<Piece> all = [whole];
        PriorityQueue<Piece, double> open = new();
        open.Enqueue(whole, -whole.Worst);
        // The least worst error reached, the number of pieces it was reached in, and the one cutting last halved
        int count = 1, best = 1, halvedAt = 1;
        double least = double.PositiveInfinity, halved = double.PositiveInfinity;
        while (open.TryPeek(out Piece? worst, out _))
        {
            if (worst.Worst < least)
            {
                least = worst.Worst;
                best = count;
            }
            if (worst.Worst < halved / 2)
            {
                halved = worst.Worst;
                halvedAt = count;
            }
            if (!(worst.Worst > 1))
            {
                break;
            }
            if (count >= maxSegments || count >= 4 * (long)Math.Max(halvedAt, settled))
            {
                // Noise is cut evenly; a piece far shorter than the rest that is still the worst has a jump in it, one of
                // several, which share the cuts, so that none is yet too short to cut
                if ((worst.Last - worst.First) * count < (last - first) / 100 && Jumps(worst))
                {
                    return false;
                }
                break;
            }

            open.Dequeue();
            if (!cutTool.Value(worst.First, worst.Last, out double middle))
            {
                // Too short to cut: the function jumps there, and no pieces follow a jump; or its rounding is reached
                if (Jumps(worst))
                {
                    return false;
                }
                break;
            }

            count++;
            worst.Until = count;
            foreach (Piece half in (ReadOnlySpan<Piece>)[new(worst.First, middle, count), new(middle, worst.Last, count)])
            {
                if (!Fit(half))
                {
                    return false;
                }
                all.Add(half);
                open.Enqueue(half, -half.Worst);
            }

            // Fitted again if it proves to be kept
            worst.Coefficients = [];
        }

        kept = [.. all.Where(piece => piece.Since <= best && best < piece.Until).OrderBy(static piece => piece.First)];
        return kept.All(piece => piece.Coefficients.Length > 0 || Fit(piece));
    }
}
