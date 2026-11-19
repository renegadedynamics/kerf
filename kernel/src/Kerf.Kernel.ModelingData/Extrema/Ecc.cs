// Port of: src/ModelingData/TKGeomBase/Extrema/Extrema_GGenExtCC.hxx
// Port of: src/ModelingData/TKGeomBase/Extrema/Extrema_ECC.hxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Measurement;
using Kerf.Engine.Numerics;
using Kerf.Geometry;
using System.Runtime.InteropServices;
using static Kerf.Engine.Extrema.GGenExtCC;
using static Kerf.Geometry.CurveKind;

namespace Kerf.Engine.Extrema;

/// <summary>
/// The minimal distances between two 3D curves, found by global optimisation (math_GlobOptMin on
/// <see cref="GlobOptFuncCcc2"/>) over the pairs of continuity intervals of the curves. When the minimum is
/// reached along a whole range (parallel curves), one solution is kept and <see cref="IsParallel"/> is true.
/// </summary>
/// <remarks>
/// The 3D instantiation of OCCT's template Extrema_GGenExtCC (Extrema_ECC). An algorithm object (decision 117): set
/// the curves, then <c>Perform</c>. Keeps references to the curves, as OCCT does. As in OCCT, <c>Perform</c> does not
/// clear the solutions of a previous <c>Perform</c> (occt-issues.md).
/// </remarks>
internal class Ecc
{
    private bool _isFindSingleSolution;
    private bool _parallel;
    private double _curveMinTol;
    private readonly math_Vector _lowBorder;
    private readonly math_Vector _uppBorder;
    private readonly NCollection_Sequence<double> _points1 = new();
    private readonly NCollection_Sequence<double> _points2 = new();
    private readonly CurveAdaptorBase?[] _c = new CurveAdaptorBase?[2];
    private bool _done;

    public Ecc()
    {
        _isFindSingleSolution = false;
        _parallel = false;
        _curveMinTol = global::Kerf.Engine.Foundation.Precision.PConfusion();
        _lowBorder = new math_Vector(1, 2);
        _uppBorder = new math_Vector(1, 2);
        _done = false;
        _c[0] = _c[1] = null;
    }

    /// <summary>The algorithm for the curves theC1 and theC2 on their whole ranges.</summary>
    public Ecc(CurveAdaptorBase c1, CurveAdaptorBase c2)
    {
        _isFindSingleSolution = false;
        _parallel = false;
        _curveMinTol = global::Kerf.Engine.Foundation.Precision.PConfusion();
        _lowBorder = new math_Vector(1, 2);
        _uppBorder = new math_Vector(1, 2);
        _done = false;
        _c[0] = c1;
        _c[1] = c2;
        _lowBorder[1] = c1.FirstParameter();
        _lowBorder[2] = c2.FirstParameter();
        _uppBorder[1] = c1.LastParameter();
        _uppBorder[2] = c2.LastParameter();
    }

    /// <summary>The algorithm for theC1 on [theUinf, theUsup] and theC2 on [theVinf, theVsup].</summary>
    public Ecc(CurveAdaptorBase c1, CurveAdaptorBase c2, double uinf, double usup, double vinf,
        double vsup)
    {
        _isFindSingleSolution = false;
        _parallel = false;
        _curveMinTol = global::Kerf.Engine.Foundation.Precision.PConfusion();
        _lowBorder = new math_Vector(1, 2);
        _uppBorder = new math_Vector(1, 2);
        _done = false;
        _c[0] = c1;
        _c[1] = c2;
        _lowBorder[1] = uinf;
        _lowBorder[2] = vinf;
        _uppBorder[1] = usup;
        _uppBorder[2] = vsup;
    }

    /// <summary>Sets the curves and their ranges.</summary>
    public void SetParams(CurveAdaptorBase c1, CurveAdaptorBase c2, double uinf, double usup,
        double vinf, double vsup)
    {
        _c[0] = c1;
        _c[1] = c2;
        _lowBorder[1] = uinf;
        _lowBorder[2] = vinf;
        _uppBorder[1] = usup;
        _uppBorder[2] = vsup;
    }

    /// <summary>Sets the parametric tolerance under which two solutions are the same.</summary>
    public void SetTolerance(double tol) => _curveMinTol = tol;

    /// <summary>Asks for one solution only (faster).</summary>
    public void SetSingleSolutionFlag(bool flag) => _isFindSingleSolution = flag;

    public bool GetSingleSolutionFlag() => _isFindSingleSolution;

    /// <summary>Asks for every place the minimum is reached: where the search's Lipschitz constant was under the curves'
    /// own bound, the places the minimum may be reached are bounded with it and each the search didn't reach is
    /// searched (Kerf, decision 33501; off by default, as OCCT).</summary>
    public bool CompleteSolutions { get; set; }

    /// <summary>Computes the minimal distances.</summary>
    public void Perform()
    {
        // a second Perform replaces the first one's solutions (OCCT appended to them: decision 1461)
        _points1.Clear();
        _points2.Clear();
        _done = false;
        _parallel = false;

        CurveAdaptorBase c1 = _c[0]!;
        CurveAdaptorBase c2 = _c[1]!;

        Span<int> nbInter = stackalloc int[2];
        Continuity continuity = global::Kerf.Geometry.Continuity.C2;
        nbInter[0] = c1.NbIntervals(continuity);
        nbInter[1] = c2.NbIntervals(continuity);

        if (nbInter[0] * nbInter[1] > 100)
        {
            continuity = global::Kerf.Geometry.Continuity.C1;
            nbInter[0] = c1.NbIntervals(continuity);
            nbInter[1] = c2.NbIntervals(continuity);
        }

        Span<double> l = stackalloc double[2];
        int indmax = -1, indmin = -1;
        const double mult = 20.0;
        if (!(global::Kerf.Engine.Foundation.Precision.IsInfinite(c1.FirstParameter()) || global::Kerf.Engine.Foundation.Precision.IsInfinite(c1.LastParameter())
              || global::Kerf.Engine.Foundation.Precision.IsInfinite(c2.FirstParameter()) || global::Kerf.Engine.Foundation.Precision.IsInfinite(c2.LastParameter())))
        {
            l[0] = AbscissaPoint.Length(c1);
            l[1] = AbscissaPoint.Length(c2);
            if (l[0] / nbInter[0] > mult * l[1] / nbInter[1])
            {
                indmax = 0;
                indmin = 1;
            }
            else if (l[1] / nbInter[1] > mult * l[0] / nbInter[0])
            {
                indmax = 1;
                indmin = 0;
            }
        }
        int nbIntOpt = 0;
        if (indmax >= 0)
        {
            nbIntOpt = RealToInt(l[indmax] * nbInter[indmin] / l[indmin] / (mult / 4.0)) + 1;
            if (nbIntOpt > 100 || nbIntOpt < nbInter[indmax])
            {
                indmax = -1;
            }
            else
            {
                if (nbIntOpt * nbInter[indmin] > 100)
                {
                    nbIntOpt = 100 / nbInter[indmin];
                    if (nbIntOpt < nbInter[indmax])
                    {
                        indmax = -1;
                    }
                }
            }
        }

        NCollection_HArray1<double> intervals1 = new(1, nbInter[0] + 1);
        NCollection_HArray1<double> intervals2 = new(1, nbInter[1] + 1);
        c1.Intervals(intervals1.ChangeArray1(), continuity);
        c2.Intervals(intervals2.ChangeArray1(), continuity);
        if (indmax >= 0)
        {
            if (indmax == 0)
            {
                Extrema_GGenExtCC_ChangeIntervals(ref intervals1, nbIntOpt);
                nbInter[0] = intervals1.Length() - 1;
            }
            else
            {
                Extrema_GGenExtCC_ChangeIntervals(ref intervals2, nbIntOpt);
                nbInter[1] = intervals2.Length() - 1;
            }
        }
        if (c1.IsClosed && nbInter[0] == 1)
        {
            Extrema_GGenExtCC_ChangeIntervals(ref intervals1, 3);
            nbInter[0] = intervals1.Length() - 1;
        }
        if (c2.IsClosed && nbInter[1] == 1)
        {
            Extrema_GGenExtCC_ChangeIntervals(ref intervals2, 3);
            nbInter[1] = intervals2.Length() - 1;
        }

        const double maxLC = 10000.0;
        double lc = 100.0;
        double maxDer1 = 1.0 / c1.Resolution(1.0);
        double maxDer2 = 1.0 / c2.Resolution(1.0);
        double maxDer = Max(maxDer1, maxDer2) * M_SQRT2;
        if (lc > maxDer)
        {
            lc = maxDer;
        }

        bool isConstLockedFlag = false;
        const double cr = 0.001;
        if (maxDer1 / maxDer < cr || maxDer2 / maxDer < cr)
        {
            isConstLockedFlag = true;
        }
        if (maxDer > maxLC)
        {
            lc = maxLC;
            isConstLockedFlag = true;
        }
        if (c1.GetType() == Line)
        {
            maxDer = 1.0 / c2.Resolution(1.0);
            if (lc > maxDer)
            {
                isConstLockedFlag = true;
                lc = maxDer;
            }
        }
        if (c2.GetType() == Line)
        {
            maxDer = 1.0 / c1.Resolution(1.0);
            if (lc > maxDer)
            {
                isConstLockedFlag = true;
                lc = maxDer;
            }
        }

        GlobOptFuncCcc2 func = new(c1, c2);
        if (lc < maxLC || maxDer > maxLC)
        {
            math_Vector t = new(1, 2), g = new(1, 2);
            double f0, maxG = 0.0;
            double t1, t2, dt1, dt2;
            int n1 = 21, n2 = 21, i1, i2;
            dt1 = (c1.LastParameter() - c1.FirstParameter()) / (n1 - 1);
            dt2 = (c2.LastParameter() - c2.FirstParameter()) / (n2 - 1);
            for (i1 = 1, t1 = c1.FirstParameter(); i1 <= n1; ++i1, t1 += dt1)
            {
                t[1] = t1;
                for (i2 = 1, t2 = c2.FirstParameter(); i2 <= n2; ++i2, t2 += dt2)
                {
                    t[2] = t2;
                    func.Values(t, out f0, g);
                    double mod = g[1] * g[1] + g[2] * g[2];
                    maxG = Max(maxG, mod);
                }
            }
            maxG = Math.Sqrt(maxG);
            if (maxG > maxDer)
            {
                lc = Min(maxG, maxLC);
                isConstLockedFlag = true;
            }
            if (maxG > 100.0 * maxLC)
            {
                lc = 100.0 * maxLC;
                isConstLockedFlag = true;
            }
            else if (maxG < 0.1 * maxDer)
            {
                isConstLockedFlag = true;
            }
        }
        GlobOptMin finder = new(func, _lowBorder, _uppBorder, lc);
        finder.SetLipConstState(isConstLockedFlag);
        finder.SetContinuity(continuity == global::Kerf.Geometry.Continuity.C2 ? 2 : 1);
        double discTol = 1.0e-2;
        double valueTol = 1.0e-2;
        double sameTol = _curveMinTol / (discTol);
        finder.SetTol(discTol, sameTol);
        finder.SetFunctionalMinimalValue(0.0);

        double cellSize = Max(Max(intervals1.Last() - intervals1.First(),
                                   intervals2.Last() - intervals2.First())
                                 * global::Kerf.Engine.Foundation.Precision.PConfusion() / (2.0 * M_SQRT2),
                               global::Kerf.Engine.Foundation.Precision.PConfusion());
        Extrema_GGenExtCC_PointsInspector inspector = new(cellSize);
        CellFilter<Extrema_GGenExtCC_PointsInspector, Xy, Xy> filter = new(cellSize);
        List<Xy> pnts = new();

        int i, j, k;
        math_Vector firstBorderInterval = new(1, 2);
        math_Vector secondBorderInterval = new(1, 2);
        double f = RealLast();
        double currF = RealLast();
        double leastC = RealLast();
        for (i = 1; i <= nbInter[0]; i++)
        {
            for (j = 1; j <= nbInter[1]; j++)
            {
                firstBorderInterval[1] = intervals1.Value(i);
                firstBorderInterval[2] = intervals2.Value(j);
                secondBorderInterval[1] = intervals1.Value(i + 1);
                secondBorderInterval[2] = intervals2.Value(j + 1);

                finder.SetLocalParams(firstBorderInterval, secondBorderInterval);
                finder.Perform(GetSingleSolutionFlag());
                leastC = Min(leastC, finder.LipschitzConstant);

                currF = finder.GetF();
                if (currF >= f + sameTol * valueTol)
                {
                    continue;
                }

                if (currF > f - sameTol * valueTol)
                {
                    if (currF < f)
                    {
                        f = currF;
                    }
                }
                else
                {
                    f = currF;
                    filter.Reset(cellSize);
                    pnts.Clear();
                }

                math_Vector sol = new(1, 2);
                for (k = 1; k <= finder.ExtremaCount; k++)
                {
                    finder.Points(k, sol);
                    Xy pnt2d = new(sol[1], sol[2]);

                    Xy xYmin = Extrema_GGenExtCC_PointsInspector.Shift(pnt2d, -cellSize);
                    Xy xYmax = Extrema_GGenExtCC_PointsInspector.Shift(pnt2d, cellSize);

                    inspector.ClearFind();
                    inspector.SetCurrent(pnt2d);
                    filter.Inspect(xYmin, xYmax, ref inspector);
                    if (!inspector.IsFind())
                    {
                        filter.Add(pnt2d, pnt2d);
                        pnts.Add(new Xy(sol[1], sol[2]));
                    }
                }
            }
        }

        List<Xy>? added = null;
        if (CompleteSolutions && !GetSingleSolutionFlag() && pnts.Count != 0)
        {
            added = Extrema_GGenExtCC_Complete(func, intervals1, intervals2, nbInter[0], nbInter[1], continuity,
                leastC, discTol, sameTol, sameTol * valueTol, cellSize, ref f, pnts);
        }

        int nbSol = pnts.Count;
        if (nbSol == 0)
        {
            _done = false;
            return;
        }

        _done = true;

        if (nbSol == 1)
        {
            Xy aSol = pnts[0];
            _points1.Append(aSol.X());
            _points2.Append(aSol.Y());
            AppendAdded(added);
            return;
        }

        CollectionsMarshal.AsSpan(pnts).Sort(Extrema_GGenExtCC_Compare);

        NCollection_List<int> solutions = new();

        bool bSaveSolution = true;
        bool bDirsCoinside = true;
        bool bDifferentSolutions = false;

        bool isParallel = true;
        double val = 0.0;
        math_Vector vec = new(1, 2, 0.0);

        for (int idx = 0; idx < nbSol - 1; idx++)
        {
            Xy current = pnts[idx];
            Xy next = pnts[idx + 1];

            vec[1] = (current.X() + next.X()) * 0.5;
            vec[2] = (current.Y() + next.Y()) * 0.5;

            func.Value(vec, out val);
            if (Math.Abs(val - f) < global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                if (bSaveSolution)
                {
                    solutions.Append(idx);
                    bSaveSolution = false;
                }
            }
            else
            {
                isParallel = false;
                solutions.Append(idx);
                bSaveSolution = true;
            }

            if (!bDifferentSolutions)
            {
                if (next.X() > current.X())
                {
                    if (next.Y() > current.Y())
                    {
                        bDifferentSolutions = true;
                        bDirsCoinside = true;
                    }
                    else if (next.Y() < current.Y())
                    {
                        bDifferentSolutions = true;
                        bDirsCoinside = false;
                    }
                }
            }
        }
        solutions.Append(nbSol - 1);

        if (!bDifferentSolutions)
        {
            isParallel = false;
        }

        if (isParallel)
        {
            ReadOnlySpan<double> aT1 = [_lowBorder[1], _uppBorder[1]];
            ReadOnlySpan<double> aT2 = [bDirsCoinside ? _lowBorder[2] : _uppBorder[2],
                                        bDirsCoinside ? _uppBorder[2] : _lowBorder[2]];

            CurvePointExtrema extPC1 = new(), extPC2 = new();
            extPC1.Initialize(c1, _lowBorder[1], _uppBorder[1]);
            extPC2.Initialize(c2, _lowBorder[2], _uppBorder[2]);

            for (int iT = 0; isParallel && (iT < 2); ++iT)
            {
                double dist1 = Extrema_GGenExtCC_ProjPOnC(c1.Value(aT1[iT]), extPC2);
                double dist2 = Extrema_GGenExtCC_ProjPOnC(c2.Value(aT2[iT]), extPC1);
                isParallel = (Math.Abs(Min(dist1, dist2) - f * f) < global::Kerf.Engine.Foundation.Precision.Confusion());
            }
        }

        if (isParallel)
        {
            Xy aSol = pnts[0];
            _points1.Append(aSol.X());
            _points2.Append(aSol.Y());
            _parallel = true;
        }
        else
        {
            NCollection_List<int>.Iterator itSol = new(solutions);
            for (; itSol.More(); itSol.Next())
            {
                Xy aSol = pnts[itSol.Value()];
                _points1.Append(aSol.X());
                _points2.Append(aSol.Y());
            }
            AppendAdded(added);
        }
    }

    // The solutions Extrema_GGenExtCC_Complete found apart from those kept, after them, so that those kept are first and
    // in their order (Kerf, decision 33501).
    private void AppendAdded(List<Xy>? added)
    {
        if (added is null)
        {
            return;
        }
        foreach (Xy aSol in added)
        {
            _points1.Append(aSol.X());
            _points2.Append(aSol.Y());
        }
    }

    // Kerf (unit 19L, decision 33501): math_GlobOptMin estimates its Lipschitz constant from 13 samples and, where the
    // estimate is under a tenth of the constant it was given, searches with a tenth of the estimate, under the
    // distance's true slope; its steps then pass over a second place the minimum is reached (OCCT #305: two offset
    // ellipse arcs crossing twice, one crossing found). Where the constant searched with is under the curves' own bound
    // L, the square root of the sum of their greatest squared speeds (sampled, with a margin), the parameter box is cut
    // into 64 by 64 cells, by halves, and a cell is dropped where the distance at its centre less L times its half
    // diagonal is over the minimum and the tolerance: no point of it can be at the minimum. The cells left, taken
    // together where they touch, are the places the minimum may be reached. One that holds a solution found is
    // accounted for; in each other one the minimum is looked for again, by Newton's method from its least cell and,
    // where that doesn't reach the minimum, by the search over its box with L, locked. A minimum found there at the
    // same value is returned where the distance halfway between it and each solution isn't the minimum (so a stretch
    // of parallel curves stays one), to be put after those found, which aren't moved; one lower by more than the
    // tolerance replaces them, in pnts, and nothing is returned.
    private List<Xy>? Extrema_GGenExtCC_Complete(GlobOptFuncCcc2 func, NCollection_HArray1<double> intervals1,
        NCollection_HArray1<double> intervals2, int nbInter1, int nbInter2, Continuity continuity, double leastC,
        double discTol, double sameTol, double valueTol, double cellSize, ref double f, List<Xy> pnts)
    {
        const double margin = 1.5;
        const double maxLC = 10000.0;
        double speed1 = margin * Math.Sqrt(Extrema_GGenExtCC_SquareMaxSpeed(_c[0]!, intervals1, nbInter1));
        double speed2 = margin * Math.Sqrt(Extrema_GGenExtCC_SquareMaxSpeed(_c[1]!, intervals2, nbInter2));
        double bound = Math.Sqrt(speed1 * speed1 + speed2 * speed2);
        if (!(leastC < bound))
        {
            return null;
        }
        bound = Min(bound, maxLC);

        // The cells left, by their index (i * nbCells + j), with the distance at their centres
        const int nbCells = 64;
        double u0 = _lowBorder[1], v0 = _lowBorder[2];
        double du = (_uppBorder[1] - u0) / nbCells, dv = (_uppBorder[2] - v0) / nbCells;
        double cellSpan = Min(speed1 * du + speed2 * dv, bound * Math.Sqrt(du * du + dv * dv));
        double best = f, level = f + valueTol;
        List<(int Cell, double Value)> left = new();
        math_Vector x = new(1, 2);
        void Cut(int i0, int j0, int size)
        {
            x[1] = u0 + (i0 + size * 0.5) * du;
            x[2] = v0 + (j0 + size * 0.5) * dv;
            func.Value(x, out double value);
            if (value - 0.5 * size * cellSpan > level)
            {
                return;
            }
            if (size == 1)
            {
                left.Add((i0 * nbCells + j0, value));
                return;
            }
            int half = size / 2;
            Cut(i0, j0, half);
            Cut(i0 + half, j0, half);
            Cut(i0, j0 + half, half);
            Cut(i0 + half, j0 + half, half);
        }
        Cut(0, 0, nbCells);
        left.Sort(static (a, b) => a.Cell.CompareTo(b.Cell));
        int IndexOf(int cell)
        {
            int lo = 0, hi = left.Count - 1;
            while (lo <= hi)
            {
                int m = (lo + hi) >> 1;
                int c = left[m].Cell;
                if (c == cell)
                {
                    return m;
                }
                if (c < cell)
                {
                    lo = m + 1;
                }
                else
                {
                    hi = m - 1;
                }
            }
            return -1;
        }
        int CellOf(double t, double t0, double dt) => Math.Clamp((int)Math.Floor((t - t0) / dt), 0, nbCells - 1);

        // The places: the cells left, taken together where they touch (sides or corners); those holding no solution
        // found, with their boxes and least cells
        List<(int IMin, int IMax, int JMin, int JMax, int Least)> places = new();
        bool[] seen = new bool[left.Count];
        Stack<int> toVisit = new();
        for (int start = 0; start < left.Count; start++)
        {
            if (seen[start])
            {
                continue;
            }
            seen[start] = true;
            bool isFound = false;
            int iMin = nbCells, iMax = -1, jMin = nbCells, jMax = -1, least = start;
            toVisit.Push(start);
            while (toVisit.Count != 0)
            {
                int at = toVisit.Pop();
                int cell = left[at].Cell;
                int ci = cell / nbCells, cj = cell % nbCells;
                foreach (Xy p in pnts)
                {
                    isFound |= CellOf(p.X(), u0, du) == ci && CellOf(p.Y(), v0, dv) == cj;
                }
                if (left[at].Value < left[least].Value)
                {
                    least = at;
                }
                iMin = Math.Min(iMin, ci);
                iMax = Math.Max(iMax, ci);
                jMin = Math.Min(jMin, cj);
                jMax = Math.Max(jMax, cj);
                for (int ni = Math.Max(ci - 1, 0); ni <= Math.Min(ci + 1, nbCells - 1); ni++)
                {
                    for (int nj = Math.Max(cj - 1, 0); nj <= Math.Min(cj + 1, nbCells - 1); nj++)
                    {
                        int next = IndexOf(ni * nbCells + nj);
                        if (next >= 0 && !seen[next])
                        {
                            seen[next] = true;
                            toVisit.Push(next);
                        }
                    }
                }
            }
            if (!isFound)
            {
                places.Add((iMin, iMax, jMin, jMax, left[least].Cell));
            }
        }
        if (places.Count == 0)
        {
            return null;
        }

        // The minimum looked for in each place not accounted for, over its box and a cell around it
        List<Xy> added = new();
        bool isLower = false;
        math_Vector low = new(1, 2), upp = new(1, 2), sol = new(1, 2), mid = new(1, 2);
        math_Vector boxLow = new(1, 2), boxUpp = new(1, 2);

        // A minimum found in a place: kept if apart from each solution, or in place of them if lower
        void Keep(double value, math_Vector point)
        {
            if (value <= level - 2.0 * valueTol)
            {
                // Lower than what was found: those found aren't the minimum
                best = value;
                level = value + valueTol;
                isLower = true;
                pnts.Clear();
                added.Clear();
            }
            List<Xy> kept = isLower ? pnts : added;
            foreach (Xy p in isLower ? pnts : pnts.Concat(added))
            {
                if (Math.Abs(p.X() - point[1]) <= cellSize && Math.Abs(p.Y() - point[2]) <= cellSize)
                {
                    return;
                }
                mid[1] = (p.X() + point[1]) * 0.5;
                mid[2] = (p.Y() + point[2]) * 0.5;
                func.Value(mid, out double val);
                if (Math.Abs(val - best) < global::Kerf.Engine.Foundation.Precision.Confusion())
                {
                    return;
                }
            }
            kept.Add(new Xy(point[1], point[2]));
        }

        // A point a local search reached, kept if it is at the minimum and in the box
        bool IsLocalMinimum(math_Vector point)
        {
            if (point[1] < boxLow[1] || point[1] > boxUpp[1] || point[2] < boxLow[2] || point[2] > boxUpp[2]
                || !func.Value(point, out double value) || value >= level)
            {
                return false;
            }
            Keep(value, point);
            return true;
        }

        NewtonMinimum? newton = null;
        foreach ((int iMin, int iMax, int jMin, int jMax, int leastCell) in places)
        {
            boxLow[1] = Max(u0 + (iMin - 1) * du, _lowBorder[1]);
            boxUpp[1] = Min(u0 + (iMax + 2) * du, _uppBorder[1]);
            boxLow[2] = Max(v0 + (jMin - 1) * dv, _lowBorder[2]);
            boxUpp[2] = Min(v0 + (jMax + 2) * dv, _uppBorder[2]);

            // Newton's method from the least cell, then BFGS, as math_GlobOptMin's local search; the search over the box
            // where neither reaches the minimum
            x[1] = u0 + (leastCell / nbCells + 0.5) * du;
            x[2] = v0 + (leastCell % nbCells + 0.5) * dv;
            newton ??= new NewtonMinimum(func);
            newton.Reset();
            newton.SetBoundary(boxLow, boxUpp);
            newton.Perform(func, x);
            if (newton.IsDone)
            {
                newton.Location(sol);
                if (IsLocalMinimum(sol))
                {
                    continue;
                }
            }
            Bfgs bfgs = new(2);
            bfgs.SetBoundary(boxLow, boxUpp);
            bfgs.Perform(func, x);
            if (bfgs.IsDone)
            {
                bfgs.Location(sol);
                if (IsLocalMinimum(sol))
                {
                    continue;
                }
            }

            GlobOptMin finder = new(func, boxLow, boxUpp, bound);
            finder.SetLipConstState(true);
            finder.SetContinuity(continuity == global::Kerf.Geometry.Continuity.C2 ? 2 : 1);
            finder.SetTol(discTol, sameTol);
            finder.SetFunctionalMinimalValue(0.0);
            for (int i = 1; i <= nbInter1; i++)
            {
                low[1] = Max(intervals1.Value(i), boxLow[1]);
                upp[1] = Min(intervals1.Value(i + 1), boxUpp[1]);
                if (low[1] >= upp[1])
                {
                    continue;
                }
                for (int j = 1; j <= nbInter2; j++)
                {
                    low[2] = Max(intervals2.Value(j), boxLow[2]);
                    upp[2] = Min(intervals2.Value(j + 1), boxUpp[2]);
                    if (low[2] >= upp[2])
                    {
                        continue;
                    }
                    finder.SetLocalParams(low, upp);
                    finder.Perform(false);
                }
            }

            double placeF = finder.GetF();
            if (placeF >= level)
            {
                // Where no search reaches the minimum and the least cell's centre is at it, that point is the place's
                sol[1] = u0 + (leastCell / nbCells + 0.5) * du;
                sol[2] = v0 + (leastCell % nbCells + 0.5) * dv;
                if (func.Value(sol, out double centre) && centre < level)
                {
                    Keep(centre, sol);
                }
                continue;
            }
            for (int k = 1; k <= finder.ExtremaCount; k++)
            {
                finder.Points(k, sol);
                Keep(placeF, sol);
            }
        }
        if (isLower)
        {
            f = best;
        }
        return isLower ? null : added;
    }

    // The greatest squared speed of the curve, sampled at 17 points of each interval.
    private static double Extrema_GGenExtCC_SquareMaxSpeed(CurveAdaptorBase c, NCollection_HArray1<double> intervals,
        int nbInter)
    {
        const int nbSamples = 16;
        double max = 0.0;
        for (int i = 1; i <= nbInter; i++)
        {
            double t0 = intervals.Value(i), dt = (intervals.Value(i + 1) - t0) / nbSamples;
            for (int k = 0; k <= nbSamples; k++)
            {
                c.D1(t0 + k * dt, out _, out Vector3D d1);
                max = Max(max, d1.SquareMagnitude);
            }
        }
        return max;
    }

    /// <summary>True if the distances are found.</summary>
    public bool IsDone => _done;

    /// <summary>True if the curves are parallel (the minimum is reached along a range; one solution is kept).</summary>
    /// <exception cref="NotDoneException">The computation failed.</exception>
    public bool IsParallel
    {
        get
        {
            if (!IsDone)
            {
                throw new NotDoneException();
            }
            return _parallel;
        }
    }

    /// <summary>The number of extremum distances.</summary>
    /// <exception cref="NotDoneException">The computation failed.</exception>
    public int ExtCount
    {
        get
        {
            if (!IsDone)
            {
                throw new NotDoneException();
            }
            return _points1.Length();
        }
    }

    /// <summary>The Nth square distance.</summary>
    /// <exception cref="OutOfRangeException">theN is not in 1..NbExt().</exception>
    public double SquareDistance(int n = 1)
    {
        if (n < 1 || n > ExtCount)
        {
            throw new OutOfRangeException();
        }

        return CurveTool.Value(_c[0]!, _points1[n])
            .SquareDistanceTo(CurveTool.Value(_c[1]!, _points2[n]));
    }

    /// <summary>The points of the Nth extremum, on the first and on the second curve.</summary>
    /// <exception cref="OutOfRangeException">theN is not in 1..NbExt().</exception>
    public void Points(int n, out POnCurv p1, out POnCurv p2)
    {
        if (n < 1 || n > ExtCount)
        {
            throw new OutOfRangeException();
        }

        p1 = new POnCurv(_points1[n], CurveTool.Value(_c[0]!, _points1[n]));
        p2 = new POnCurv(_points2[n], CurveTool.Value(_c[1]!, _points2[n]));
    }
}
