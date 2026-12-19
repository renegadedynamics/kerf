// Port of: src/ModelingData/TKGeomBase/Extrema/Extrema_GenExtCS.hxx
// Port of: src/ModelingData/TKGeomBase/Extrema/Extrema_GenExtCS.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1995-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Evaluation.Grid;
using Kerf.Engine.Numerics;
using Kerf.Geometry;
using static Kerf.Geometry.CurveKind;
using static Kerf.Geometry.SurfaceKind;

namespace Kerf.Engine.Extrema;

/// <summary>
/// The extrema of the distance between a curve and a surface in the general case: a global minimum search by
/// particle swarm optimisation (math_PSO) over sampled points, over (t, u, v), over (u, v) for a conic or over t for
/// a quadric, refined by math_FunctionSetRoot on <see cref="FuncExtCS"/>.
/// </summary>
/// <remarks>
/// The surface (set by <see cref="Initialize(SurfaceAdaptorBase, int, int, double)"/>) and the curve (given to
/// <see cref="Perform(CurveAdaptorBase, int, double)"/>) are kept by reference, as OCCT keeps them: they must outlive
/// the algorithm. Infinite ranges are bounded at 1e10 (23 on hyperbolas and surfaces built on them).
/// </remarks>
internal class GenExtCS
{
    private const double MaxParamVal = 1.0e+10;
    private const double ABorderDivisor = 1.0e+4;
    private const double HyperbolaLimit = 23.0; // ln(MaxParamVal)

    private bool _done;
    private double _mytmin;
    private double _mytsup;
    private double _myumin;
    private double _myusup;
    private double _myvmin;
    private double _myvsup;
    private int _mytsample;
    private int _myusample;
    private int _myvsample;
    private double _mytol1;
    private double _mytol2;
    private readonly FuncExtCS _f = new();
    private SurfaceAdaptorBase? _s;
    private NCollection_HArray2<Point3D>? _surfPnts;

    private static bool IsQuadric(SurfaceKind sType)
    {
        if (sType == Plane)
        {
            return true;
        }
        if (sType == SurfaceKind.Cylinder)
        {
            return true;
        }
        if (sType == SurfaceKind.Cone)
        {
            return true;
        }
        if (sType == SurfaceKind.Sphere)
        {
            return true;
        }
        if (sType == SurfaceKind.Torus)
        {
            return true;
        }
        return false;
    }

    private static bool IsConic(CurveKind cType)
    {
        if (cType == Line)
        {
            return true;
        }
        if (cType == Circle)
        {
            return true;
        }
        if (cType == Ellipse)
        {
            return true;
        }
        if (cType == Hyperbola)
        {
            return true;
        }
        if (cType == Parabola)
        {
            return true;
        }
        return false;
    }

    // restrict maximal parameter on hyperbola to avoid FPE
    private static double GetCurvMaxParamVal(CurveAdaptorBase c)
    {
        if (c.GetType() == Hyperbola)
        {
            return HyperbolaLimit;
        }
        if (c.GetType() == OffsetCurve)
        {
            Curve3D bc = c.OffsetCurve().BasisCurve;
            TrimmedCurve3D? tc = bc as TrimmedCurve3D;
            if (tc is not null)
            {
                bc = tc.BasisCurve;
            }
            if (bc is HyperbolaCurve3D)
            {
                return HyperbolaLimit;
            }
        }
        return MaxParamVal;
    }

    // restrict maximal parameter on surfaces based on hyperbola to avoid FPE
    private static void GetSurfMaxParamVals(SurfaceAdaptorBase s, out double umax, out double vmax)
    {
        umax = vmax = MaxParamVal;

        if (s.GetType() == SurfaceOfExtrusion)
        {
            umax = GetCurvMaxParamVal(s.BasisCurve());
        }
        else if (s.GetType() == SurfaceOfRevolution)
        {
            vmax = GetCurvMaxParamVal(s.BasisCurve());
        }
        else if (s.GetType() == SurfaceKind.OffsetSurface)
        {
            GetSurfMaxParamVals(s.BasisSurface(), out umax, out vmax);
        }
    }

    /// <summary>An empty algorithm.</summary>
    public GenExtCS()
    {
        _done = false;
        _mytmin = 0.0;
        _mytsup = 0.0;
        _myumin = 0.0;
        _myusup = 0.0;
        _myvmin = 0.0;
        _myvsup = 0.0;
        _mytsample = 0;
        _myusample = 0;
        _myvsample = 0;
        _mytol1 = 0.0;
        _mytol2 = 0.0;
        _s = null;
    }

    /// <summary>
    /// Computes all the extrema between C and S over their whole ranges. NbU and NbV sample the surface, NbT the
    /// curve, to locate the starting points.
    /// </summary>
    public GenExtCS(CurveAdaptorBase c, SurfaceAdaptorBase s, int nbT, int nbU, int nbV, double tol1, double tol2)
    {
        Initialize(s, nbU, nbV, tol2);
        Perform(c, nbT, tol1);
    }

    /// <summary>Computes all the extrema between C on [tmin, tsup] and S on [Umin, Usup] x [Vmin, Vsup].</summary>
    public GenExtCS(CurveAdaptorBase c, SurfaceAdaptorBase s, int nbT, int nbU, int nbV, double tmin,
        double tsup, double umin, double usup, double vmin, double vsup, double tol1, double tol2)
    {
        Initialize(s, nbU, nbV, umin, usup, vmin, vsup, tol2);
        Perform(c, nbT, tmin, tsup, tol1);
    }

    /// <summary>Sets the surface over its whole range and samples it.</summary>
    public void Initialize(SurfaceAdaptorBase s, int nbU, int nbV, double tol2)
    {
        _myumin = s.FirstUParameter();
        _myusup = s.LastUParameter();
        _myvmin = s.FirstVParameter();
        _myvsup = s.LastVParameter();
        Initialize(s, nbU, nbV, _myumin, _myusup, _myvmin, _myvsup, tol2);
    }

    /// <summary>Sets the surface over [Umin, Usup] x [Vmin, Vsup] and samples it.</summary>
    public void Initialize(SurfaceAdaptorBase s, int nbU, int nbV, double umin, double usup, double vmin, double vsup,
        double tol2)
    {
        _s = s;
        _myusample = nbU;
        _myvsample = nbV;
        _myumin = umin;
        _myusup = usup;
        _myvmin = vmin;
        _myvsup = vsup;
        _mytol2 = tol2;

        GetSurfMaxParamVals(_s, out double umaxpar, out double vmaxpar);

        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(_myusup))
        {
            _myusup = umaxpar;
        }
        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(_myumin))
        {
            _myumin = -umaxpar;
        }
        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(_myvsup))
        {
            _myvsup = vmaxpar;
        }
        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(_myvmin))
        {
            _myvmin = -vmaxpar;
        }

        double du = (_myusup - _myumin) / ABorderDivisor;
        double dv = (_myvsup - _myvmin) / ABorderDivisor;
        double minU = _myumin + du;
        double minV = _myvmin + dv;
        double maxU = _myusup - du;
        double maxV = _myvsup - dv;

        double stepSU = (maxU - minU) / _myusample;
        double stepSV = (maxV - minV) / _myvsample;

        _surfPnts = new NCollection_HArray2<Point3D>(0, _myusample, 0, _myvsample);

        // Build UV parameter arrays for batch evaluation
        NCollection_Array1<double> uParams = new(0, _myusample);
        NCollection_Array1<double> vParams = new(0, _myvsample);

        double su = minU;
        for (int sui = 0; sui <= _myusample; sui++, su += stepSU)
        {
            uParams.SetValue(sui, su);
        }
        double sv = minV;
        for (int svi = 0; svi <= _myvsample; svi++, sv += stepSV)
        {
            vParams.SetValue(svi, sv);
        }

        // Use batch grid evaluation for optimized surface point computation
        SurfaceGrid evaluator = new(_s);

        // Kerf (decision 2681): an empty grid, where a point can't be evaluated, is an undefined value, not an index past it
        NCollection_Array2<Point3D> grid = GridEvaluated.Checked(evaluator.EvaluateGrid(uParams, vParams));

        // aGrid is 1-based, mySurfPnts is 0-based - adjust indexing
        for (int sui = 0; sui <= _myusample; sui++)
        {
            for (int svi = 0; svi <= _myvsample; svi++)
            {
                _surfPnts.ChangeValue(sui, svi) = grid.Value(sui + 1, svi + 1);
            }
        }
    }

    /// <summary>Computes the extrema with C over its whole range (the surface must have been initialised).</summary>
    public void Perform(CurveAdaptorBase c, int nbT, double tol1)
    {
        _mytmin = c.FirstParameter();
        _mytsup = c.LastParameter();
        Perform(c, nbT, _mytmin, _mytsup, tol1);
    }

    /// <summary>Computes the extrema with C over [tmin, tsup] (the surface must have been initialised).</summary>
    public void Perform(CurveAdaptorBase c, int nbT, double tmin, double tsup, double tol1)
    {
        _done = false;
        if (_s is null)
        {
            throw new NotDoneException("Extrema_GenExtCS: the surface is not initialized");
        }
        _f.Initialize(c, _s);
        _mytmin = tmin;
        _mytsup = tsup;
        _mytol1 = tol1;
        _mytsample = nbT;
        // Modification by lvt to trim the surface not to infinity but to +/- 10000

        double trimusup = _myusup, trimumin = _myumin, trimvsup = _myvsup, trimvmin = _myvmin;
        double cMaxVal = GetCurvMaxParamVal(c);
        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(_mytsup))
        {
            _mytsup = cMaxVal;
        }
        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(_mytmin))
        {
            _mytmin = -cMaxVal;
        }
        //
        int nbVar = 3;
        SurfaceKind sType = _s.GetType();
        if (IsQuadric(sType))
        {
            nbVar = 1;
        }
        else
        {
            CurveKind cType = c.GetType();
            if (IsConic(cType))
            {
                nbVar = 2;
            }
        }

        math_Vector Tol = new(1, 3), tuv = new(1, 3), tuVinf = new(1, 3), tuVsup = new(1, 3);
        //
        Tol[1] = _mytol1;
        Tol[2] = _mytol2;
        Tol[3] = _mytol2;
        //
        // Number of particles used in PSO algorithm (particle swarm optimization).
        const int nbParticles = 48;

        int nbIntC = 1;
        if (c.IsClosed || c.IsPeriodic)
        {
            double period = c.Period();
            if (c.LastParameter() - c.FirstParameter() > 2.0 * period / 3.0)
            {
                nbIntC = 2;
            }
        }

        int anInt;
        AddedCount = 0;
        List<(double T, double U, double V)> starts = new(nbIntC);
        double dT = (_mytsup - _mytmin) / nbIntC;
        for (anInt = 1; anInt <= nbIntC; anInt++)
        {
            tuVinf[1] = _mytmin + (anInt - 1) * dT;
            tuVinf[2] = trimumin;
            tuVinf[3] = trimvmin;
            //
            tuVsup[1] = tuVinf[1] + dT; // mytsup;
            tuVsup[2] = trimusup;
            tuVsup[3] = trimvsup;
            //
            if (nbVar == 3)
            {
                GlobMinGenCS(c, nbParticles, tuVinf, tuVsup, tuv, starts);
            }
            else if (nbVar == 2)
            {
                GlobMinConicS(c, nbParticles, tuVinf, tuVsup, tuv);
            }
            else
            {
                GlobMinCQuadric(c, nbParticles, tuVinf, tuVsup, tuv);
            }

            // Kerf (decision 96201): the swarm's minimum, which the root search below may leave for a further point
            starts.Add((tuv[1], tuv[2], tuv[3]));

            // Find min approximation
            FunctionSetRoot a = new(_f, Tol);
            a.Perform(_f, tuv, tuVinf, tuVsup);
        }
        if (nbIntC > 1 && _f.ExtCount > 1)
        {
            // Try to remove "false" extrema caused by dividing curve interval
            NCollection_Sequence<double> sqDists = _f.SquareDistances();
            NCollection_Sequence<POnCurv> pntsOnCrv = _f.PointsOnCurve();
            NCollection_Sequence<POnSurf> pntsOnSurf = _f.PointsOnSurf();
            NCollection_Sequence<double> sqDists1 = new(sqDists);
            NCollection_Sequence<POnCurv> pntsOnCrv1 = new(pntsOnCrv);
            NCollection_Sequence<POnSurf> pntsOnSurf1 = new(pntsOnSurf);

            double minDist = sqDists[1];
            int i;
            for (i = 2; i <= sqDists.Length(); ++i)
            {
                double dist = sqDists[i];
                if (dist < minDist)
                {
                    minDist = dist;
                }
            }
            sqDists.Clear();
            pntsOnCrv.Clear();
            pntsOnSurf.Clear();
            double tol = global::Kerf.Engine.Foundation.Precision.SquareConfusion();
            for (i = 1; i <= sqDists1.Length(); ++i)
            {
                double dist = sqDists1[i];
                if (Math.Abs(dist - minDist) <= tol)
                {
                    sqDists.Append(dist);
                    pntsOnCrv.Append(pntsOnCrv1[i]);
                    pntsOnSurf.Append(pntsOnSurf1[i]);
                }
            }
        }
        _done = true;
        RecoverNearest(c, starts);
    }

    private void GlobMinGenCS(CurveAdaptorBase c, int nbParticles, math_Vector tuVinf, math_Vector tuVsup,
        math_Vector tuv, List<(double T, double U, double V)> starts)
    {
        PsoParticlesPool particles = new(nbParticles, 3);

        math_Vector minTUV = new(1, 3);
        minTUV.Initialized(tuVinf + (tuVsup - tuVinf) / ABorderDivisor);

        math_Vector maxTUV = new(1, 3);
        maxTUV.Initialized(tuVsup - (tuVsup - tuVinf) / ABorderDivisor);

        double stepCU = (maxTUV[1] - minTUV[1]) / _mytsample;
        double stepSU = (maxTUV[2] - minTUV[2]) / _myusample;
        double stepSV = (maxTUV[3] - minTUV[3]) / _myvsample;

        // Correct number of curve samples in case of low resolution
        int newCsample = _mytsample;
        double scaleFactor = 5.0;
        double resolutionCU = stepCU / c.Resolution(1.0);

        double minResolution = scaleFactor
                                * Min(resolutionCU,
                                    Min(stepSU / _s!.UResolution(1.0), stepSV / _s.VResolution(1.0)));

        if (minResolution > Epsilon(1.0))
        {
            if (resolutionCU > minResolution)
            {
                const int maxNbNodes = 50;

                newCsample = Min(maxNbNodes, RealToInt(_mytsample * resolutionCU / minResolution));

                stepCU = (maxTUV[1] - minTUV[1]) / newCsample;
            }
        }

        // Pre-compute curve sample points.
        NCollection_Array1<Point3D> curvPnts = new(0, newCsample);

        double cu1 = minTUV[1];
        for (int cui = 0; cui <= newCsample; cui++, cu1 += stepCU)
        {
            curvPnts.SetValue(cui, c.Value(cu1));
        }

        // Kerf (decision 96201): each curve sample's nearest surface sample, for RecoverNearest's starts
        Span<(double D, double U, double V)> nearestOfSample = newCsample < 256
            ? stackalloc (double, double, double)[newCsample + 1]
            : new (double, double, double)[newCsample + 1];
        nearestOfSample.Fill((double.PositiveInfinity, 0, 0));

        Particle particle = particles.GetWorstParticle();
        // Select specified number of particles from pre-computed set of samples
        double su = minTUV[2];
        for (int sui = 0; sui <= _myusample; sui++, su += stepSU)
        {
            double sv = minTUV[3];
            for (int svi = 0; svi <= _myvsample; svi++, sv += stepSV)
            {
                double cu2 = minTUV[1];
                for (int cui = 0; cui <= newCsample; cui++, cu2 += stepCU)
                {
                    double sqDist = _surfPnts!.Value(sui, svi).DistanceSquaredTo(curvPnts.Value(cui));
                    if (sqDist < nearestOfSample[cui].D)
                    {
                        nearestOfSample[cui] = (sqDist, su, sv);
                    }

                    if (sqDist < particle.Distance)
                    {
                        particle.Position[0] = cu2;
                        particle.Position[1] = su;
                        particle.Position[2] = sv;

                        particle.BestPosition[0] = cu2;
                        particle.BestPosition[1] = su;
                        particle.BestPosition[2] = sv;

                        particle.Distance = sqDist;
                        particle.BestDistance = sqDist;

                        particle = particles.GetWorstParticle();
                    }
                }
            }
        }

        // Kerf (decision 96201): the curve samples nearer the surface's samples than their neighbours along the curve: each
        // a start of RecoverNearest's descent (the swarm follows one basin; a crossing the swarm leaves is in another)
        for (int cui = 0; cui <= newCsample; cui++)
        {
            double d = nearestOfSample[cui].D;
            if ((cui > 0 && nearestOfSample[cui - 1].D < d) || (cui < newCsample && nearestOfSample[cui + 1].D < d))
            {
                continue;
            }
            starts.Add((minTUV[1] + cui * stepCU, nearestOfSample[cui].U, nearestOfSample[cui].V));
        }

        math_Vector step = new(1, 3);
        step[1] = stepCU;
        step[2] = stepSU;
        step[3] = stepSV;

        // Find min approximation
        GlobOptFuncCS func = new(c, _s);
        Pso pso = new(func, tuVinf, tuVsup, step);
        pso.Perform(particles, nbParticles, out _, tuv);
    }

    private void GlobMinConicS(CurveAdaptorBase c, int nbParticles, math_Vector tuVinf, math_Vector tuVsup,
        math_Vector tuv)
    {
        int nbVar = 2;
        math_Vector uVinf = new(1, nbVar), uVsup = new(1, nbVar), uv = new(1, nbVar);
        int i;
        for (i = 1; i <= nbVar; ++i)
        {
            uVinf[i] = tuVinf[i + 1];
            uVsup[i] = tuVsup[i + 1];
        }
        //
        //
        PsoParticlesPool particles = new(nbParticles, nbVar);

        math_Vector minUV = new(1, nbVar);
        minUV.Initialized(uVinf + (uVsup - uVinf) / ABorderDivisor);

        math_Vector maxUV = new(1, nbVar);
        maxUV.Initialized(uVsup - (uVsup - uVinf) / ABorderDivisor);

        // Increase numbers of UV samples to improve searching global minimum
        int addsample = Max(_mytsample / 2, 3);
        int usample = _myusample + addsample;
        int vsample = _myvsample + addsample;
        //
        double stepSU = (maxUV[1] - minUV[1]) / usample;
        double stepSV = (maxUV[2] - minUV[2]) / vsample;
        //
        GlobOptFuncConicS func = new(_s!, uVinf[1], uVsup[1], uVinf[2], uVsup[2]);
        func.LoadConic(c, tuVinf[1], tuVsup[1]);

        Particle particle = particles.GetWorstParticle();
        // Select specified number of particles from pre-computed set of samples
        double su = minUV[1];

        for (int sui = 0; sui <= usample; sui++, su += stepSU)
        {
            uv[1] = su;
            double sv = minUV[2];
            for (int svi = 0; svi <= vsample; svi++, sv += stepSV)
            {
                uv[2] = sv;
                if (!func.Value(uv, out double sqDist))
                {
                    sqDist = global::Kerf.Engine.Foundation.Precision.Infinite();
                }

                if (sqDist < particle.Distance)
                {
                    particle.Position[0] = su;
                    particle.Position[1] = sv;

                    particle.BestPosition[0] = su;
                    particle.BestPosition[1] = sv;

                    particle.Distance = sqDist;
                    particle.BestDistance = sqDist;

                    particle = particles.GetWorstParticle();
                }
            }
        }

        math_Vector step = new(1, nbVar);
        step[1] = stepSU;
        step[2] = stepSV;

        // Find min approximation
        Pso pso = new(func, uVinf, uVsup, step);
        pso.Perform(particles, nbParticles, out _, uv);
        //
        double ct = func.ConicParameter(uv);
        if (c.IsPeriodic)
        {
            if (ct < tuVinf[1] - global::Kerf.Engine.Foundation.Precision.PConfusion() || ct > tuVsup[1] + global::Kerf.Engine.Foundation.Precision.PConfusion())
            {
                ct = global::Kerf.Engine.Geometry.ElCLib.InPeriod(ct, tuVinf[1], tuVinf[1] + 2.0 * M_PI);
            }
        }

        tuv[1] = ct;
        tuv[2] = uv[1];
        tuv[3] = uv[2];

        bool isBadSol = false;
        _s!.D1(uv[1], uv[2], out Point3D pOnS, out Vector3D du, out Vector3D dv);
        c.D1(ct, out Point3D pOnC, out Vector3D dt);
        double sqDist2 = pOnC.DistanceSquaredTo(pOnS);
        if (sqDist2 <= global::Kerf.Engine.Foundation.Precision.SquareConfusion())
        {
            return;
        }

        Vector3D n = du.Cross(dv);
        if (n.MagnitudeSquared < global::Kerf.Engine.Foundation.Precision.SquareConfusion())
        {
            return;
        }

        Vector3D pcPs = new(pOnC, pOnS);

        double angMin = M_PI_2 - M_PI_2 / 10.0;
        double angMax = M_PI_2 + M_PI_2 / 10.0;

        double angN = pcPs.AngleRadiansTo(n);
        if (angN >= angMin && angN <= angMax)
        {
            // PcPs is perpendicular to surface normal, it means that
            // aPOnC can be on surface, but far from aPOnS
            isBadSol = true;
            int iu, iv;
            for (iu = -1; iu <= 1; ++iu)
            {
                double u = uv[1] + iu * stepSU;
                u = Max(uVinf[1], u);
                u = Min(uVsup[1], u);
                for (iv = -1; iv <= 1; ++iv)
                {
                    double v = uv[2] + iv * stepSV;
                    v = Max(uVinf[2], v);
                    v = Min(uVsup[2], v);
                    _s.D1(u, v, out pOnS, out du, out dv);
                    if (pOnC.DistanceSquaredTo(pOnS) < global::Kerf.Engine.Foundation.Precision.SquareConfusion())
                    {
                        isBadSol = false;
                        break;
                    }
                    n = du.Cross(dv);
                    if (n.MagnitudeSquared < global::Kerf.Engine.Foundation.Precision.SquareConfusion())
                    {
                        isBadSol = false;
                        break;
                    }
                    pcPs = pcPs.WithXYZ(pOnS.XYZ() - pOnC.XYZ());
                    angN = pcPs.AngleRadiansTo(n);
                    if (angN < angMin || angN > angMax)
                    {
                        isBadSol = false;
                        break;
                    }
                }
                if (!isBadSol)
                {
                    break;
                }
            }
        }

        if (isBadSol)
        {
            // Try to precise solution with help of Extrema PS

            math_Vector f = new(1, 3);
            f[1] = pcPs.Dot(dt);
            f[2] = pcPs.Dot(du);
            f[3] = pcPs.Dot(dv);
            double ff = f.Norm2();

            GenLocateExtPS extPS = new(_s, _mytol2, _mytol2);
            extPS.Perform(pOnC, uv[1], uv[2], false);
            if (extPS.IsDone)
            {
                POnSurf pmin = extPS.Point();
                pmin.Parameter(out uv[1], out uv[2]);
                math_Vector aTUV = new(tuv);
                aTUV[2] = uv[1];
                aTUV[3] = uv[2];
                _f.Value(aTUV, f);
                double ff1 = f.Norm2();

                if (extPS.SquareDistance() < sqDist2 && ff1 <= 1.1 * ff)
                {
                    tuv[2] = aTUV[2];
                    tuv[3] = aTUV[3];
                }
            }
        }
    }

    private void GlobMinCQuadric(CurveAdaptorBase c, int nbParticles, math_Vector tuVinf,
        math_Vector tuVsup, math_Vector tuv)
    {
        int nbVar = 1;
        math_Vector tinf = new(1, nbVar), tsup = new(1, nbVar), t = new(1, nbVar);
        tinf[1] = tuVinf[1];
        tsup[1] = tuVsup[1];
        //
        PsoParticlesPool particles = new(nbParticles, nbVar);

        math_Vector minT = new(1, nbVar);
        minT.Initialized(tinf + (tsup - tinf) / ABorderDivisor);

        math_Vector maxT = new(1, nbVar);
        maxT.Initialized(tsup - (tsup - tinf) / ABorderDivisor);
        //

        // Increase numbers of curve samples to improve searching global minimum
        // because dimension of optimisation task is reduced
        const int maxNbNodes = 50;
        int newCsample = _mytsample;
        int addsample = Max(_myusample / 2, 3);
        newCsample += addsample;
        newCsample = Min(newCsample, maxNbNodes);
        //
        // Correct number of curve samples in case of low resolution
        double stepCT = (maxT[1] - minT[1]) / newCsample;
        double stepSU = (tuVsup[2] - tuVinf[2]) / _myusample;
        double stepSV = (tuVsup[3] - tuVinf[3]) / _myvsample;
        double scaleFactor = 5.0;
        double resolutionCU = stepCT / c.Resolution(1.0);

        double minResolution = scaleFactor
                                * Min(resolutionCU,
                                    Min(stepSU / _s!.UResolution(1.0), stepSV / _s.VResolution(1.0)));

        if (minResolution > Epsilon(1.0))
        {
            if (resolutionCU > minResolution)
            {
                newCsample = Min(maxNbNodes, RealToInt(newCsample * resolutionCU / minResolution));

                stepCT = (maxT[1] - minT[1]) / newCsample;
            }
        }

        //
        GlobOptFuncCQuadric func = new(c, tinf[1], tsup[1]);
        func.LoadQuad(_s, tuVinf[2], tuVsup[2], tuVinf[3], tuVsup[3]);

        Particle particle = particles.GetWorstParticle();
        // Select specified number of particles from pre-computed set of samples
        double ct = minT[1];
        for (int cui = 0; cui <= newCsample; cui++, ct += stepCT)
        {
            t[1] = ct;
            if (!func.Value(t, out double sqDist))
            {
                sqDist = global::Kerf.Engine.Foundation.Precision.Infinite();
            }

            if (sqDist < particle.Distance)
            {
                particle.Position[0] = ct;

                particle.BestPosition[0] = ct;

                particle.Distance = sqDist;
                particle.BestDistance = sqDist;

                particle = particles.GetWorstParticle();
            }
        }
        //
        math_Vector step = new(1, nbVar);
        step[1] = stepCT;

        // Find min approximation
        Pso pso = new(func, tinf, tsup, step);
        pso.Perform(particles, nbParticles, out _, t);
        //
        math_Vector uv = new(1, 2);
        func.QuadricParameters(t, uv);
        if (_s.IsUPeriodic)
        {
            if (uv[1] < tuVinf[2] - global::Kerf.Engine.Foundation.Precision.PConfusion() || uv[1] > tuVsup[2] + global::Kerf.Engine.Foundation.Precision.PConfusion())
            {
                uv[1] = global::Kerf.Engine.Geometry.ElCLib.InPeriod(uv[1], tuVinf[2], tuVinf[2] + 2.0 * M_PI);
            }
        }
        //
        if (_s.IsVPeriodic)
        {
            if (uv[2] < tuVinf[3] - global::Kerf.Engine.Foundation.Precision.PConfusion() || uv[2] > tuVsup[3] + global::Kerf.Engine.Foundation.Precision.PConfusion())
            {
                uv[2] = global::Kerf.Engine.Geometry.ElCLib.InPeriod(uv[2], tuVinf[3], tuVinf[3] + 2.0 * M_PI);
            }
        }
        //
        tuv[1] = t[1];
        tuv[2] = uv[1];
        tuv[3] = uv[2];
    }

    // Kerf (decision 96201): OCCT refines the particle swarm's minimum with math_FunctionSetRoot, which looks for a zero of
    // the distance's gradient. From a start near a minimum on the parameters' boundary (an end of the curve, an edge of the
    // surface, where the gradient need not be zero) it can climb to a saddle or another critical point, or stop at a bound
    // short of the minimum; Extrema_FuncExtCS::GetStateNumber records wherever it ended, and that is the only extremum (or
    // with a closed curve, the nearer of two). A caller taking the nearest extremum as the least distance then has a
    // distance too great: on random cubic Bézier curves against bicubic patches, 21 of 150 by more than 1e-6, up to 2.37.
    // As decision 94801 does for the point/surface extrema: a descent that never climbs from the nearest extremum (and off
    // it where it is a saddle), and from the swarm's minimum where that is nearer; the result, polished by OCCT's own root
    // search where that ends nearer still, is added as one more extremum where it is nearer than every extremum by more
    // than Precision.Confusion. OCCT's extrema are kept, in their order; where they were right nothing is added
    private void RecoverNearest(CurveAdaptorBase c, List<(double T, double U, double V)> starts)
    {
        if (!_done || _f.ExtCount == 0 || t_asOcct)
        {
            return;
        }

        double found = double.PositiveInfinity;
        int best = 0;
        for (int n = 1; n <= _f.ExtCount; n++)
        {
            if (_f.SquareDistance(n) < found)
            {
                (found, best) = (_f.SquareDistance(n), n);
            }
        }

        Box3 box = new(_mytmin, _mytsup, _myumin, _myusup, _myvmin, _myvsup, _mytol1, _mytol2);
        double confusion = global::Kerf.Engine.Foundation.Precision.Confusion();
        double t = _f.PointOnCurve(best).Parameter();
        _f.PointOnSurface(best).Parameter(out double u, out double v);
        (t, u, v) = Descended(c, _s!, t, u, v, box);
        if (OffSaddle(c, _s!, t, u, v, box) is { } off)
        {
            (t, u, v) = Descended(c, _s!, off.T, off.U, off.V, box);
        }
        double reached = SquareDistanceAt(c, _s!, t, u, v);
        // Where a start's descent ends: one that ends where another did (within the tolerances) isn't tried off a saddle
        // again
        List<(double T, double U, double V)> ends = new(starts.Count + 1) { (t, u, v) };
        foreach ((double T, double U, double V) start in starts)
        {
            Cancellation.ThrowIfRequested();
            double st = Math.Clamp(start.T, box.TMin, box.TMax), su = Math.Clamp(start.U, box.UMin, box.UMax),
                sv = Math.Clamp(start.V, box.VMin, box.VMax);
            (st, su, sv) = Descended(c, _s!, st, su, sv, box);
            bool seen = false;
            foreach ((double T, double U, double V) end in ends)
            {
                seen |= Math.Abs(end.T - st) <= 10 * box.TolT && Math.Abs(end.U - su) <= 10 * box.TolUV
                        && Math.Abs(end.V - sv) <= 10 * box.TolUV;
            }
            if (seen)
            {
                continue;
            }
            ends.Add((st, su, sv));
            if (OffSaddle(c, _s!, st, su, sv, box) is { } offStart)
            {
                (st, su, sv) = Descended(c, _s!, offStart.T, offStart.U, offStart.V, box);
            }
            double fromStart = SquareDistanceAt(c, _s!, st, su, sv);
            if (fromStart < reached)
            {
                (t, u, v, reached) = (st, su, sv, fromStart);
            }
        }

        if (!(Math.Sqrt(reached) + confusion < Math.Sqrt(found)))
        {
            return;
        }

        // The descent closes on a minimum only linearly where the curve is far from the surface (Gauss-Newton leaves out
        // the curvatures): OCCT's own root search, started there, closes on it as OCCT's extrema do; kept where it ends
        // nearer and inside the range
        FuncExtCS polish = new(c, _s!);
        math_Vector start3 = new(1, 3), tol = new(1, 3), lower = new(1, 3), upper = new(1, 3);
        (start3[1], start3[2], start3[3]) = (t, u, v);
        (tol[1], tol[2], tol[3]) = (_mytol1, _mytol2, _mytol2);
        (lower[1], lower[2], lower[3]) = (box.TMin, box.UMin, box.VMin);
        (upper[1], upper[2], upper[3]) = (box.TMax, box.UMax, box.VMax);
        new FunctionSetRoot(polish, tol).Perform(polish, start3, lower, upper);
        for (int n = 1; n <= polish.ExtCount; n++)
        {
            double pt = polish.PointOnCurve(n).Parameter();
            polish.PointOnSurface(n).Parameter(out double pu, out double pv);
            if (polish.SquareDistance(n) < reached && box.Contains(pt, pu, pv))
            {
                (t, u, v, reached) = (pt, pu, pv, polish.SquareDistance(n));
            }
        }

        // Appended as it stands: FuncExtCS.GetStateNumber would refuse it where its curve parameter repeats an extremum's
        // (the same point of the curve, a nearer point of the surface)
        Point3D onCurve = c.Value(t), onSurface = _s!.Value(u, v);
        _f.SquareDistances().Append(onCurve.DistanceSquaredTo(onSurface));
        _f.PointsOnCurve().Append(new POnCurv(t, onCurve));
        _f.PointsOnSurf().Append(new POnSurf(u, v, onSurface));
        AddedCount++;
        RecoveredFeet++;
    }

    // For the tests: while set on this thread, the extrema are OCCT's alone, as before decision 96201
    [ThreadStatic]
    internal static bool t_asOcct;


    /// <summary>The extrema the last Perform added after OCCT's, last in the list (decision 96201).</summary>
    internal int AddedCount { get; private set; }

    // For the tests: on this algorithm, the extrema added by RecoverNearest over all its Performs (decision 96201)
    internal int RecoveredFeet { get; private set; }

    // The parameters' box of a recovery, with the tolerances its descent stops within
    private readonly record struct Box3(double TMin, double TMax, double UMin, double UMax, double VMin, double VMax,
        double TolT, double TolUV)
    {
        public bool Contains(double t, double u, double v) =>
            t >= TMin && t <= TMax && u >= UMin && u <= UMax && v >= VMin && v <= VMax;
    }

    private static double SquareDistanceAt(CurveAdaptorBase c, SurfaceAdaptorBase s, double t, double u, double v) =>
        c.Value(t).DistanceSquaredTo(s.Value(u, v));

    // Kerf (decision 96201): a local minimum of |C(t) - S(u, v)|^2 over the box, from (t, u, v), by projected Newton
    // steps: a parameter at a bound that the gradient pushes out of the box is held there, and the step is solved for the
    // others with the distance's Hessian where that is positive definite on them (closing on a minimum quadratically), else
    // with the (slightly damped) Gauss-Newton normal equations; the step is halved until it lowers the distance. Each step
    // lowers it, so it can't end further than it starts; it stops when a step is within the tolerances or none lowers it
    // (at most 100 steps of at most 30 halvings)
    private static (double T, double U, double V) Descended(CurveAdaptorBase c, SurfaceAdaptorBase s, double t, double u,
        double v, in Box3 box)
    {
        Span<double> x = [Math.Clamp(t, box.TMin, box.TMax), Math.Clamp(u, box.UMin, box.UMax), Math.Clamp(v, box.VMin, box.VMax)];
        ReadOnlySpan<double> lo = [box.TMin, box.UMin, box.VMin], hi = [box.TMax, box.UMax, box.VMax];
        ReadOnlySpan<double> tolerance = [box.TolT, box.TolUV, box.TolUV];
        Span<double> g = stackalloc double[3], step = stackalloc double[3], trial = stackalloc double[3];
        Span<double> m = stackalloc double[9], h = stackalloc double[9];
        Span<bool> free = stackalloc bool[3];
        double d2 = SquareDistanceAt(c, s, x[0], x[1], x[2]);
        for (int iteration = 0; iteration < 100 && d2 > 0; iteration++)
        {
            c.D2(x[0], out Point3D pc, out Vector3D ct, out Vector3D ctt);
            s.D2(x[1], x[2], out Point3D ps, out Vector3D su, out Vector3D sv, out Vector3D suu, out Vector3D svv, out Vector3D suv);
            // r = C - S; its derivatives along t, u, v are C', -Su, -Sv
            Vector3D r = new(ps, pc);
            Span<Vector3D> j = [ct, -su, -sv];
            for (int a = 0; a < 3; a++)
            {
                g[a] = r.Dot(j[a]);
                free[a] = !((x[a] <= lo[a] && g[a] > 0) || (x[a] >= hi[a] && g[a] < 0));
                for (int b = 0; b < 3; b++)
                {
                    m[3 * a + b] = j[a].Dot(j[b]);
                }
            }
            // the Hessian of |r|^2 / 2: J^T J and r against the second derivatives (C'' along t; -Suu, -Suv, -Svv)
            m.CopyTo(h);
            h[0] += r.Dot(ctt);
            h[4] -= r.Dot(suu);
            h[8] -= r.Dot(svv);
            h[5] -= r.Dot(suv);
            h[7] -= r.Dot(suv);
            if (!NewtonStep(h, g, free, step))
            {
                SolvedStep(m, g, free, step);
            }

            bool withinTolerance = true;
            for (int a = 0; a < 3; a++)
            {
                withinTolerance &= Math.Abs(step[a]) <= tolerance[a];
            }
            if (withinTolerance)
            {
                break;
            }

            bool lowered = false;
            double nd2 = d2;
            for (double k = 1; k > 1e-9; k *= 0.5)
            {
                for (int a = 0; a < 3; a++)
                {
                    trial[a] = Math.Clamp(x[a] + k * step[a], lo[a], hi[a]);
                }
                nd2 = SquareDistanceAt(c, s, trial[0], trial[1], trial[2]);
                if (nd2 < d2)
                {
                    lowered = true;
                    break;
                }
            }
            if (!lowered)
            {
                break;
            }

            bool small = true;
            for (int a = 0; a < 3; a++)
            {
                small &= Math.Abs(trial[a] - x[a]) <= tolerance[a];
                x[a] = trial[a];
            }
            d2 = nd2;
            if (small)
            {
                break;
            }
        }
        return (x[0], x[1], x[2]);
    }

    // The Newton step on the free parameters where the Hessian's free block is positive definite (its Cholesky pivots all
    // above 1e-12 of its largest diagonal term); false, and no step, where it isn't
    private static bool NewtonStep(ReadOnlySpan<double> h, ReadOnlySpan<double> g, ReadOnlySpan<bool> free, Span<double> step)
    {
        Span<int> index = stackalloc int[3];
        int n = 0;
        for (int a = 0; a < 3; a++)
        {
            step[a] = 0;
            if (free[a])
            {
                index[n++] = a;
            }
        }
        if (n == 0)
        {
            return true;
        }
        double largest = 0;
        for (int a = 0; a < n; a++)
        {
            largest = Math.Max(largest, Math.Abs(h[4 * index[a]]));
        }
        Span<double> l = stackalloc double[9];
        for (int a = 0; a < n; a++)
        {
            for (int b = 0; b <= a; b++)
            {
                double sum = h[3 * index[a] + index[b]];
                for (int k = 0; k < b; k++)
                {
                    sum -= l[3 * a + k] * l[3 * b + k];
                }
                if (a == b)
                {
                    if (!(sum > 1e-12 * largest))
                    {
                        return false;
                    }
                    l[3 * a + a] = Math.Sqrt(sum);
                }
                else
                {
                    l[3 * a + b] = sum / l[3 * b + b];
                }
            }
        }
        Span<double> y = stackalloc double[3];
        for (int a = 0; a < n; a++)
        {
            double sum = -g[index[a]];
            for (int k = 0; k < a; k++)
            {
                sum -= l[3 * a + k] * y[k];
            }
            y[a] = sum / l[3 * a + a];
        }
        for (int a = n - 1; a >= 0; a--)
        {
            double sum = y[a];
            for (int k = a + 1; k < n; k++)
            {
                sum -= l[3 * k + a] * y[k];
            }
            y[a] = sum / l[3 * a + a];
        }
        for (int a = 0; a < n; a++)
        {
            if (!double.IsFinite(y[a]))
            {
                return false;
            }
            step[index[a]] = y[a];
        }
        return true;
    }

    // The Gauss-Newton step on the free parameters (the others held): m's free block, damped by 1e-9 of its largest
    // diagonal term (singular where the curve's tangent lies in the surface's tangent plane; the gradient lies in its range
    // there, so the damping only picks the shortest step), solved by Gaussian elimination with partial pivoting
    private static void SolvedStep(ReadOnlySpan<double> m, ReadOnlySpan<double> g, ReadOnlySpan<bool> free, Span<double> step)
    {
        Span<int> index = stackalloc int[3];
        int n = 0;
        for (int a = 0; a < 3; a++)
        {
            step[a] = 0;
            if (free[a])
            {
                index[n++] = a;
            }
        }
        if (n == 0)
        {
            return;
        }
        double largest = 0;
        for (int a = 0; a < n; a++)
        {
            largest = Math.Max(largest, m[4 * index[a]]);
        }
        if (!(largest > 0))
        {
            return;
        }
        Span<double> k = stackalloc double[12];
        for (int a = 0; a < n; a++)
        {
            for (int b = 0; b < n; b++)
            {
                k[4 * a + b] = m[3 * index[a] + index[b]] + (a == b ? 1e-9 * largest : 0);
            }
            k[4 * a + 3] = -g[index[a]];
        }
        for (int col = 0; col < n; col++)
        {
            int pivot = col;
            for (int row = col + 1; row < n; row++)
            {
                if (Math.Abs(k[4 * row + col]) > Math.Abs(k[4 * pivot + col]))
                {
                    pivot = row;
                }
            }
            if (!(Math.Abs(k[4 * pivot + col]) > 0))
            {
                return;
            }
            if (pivot != col)
            {
                for (int b = 0; b < 4; b++)
                {
                    (k[4 * col + b], k[4 * pivot + b]) = (k[4 * pivot + b], k[4 * col + b]);
                }
            }
            for (int row = col + 1; row < n; row++)
            {
                double f = k[4 * row + col] / k[4 * col + col];
                for (int b = col; b < 4; b++)
                {
                    k[4 * row + b] -= f * k[4 * col + b];
                }
            }
        }
        Span<double> y = stackalloc double[3];
        for (int a = n - 1; a >= 0; a--)
        {
            double sum = k[4 * a + 3];
            for (int b = a + 1; b < n; b++)
            {
                sum -= k[4 * a + b] * y[b];
            }
            y[a] = sum / k[4 * a + a];
        }
        for (int a = 0; a < n; a++)
        {
            step[index[a]] = double.IsFinite(y[a]) ? y[a] : 0;
        }
    }

    // Kerf (decision 96201): where the Hessian of |C(t) - S(u, v)|^2 / 2 at (t, u, v) has a negative eigenvalue (a saddle,
    // where a descent can't start as the gradient is zero), a point along its eigenvector, either way, within the box,
    // where the distance is lower; null where the Hessian has none or no such point is found (the step halved from a tenth
    // of the box's largest side, at most 60 times)
    private static (double T, double U, double V)? OffSaddle(CurveAdaptorBase c, SurfaceAdaptorBase s, double t, double u,
        double v, in Box3 box)
    {
        c.D2(t, out Point3D pc, out Vector3D ct, out Vector3D ctt);
        s.D2(u, v, out Point3D ps, out Vector3D su, out Vector3D sv, out Vector3D suu, out Vector3D svv, out Vector3D suv);
        Vector3D r = new(ps, pc);
        Span<double> h =
        [
            ct.Dot(ct) + r.Dot(ctt), -ct.Dot(su), -ct.Dot(sv),
            -ct.Dot(su), su.Dot(su) - r.Dot(suu), su.Dot(sv) - r.Dot(suv),
            -ct.Dot(sv), su.Dot(sv) - r.Dot(suv), sv.Dot(sv) - r.Dot(svv),
        ];
        double scale = Math.Abs(h[0]) + Math.Abs(h[4]) + Math.Abs(h[8]);
        Span<double> e = stackalloc double[3];
        double lowest = LowestEigen(h, e);
        if (!(lowest < -1e-9 * Math.Max(1.0, scale)))
        {
            return null;
        }
        double d2 = pc.DistanceSquaredTo(ps);
        double side = Math.Max(box.TMax - box.TMin, Math.Max(box.UMax - box.UMin, box.VMax - box.VMin));
        double step = 0.1 * side;
        for (int halving = 0; halving < 60; halving++, step *= 0.5)
        {
            foreach (double sign in (ReadOnlySpan<double>)[1.0, -1.0])
            {
                double nt = Math.Clamp(t + sign * step * e[0], box.TMin, box.TMax);
                double nu = Math.Clamp(u + sign * step * e[1], box.UMin, box.UMax);
                double nv = Math.Clamp(v + sign * step * e[2], box.VMin, box.VMax);
                if (SquareDistanceAt(c, s, nt, nu, nv) < d2)
                {
                    return (nt, nu, nv);
                }
            }
        }
        return null;
    }

    // The lowest eigenvalue of a symmetric 3 x 3 matrix and its unit eigenvector, by cyclic Jacobi rotations (at most 50
    // sweeps; each converges quadratically)
    internal static double LowestEigen(ReadOnlySpan<double> matrix, Span<double> vector)
    {
        Span<double> a = stackalloc double[9];
        Span<double> w = stackalloc double[9];
        matrix.CopyTo(a);
        w.Clear();
        w[0] = w[4] = w[8] = 1;
        for (int sweep = 0; sweep < 50; sweep++)
        {
            double off = a[1] * a[1] + a[2] * a[2] + a[5] * a[5];
            double diag = a[0] * a[0] + a[4] * a[4] + a[8] * a[8];
            if (!(off > 1e-30 * diag))
            {
                break;
            }
            foreach ((int p, int q) in (ReadOnlySpan<(int, int)>)[(0, 1), (0, 2), (1, 2)])
            {
                double apq = a[3 * p + q];
                if (apq == 0)
                {
                    continue;
                }
                double theta = (a[3 * q + q] - a[3 * p + p]) / (2 * apq);
                double tn = Math.Sign(theta == 0 ? 1 : theta) / (Math.Abs(theta) + Math.Sqrt(theta * theta + 1));
                double cs = 1 / Math.Sqrt(tn * tn + 1), sn = tn * cs;
                for (int k = 0; k < 3; k++)
                {
                    double akp = a[3 * k + p], akq = a[3 * k + q];
                    a[3 * k + p] = cs * akp - sn * akq;
                    a[3 * k + q] = sn * akp + cs * akq;
                }
                for (int k = 0; k < 3; k++)
                {
                    double apk = a[3 * p + k], aqk = a[3 * q + k];
                    a[3 * p + k] = cs * apk - sn * aqk;
                    a[3 * q + k] = sn * apk + cs * aqk;
                }
                for (int k = 0; k < 3; k++)
                {
                    double wkp = w[3 * k + p], wkq = w[3 * k + q];
                    w[3 * k + p] = cs * wkp - sn * wkq;
                    w[3 * k + q] = sn * wkp + cs * wkq;
                }
            }
        }
        int lowest = 0;
        for (int k = 1; k < 3; k++)
        {
            if (a[4 * k] < a[4 * lowest])
            {
                lowest = k;
            }
        }
        for (int k = 0; k < 3; k++)
        {
            vector[k] = w[3 * k + lowest];
        }
        return a[4 * lowest];
    }

    /// <summary>True if the distances are found.</summary>
    public bool IsDone => _done;

    /// <summary>The number of extrema.</summary>
    public int ExtCount
    {
        get
        {
            if (!IsDone)
            {
                throw new NotDoneException();
            }
            return _f.ExtCount;
        }
    }

    /// <summary>The square distance of the Nth extremum.</summary>
    public double SquareDistance(int n)
    {
        if (n < 1 || n > ExtCount)
        {
            throw new OutOfRangeException();
        }

        return _f.SquareDistance(n);
    }

    /// <summary>The point on the curve of the Nth extremum.</summary>
    public POnCurv PointOnCurve(int n)
    {
        if (n < 1 || n > ExtCount)
        {
            throw new OutOfRangeException();
        }

        return _f.PointOnCurve(n);
    }

    /// <summary>The point on the surface of the Nth extremum.</summary>
    public POnSurf PointOnSurface(int n)
    {
        if (n < 1 || n > ExtCount)
        {
            throw new OutOfRangeException();
        }

        return _f.PointOnSurface(n);
    }
}
