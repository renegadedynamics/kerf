// Port of: src/ModelingData/TKGeomBase/Extrema/Extrema_GGExtPC.hxx
// Port of: src/ModelingData/TKGeomBase/Extrema/Extrema_ExtPC.hxx
// Port of: src/ModelingData/TKGeomBase/Extrema/Extrema_ELPCOfLocateExtPC.hxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;
using static Kerf.Geometry.CurveKind;
using static Kerf.Geometry.Continuity;

namespace Kerf.Engine.Extrema;

/// <summary>
/// All the extremum distances (minima and maxima) between a point and a 3D curve on a parameter range. Elementary
/// curves are solved analytically (<see cref="ExtPElC"/>); Bezier and B-spline curves are searched span by
/// span, other curves interval by interval of C2 continuity (or of nearly constant deflection).
/// </summary>
/// <remarks>
/// The 3D instantiation of OCCT's template Extrema_GGExtPC, which OCCT names Extrema_ExtPC and
/// Extrema_ELPCOfLocateExtPC (one type). An algorithm object (decision 117): construct it with the point and the
/// curve, or <c>Initialize</c> and <c>Perform</c>. Keeps a reference to the curve, as OCCT does.
/// </remarks>
internal class CurvePointExtrema
{
    private CurveAdaptorBase? _c;
    private Point3D _pf = new();
    private Point3D _pl = new();
    // Made when first needed: an elementary curve uses only the first, any other only the second (unit 15F)
    private ExtPElC? _extPElC;
    private readonly NCollection_Sequence<POnCurv> _mypoint = new();
    private bool _mydone;
    private double _mydist1;
    private double _mydist2;
    private EpcOfExtPC? _extPC;
    private double _mytolu;
    private double _mytolf;
    private int _mysample;
    private double _myintuinf;
    private double _myintusup;
    private double _myuinf;
    private double _myusup;
    private CurveKind _type;
    private readonly NCollection_Sequence<bool> _myismin = new();
    private readonly NCollection_Sequence<double> _sqDist = new();

    private ExtPElC Elementary => _extPElC ??= new();

    private EpcOfExtPC General => _extPC ??= new();

    public CurvePointExtrema()
    {
        _c = null;
        _mydone = false;
        _mydist1 = RealLast();
        _mydist2 = RealLast();
        _mytolu = 0.0;
        _mytolf = 0.0;
        _mysample = 17;
        _myintuinf = global::Kerf.Engine.Foundation.Precision.Infinite();
        _myintusup = global::Kerf.Engine.Foundation.Precision.Infinite();
        _myuinf = global::Kerf.Engine.Foundation.Precision.Infinite();
        _myusup = global::Kerf.Engine.Foundation.Precision.Infinite();
        _type = OtherCurve;
    }

    /// <summary>All the extremum distances between theP and theC on [theUinf, theUsup];
    /// theTolF is the tolerance on the function value of the root search.</summary>
    public CurvePointExtrema(in Point3D p, CurveAdaptorBase c, double uinf, double usup, double tolF = 1.0e-10)
    {
        Initialize(c, uinf, usup, tolF);
        Perform(p);
    }

    /// <summary>All the extremum distances between theP and theC over the curve's whole range;
    /// theTolF is the tolerance on the function value of the root search.</summary>
    public CurvePointExtrema(in Point3D p, CurveAdaptorBase c, double tolF = 1.0e-10)
    {
        Initialize(c, CurveTool.FirstParameter(c), CurveTool.LastParameter(c), tolF);
        Perform(p);
    }

    /// <summary>Sets the curve, the range and the tolerance; <c>Perform</c> then computes.</summary>
    public void Initialize(CurveAdaptorBase c, double uinf, double usup, double tolF = 1.0e-10)
    {
        _c = c;
        _myintuinf = _myuinf = uinf;
        _myintusup = _myusup = usup;
        _mytolf = tolF;
        _mytolu = CurveTool.Resolution(_c, global::Kerf.Engine.Foundation.Precision.Confusion());
        _type = CurveTool.GetType(c);
        _mydone = false;
        _mydist1 = RealLast();
        _mydist2 = RealLast();
        _mysample = 17;
    }

    /// <summary>Computes the extremum distances for the point theP.</summary>
    public void Perform(in Point3D p)
    {
        _sqDist.Clear();
        _mypoint.Clear();
        _myismin.Clear();
        int i, nbExt, n;
        double u;
        _mysample = 17;
        double t3d = global::Kerf.Engine.Foundation.Precision.Confusion();

        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(_myuinf))
        {
            _mydist1 = RealLast();
        }
        else
        {
            _pf = CurveTool.Value(_c!, _myuinf);
            _mydist1 = p.DistanceSquaredTo(_pf);
        }

        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(_myusup))
        {
            _mydist2 = RealLast();
        }
        else
        {
            _pl = CurveTool.Value(_c!, _myusup);
            _mydist2 = p.DistanceSquaredTo(_pl);
        }

        CurveAdaptorBase curve = _c!;

        switch (_type)
        {
            case Circle:
            {
                Elementary.Perform(p, CurveTool.Circle(curve), t3d, _myuinf, _myusup);
                break;
            }
            case Ellipse:
            {
                Elementary.Perform(p, CurveTool.Ellipse(curve), t3d, _myuinf, _myusup);
                break;
            }
            case Parabola:
            {
                Elementary.Perform(p, CurveTool.Parabola(curve), t3d, _myuinf, _myusup);
                break;
            }
            case Hyperbola:
            {
                Elementary.Perform(p, CurveTool.Hyperbola(curve), t3d, _myuinf, _myusup);
                break;
            }
            case Line:
            {
                Elementary.Perform(p, CurveTool.Line(curve), t3d, _myuinf, _myusup);
                break;
            }
            case BezierCurve:
            {
                _myintuinf = _myuinf;
                _myintusup = _myusup;
                _mysample = (CurveTool.Bezier(curve)).ControlPointCount * 2;
                General.Initialize(curve);
                IntervalPerform(p);
                return;
            }
            case BSplineCurve:
            {
                BSplineCurve3D bSpline = CurveTool.BSpline(curve);
                int firstIdx = bSpline.FirstUKnotIndex();
                int lastIdx = bSpline.LastUKnotIndex();
                NCollection_Array1<double> knots = bSpline.InternalKnots();

                double periodJump = 0.0;
                bool moved = false;
                double tolCoeff = (_myusup - _myuinf) * global::Kerf.Engine.Foundation.Precision.PConfusion();
                // Kerf (decision 3154): never more than half the least gap between two knots. Wider, every knot within it of
                // the range's start (or end) was passed over, and the spans between them sampled as one: knots k⁸ from 0 put
                // nine spans and a pole's width per span within 1e-9 of it, ten even samples missed the nearest point, and the
                // distance to the curve was 0.04 too long. Knots 2e-9 (of the range) or more apart see OCCT's tolerance.
                for (int g = firstIdx + 1; g <= lastIdx; g++)
                {
                    tolCoeff = Min(tolCoeff, (knots[g] - knots[g - 1]) / 2);
                }
                if (CurveTool.IsPeriodic(curve))
                {
                    int periodShift = (int)((_myuinf - knots[firstIdx]) / CurveTool.Period(curve));
                    if (_myuinf < knots[firstIdx] - tolCoeff)
                    {
                        periodShift--;
                    }
                    periodJump = CurveTool.Period(curve) * periodShift;

                    // Kerf (decision 83101): OCCT looks at one period's knots only, and samples all that the range has past them
                    // as one span
                    double jump = periodJump;
                    moved = KnotsOfRange.Leaves(jump, KnotsOfRange.Unroll(ref knots, ref firstIdx, ref lastIdx, ref periodJump, CurveTool.Period(curve), _myuinf,
                        _myusup, tolCoeff));
                }

                int idx;
                int firstUsedKnot = firstIdx, lastUsedKnot = lastIdx;
                for (idx = firstIdx; idx <= lastIdx; idx++)
                {
                    double knot = knots[idx] + periodJump;
                    if (_myuinf >= knot - tolCoeff)
                    {
                        firstUsedKnot = idx;
                    }
                    else
                    {
                        break;
                    }
                }
                for (idx = lastIdx; idx >= firstIdx; idx--)
                {
                    double knot = knots[idx] + periodJump;
                    if (_myusup <= knot + tolCoeff)
                    {
                        lastUsedKnot = idx;
                    }
                    else
                    {
                        break;
                    }
                }

                if (firstUsedKnot == lastUsedKnot)
                {
                    firstUsedKnot = firstIdx;
                    lastUsedKnot = firstIdx + 1;
                }

                _mysample = bSpline.Degree + 1;

                if (_mysample == 2)
                {
                    Point3D pmin = new();
                    double tmin = 0.0, distmin = RealLast();
                    double min1 = 0.0, min2 = 0.0;
                    General.Initialize(curve);
                    for (idx = firstUsedKnot; idx < lastUsedKnot; idx++)
                    {
                        double f = knots[idx] + periodJump, l = knots[idx + 1] + periodJump;

                        if (idx == firstUsedKnot)
                        {
                            f = _myuinf;
                        }
                        else if (idx == lastUsedKnot - 1)
                        {
                            l = _myusup;
                        }

                        CurveTool.D0(curve, f, out Point3D p1);
                        CurveTool.D0(curve, l, out Point3D p2);
                        Vector3D base1 = new(p, p1), base2 = new(p, p2);
                        Vector3D v = new(p2, p1);
                        double val1 = v.Dot(base1);
                        double val2 = v.Dot(base2);
                        if (idx == firstUsedKnot)
                        {
                            min1 = p.DistanceSquaredTo(p1);
                        }
                        else
                        {
                            min1 = min2;
                            if (distmin > min1)
                            {
                                distmin = min1;
                                tmin = f;
                                pmin = p1;
                            }
                        }
                        min2 = p.DistanceSquaredTo(p2);
                        double minSqDist = Min(min1, min2);
                        double minDer = Min(Math.Abs(val1), Math.Abs(val2));
                        if (!(global::Kerf.Engine.Foundation.Precision.IsInfinite(val1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(val2)))
                        {
                            if (val1 * val2 <= 0.0 || minSqDist < 100.0 * global::Kerf.Engine.Foundation.Precision.SquareConfusion()
                                || 2.0 * minDer < global::Kerf.Engine.Foundation.Precision.Confusion())
                            {
                                _myintuinf = f;
                                _myintusup = l;
                                IntervalPerform(p);
                            }
                        }
                    }
                    if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(distmin))
                    {
                        bool isToAdd = true;
                        nbExt = _mypoint.Length();
                        for (i = 1; i <= nbExt && isToAdd; i++)
                        {
                            double t = _mypoint.Value(i).Parameter();
                            isToAdd = (distmin < _sqDist[i]) && (Math.Abs(t - tmin) > _mytolu);
                        }
                        if (isToAdd)
                        {
                            POnCurv pc = new(tmin, pmin);
                            _sqDist.Append(distmin);
                            _myismin.Append(true);
                            _mypoint.Append(pc);
                        }
                    }
                }
                else
                {
                    int valIdx = 1;
                    NCollection_Array1<double> val = new(1, (_mysample) * (lastUsedKnot - firstUsedKnot) + 1);
                    NCollection_Array1<double> param = new(1, (_mysample) * (lastUsedKnot - firstUsedKnot) + 1);
                    for (idx = firstUsedKnot; idx < lastUsedKnot; idx++)
                    {
                        double f = knots[idx] + periodJump, l = knots[idx + 1] + periodJump;

                        if (idx == firstUsedKnot)
                        {
                            f = _myuinf;
                        }
                        if (idx == lastUsedKnot - 1)
                        {
                            l = _myusup;
                        }

                        double step = (l - f) / _mysample;
                        for (int pntIdx = 0; pntIdx < _mysample; pntIdx++)
                        {
                            double currentParam = f + step * pntIdx;
                            val[valIdx] = CurveTool.Value(curve, currentParam).DistanceSquaredTo(p);
                            param[valIdx] = currentParam;
                            valIdx++;
                        }
                    }
                    val[valIdx] = CurveTool.Value(curve, _myusup).DistanceSquaredTo(p);
                    param[valIdx] = _myusup;

                    General.Initialize(curve);

                    for (idx = val.Lower() + 1; idx < val.Upper(); idx++)
                    {
                        if (val[idx] <= global::Kerf.Engine.Foundation.Precision.SquareConfusion())
                        {
                            _sqDist.Append(val[idx]);
                            _myismin.Append(true);
                            _mypoint.Append(new POnCurv(param[idx], CurveTool.Value(curve, param[idx])));
                        }
                        if ((val[idx] >= val[idx + 1] && val[idx] >= val[idx - 1])
                            || (val[idx] <= val[idx + 1] && val[idx] <= val[idx - 1]))
                        {
                            _myintuinf = param[idx - 1];
                            _myintusup = param[idx + 1];
                            IntervalPerform(p);
                        }
                    }

                    if (_mydist1 > global::Kerf.Engine.Foundation.Precision.SquareConfusion() && !global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(_mydist1))
                    {
                        CurveTool.D1(curve, param.Value(param.Lower()), out Point3D p1, out Vector3D aV1);
                        CurveTool.D1(curve, param.Value(param.Lower() + 1), out Point3D p2, out Vector3D v2);
                        Vector3D base1 = new(p, p1), base2 = new(p, p2);
                        double val1 = aV1.Dot(base1);
                        double val2 = v2.Dot(base2);
                        if (!(global::Kerf.Engine.Foundation.Precision.IsInfinite(val1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(val2)))
                        {
                            if (val1 * val2 <= 0.0 || base1.Dot(base2) <= 0.0
                                || 2.0 * Math.Abs(val1) < global::Kerf.Engine.Foundation.Precision.Confusion())
                            {
                                _myintuinf = param[val.Lower()];
                                _myintusup = param[val.Lower() + 1];
                                IntervalPerform(p);
                            }
                        }
                    }

                    if (_mydist2 > global::Kerf.Engine.Foundation.Precision.SquareConfusion() && !global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(_mydist2))
                    {
                        CurveTool.D1(curve, param.Value(param.Upper() - 1), out Point3D p1, out Vector3D aV1);
                        CurveTool.D1(curve, param.Value(param.Upper()), out Point3D p2, out Vector3D v2);
                        Vector3D base1 = new(p, p1), base2 = new(p, p2);
                        double val1 = aV1.Dot(base1);
                        double val2 = v2.Dot(base2);

                        if (!(global::Kerf.Engine.Foundation.Precision.IsInfinite(val1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(val2)))
                        {
                            if (val1 * val2 <= 0.0 || base1.Dot(base2) <= 0.0
                                || 2.0 * Math.Abs(val2) < global::Kerf.Engine.Foundation.Precision.Confusion())
                            {
                                _myintuinf = param[val.Upper() - 1];
                                _myintusup = param[val.Upper()];
                                IntervalPerform(p);
                            }
                        }
                    }
                }

                if (moved)
                {
                    AddMissed(p, knots, periodJump, firstUsedKnot, lastUsedKnot);
                }

                _mydone = true;
                break;
            }
            default:
            {
                const int maxSample = 17;
                bool intExtIsDone = false;
                bool intIsNotValid;
                NCollection_HArray1<double> theHInter;
                n = CurveTool.NbIntervals(curve, C2);
                if (n > 1)
                {
                    theHInter = new NCollection_HArray1<double>(1, n + 1);
                    CurveTool.Intervals(curve, theHInter.ChangeArray1(), C2);
                }
                else
                {
                    theHInter = CurveTool.DeflCurvIntervals(curve);
                    n = theHInter.Length() - 1;
                }
                _mysample = Max(_mysample / n, maxSample);
                double maxint = 0.0;
                for (i = 1; i <= n; ++i)
                {
                    double dt = theHInter.Value(i + 1) - theHInter.Value(i);
                    if (maxint < dt)
                    {
                        maxint = dt;
                    }
                }
                bool isPeriodic = CurveTool.IsPeriodic(curve);
                Vector3D v1;
                Point3D pp;
                double s1 = 0.0;
                double s2 = 0.0;
                General.Initialize(curve);
                for (i = 1; i <= n; i++)
                {
                    _myintuinf = theHInter.Value(i);
                    _myintusup = theHInter.Value(i + 1);
                    _mysample = Max(RealToInt(maxSample * (_myintusup - _myintuinf) / maxint), 3);

                    double infToCheck = _myintuinf;
                    double supToCheck = _myintusup;

                    if (isPeriodic)
                    {
                        double period = CurveTool.Period(curve);
                        infToCheck = global::Kerf.Engine.Geometry.ElCLib.InPeriod(_myintuinf, _myuinf, _myuinf + period);
                        supToCheck = _myintusup + (infToCheck - _myintuinf);
                    }
                    intIsNotValid = (_myuinf > supToCheck) || (_myusup < infToCheck);

                    if (intIsNotValid)
                    {
                        continue;
                    }

                    if (_myuinf >= infToCheck)
                    {
                        infToCheck = _myuinf;
                    }
                    if (_myusup <= supToCheck)
                    {
                        supToCheck = _myusup;
                    }
                    if ((supToCheck - infToCheck) <= _mytolu)
                    {
                        continue;
                    }

                    if (i != 1)
                    {
                        CurveTool.D1(curve, _myintuinf, out pp, out v1);
                        s1 = (new Vector3D(p, pp)).Dot(v1);
                        if (s1 * s2 < 0.0)
                        {
                            _sqDist.Append(pp.DistanceSquaredTo(p));
                            _myismin.Append((s1 < 0.0));
                            _mypoint.Append(new POnCurv(_myintuinf, pp));
                        }
                    }
                    if (i != n)
                    {
                        CurveTool.D1(curve, _myintusup, out pp, out v1);
                        s2 = (new Vector3D(p, pp)).Dot(v1);
                    }

                    IntervalPerform(p);
                    intExtIsDone = intExtIsDone || _mydone;
                }

                _mydone = intExtIsDone;
                break;
            }
        }

        // Postprocessing
        if (_type == BSplineCurve || _type == OffsetCurve || _type == OtherCurve)
        {
            if (_mydist1 < global::Kerf.Engine.Foundation.Precision.SquareConfusion() || _mydist2 < global::Kerf.Engine.Foundation.Precision.SquareConfusion())
            {
                bool isFirstAdded = false;
                bool isLastAdded = false;
                int nbPoints = _mypoint.Length();
                for (i = 1; i <= nbPoints; i++)
                {
                    u = _mypoint.Value(i).Parameter();
                    if (Math.Abs(u - _myuinf) < _mytolu)
                    {
                        isFirstAdded = true;
                    }
                    else if (Math.Abs(_myusup - u) < _mytolu)
                    {
                        isLastAdded = true;
                    }
                }
                if (!isFirstAdded && _mydist1 < global::Kerf.Engine.Foundation.Precision.SquareConfusion())
                {
                    _sqDist.Prepend(_mydist1);
                    _myismin.Prepend(true);
                    _mypoint.Prepend(new POnCurv(_myuinf, _pf));
                }
                if (!isLastAdded && _mydist2 < global::Kerf.Engine.Foundation.Precision.SquareConfusion())
                {
                    _sqDist.Append(_mydist2);
                    _myismin.Append(true);
                    _mypoint.Append(new POnCurv(_myusup, _pl));
                }
                _mydone = true;
            }
        }
        else
        {
            _mydone = Elementary.IsDone;
            if (_mydone)
            {
                nbExt = Elementary.ExtCount;
                for (i = 1; i <= nbExt; i++)
                {
                    POnCurv pc = Elementary.Point(i);
                    u = pc.Parameter();
                    if (CurveTool.IsPeriodic(curve))
                    {
                        u = global::Kerf.Engine.Geometry.ElCLib.InPeriod(u, _myuinf, _myuinf + CurveTool.Period(curve));
                    }
                    if ((u >= _myuinf - _mytolu) && (u <= _myusup + _mytolu))
                    {
                        pc.SetValues(u, Elementary.Point(i).Value());
                        _sqDist.Append(Elementary.SquareDistance(i));
                        _myismin.Append(Elementary.IsMin(i));
                        _mypoint.Append(pc);
                    }
                }
            }
        }
    }

    /// <summary>True if the distances are found.</summary>
    public bool IsDone => _mydone;

    /// <summary>The Nth extremum square distance.</summary>
    /// <exception cref="OutOfRangeException">theN is not in 1..NbExt().</exception>
    public double SquareDistance(int n)
    {
        if ((n < 1) || (n > ExtCount))
        {
            throw new OutOfRangeException();
        }
        return _sqDist.Value(n);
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
            return _sqDist.Length();
        }
    }

    /// <summary>True if the Nth extremum distance is a minimum.</summary>
    /// <exception cref="OutOfRangeException">theN is not in 1..NbExt().</exception>
    public bool IsMin(int n)
    {
        if ((n < 1) || (n > ExtCount))
        {
            throw new OutOfRangeException();
        }
        return _myismin.Value(n);
    }

    /// <summary>The point of the Nth extremum distance.</summary>
    /// <exception cref="OutOfRangeException">theN is not in 1..NbExt().</exception>
    public POnCurv Point(int n)
    {
        if ((n < 1) || (n > ExtCount))
        {
            throw new OutOfRangeException();
        }
        return _mypoint.Value(n);
    }

    /// <summary>The square distances to the ends of the range and the end points (RealLast for an infinite end, whose
    /// point is then the one of a previous computation, or the origin).</summary>
    public void TrimmedSquareDistances(out double dist1, out double dist2, out Point3D p1, out Point3D p2)
    {
        dist1 = _mydist1;
        dist2 = _mydist2;
        p1 = _pf;
        p2 = _pl;
    }

    /// <summary>Searches the extrema on the current interval [myintuinf, myintusup].</summary>
    protected void IntervalPerform(in Point3D p)
    {
        int i;
        double u;
        Cancellation.ThrowIfRequested(); // Kerf: a damaged range calls this over and over, and each costs more than the last
        General.Initialize(_mysample, _myintuinf, _myintusup, _mytolu, _mytolf);
        General.Perform(p);
        _mydone = General.IsDone;
        if (_mydone)
        {
            int nbExt = General.ExtCount;
            for (i = 1; i <= nbExt; i++)
            {
                POnCurv pc = General.Point(i);
                u = pc.Parameter();
                if (CurveTool.IsPeriodic(_c!))
                {
                    u = global::Kerf.Engine.Geometry.ElCLib.InPeriod(u, _myuinf, _myuinf + CurveTool.Period(_c!));
                }
                if ((u >= _myuinf - _mytolu) && (u <= _myusup + _mytolu))
                {
                    AddSol(u, pc.Value(), General.SquareDistance(i), General.IsMin(i));
                }
            }
        }
    }

    // Kerf (decision 83101): a range that leaves the first period gets the nearest dip that the samples passed over, if it is nearer
    // than all that was found, so no distance is longer than one period's samples used to give by luck
    private void AddMissed(in Point3D p, NCollection_Array1<double> knots, double jump, int firstUsed, int lastUsed)
    {
        CurveAdaptorBase curve = _c!;
        Point3D from = p;
        double least = Min(_mydist1, _mydist2);
        for (int i = 1; i <= _sqDist.Length(); i++)
        {
            least = Min(least, _sqDist.Value(i));
        }

        double nearer = Max(0.0, Math.Sqrt(least) - global::Kerf.Engine.Foundation.Precision.Confusion());
        if (KnotsOfRange.Missed(knots, jump, firstUsed, lastUsed, _myuinf, _myusup, _mysample, nearer * nearer, Slope, Square) is { } u)
        {
            AddSol(global::Kerf.Engine.Geometry.ElCLib.InPeriod(u, _myuinf, _myuinf + CurveTool.Period(curve)), CurveTool.Value(curve, u), Square(u), true);
        }

        double Slope(double t)
        {
            CurveTool.D1(curve, t, out Point3D at, out Vector3D v);
            return new Vector3D(from, at).Dot(v);
        }

        double Square(double t) => CurveTool.Value(curve, t).DistanceSquaredTo(from);
    }

    /// <summary>Adds a solution unless one with the same parameter (within the parametric tolerance) is there.</summary>
    protected void AddSol(double u, in Point3D p, double sqDist, bool isMin)
    {
        int i, nbExt = _mypoint.Length();
        for (i = 1; i <= nbExt; i++)
        {
            double t = _mypoint.Value(i).Parameter();
            if (Math.Abs(t - u) <= _mytolu)
            {
                return;
            }
        }
        POnCurv pc = new(u, p);
        _sqDist.Append(sqDist);
        _myismin.Append(isMin);
        _mypoint.Append(pc);
    }
}
