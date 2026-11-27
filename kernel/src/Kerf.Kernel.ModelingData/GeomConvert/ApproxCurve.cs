// Port of: src/ModelingData/TKGeomBase/GeomConvert/GeomConvert_ApproxCurve.hxx
// Port of: src/ModelingData/TKGeomBase/GeomConvert/GeomConvert_ApproxCurve.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Approximation.Advanced;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;
using System.Globalization;
using static Kerf.Geometry.Continuity;

namespace Kerf.Engine.Geometry.Conversion;

/// <summary>
/// Converts a 3D curve to a B-spline curve by approximation (AdvApprox) within a tolerance, a continuity, a maximum
/// number of segments and a maximum degree. The approximation is made by the constructor.
/// </summary>
internal sealed class ApproxCurve
{
    private sealed class GeomConvert_ApproxCurve_Eval : EvaluatorFunction
    {
        // Reassigned when AdvApprox asks for another interval, as OCCT's mutable handle is.
        private CurveAdaptorBase _fonct;
        private double _startEndSav0;
        private double _startEndSav1;

        public GeomConvert_ApproxCurve_Eval(CurveAdaptorBase func, double first, double last)
        {
            _fonct = func;
            _startEndSav0 = first;
            _startEndSav1 = last;
        }

        public override void Evaluate(int dimension, ReadOnlySpan<double> startEnd, double param, int order,
                                      Span<double> result, out int errorCode)
        {
            errorCode = 0;
            double par = param;

            // Dimension is incorrect
            if (dimension != 3)
            {
                errorCode = 1;
            }

            if (startEnd[0] != _startEndSav0 || startEnd[1] != _startEndSav1)
            {
                _fonct = _fonct.Trim(startEnd[0], startEnd[1], global::Kerf.Engine.Foundation.Precision.PConfusion());
                _startEndSav0 = startEnd[0];
                _startEndSav1 = startEnd[1];
            }

            Point3D pnt;
            Vector3D v1, v2;

            switch (order)
            {
                case 0:
                    pnt = _fonct.Value(par);
                    result[0] = pnt.X;
                    result[1] = pnt.Y;
                    result[2] = pnt.Z;
                    break;
                case 1:
                    _fonct.D1(par, out pnt, out v1);
                    result[0] = v1.X;
                    result[1] = v1.Y;
                    result[2] = v1.Z;
                    break;
                case 2:
                    _fonct.D2(par, out pnt, out v1, out v2);
                    result[0] = v2.X;
                    result[1] = v2.Y;
                    result[2] = v2.Z;
                    break;
                default:
                    result[0] = result[1] = result[2] = 0.0;
                    errorCode = 3;
                    break;
            }
        }
    }

    private bool _hasResult;
    private bool _occtDone; // Kerf: AdvApprox's own "done" and figure, for the oracle's comparison with OCCT only
    private double _occtError;
    private BSplineCurve3D? _bSplCurve;
    private double _deviation = double.PositiveInfinity;
    private double _tolerance; // Kerf: the tolerance asked, for IsWithin

    /// <summary>
    /// Approximates Curve within Tol3d, with continuity Order, at most MaxSegments segments and degree at most
    /// MaxDegree.
    /// </summary>
    public ApproxCurve(Curve3D curve, double tol3d, Continuity order, int maxSegments, int maxDegree)
    {
        CurveAdaptor hCurve = new(curve);
        Approximate(hCurve, tol3d, order, maxSegments, maxDegree);
    }

    /// <summary>As the other constructor, for a curve given by an adaptor (which the approximation evaluates).</summary>
    public ApproxCurve(CurveAdaptorBase curve, double tol3d, Continuity order, int maxSegments, int maxDegree)
    {
        Approximate(curve, tol3d, order, maxSegments, maxDegree);
    }

    private void Approximate(CurveAdaptorBase curve, double tol3d, Continuity order, int maxSegments,
                             int maxDegree)
    {
        // Initialisation of input parameters of AdvApprox

        int num1DSS = 0, num2DSS = 0, num3DSS = 1;
        NCollection_HArray1<double>? oneDTolNul = null, twoDTolNul = null;
        NCollection_HArray1<double> threeDTol = new(1, num3DSS);
        threeDTol.Init(tol3d);

        double first = curve.FirstParameter();
        double last = curve.LastParameter();

        int NbInterv_C2 = curve.NbIntervals(C2);
        NCollection_Array1<double> CutPnts_C2 = new(1, NbInterv_C2 + 1);
        curve.Intervals(CutPnts_C2, C2);
        int NbInterv_C3 = curve.NbIntervals(C3);
        NCollection_Array1<double> CutPnts_C3 = new(1, NbInterv_C3 + 1);
        curve.Intervals(CutPnts_C3, C3);
        PrefAndRec cutTool = new(CutPnts_C2, CutPnts_C3);

        _tolerance = tol3d;

        GeomConvert_ApproxCurve_Eval ev = new(curve, first, last);
        ApproxAFunction approx = new(num1DSS,
                                                num2DSS,
                                                num3DSS,
                                                oneDTolNul,
                                                twoDTolNul,
                                                threeDTol,
                                                first,
                                                last,
                                                order,
                                                maxDegree,
                                                maxSegments,
                                                ev,
                                                cutTool);

        _hasResult = approx.HasResult;
        _occtDone = approx.IsDone;

        if (_hasResult)
        {
            NCollection_Array1<Point3D> poles = new(1, approx.NbPoles());
            approx.Poles(1, poles);
            NCollection_HArray1<double> knots = approx.Knots()!;
            NCollection_HArray1<int> mults = approx.Multiplicities()!;
            int degree = approx.Degree();
            _bSplCurve = new BSplineCurve3D(poles, knots, mults, degree);
            _occtError = approx.MaxError(3, 1);
            _deviation = FitDeviation.Of(curve, _bSplCurve, tol3d).Upper;
        }
    }

    /// <summary>
    /// The B-spline approximation (frozen: the same object at each call), or null when there is no result
    /// (<see cref="HasResult"/> false).
    /// </summary>
    public BSplineCurve3D? Curve()
    {
        _bSplCurve?.Freeze();
        return _bSplCurve;
    }

    // The result without freezing it, for ported code that discards this object (GeomConvert's statics).
    internal BSplineCurve3D? InternalCurve() => _bSplCurve;

    /// <summary>Whether the approximation has a result, not necessarily within the required tolerance.</summary>
    public bool HasResult => _hasResult;

    /// <summary>
    /// Kerf (decision 11306): whether there is an approximation proved within the tolerance asked (its proved bound
    /// <see cref="Deviation"/> within it). AdvApprox's "done", which OCCT's callers read as that, is given when it stops cutting,
    /// within or not (an offset curve asked for 1e-7 came back done 0.238 off), so it isn't offered.
    /// </summary>
    public bool IsWithin => _hasResult && _deviation <= _tolerance;

    /// <summary>
    /// Kerf (decision 11306): a proved bound on how far the approximation is from what it stands for at the same
    /// parameter (<see cref="FitDeviation"/>; infinite where none could be proved); infinity without an approximation.
    /// AdvApprox's own figure, made at the points it fitted, isn't read (it can overstate a proved fit, the review of
    /// f476fc251).
    /// </summary>
    public double Deviation => _deviation;

    /// <summary>
    /// AdvApprox's own "done" and error, as OCCT's <c>IsDone</c> and <c>MaxError</c> give them: for comparing the port with
    /// OCCT only, never for whether the approximation is within its tolerance (<see cref="IsWithin"/>; decision 11306).
    /// </summary>
    internal (bool Done, double Error) Occt => (_occtDone, _occtError);

    /// <summary>Writes the maximum error.</summary>
    public void Dump(TextWriter o)
    {
        o.Write("******* Dump of ApproxCurve *******" + '\n');
        o.Write("*******Error   " + Deviation.ToString(CultureInfo.InvariantCulture) + '\n');
    }

    /// <summary>What <see cref="Dump"/> writes.</summary>
    public override string ToString()
    {
        using StringWriter writer = new(CultureInfo.InvariantCulture);
        Dump(writer);
        return writer.ToString();
    }
}
