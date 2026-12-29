// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Face.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Face.lxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Face.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Numerics;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Geometry.CurveKind;
using static Kerf.Engine.Geometry.IsoType;
using static Kerf.Geometry.SurfaceKind;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Measurement;

/// <summary>
/// The surface tool of BRepGProp's surface and volume integrations: a face (its surface, placed and forward) and the
/// current arc of its boundary (a pcurve, or a side of the UV rectangle), with the integration orders and knots
/// chosen for each type of surface and curve.
/// </summary>
/// <remarks>
/// A working object, as OCCT's: the Load methods change the current arc. OCCT copies it by value into
/// BRepGProp_TFunction and BRepGProp_UFunction; the port's copy is the internal copy constructor.
/// </remarks>
internal sealed class FaceIntegrand
{
    private static readonly double Epsilon1 = Epsilon(1.0);

    private readonly FaceSurfaceAdaptor _surface;
    private readonly CurveAdaptor2D _curve;
    private Surface? _faceSurface;
    private Placement _faceLocation;
    private bool _isFaceContextReady;
    private bool _sReverse;
    private readonly bool _isUseSpan;

    /// <summary>
    /// An empty face tool. <paramref name="isUseSpan"/> asks for the spans of a B-spline face
    /// (<see cref="GetUKnots"/>, <see cref="GetTKnots"/>); it has no effect on other faces.
    /// </summary>
    public FaceIntegrand(bool isUseSpan = false)
    {
        // Kerf (decision 3069): the integration walks each Gauss point's line across every knot span, so the surface's span
        // caches are kept for the integrand's life
        _surface = new FaceSurfaceAdaptor();
        _surface.AdaptorSurfaceOriginal().KeepsSpans = true;
        _curve = new CurveAdaptor2D();
        _faceLocation = new Placement();
        _isFaceContextReady = false;
        _sReverse = false;
        _isUseSpan = isUseSpan;
    }

    /// <summary>The face tool of <paramref name="f"/>; see <see cref="FaceIntegrand(bool)"/> for <paramref name="isUseSpan"/>.</summary>
    public FaceIntegrand(in Face f, bool isUseSpan = false)
        : this(isUseSpan)
    {
        Load(f);
    }

    /// <summary>C++ copy construction: the adaptors are shallow-copied, so the copy can be reloaded on its own.</summary>
    internal FaceIntegrand(FaceIntegrand other)
    {
        _surface = (FaceSurfaceAdaptor)other._surface.ShallowCopy();
        _curve = (CurveAdaptor2D)other._curve.ShallowCopy();
        _faceSurface = other._faceSurface;
        _faceLocation = other._faceLocation;
        _isFaceContextReady = other._isFaceContextReady;
        _sReverse = other._sReverse;
        _isUseSpan = other._isUseSpan;
        _vCrossings = other._vCrossings;
    }

    /// <summary>Loads the face: its surface, forward, and whether it is reversed.</summary>
    public void Load(in Face f)
    {
        Shape localShape = f.Oriented(Forward);
        _surface.Initialize(ShapeCasts.Face(localShape));
        _faceSurface = Tool.Surface(_surface.Face(), out _faceLocation);
        _isFaceContextReady = _faceSurface is not null;
        //  mySurface.Initialize(TopoDS::Face(F.Oriented(TopAbs_FORWARD)));
        _sReverse = (f.Orientation == Reversed);
        _vCrossings = null;
    }

    // ---- Kerf: the other way round (decision 89216) ----

    private bool _across;

    /// <summary>
    /// Whether the integration sees the face with its U and V changed over, so that its inner integral runs along V: what
    /// Green's form then gives is the same figure, as the boundary's step is turned a quarter with them. Set for one
    /// adaptive integration at a time (<see cref="RunsAcross"/>); the normal is the face's own either way.
    /// </summary>
    internal bool Across
    {
        get => _across;
        set
        {
            if (_across != value)
            {
                _across = value;
                _vCrossings = null;
            }
        }
    }

    // The least U spans, and how many times the work across, for the face to be integrated across; and how far apart its boundary's
    // arcs may end, of its U range and of its V range
    private const int LeastSpansAcross = 8, WorthAcross = 3;
    private const double ClosedInU = 1e-6, ClosedInV = 1e-3;
    private const int MostArcsAcross = 1000;

    /// <summary>
    /// Whether the face bounded by <paramref name="domain"/> is integrated in much less work across (decision 89216). Green's form
    /// integrates along U, from the face's first, for each point of its boundary, so a long face whose long sides aren't
    /// exact isolines costs the square of its U spans; across, each point costs only its V spans. Only where the boundary
    /// closes in the face's parameters: a small gap along U, nothing to the one form, is what <see cref="Joins"/> says for the
    /// other to add.
    /// Leaves the domain at its start.
    /// </summary>
    internal bool RunsAcross(Domain domain, double[] uBreaks, double[] vBreaks, double eps)
    {
        _joins.Clear();
        Bounds(out double u1, out double u2, out double v1, out double v2);
        int uSpans = Within(uBreaks, u1, u2), vSpans = Within(vBreaks, v1, v2);
        if (IsElementary || uSpans < LeastSpansAcross || uSpans < WorthAcross * vSpans)
        {
            return false;
        }

        double u = _surface.LastUParameter() - _surface.FirstUParameter(), v = _surface.LastVParameter() - _surface.FirstVParameter();
        if (!(double.IsFinite(u) && double.IsFinite(v) && u > 0 && v > 0))
        {
            return false;
        }

        double along = 0, across = 0;
        int alongU = IntegrationSIntOrder(eps), acrossV = ChangedOver(() => IntegrationSIntOrder(eps));
        var starts = new List<Point2D>();
        var ends = new List<Point2D>();
        bool usable = true;
        for (; usable && domain.More(); domain.Next())
        {
            if (starts.Count == MostArcsAcross || !Load(domain.Value()) || !ArcIsPlain())
            {
                usable = false;
                break;
            }

            double first = _curve.FirstParameter(), last = _curve.LastParameter();
            int samples = Math.Clamp(2 * LIntSubs(), 4, 32);
            double du = 0, dv = 0, us = 0, vs = 0, step = (last - first) / samples;
            bool uMoves = false, vMoves = false;
            for (int i = 0; i < samples; i++)
            {
                // Off the middles, where a symmetric arc's derivative may be nought
                _curve.D1(first + (i + 0.37) * step, out Point2D p, out Vector2D d);
                (us, vs) = (us + (p.X - u1) / (u2 - u1), vs + (p.Y - v1) / (v2 - v1));
                (du, dv) = (du + Math.Abs(d.X * step), dv + Math.Abs(d.Y * step));
                uMoves |= Math.Abs(d.X) * (last - first) > StillAcross * u;
                vMoves |= Math.Abs(d.Y) > IsolineSpeed;
            }

            // The intervals, the points on each, and the spans and points of the line from each: to as far as the arc is on average
            along += vMoves ? (LIntSubs() + dv / v * vSpans) * LIntOrder(eps) * (us / samples * uSpans + 1) * alongU : 0;
            across += uMoves ? (LIntSubs() + du / u * uSpans) * ChangedOver(() => LIntOrder(eps)) * (vs / samples * vSpans + 1) * acrossV : 0;
            starts.Add(_curve.Value(first));
            ends.Add(_curve.Value(last));
        }

        ArcCount = starts.Count;
        domain.Init();
        return usable && along > WorthAcross * across && Closes(starts, ends, ClosedInU * u, ClosedInV * v);
    }

    // The boundary's speed across an isoline that MeasurementGauss leaves out as nought (EPS_PARAM); across, how much of the U
    // range the arc would go over at that speed, as an arc of a long parameter over a short range is slow all along
    private const double IsolineSpeed = 1e-12;
    internal const double StillAcross = 1e-15;

    // How far past the face's bounds rounding may put a boundary, of their range
    internal const double Rounding = 1e-11;

    // The widest span over the narrowest from which a face or an arc keeps OCCT's integration
    private const double WildKnots = 1e8;

    /// <summary>
    /// Whether the current arc lies in the surface's own range, by its poles, and neither its knots nor the surface's differ in width
    /// a hundred million times: only such an arc is integrated across or in runs (decisions 89216 and 89217). Past the
    /// range the points are the edge's while the arc's step counts on, which each way round takes differently.
    /// </summary>
    internal bool ArcIsPlain()
    {
        if (_faceSurface is null)
        {
            return false;
        }

        double u1 = double.PositiveInfinity, u2 = double.NegativeInfinity, v1 = u1, v2 = u2;
        void Add(Point2D p) => (u1, u2, v1, v2) = (Math.Min(u1, p.X), Math.Max(u2, p.X), Math.Min(v1, p.Y), Math.Max(v2, p.Y));
        double first = _curve.FirstParameter(), last = _curve.LastParameter();
        switch (_curve.Curve())
        {
            case BSplineCurve2D c:
            {
                int before = 0, multiplicities = 0;
                double narrowest = double.PositiveInfinity, widest = 0;
                for (int k = 1; k < c.KnotCount; k++)
                {
                    multiplicities += c.Multiplicity(k);
                    double width = c.Knot(k + 1) - c.Knot(k);
                    (narrowest, widest) = (Math.Min(narrowest, width), Math.Max(widest, width));
                    if (c.IsPeriodic || c.Knot(k + 1) < first || c.Knot(k) > last)
                    {
                        continue;
                    }

                    // The span's own poles
                    for (int i = Math.Max(before + 1, multiplicities - c.Degree); i <= Math.Min(multiplicities, c.ControlPointCount); i++)
                    {
                        Add(c.Pole(i));
                        before = i;
                    }
                }

                for (int i = 1; c.IsPeriodic && i <= c.ControlPointCount; i++)
                {
                    Add(c.Pole(i));
                }

                if (!(widest < WildKnots * narrowest))
                {
                    return false;
                }

                break;
            }

            case BezierCurve2D c:
                for (int i = 1; i <= c.ControlPointCount; i++)
                {
                    Add(c.Pole(i));
                }

                break;
            default:
                switch (_curve.GetType())
                {
                    case Line:
                        Add(_curve.Value(first));
                        Add(_curve.Value(last));
                        break;
                    case Circle:
                    case Ellipse:
                    {
                        // Opposite points are the centre's either side: the box of the whole of it, or more
                        Point2D a = _curve.Value(first), b = _curve.Value(first + M_PI), c = _curve.Value(first + 0.5 * M_PI);
                        double r = Math.Max(a.DistanceTo(b), 2 * c.DistanceTo(new Point2D(0.5 * (a.X + b.X), 0.5 * (a.Y + b.Y))));
                        Add(new Point2D(0.5 * (a.X + b.X) - r, 0.5 * (a.Y + b.Y) - r));
                        Add(new Point2D(0.5 * (a.X + b.X) + r, 0.5 * (a.Y + b.Y) + r));
                        break;
                    }

                    default:
                        return false;
                }

                break;
        }

        _faceSurface.ParameterBounds(out double su1, out double su2, out double sv1, out double sv2);
        double u = Rounding * (su2 - su1), v = Rounding * (sv2 - sv1);
        return (_faceSurface.IsUPeriodic || (u1 >= su1 - u && u2 <= su2 + u)) && (_faceSurface.IsVPeriodic || (v1 >= sv1 - v && v2 <= sv2 + v)) && KnotsAreTame();
    }

    private bool KnotsAreTame()
    {
        return Tame(SpansOf(isU: true)) && Tame(SpansOf(isU: false));

        // The first and the last may be what the face's bounds leave of a span
        static bool Tame(double[] spans)
        {
            double narrowest = double.PositiveInfinity, widest = 0;
            for (int i = 0; i + 1 < spans.Length; i++)
            {
                double width = spans[i + 1] - spans[i];
                widest = Math.Max(widest, width);
                narrowest = i > 0 && i + 2 < spans.Length ? Math.Min(narrowest, width) : narrowest;
            }

            return double.IsInfinity(narrowest) || widest < WildKnots * narrowest;
        }
    }

    // What a count is with U and V changed over
    private int ChangedOver(Func<int> count)
    {
        _across = true;
        try
        {
            return count();
        }
        finally
        {
            _across = false;
        }
    }

    // The arcs of the boundary RunsAcross went over, and where one's end isn't quite the next one's start: the step between them, in
    // the parameters changed over (as D12d's)
    internal int ArcCount { get; private set; }

    private readonly List<(Point2D Middle, double Step)> _joins = [];

    internal IReadOnlyList<(Point2D Middle, double Step)> Joins => _joins;

    private static int Within(double[] breaks, double first, double last)
    {
        int spans = 0;
        for (int i = 0; i + 1 < breaks.Length; i++)
        {
            spans += breaks[i + 1] > first && breaks[i] < last ? 1 : 0;
        }

        return spans;
    }

    // Whether each arc's end is another's start
    private bool Closes(List<Point2D> starts, List<Point2D> ends, double withinU, double withinV)
    {
        foreach (Point2D end in ends)
        {
            int next = starts.FindIndex(start => Math.Abs(start.X - end.X) <= withinU && Math.Abs(start.Y - end.Y) <= withinV);
            if (next < 0)
            {
                return false;
            }

            Point2D start = starts[next];
            if (start.X != end.X)
            {
                _joins.Add((new Point2D(0.5 * (start.Y + end.Y), 0.5 * (start.X + end.X)), end.X - start.X));
            }

            starts.RemoveAt(next);
        }

        return true;
    }

    /// <summary>The number of points for an accurate integration in the U direction.</summary>
    public int UIntegrationOrder() => _across ? OrderInV() : OrderInU();

    /// <summary>The number of points for an accurate integration in the V direction.</summary>
    public int VIntegrationOrder() => _across ? OrderInU() : OrderInV();

    private int OrderInU()
    {
        int nu;
        switch (_surface.GetType())
        {
            case Plane:
                nu = 4;
                break;

            case SurfaceKind.BezierSurface:
            {
                nu = ((global::Kerf.Geometry.BezierSurface)_surface.GeomSurfaceOriginal()!).UDegree + 1;
                nu = Max(4, nu);
            }

                break;
            case SurfaceKind.BSplineSurface:
            {
                int a = ((global::Kerf.Geometry.BSplineSurface)_surface.GeomSurfaceOriginal()!).UDegree + 1;
                int b = ((global::Kerf.Geometry.BSplineSurface)_surface.GeomSurfaceOriginal()!).UKnotCount - 1;
                nu = Max(4, a * b);
            }

                break;
            default:
                nu = 9;
                break;
        }

        return Max(8, 2 * nu);
    }

    private int OrderInV()
    {
        int nv;
        switch (_surface.GetType())
        {
            case Plane:
                nv = 4;
                break;

            case SurfaceKind.BezierSurface:
            {
                nv = ((global::Kerf.Geometry.BezierSurface)_surface.GeomSurfaceOriginal()!).VDegree + 1;
                nv = Max(4, nv);
            }

                break;
            case SurfaceKind.BSplineSurface:
            {
                int a = ((global::Kerf.Geometry.BSplineSurface)_surface.GeomSurfaceOriginal()!).VDegree + 1;
                int b = ((global::Kerf.Geometry.BSplineSurface)_surface.GeomSurfaceOriginal()!).VKnotCount - 1;
                nv = Max(4, a * b);
            }

                break;
            default:
                nv = 9;
                break;
        }

        return Max(8, 2 * nv);
    }

    /// <summary>True if the face is not trimmed.</summary>
    public bool NaturalRestriction() => Tool.NaturalRestriction(_surface.Face());

    /// <summary>The face, forward.</summary>
    public Face GetFace() => _surface.Face();

    /// <summary>The point of parameter U on the current boundary curve.</summary>
    public Point2D Value2d(double u) => _curve.Value(u);

    /// <summary>The number of points along the current boundary curve for an accurate integration.</summary>
    public int IntegrationOrder()
    {
        int n;

        switch (_curve.GetType())
        {
            case Line:
                n = 2;
                break;

            case Circle:
            case Ellipse:
            case Hyperbola:
                n = 9;
                break;

            case Parabola:
                n = 9;
                break;

            case BezierCurve:
            {
                n = ((BezierCurve2D)_curve.Curve()!).Degree + 1;
            }

                break;
            case BSplineCurve:
            {
                int a = ((BSplineCurve2D)_curve.Curve()!).Degree + 1;
                int b = ((BSplineCurve2D)_curve.Curve()!).KnotCount - 1;
                n = a * b;
            }

                break;
            default:
                n = 9;
                break;
        }

        return Max(4, 2 * n);
    }

    /// <summary>The parametric bounds of the face.</summary>
    public void Bounds(out double u1, out double u2, out double v1, out double v2)
    {
        u1 = _surface.FirstUParameter();
        u2 = _surface.LastUParameter();
        v1 = _surface.FirstVParameter();
        v2 = _surface.LastVParameter();
        if (_across)
        {
            (u1, u2, v1, v2) = (v1, v2, u1, u2);
        }
    }

    /// <summary>Loads the boundary arc of the edge; false if the edge has no pcurve on the face.</summary>
    public bool Load(in Edge e)
    {
        double a, b;
        if (!_isFaceContextReady)
        {
            return false;
        }

        Curve2D? c = Tool.CurveOnSurface(e, _faceSurface, _faceLocation, out a, out b);
        if (c is null)
        {
            return false;
        }

        if (e.Orientation == Reversed)
        {
            double x = a;
            a = c.ReversedParameter(b);
            b = c.ReversedParameter(x);
            c = c.Reversed();
        }

        _curve.Load(c, a, b);
        return true;
    }

    /// <summary>The point of parameters (U, V) on the face and the normal there (D1U ^ D1V, reversed with the face).</summary>
    public void Normal(double u, double v, out Point3D p, out Vector3D vNor)
    {
        // The surface's own, so that what is kept of an integration across isn't read back along, nor the other way round
        if (_across)
        {
            (u, v) = (v, u);
        }

        // Kerf (decision 3021): what an integration of this face about another point evaluated here, given back
        if (Tape is { } tape && tape.TryRead(u, v, out p, out vNor))
        {
            return;
        }
        _surface.D1(u, v, out p, out Vector3D d1U, out Vector3D d1V);
        vNor = d1U.Cross(d1V);
        if (_sReverse)
        {
            vNor = vNor.Reversed();
        }
        Tape?.Write(u, v, p, vNor);
    }

    /// <summary>Kerf (decision 3021): where this face's evaluations are recorded for, or given back from, another integration
    /// of it; null for none.</summary>
    internal NormalTape? Tape { get; set; }

    //  APO 17.04.2002 (OCC104)
    // This is functions that calculate coeff. to optimize "integration order".
    // They had been produced experimentally for some hard example.
    private const double As = -0.15, Al = -0.50, B = 1.0, C = 0.75, D = 0.25;

    private static double SCoeff(double eps) => eps < 0.1 ? As * (B + Math.Log10(eps)) + C : C;

    private static double LCoeff(double eps) => eps < 0.1 ? Al * (B + Math.Log10(eps)) + D : D;

    /// <summary>The number of Gauss points over the surface for the relative precision <paramref name="eps"/>.</summary>
    public int SIntOrder(double eps)
    {
        int nv, nu;
        switch (_surface.GetType())
        {
            case Plane:
                nu = 1;
                nv = 1;
                break;
            case SurfaceKind.Cylinder:
                nu = 2;
                nv = 1;
                break;
            case SurfaceKind.Cone:
                nu = 2;
                nv = 1;
                break;
            case SurfaceKind.Sphere:
                nu = 2;
                nv = 2;
                break;
            case SurfaceKind.Torus:
                nu = 2;
                nv = 2;
                break;
            case SurfaceKind.BezierSurface:
                nv = ((global::Kerf.Geometry.BezierSurface)_surface.GeomSurfaceOriginal()!).VDegree;
                nu = ((global::Kerf.Geometry.BezierSurface)_surface.GeomSurfaceOriginal()!).UDegree;
                break;
            case SurfaceKind.BSplineSurface:
                nv = ((global::Kerf.Geometry.BSplineSurface)_surface.GeomSurfaceOriginal()!).VDegree;
                nu = ((global::Kerf.Geometry.BSplineSurface)_surface.GeomSurfaceOriginal()!).UDegree;
                break;
            default:
                nu = 2;
                nv = 2;
                break;
        }

        return Min(RealToInt(Math.Ceiling(SCoeff(eps) * Max((nu + 1), (nv + 1)))), NumericTables.GaussPointsMax());
    }

    /// <summary>The number of subintervals in U over the surface.</summary>
    public int SUIntSubs()
    {
        int n;
        switch (_surface.GetType())
        {
            case Plane:
                n = 2;
                break;
            case SurfaceKind.Cylinder:
                n = 4;
                break;
            case SurfaceKind.Cone:
                n = 4;
                break;
            case SurfaceKind.Sphere:
                n = 4;
                break;
            case SurfaceKind.Torus:
                n = 4;
                break;
            case SurfaceKind.BezierSurface:
                n = 2;
                break;
            case SurfaceKind.BSplineSurface:
                n = ((global::Kerf.Geometry.BSplineSurface)_surface.GeomSurfaceOriginal()!).UKnotCount;
                break;
            default:
                n = 2;
                break;
        }

        return n - 1;
    }

    /// <summary>The number of subintervals in V over the surface.</summary>
    public int SVIntSubs()
    {
        int n;
        switch (_surface.GetType())
        {
            case Plane:
                n = 2;
                break;
            case SurfaceKind.Cylinder:
                n = 2;
                break;
            case SurfaceKind.Cone:
                n = 2;
                break;
            case SurfaceKind.Sphere:
                n = 3;
                break;
            case SurfaceKind.Torus:
                n = 4;
                break;
            case SurfaceKind.BezierSurface:
                n = 2;
                break;
            case SurfaceKind.BSplineSurface:
                n = ((global::Kerf.Geometry.BSplineSurface)_surface.GeomSurfaceOriginal()!).VKnotCount;
                break;
            default:
                n = 2;
                break;
        }

        return n - 1;
    }

    /// <summary>Fills <paramref name="knots"/> (SUIntSubs() + 1 values) with the U bounds of the subintervals.</summary>
    public void UKnots(NCollection_Array1<double> knots)
    {
        switch (_surface.GetType())
        {
            case Plane:
                knots[1] = _surface.FirstUParameter();
                knots[2] = _surface.LastUParameter();
                break;
            case SurfaceKind.Cylinder:
            case SurfaceKind.Cone:
            case SurfaceKind.Sphere:
            case SurfaceKind.Torus:
                knots[1] = 0.0;
                knots[2] = M_PI * 2.0 / 3.0;
                knots[3] = M_PI * 4.0 / 3.0;
                knots[4] = M_PI * 6.0 / 3.0;
                break;
            case SurfaceKind.BSplineSurface:
            {
                NCollection_Array1<double> srcKnots = ((global::Kerf.Geometry.BSplineSurface)_surface.GeomSurfaceOriginal()!).InternalUKnots();
                for (int i = knots.Lower(); i <= knots.Upper(); i++)
                {
                    knots[i] = srcKnots[i];
                }
            }

                break;
            default:
                knots[1] = _surface.FirstUParameter();
                knots[2] = _surface.LastUParameter();
                break;
        }
    }

    /// <summary>Fills <paramref name="knots"/> (SVIntSubs() + 1 values) with the V bounds of the subintervals.</summary>
    public void VKnots(NCollection_Array1<double> knots)
    {
        switch (_surface.GetType())
        {
            case Plane:
            case SurfaceKind.Cylinder:
            case SurfaceKind.Cone:
                // the V bounds (OCCT took the U bounds, here and below: decision 1469)
                knots[1] = _surface.FirstVParameter();
                knots[2] = _surface.LastVParameter();
                break;
            case SurfaceKind.Sphere:
                knots[1] = -M_PI / 2.0;
                knots[2] = 0.0;
                knots[3] = +M_PI / 2.0;
                break;
            case SurfaceKind.Torus:
                knots[1] = 0.0;
                knots[2] = M_PI * 2.0 / 3.0;
                knots[3] = M_PI * 4.0 / 3.0;
                knots[4] = M_PI * 6.0 / 3.0;
                break;
            case SurfaceKind.BSplineSurface:
            {
                NCollection_Array1<double> srcKnots = ((global::Kerf.Geometry.BSplineSurface)_surface.GeomSurfaceOriginal()!).InternalVKnots();
                for (int i = knots.Lower(); i <= knots.Upper(); i++)
                {
                    knots[i] = srcKnots[i];
                }
            }

                break;
            default:
                knots[1] = _surface.FirstVParameter();
                knots[2] = _surface.LastVParameter();
                break;
        }
    }

    /// <summary>The number of Gauss points along the current boundary curve for the relative precision <paramref name="eps"/>.</summary>
    public int LIntOrder(double eps)
    {
        if (_across)
        {
            // Kerf (decision 89216): the arc is broken at every span of the surface it crosses, so each piece needs the order
            // of one span and of its own degree, not of all the spans the arc goes over; half as much more for the precision as
            // OCCT gives a whole arc, as what is missed is split
            int own = _curve.GetType() is Line ? 1 : ArcDegree;
            return Min(RealToInt(Math.Ceiling(Math.Max(1.0, 0.5 * LCoeff(eps)) * (Max(own, IntegrationSIntOrder(1.0)) + 1))), NumericTables.GaussPointsMax());
        }

        Box2d box = new();

        Add2dCurve.Add(_curve, 1.0e-7, ref box);
        double xmin, xmax, ymin, ymax;
        box.Get(out xmin, out ymin, out xmax, out ymax);
        double vmin = _surface.FirstVParameter();
        double vmax = _surface.LastVParameter();

        double dv = (vmax - vmin);
        double r = (dv > Epsilon1 ? Min((ymax - ymin) / dv, 1.0) : 1.0);

        int rInt = RealToInt(Math.Ceiling(SVIntSubs() * r));
        int lSubs = LIntSubs();

        //  double NL, NS = std::max(SIntOrder(1.0)*anRInt/LIntSubs(), 1);
        double nl, ns = Max(SIntOrder(1.0) * rInt / lSubs, 1);
        switch (_curve.GetType())
        {
            case Line:
                nl = 1;
                break;
            case Circle:
                nl = 2 * 3;
                break; // correction for the spans of converted curve
            case Ellipse:
                nl = 2 * 3;
                break; //
            case Parabola:
                nl = 2 * 3;
                break;
            case Hyperbola:
                nl = 3 * 3;
                break;
            case BezierCurve:
                nl = ((BezierCurve2D)_curve.Curve()!).Degree;
                break;
            case BSplineCurve:
                nl = ((BSplineCurve2D)_curve.Curve()!).Degree;
                break;
            default:
                nl = 3 * 3;
                break;
        }

        nl = Max(nl, ns);

        int nn = RealToInt(lSubs <= 4 ? Math.Ceiling(LCoeff(eps) * (nl + 1)) : nl + 1);

        return Min(nn, NumericTables.GaussPointsMax());
    }

    /// <summary>The number of subintervals of the current boundary curve.</summary>
    public int LIntSubs()
    {
        int n;
        switch (_curve.GetType())
        {
            case Line:
                n = 2;
                break;
            case Circle:
            case Ellipse:
                n = 4;
                break;
            case Parabola:
            case Hyperbola:
                n = 2;
                break;
            case BSplineCurve:
                n = ((BSplineCurve2D)_curve.Curve()!).KnotCount;
                break;
            default:
                n = 2;
                break;
        }

        return n - 1;
    }

    /// <summary>Fills <paramref name="knots"/> (LIntSubs() + 1 values) with the bounds of the subintervals of the current curve.</summary>
    public void LKnots(NCollection_Array1<double> knots)
    {
        switch (_curve.GetType())
        {
            case Line:
                knots[1] = _curve.FirstParameter();
                knots[2] = _curve.LastParameter();
                break;
            case Circle:
            case Ellipse:
                knots[1] = 0.0;
                knots[2] = M_PI * 2.0 / 3.0;
                knots[3] = M_PI * 4.0 / 3.0;
                knots[4] = M_PI * 6.0 / 3.0;
                break;
            case Parabola:
            case Hyperbola:
                knots[1] = _curve.FirstParameter();
                knots[2] = _curve.LastParameter();
                break;
            case BSplineCurve:
            {
                NCollection_Array1<double> srcKnots = ((BSplineCurve2D)_curve.Curve()!).InternalKnots();
                for (int i = knots.Lower(); i <= knots.Upper(); i++)
                {
                    knots[i] = srcKnots[i];
                }
            }

                break;
            default:
                knots[1] = _curve.FirstParameter();
                knots[2] = _curve.LastParameter();
                break;
        }
    }

    // ---- Kerf: where the adaptive integration breaks its intervals (unit 15E15, decisions 2455 and 2978) ----
    //
    // OCCT's SUIntSubs and UKnots give one interval to an offset, extrusion or revolution surface whatever its basis, and
    // LKnots breaks a boundary only at its own knots. Gauss points have no point inside a span they straddle that is short
    // beside its neighbours, nor near the ends of a rational span whose weights differ widely, and the two orders the
    // estimate compares then agree far from the integral (a prism of a cubic with a span of 0.005, 2.3% out; a revolved
    // polyline with a span of 1e-5, 79%). The adaptive path breaks at every knot of the surface or its basis, graded in
    // rational spans (IntegrationSpans), and a boundary at its own spans and where it crosses the surface's V spans. OCCT's
    // methods above are kept as they are for the oracle's comparisons; only MeasurementGauss's adaptive form calls these.

    /// <summary>Whether the face's surface is a plane, cylinder, cone, sphere or torus, where the adaptive estimate is
    /// taken as it stands (decision 2456).</summary>
    public bool IsElementary => _surface.GetType() is Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus;

    /// <summary>
    /// The number of Gauss points over the surface for the adaptive integration (decision 2979): <see cref="SIntOrder"/>, but
    /// for a swept or offset surface by its basis's degrees, as OCCT has it for a B-spline surface, where OCCT takes every
    /// such surface as of degree 2: on a quintic's extrusion its five points and four agreed 1e-6 from the area, ten times
    /// finer too.
    /// </summary>
    public int IntegrationSIntOrder(double eps)
    {
        if (IsElementary || IntegrationSpans.Degrees(_surface.GeomSurfaceOriginal()) is not (int nu, int nv))
        {
            return SIntOrder(eps);
        }

        return Max(SIntOrder(eps), Min(RealToInt(Math.Ceiling(SCoeff(eps) * Max(nu + 1, nv + 1))), NumericTables.GaussPointsMax()));
    }

    /// <summary>The U bounds of the surface's spans for the adaptive integration: <see cref="UKnots"/>, with every knot of
    /// the surface or its basis and the graded breaks of its rational spans (decision 2978).</summary>
    public double[] IntegrationUKnots() => IntegrationKnots(isU: !_across);

    /// <summary>The V bounds of the surface's spans for the adaptive integration (see <see cref="IntegrationUKnots"/>).</summary>
    public double[] IntegrationVKnots() => IntegrationKnots(isU: _across);

    private double[] IntegrationKnots(bool isU)
    {
        bool elementary = IsElementary;
        bool own = elementary || _surface.GetType() is SurfaceKind.BezierSurface or SurfaceKind.BSplineSurface;
        int n = own ? (isU ? SUIntSubs() : SVIntSubs()) : (isU ? _surface.NbUIntervals(Continuity.C2) : _surface.NbVIntervals(Continuity.C2));
        var knots = new NCollection_Array1<double>(1, n + 1);
        if (own)
        {
            if (isU)
            {
                UKnots(knots);
            }
            else
            {
                VKnots(knots);
            }
        }
        else if (isU)
        {
            _surface.UIntervals(knots, Continuity.C2);
        }
        else
        {
            _surface.VIntervals(knots, Continuity.C2);
        }

        if (elementary)
        {
            return knots.AsSpan().ToArray();
        }

        // Every knot and the rational spans' grades (decision 2978): a polynomial B-spline face's knots are UKnots already.
        // Every distinct knot is kept, however crowded (decision 3152): knots k⁸ from 0 put a fiftieth of the area within
        // 1e-12 of the edge, which merged into one break and was integrated as nothing
        double apart = IntegrationSpans.ApartKeeping(_surface.GeomSurfaceOriginal(), isU);
        return IntegrationSpans.Merge(knots.AsSpan(), SpansOf(isU), apart);
    }

    // The surface's own spans over the face's bounds in U or V, both bounds included
    private double[] SpansOf(bool isU) => IntegrationSpans.OfSurface(_surface.GeomSurfaceOriginal(), isU,
                                                                     isU ? _surface.FirstUParameter() : _surface.FirstVParameter(),
                                                                     isU ? _surface.LastUParameter() : _surface.LastVParameter(),
                                                                     everyKnot: true);

    // The surface's V breaks inside its bounds, which a boundary is broken where it crosses (none on an elementary face):
    // computed once a face, forgotten when another is loaded
    private double[]? _vCrossings;

    /// <summary>Whether OCCT's <see cref="LKnots"/> are the current arc's breaks as they stand: an elementary face's arc that
    /// is a line or a conic, which has no spans of its own and no V spans to cross, so nothing need be made.</summary>
    public bool LKnotsSuffice => IsElementary && _curve.GetType() is Line or Circle or Ellipse or Hyperbola or Parabola;

    /// <summary>Whether the current arc is a B-spline or Bézier curve on the face, which OCCT's fixed Gauss points integrate
    /// whole, whatever its spans (decision 3092).</summary>
    public bool ArcIsSpline => _curve.GetType() is BSplineCurve or BezierCurve;

    /// <summary>The degree of the current arc, a <see cref="ArcIsSpline">spline</see>, plus one where it's rational.</summary>
    public int ArcDegree => _curve.Curve() switch
    {
        BSplineCurve2D c => c.Degree + (c.IsRational ? 1 : 0),
        BezierCurve2D c => c.Degree + (c.IsRational ? 1 : 0),
        _ => 9,
    };

    /// <summary>
    /// The bounds of the current boundary arc's subintervals for the adaptive integration (decision 2978): <see cref="LKnots"/>,
    /// the arc's own knots and graded rational spans, and the parameters where it crosses one of the surface's V spans, so
    /// that the boundary integral, which runs over V along the arc, breaks where the surface's parametrisation does.
    /// </summary>
    public double[] IntegrationLKnots()
    {
        var occt = new NCollection_Array1<double>(1, LIntSubs() + 1);
        LKnots(occt);
        double first = _curve.FirstParameter(), last = _curve.LastParameter();
        // Kerf (decision 3156): one rule for every merge on this path, as the surface's spans (3152): breaks closer than
        // 1e-12 merge only where neither list is crowded closer than that, so a crowded pcurve's knots stay apart
        double ownApart = Math.Min(IntegrationSpans.ApartKeeping(_curve.Curve()), IntegrationSpans.ApartKeeping(occt.AsSpan()));
        double[] own = IntegrationSpans.Merge(occt.AsSpan(), IntegrationSpans.OfCurve(_curve.Curve(), first, last, everyKnot: true),
                                              ownApart);
        double[] crossings = VCrossings();
        // Kerf (decision 89216): across, the spans' ends the inner lines go over too, where a surface may only be continuous and
        // the line's integral has a kink as the arc passes. Along, those would be a break at every U span
        double[] ends = _across ? InnerCrossings() : [];
        if (crossings.Length + ends.Length == 0 || !(last > first))
        {
            return own;
        }

        var at = new List<double>();
        AddCrossings(at, own, first, last, crossings, inU: _across);
        AddCrossings(at, own, first, last, ends, inU: false);
        if (at.Count == 0)
        {
            return own;
        }

        at.Sort();
        // Kerf (decision 3156): the crossings of crowded V spans are as crowded, and with the arc's ends they stay apart.
        // Merged at 1e-12, a crowd in V became one break (area -0.97% on k⁸ V knots over 100 spans), and with V knots
        // crowded at both ends the crossings just before the arc's end were kept and its end merged into them (-1.0%)
        at.Insert(0, first);
        at.Add(last);
        double atApart = IntegrationSpans.ApartKeeping(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(at));
        return IntegrationSpans.Merge(own, at.ToArray()[1..^1], Math.Min(ownApart, atApart));
    }

    // Where the current arc passes one of the breaks, in U or in V
    private void AddCrossings(List<double> at, double[] own, double first, double last, double[] breaks, bool inU)
    {
        if (breaks.Length == 0)
        {
            return;
        }

        if (_curve.GetType() == Line)
        {
            // Both are linear along a line: exactly
            _curve.D1(first, out Point2D p0, out Vector2D d);
            (double start, double speed) = inU ? (p0.X, d.X) : (p0.Y, d.Y);
            if (Math.Abs(speed) > 0)
            {
                foreach (double k in breaks)
                {
                    double t = first + (k - start) / speed;
                    if (t > first && t < last)
                    {
                        at.Add(t);
                    }
                }
            }

            return;
        }

        // Bracketed between points on each of the arc's own spans, then bisected
        const int Samples = 8;
        for (int i = 0; i + 1 < own.Length; i++)
        {
            double a = Math.Max(own[i], first), b = Math.Min(own[i + 1], last);
            if (!(b > a))
            {
                continue;
            }

            Kerf.Cancellation.ThrowIfRequested();
            double ta = a, va = Coordinate(a, inU), da = Speed(a, inU);
            for (int k = 1; k <= Samples; k++)
            {
                double tb = k == Samples ? b : a + (b - a) * k / Samples, db = Speed(tb, inU);
                if (da * db < 0)
                {
                    // Kerf (decision 89216): the arc turns between the points: over a break and back, if one is there
                    double turn = Turn(ta, tb, da, inU);
                    AddBetween(ref va, ta, turn, last: false);
                    ta = turn;
                }

                AddBetween(ref va, ta, tb, k == Samples);
                (ta, da) = (tb, db);
            }
        }

        void AddBetween(ref double va, double ta, double tb, bool last)
        {
            double vb = Coordinate(tb, inU);
            double hi = Math.Max(va, vb);
            int from = Array.BinarySearch(breaks, Math.Min(va, vb));
            for (int i = from >= 0 ? from : ~from; i < breaks.Length && breaks[i] <= hi; i++)
            {
                double k = breaks[i];
                if ((va - k) * (vb - k) < 0)
                {
                    at.Add(Bisect(ta, tb, va - k, k, inU));
                }
                else if (vb == k && va != k && !last)
                {
                    at.Add(tb);
                }
            }

            va = vb;
        }
    }

    private double Coordinate(double t, bool inU) => inU ? _curve.Value(t).X : _curve.Value(t).Y;

    // How fast it moves, looked at only across: along, an arc's turns are left as they were
    private double Speed(double t, bool inU)
    {
        if (!_across)
        {
            return 0.0;
        }

        _curve.D1(t, out _, out Vector2D d);
        return inU ? d.X : d.Y;
    }

    private double Turn(double a, double b, double da, bool inU)
    {
        for (int i = 0; i < 40 && b - a > 1e-12 * Math.Max(1, Math.Abs(a)); i++)
        {
            double m = 0.5 * (a + b);
            if (Speed(m, inU) * da > 0)
            {
                a = m;
            }
            else
            {
                b = m;
            }
        }

        return 0.5 * (a + b);
    }

    private double Bisect(double a, double b, double fa, double vk, bool inU)
    {
        for (int i = 0; i < 60 && b - a > 1e-15 * Math.Max(1, Math.Abs(a)); i++)
        {
            double m = 0.5 * (a + b), fm = Coordinate(m, inU) - vk;
            if ((fa < 0) == (fm < 0))
            {
                (a, fa) = (m, fm);
            }
            else
            {
                b = m;
            }
        }

        return 0.5 * (a + b);
    }

    // The ends of the surface's V spans inside its bounds
    private double[] InnerCrossings()
    {
        double[] spans = SpansOf(isU: false);
        return spans.Length > 2 ? spans[1..^1] : [];
    }

    private double[] VCrossings()
    {
        if (_vCrossings is null)
        {
            if (IsElementary)
            {
                _vCrossings = [];
            }
            else
            {
                double[] spans = SpansOf(isU: _across);
                _vCrossings = spans.Length > 2 ? spans[1..^1] : [];
            }
        }

        return _vCrossings;
    }

    /// <summary>The parameter of the start point of the current arc.</summary>
    public double FirstParameter() => _curve.FirstParameter();

    /// <summary>The parameter of the end point of the current arc.</summary>
    public double LastParameter() => _curve.LastParameter();

    /// <summary>The point of parameter U of the current boundary curve and the first derivative there.</summary>
    public void D12d(double u, out Point2D p, out Vector2D v1)
    {
        _curve.D1(u, out p, out v1);
        if (_across)
        {
            // The loop runs the other way round in the parameters changed over
            (p, v1) = (new Point2D(p.Y, p.X), new Vector2D(v1.Y, -v1.X));
        }
    }

    /// <summary>
    /// Loads a side of the UV rectangle of the face as the current arc: with <see cref="IsoU"/> the left
    /// (<paramref name="isFirstParam"/>) or right side, with <see cref="IsoV"/> the bottom or top one.
    /// </summary>
    public void Load(bool isFirstParam, IsoType isoType)
    {
        double len;
        double u1;
        double u2;
        double v1;
        double v2;
        Point2D loc = new();
        Direction2D dir = new();

        Bounds(out u1, out u2, out v1, out v2);

        if (isoType == IsoU)
        {
            len = v2 - v1;

            if (isFirstParam)
            {
                loc = loc.WithCoord(u1, v2);
                dir = dir.WithCoord(0.0, -1.0);
            }
            else
            {
                loc = loc.WithCoord(u2, v1);
                dir = dir.WithCoord(0.0, 1.0);
            }
        }
        else if (isoType == IsoV)
        {
            len = u2 - u1;

            if (isFirstParam)
            {
                loc = loc.WithCoord(u1, v1);
                dir = dir.WithCoord(1.0, 0.0);
            }
            else
            {
                loc = loc.WithCoord(u2, v2);
                dir = dir.WithCoord(-1.0, 0.0);
            }
        }
        else
        {
            return;
        }

        Curve2D lin = new LineCurve2D(loc, dir);

        _curve.Load(lin, 0.0, len);
    }

    private static void GetRealKnots(double min,
                                     double max,
                                     NCollection_HArray1<double> knots,
                                     out NCollection_HArray1<double> realKnots)
    {
        int i = knots.Lower() - 1;
        int iU = knots.Upper();
        int startI = 0;
        int endI = 0;
        double tol = global::Kerf.Engine.Foundation.Precision.Confusion();

        while (++i < iU)
        {
            if (startI == 0 && knots.Value(i) > min + tol)
            {
                startI = i;
            }

            if (endI == 0 && knots.Value(i + 1) > max - tol)
            {
                endI = i;
            }

            if (startI != 0 && endI != 0)
            {
                break;
            }
        }

        if (startI == 0)
        {
            startI = iU;
        }

        int nbNode = Max(0, endI - startI + 1) + 2;
        int j;

        realKnots = new NCollection_HArray1<double>(1, nbNode);
        realKnots.SetValue(1, min);
        realKnots.SetValue(nbNode, max);

        for (i = 2, j = startI; j <= endI; i++, j++)
        {
            realKnots.SetValue(i, knots.Value(j));
        }
    }

    private static void GetCurveKnots(double min,
                                      double max,
                                      CurveAdaptor2D curve,
                                      out NCollection_HArray1<double> knots)
    {
        bool isSBSpline = curve.GetType() == BSplineCurve;

        if (isSBSpline)
        {
            BSplineCurve2D crv;
            NCollection_HArray1<double> crvKnots;

            crv = (BSplineCurve2D)curve.Curve()!;
            crvKnots = new NCollection_HArray1<double>(crv.InternalKnots());
            GetRealKnots(min, max, crvKnots, out knots);
        }
        else
        {
            knots = new NCollection_HArray1<double>(1, 2);
            knots.SetValue(1, min);
            knots.SetValue(2, max);
        }
    }

    /// <summary>
    /// The U knots of the face in [theUMin, theUMax]: theUMin, the knots of a B-spline face (or of the B-spline basis
    /// curve of an extrusion) strictly inside, in increasing order, if the face uses spans, then theUMax.
    /// </summary>
    public NCollection_HArray1<double> GetUKnots(double uMin, double uMax)
    {
        NCollection_HArray1<double> theUKnots;
        bool isSBSpline = _surface.GetType() == SurfaceKind.BSplineSurface;
        bool isCBSpline = false;

        if (!isSBSpline)
        {
            if (_surface.GetType() == SurfaceOfExtrusion)
            {
                var curve = new CurveAdaptor();
                Surface surf = _surface.GeomSurfaceOriginal()!;

                curve.Load(((ExtrusionSurface)surf).BasisCurve);
                isCBSpline = curve.GetType() == BSplineCurve;
            }
        }

        if (_isUseSpan && (isSBSpline || isCBSpline))
        {
            NCollection_HArray1<double> knots;

            if (isSBSpline)
            {
                Surface surf = _surface.GeomSurfaceOriginal()!;
                global::Kerf.Geometry.BSplineSurface bSplSurf;

                bSplSurf = (global::Kerf.Geometry.BSplineSurface)surf;
                knots = new NCollection_HArray1<double>(bSplSurf.InternalUKnots());
            }
            else
            {
                var curve = new CurveAdaptor();
                Surface surf = _surface.GeomSurfaceOriginal()!;
                BSplineCurve3D bSplCurve;

                curve.Load(((ExtrusionSurface)surf).BasisCurve);
                bSplCurve = curve.BSpline();
                knots = new NCollection_HArray1<double>(bSplCurve.InternalKnots());
            }

            GetRealKnots(uMin, uMax, knots, out theUKnots);
        }
        else
        {
            theUKnots = new NCollection_HArray1<double>(1, 2);
            theUKnots.SetValue(1, uMin);
            theUKnots.SetValue(2, uMax);
        }

        return theUKnots;
    }

    /// <summary>
    /// The T knots of the current arc in [theTMin, theTMax]: theTMin, the knots of a B-spline arc strictly inside, in
    /// increasing order, if the face is a B-spline using spans, then theTMax.
    /// </summary>
    public NCollection_HArray1<double> GetTKnots(double tMin, double tMax)
    {
        NCollection_HArray1<double> theTKnots;
        bool isBSpline = _surface.GetType() == SurfaceKind.BSplineSurface;

        if (_isUseSpan && isBSpline)
        {
            // OCCT copies the V knots of the face here and doesn't use them
            NCollection_HArray1<double> surfKnots;
            Surface surf = _surface.GeomSurfaceOriginal()!;
            global::Kerf.Geometry.BSplineSurface bSplSurf;

            bSplSurf = (global::Kerf.Geometry.BSplineSurface)surf;
            surfKnots = new NCollection_HArray1<double>(bSplSurf.InternalVKnots());
            _ = surfKnots;
            GetCurveKnots(tMin, tMax, _curve, out theTKnots);
        }
        else
        {
            theTKnots = new NCollection_HArray1<double>(1, 2);
            theTKnots.SetValue(1, tMin);
            theTKnots.SetValue(2, tMax);
        }

        return theTKnots;
    }
}
