// Port of: src/ModelingAlgorithms/TKBO/IntTools/IntTools_FClass2d.hxx
// Port of: src/ModelingAlgorithms/TKBO/IntTools/IntTools_FClass2d.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1995-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Intersection.TwoD;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Orientation;
using static Kerf.Topology.Containment;

namespace Kerf.Engine.Classification;

/// <summary>
/// The 2D point classifier of a face used by the Boolean component: each wire is sampled once into a polygon
/// (<see cref="Class2d"/>), and points the polygons can't decide go to <see cref="FClassifier"/> over a
/// face explorer made on the first such point.
/// </summary>
/// <remarks>
/// <para>
/// A working object (decision 21), cached per face by <see cref="IntersectionContext.FClass2d"/>. Its queries keep no
/// result-changing state: the only thing they change is the lazily made face explorer, whose probing restarts at
/// every classification (decision 723).
/// </para>
/// <para>
/// OCCT's DEBUG_PCLASS_POLYGON block (DrawTrSurf) is left out.
/// </para>
/// </remarks>
internal sealed class FaceClassifier2D
{
    private readonly NCollection_Sequence<Class2d> _tabClass = new();
    private readonly NCollection_Sequence<int> _tabOrien = new();
    private double _toluv;
    private Face _face;
    // The period of the surface, set in U1..U2, V1..V2 and never read (as decision 221's fields)
#pragma warning disable CS0414
#pragma warning restore CS0414
    private double _umin;
    private double _umax;
    private double _vmin;
    private double _vmax;
    private bool _isHole;

    // OCCT's mutable std::unique_ptr<BRepClass_FaceExplorer>, made by the first query the polygons can't decide.
    private FaceExplorer? _fExplorer;

    // Kerf (decision 3340): each polygon's own sag in U and V, before the tolerance widens it (its tolerances are the
    // larger of the two), so the polygons serve any tolerance; and the index of the holes' boxes, made by the first query
    // of a classifier of many wires
    private readonly List<(double U, double V)> _sags = [];
    private WireIndex? _wireIndex;
    private bool _wireIndexMade;

    /// <summary>Kerf (decision 3340): the fewest wires for which the polygons a point is tested against are found by
    /// their boxes rather than all visited. A hook for tests only: read when a classifier's index is made, not safe to
    /// change while another thread makes one (the tests that change it are in one collection, not run in parallel).</summary>
    internal static int IndexFrom = 16;

    /// <summary>An empty classifier (every point is IN). OCCT leaves its numbers uninitialised; the port's are 0.</summary>
    public FaceClassifier2D()
    {
        _face = new Face();
    }

    /// <summary>The classifier of the face <paramref name="aFace"/> with the tolerance <paramref name="tolUV"/> in its parameter space.</summary>
    public FaceClassifier2D(in Face aFace, double tolUV)
    {
        _toluv = tolUV;
        _face = aFace;
        Init(_face, _toluv);
    }

    /// <summary>True if the last wire sampled with a non-zero area is clockwise (a hole), or no wire was.</summary>
    public bool IsHole => _isHole;

    /// <summary>Initializes the classifier with the face and the tolerance in its parameter space.</summary>
    /// <remarks>
    /// As in OCCT, a second <c>Init</c> appends the new face's polygons to the old ones and keeps the face explorer made
    /// for the old face (occt-issues.md); IntTools_Context never re-initializes a classifier.
    /// </remarks>
    public void Init(in Face aFace, double tolUV)
    {
        bool wireIsNotEmpty, ancienpnt3dinitialise, degenerated;
        int firstpoint, nbEdges;
        int iX, nbs1, nbs, avant, badWire;
        double u, du, tole, tol, pfbid, plbid;
        double flecheU, flecheV, tolVertex1, tolVertex;
        double uFirst, uLast;
        double prCf, prCf2;
        //
        Edge edge;
        Orientation or;
        WireExplorer wExp = new();
        Explorer expF = new(), exp = new();
        Curve2D? c2D;
        Point3D ancienpnt3d = new();
        NCollection_Sequence<Point2D> seqPnt2d = Class2dPoints.Rent();
        Dictionary<int, int> indexMap = new();
        NCollection_Sequence<Vector2D> d1Prev = new();
        NCollection_Sequence<Vector2D> d1Next = new();
        //
        prCf = global::Kerf.Engine.Foundation.Precision.Confusion();
        prCf2 = prCf * prCf;
        _isHole = true;
        Volatile.Write(ref _wireIndex, null);
        _wireIndexMade = false;
        //
        _toluv = tolUV;
        _face = aFace;
        _face.Orient(Forward);
        FaceSurfaceAdaptor surf = new();
        surf.Initialize(aFace, false);
        //
        tole = 0.0;
        tol = 0.0;
        _umin = _vmin = RealLast();
        _umax = _vmax = -_umin;
        badWire = 0;
        //
        // if face has several wires and one of them is bad,
        // it is necessary to process all of them for correct
        // calculation of Umin, Umax, Vmin, Vmax - ifv, 23.08.06
        //
        expF.Init(_face, ShapeKind.Wire);
        for (; expF.More(); expF.Next())
        {
            Wire w = ShapeCasts.Wire(expF.Current());
            //
            firstpoint = 1;
            flecheU = 0.0;
            flecheV = 0.0;
            tolVertex1 = 0.0;
            tolVertex = 0.0;
            wireIsNotEmpty = false;
            ancienpnt3dinitialise = false;
            ancienpnt3d = ancienpnt3d.WithCoord(0.0, 0.0, 0.0);
            //
            seqPnt2d.Clear();
            indexMap.Clear();
            d1Prev.Clear();
            d1Next.Clear();
            //
            // NbEdges
            nbEdges = 0;
            exp.Init(w, ShapeKind.Edge);
            for (; exp.More(); exp.Next())
            {
                nbEdges++;
            }
            //
            wExp.Init(w, _face);
            for (; wExp.More(); wExp.Next())
            {
                nbEdges--;
                edge = wExp.Current();
                or = edge.Orientation;
                if (or != Forward && or != Reversed)
                {
                    continue;
                }
                // Only whether there is one, and its range: a projection kept for the thread is read, not copied (unit 19C)
                c2D = Tool.CurveOnSurfaceToRead(edge, _face, out pfbid, out plbid);
                if (c2D is null)
                {
                    // OCCT returns here, leaving the classifier half built: the wires sampled so far, Umin..Vmax as far
                    // as they got, U1..V2 unset (occt-issues.md)
                    return;
                }
                //
                EdgeCurve2DAdaptor c = new(edge, _face);
                EdgeCurveAdaptor c3d = new();
                //------------------------------------------
                degenerated = false;
                if (Tool.Degenerated(edge) || Tool.IsClosed(edge, _face))
                {
                    degenerated = true;
                }
                //
                Exploration.Vertices(edge, out Vertex va, out Vertex vb);
                //
                tolVertex1 = 0.0;
                tolVertex = 0.0;
                if (va.IsDefault)
                {
                    degenerated = true;
                }
                else
                {
                    tolVertex1 = Tool.Tolerance(va);
                }
                if (vb.IsDefault)
                {
                    degenerated = true;
                }
                else
                {
                    tolVertex = Tool.Tolerance(vb);
                }
                //
                if (tolVertex < tolVertex1)
                {
                    tolVertex = tolVertex1;
                }
                //
                //-- Verification of cases when forgotten to code degenereted
                if (!degenerated)
                {
                    // check that whole curve is located in vicinity of its middle point
                    // (within sphere of Precision::Confusion() diameter)
                    c3d.Initialize(edge, _face);
                    Point3D p3da = c3d.Value(0.5 * (pfbid + plbid));
                    du = plbid - pfbid;
                    const int nbsteps = 10;
                    double prec2 = 0.25 * global::Kerf.Engine.Foundation.Precision.Confusion() * global::Kerf.Engine.Foundation.Precision.Confusion();
                    degenerated = true;
                    for (int i = 0; i <= nbsteps; i++)
                    {
                        double U = pfbid + i * du / nbsteps;
                        Point3D p3db = c3d.Value(U);
                        double r2 = p3da.DistanceSquaredTo(p3db);
                        if (r2 > prec2)
                        {
                            degenerated = false;
                            break;
                        }
                    }
                } // if(!degenerated)
                //-- ----------------------------------------
                tole = Tool.Tolerance(edge);
                if (tole > tol)
                {
                    tol = tole;
                }
                //
                // NbSamples +> nbs
                nbs = Geom2dCurveTool.NbSamples(c);
                if (nbs > 2)
                {
                    nbs *= 4;
                }
                du = (plbid - pfbid) / (double)(nbs - 1);
                //
                if (or == Forward)
                {
                    u = pfbid;
                    uFirst = pfbid;
                    uLast = plbid;
                }
                else
                {
                    u = plbid;
                    uFirst = plbid;
                    uLast = pfbid;
                    du = -du;
                }
                //
                // aPrms
                nbs1 = nbs + 1;
                NCollection_Array1<double> prms = new(1, nbs1);
                //
                if (nbs == 2)
                {
                    double coef = 0.0025;
                    prms[1] = uFirst;
                    prms[2] = uFirst + coef * (uLast - uFirst);
                    prms[3] = uLast;
                }
                else if (nbs > 2)
                {
                    nbs1 = nbs;
                    prms[1] = uFirst;
                    for (iX = 2; iX < nbs1; ++iX)
                    {
                        prms[iX] = u + (iX - 1) * du;
                    }
                    prms[nbs1] = uLast;
                }
                //
                //-- ------------------------------------------------------------
                //-- Check distance uv between the start point of the edge
                //-- and the last point saved in SeqPnt2d
                //-- To to set the first point of the current
                //-- afar from the last saved point
                avant = seqPnt2d.Length();
                for (iX = firstpoint; iX <= nbs1; iX++)
                {
                    bool isRealCurve3d;
                    int ii;
                    double dstX;
                    Point2D P2d;
                    Point3D p3d = new();
                    //
                    u = prms[iX];
                    P2d = c.Value(u);
                    if (P2d.X < _umin)
                    {
                        _umin = P2d.X;
                    }
                    if (P2d.X > _umax)
                    {
                        _umax = P2d.X;
                    }
                    if (P2d.Y < _vmin)
                    {
                        _vmin = P2d.Y;
                    }
                    if (P2d.Y > _vmax)
                    {
                        _vmax = P2d.Y;
                    }
                    //
                    dstX = RealLast();
                    if (!degenerated)
                    {
                        p3d = c3d.Value(u);
                        if (!seqPnt2d.IsEmpty())
                        {
                            if (ancienpnt3dinitialise)
                            {
                                dstX = p3d.DistanceSquaredTo(ancienpnt3d);
                            }
                        }
                    }
                    //
                    isRealCurve3d = true;
                    if (dstX < prCf2)
                    {
                        if (iX > 1)
                        {
                            double dstX1;
                            Point3D midP3d;
                            //
                            midP3d = c3d.Value(0.5 * (u + prms[iX - 1]));
                            dstX1 = p3d.DistanceSquaredTo(midP3d);
                            if (dstX1 < prCf2)
                            {
                                isRealCurve3d = false;
                            }
                        }
                    }
                    //
                    if (isRealCurve3d)
                    {
                        if (!degenerated)
                        {
                            ancienpnt3d = p3d;
                            ancienpnt3dinitialise = true;
                        }
                        seqPnt2d.Append(P2d);
                    }
                    //
                    ii = seqPnt2d.Length();
                    if (ii > (avant + 4))
                    {
                        double ul, dU, dV;
                        Point2D pp;
                        //
                        Line2D lin = new(seqPnt2d[ii - 2], new Direction2D(new Vector2D(seqPnt2d[ii - 2], seqPnt2d[ii])));
                        ul = global::Kerf.Engine.Geometry.ElCLib.Parameter(lin, seqPnt2d[ii - 1]);
                        pp = global::Kerf.Engine.Geometry.ElCLib.Value(ul, lin);
                        dU = Math.Abs(pp.X - seqPnt2d[ii - 1].X);
                        dV = Math.Abs(pp.Y - seqPnt2d[ii - 1].Y);
                        if (dU > flecheU)
                        {
                            flecheU = dU;
                        }
                        if (dV > flecheV)
                        {
                            flecheV = dV;
                        }
                    }
                } // for(iX=firstpoint; iX<=aNbs1; iX++) {
                //
                if (badWire != 0)
                {
                    continue; // if face has several wires and one of them is bad,
                              // it is necessary to process all of them for correct
                              // calculation of Umin, Umax, Vmin, Vmax - ifv, 23.08.06
                }
                //
                if (firstpoint == 1)
                {
                    firstpoint = 2;
                }
                wireIsNotEmpty = true;
                // Append the derivative of the first parameter.
                double aU = prms[1];
                c.D1(aU, out _, out Vector2D v);

                if (or == Reversed)
                {
                    v = v.Reversed();
                }

                d1Next.Append(v);

                // Append the derivative of the last parameter.
                aU = prms[nbs1];
                c.D1(aU, out _, out v);

                if (or == Reversed)
                {
                    v = v.Reversed();
                }

                if (nbEdges > 0)
                {
                    d1Prev.Append(v);
                }
                else
                {
                    d1Prev.Prepend(v);
                }

                // Fill the map anIndexMap.
                if (avant > 0)
                {
                    indexMap[avant] = d1Next.Length();
                }
                else
                {
                    indexMap[1] = d1Next.Length();
                }
            } // for(;aWExp.More(); aWExp.Next()) {
            // ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
            //
            if (nbEdges != 0)
            {
                //-- count ++ with normal explorer and -- with Wire Explorer
                // Kerf (decision 87409): the walk left edges out, so the bounds are of a part only, and a closed surface's face
                // may lie a turn past them, where no point would be tried: they are taken from every edge
                if (surf.IsUPeriodic || surf.IsVPeriodic)
                {
                    BrepTools.UVBounds(_face, w, out double u0, out double u1, out double v0, out double v1);
                    (_umin, _umax) = (Min(_umin, u0), Max(_umax, u1));
                    (_vmin, _vmax) = (Min(_vmin, v0), Max(_vmax, v1));
                }
                NCollection_Array1<Point2D> pClass = new(1, 2);
                Point2D initPnt = new(0.0, 0.0);
                //
                pClass.Init(initPnt);
                _tabClass.Append(new Class2d(pClass, flecheU, flecheV, _umin, _vmin, _umax, _vmax));
                _sags.Add((flecheU, flecheV));
                badWire = 1;
                _tabOrien.Append(-1);
            }
            //
            else if (wireIsNotEmpty)
            {
                if (seqPnt2d.Length() > 3)
                {
                    global::Kerf.Engine.Meshing.Poly.PolygonProperties(seqPnt2d, out double s, out double per);

                    double expThick = Max(2.0 * Math.Abs(s) / per, 1e-7);
                    double defl = Max(flecheU, flecheV);
                    double discrDefl = Min(defl * 0.1, expThick * 10.0);
                    bool isChanged = false;
                    while (defl > expThick && discrDefl > 1e-7)
                    {
                        // Deflection of the polygon is too much for this ratio of area and perimeter,
                        // and this might lead to self-intersections.
                        // Discretize the wire more tightly to eliminate the error.
                        firstpoint = 1;
                        isChanged = true;
                        seqPnt2d.Clear();
                        flecheU = 0.0;
                        flecheV = 0.0;
                        for (wExp.Init(ShapeCasts.Wire(expF.Current()), _face); wExp.More(); wExp.Next())
                        {
                            edge = wExp.Current();
                            or = edge.Orientation;
                            if (or == Forward || or == Reversed)
                            {
                                Tool.Range(edge, _face, out pfbid, out plbid);
                                if (Math.Abs(plbid - pfbid) < 1.0e-9)
                                {
                                    continue;
                                }
                                EdgeCurve2DAdaptor c = new(edge, _face);
                                QuasiUniformDeflection discr = new(c, discrDefl);
                                if (!discr.IsDone)
                                {
                                    break;
                                }
                                int nbp = discr.PointCount;
                                int iStep = 1, i = 1, iEnd = nbp + 1;
                                if (or == Reversed)
                                {
                                    iStep = -1;
                                    i = nbp;
                                    iEnd = 0;
                                }
                                if (firstpoint == 2)
                                {
                                    i += iStep;
                                }
                                for (; i != iEnd; i += iStep)
                                {
                                    Point2D p2d = c.Value(discr.Parameter(i));
                                    seqPnt2d.Append(p2d);
                                }
                                if (nbp > 2)
                                {
                                    int ii = seqPnt2d.Length();
                                    Line2D lin = new(seqPnt2d[ii - 2], new Direction2D(new Vector2D(seqPnt2d[ii - 2], seqPnt2d[ii])));
                                    double ul = global::Kerf.Engine.Geometry.ElCLib.Parameter(lin, seqPnt2d[ii - 1]);
                                    Point2D pp = global::Kerf.Engine.Geometry.ElCLib.Value(ul, lin);
                                    double dU = Math.Abs(pp.X - seqPnt2d[ii - 1].X);
                                    double dV = Math.Abs(pp.Y - seqPnt2d[ii - 1].Y);
                                    if (dU > flecheU)
                                    {
                                        flecheU = dU;
                                    }
                                    if (dV > flecheV)
                                    {
                                        flecheV = dV;
                                    }
                                }
                                firstpoint = 2;
                            }
                        }
                        // OCCT doesn't recompute the polygon's area and perimeter inside the loop, so anExpThick
                        // stays the first polygon's
                        expThick = Max(2.0 * Math.Abs(s) / per, 1e-7);
                        defl = Max(flecheU, flecheV);
                        discrDefl = Min(discrDefl * 0.1, expThick * 10.0);
                    }

                    if (isChanged)
                    {
                        global::Kerf.Engine.Meshing.Poly.PolygonProperties(seqPnt2d, out s, out per);
                    }
                    //
                    _sags.Add((flecheU, flecheV));
                    if (flecheU < _toluv)
                    {
                        flecheU = _toluv;
                    }

                    if (flecheV < _toluv)
                    {
                        flecheV = _toluv;
                    }

                    _tabClass.Append(new Class2d(seqPnt2d, flecheU, flecheV, _umin, _vmin, _umax, _vmax));
                    //
                    if (Math.Abs(s) < global::Kerf.Engine.Foundation.Precision.SquareConfusion())
                    {
                        badWire = 1;
                        _tabOrien.Append(-1);
                    }
                    else
                    {
                        if (s > 0.0)
                        {
                            _isHole = false;
                            _tabOrien.Append(1);
                        }
                        else
                        {
                            _isHole = true;
                            _tabOrien.Append(0);
                        }
                    }
                }
                else
                {
                    badWire = 1;
                    _tabOrien.Append(-1);
                    seqPnt2d.Clear();
                    _tabClass.Append(new Class2d(seqPnt2d, flecheU, flecheV, _umin, _vmin, _umax, _vmax));
                    _sags.Add((flecheU, flecheV));
                }
            } // else if(WireIsNotEmpty)
        } // for(; aExpF.More();  aExpF.Next()) {
        //
        int nbtabclass = _tabClass.Length();
        //
        if (nbtabclass > 0)
        {
            //-- if an error on a wire was detected : all TabOrien set to -1
            if (badWire != 0)
            {
                _tabOrien[1] = -1;
            }
        }
        Class2dPoints.Return(seqPnt2d);
    }

    /// <summary>The state of a point far outside the face's UV box (IN if the face has no box).</summary>
    public Containment PerformInfinitePoint()
    {
        if (_umax == -RealLast() || _vmax == -RealLast() || _umin == RealLast() || _vmin == RealLast())
        {
            return (In);
        }
        Point2D p = new(_umin - (_umax - _umin), _vmin - (_vmax - _vmin));
        return (Perform(p, false));
    }

    // The most periods of its surface a point is tried at (decision 2824)
    private const int MostPeriods = 64;

    /// <summary>
    /// The state of the point <paramref name="_Puv"/> in the face. On a periodic surface the point is also tried at
    /// its periods within the face's UV box, if <paramref name="recadreOnPeriodic"/>.
    /// </summary>
    public Containment Perform(in Point2D _Puv, bool recadreOnPeriodic = true) => Decide(_Puv, recadreOnPeriodic, _toluv, false, out _, out _);

    /// <summary>
    /// Kerf (decision 3340): the state of the point in the face as a classifier made with the tolerance
    /// <paramref name="tolUV"/> gives it, bit for bit: its polygons are the same whatever the tolerance, which only
    /// widens each polygon's band (to the larger of its sag and the tolerance) and the band of the classifier the
    /// polygons fall back on. Also gives the steps it took (decision 3341: the points of each polygon tested, at least
    /// one a polygon, and the nodes of the holes' index looked at) and whether the face's edges were classified against
    /// (the fallback, as many steps as the face has edges).
    /// </summary>
    public Containment PerformWith(in Point2D puv, double tolUV, out long steps, out bool explored) =>
        Decide(puv, true, tolUV, true, out steps, out explored);

    private Containment Decide(in Point2D _Puv, bool recadreOnPeriodic, double toluv, bool given, out long work, out bool explored)
    {
        work = 0;
        explored = false;
        int nbtabclass = _tabClass.Length();
        if (nbtabclass == 0)
        {
            return In;
        }

        //-- U1 is the First Param and U2 is in this case U1+Period
        double u = _Puv.X;
        double v = _Puv.Y;
        double uu = u;
        double vv = v;
        Containment status = Unknown;

        FaceSurfaceAdaptor surf = new();
        surf.Initialize(_face, false);

        bool isUPer = surf.IsUPeriodic;
        bool isVPer = surf.IsVPeriodic;
        double uperiod = isUPer ? surf.UPeriod() : 0.0;
        double vperiod = isVPer ? surf.VPeriod() : 0.0;
        // Stepping by a period would never reach a range from here: NaN stays NaN, and a period is below the last digit of 1e16 (decision 1883)
        if (double.IsNaN(u) || double.IsNaN(v) || (isUPer && !(Math.Abs(u) < 1e15)) || (isVPer && !(Math.Abs(v) < 1e15)))
        {
            return Out;
        }

        bool urecadre, vrecadre, bUseClassifier;
        int dedans;
        //
        urecadre = false;
        vrecadre = false;
        //
        if (recadreOnPeriodic)
        {
            if (isUPer)
            {
                global::Kerf.Engine.Intersection.Surfaces.GeomInt.AdjustPeriodic(uu, _umin, _umax, uperiod, out uu, out _);
            } // if (IsUPer) {
            //
            if (isVPer)
            {
                global::Kerf.Engine.Intersection.Surfaces.GeomInt.AdjustPeriodic(vv, _vmin, _vmax, vperiod, out vv, out _);
            } // if (IsVPer) {
        }
        //
        // Kerf (decision 2824): a face spans a period or two of a periodic surface, so the point is tried at that many; a face
        // whose curves on it reach billions of periods (a hemisphere fused with its copy 1e-4 along (1, 1, 0), its crossings held
        // apart, spanned 1.7e9 turns of its sphere) would be tried at each, for hours, past any cancellation
        int steps = 0;
        for (;;)
        {
            if (++steps > MostPeriods)
            {
                return status;
            }
            Cancellation.ThrowIfRequested();
            dedans = 1;
            Point2D puv = new(u, v);
            bUseClassifier = (_tabOrien[1] == -1);
            if (!bUseClassifier)
            {
                int n, cur, TabOrien_n;
                // Kerf (decision 3340): of many wires, only the polygons whose box the point is near, and those that
                // aren't holes, in order; every other is a hole the point is outside, which agrees and decides nothing
                int looked = 0;
                List<int>? visit = WireIndex.Of(this)?.Visit(puv, toluv, out looked);
                work += looked;
                int count = visit?.Count ?? nbtabclass;
                for (int k = 0; k < count; k++)
                {
                    n = visit is null ? k + 1 : visit[k];
                    work += Math.Max(1, _tabClass[n].PointCount);
                    cur = given ? (int)_tabClass[n].SiDansWith(puv, Widened(_sags[n - 1].U, toluv), Widened(_sags[n - 1].V, toluv)) : (int)_tabClass[n].SiDans(puv);
                    TabOrien_n = _tabOrien[n];

                    if (cur == 1)
                    {
                        if (TabOrien_n == 0)
                        {
                            dedans = -1;
                            break;
                        }
                    }
                    else if (cur == -1)
                    {
                        if (TabOrien_n == 1)
                        {
                            dedans = -1;
                            break;
                        }
                    }
                    else
                    {
                        dedans = 0;
                        break;
                    }
                } // for(n=1; n<=nbtabclass; n++)

                if (dedans == 0)
                {
                    bUseClassifier = true;
                }
                else
                {
                    status = (dedans == 1) ? In : Out;
                }
            } // if(TabOrien(1)!=-1) {
            // compute state of the point using face classifier
            if (bUseClassifier)
            {
                // compute tolerance to use in face classifier
                double uRes, vRes, fcTol;
                bool bUIn, bVIn;
                //
                uRes = surf.UResolution(toluv);
                vRes = surf.VResolution(toluv);
                explored = true;
                //
                bUIn = (u >= _umin) && (u <= _umax);
                bVIn = (v >= _vmin) && (v <= _vmax);
                //
                if (bUIn == bVIn)
                {
                    fcTol = Min(uRes, vRes);
                }
                else
                {
                    fcTol = (!bUIn) ? uRes : vRes;
                }
                //

                _fExplorer ??= new FaceExplorer(_face);

                FClassifier classifier = new();
                classifier.Perform(_fExplorer, puv, fcTol);
                status = classifier.State();
            }

            if (!recadreOnPeriodic || (!isUPer && !isVPer))
            {
                return status;
            }

            if (status == In || status == On)
            {
                return status;
            }

            if (!urecadre)
            {
                u = uu;
                urecadre = true;
            }
            else
            {
                if (isUPer)
                {
                    u += uperiod;
                }
            }

            if (u > _umax || !isUPer)
            {
                if (!vrecadre)
                {
                    v = vv;
                    vrecadre = true;
                }
                else
                {
                    if (isVPer)
                    {
                        v += vperiod;
                    }
                }

                u = uu;

                if (v > _vmax || !isVPer)
                {
                    return status;
                }
            }
        } // while (1)
    }

    /// <summary>
    /// The state of the point <paramref name="_Puv"/> tested with an offset of <paramref name="tol"/>: ON where some
    /// offset points are IN and some OUT (internal use).
    /// </summary>
    public Containment TestOnRestriction(in Point2D _Puv, double tol, bool recadreOnPeriodic = true)
    {
        int nbtabclass = _tabClass.Length();
        if (nbtabclass == 0)
        {
            return In;
        }

        //-- U1 is the First Param and U2 in this case is U1+Period
        double u = _Puv.X;
        double v = _Puv.Y;
        double uu = u, vv = v;

        FaceSurfaceAdaptor surf = new();
        surf.Initialize(_face, false);
        bool isUPer = surf.IsUPeriodic;
        bool isVPer = surf.IsVPeriodic;
        double uperiod = isUPer ? surf.UPeriod() : 0.0;
        double vperiod = isVPer ? surf.VPeriod() : 0.0;
        // Stepping by a period would never reach a range from here: NaN stays NaN, and a period is below the last digit of 1e16 (decision 1883)
        if (double.IsNaN(u) || double.IsNaN(v) || (isUPer && !(Math.Abs(u) < 1e15)) || (isVPer && !(Math.Abs(v) < 1e15)))
        {
            return Out;
        }
        Containment status = Unknown;
        bool urecadre = false, vrecadre = false;
        int dedans;

        if (recadreOnPeriodic)
        {
            if (isUPer)
            {
                global::Kerf.Engine.Intersection.Surfaces.GeomInt.AdjustPeriodic(uu, _umin, _umax, uperiod, out uu, out _);
            } // if (IsUPer) {
            //
            if (isVPer)
            {
                global::Kerf.Engine.Intersection.Surfaces.GeomInt.AdjustPeriodic(vv, _vmin, _vmax, vperiod, out vv, out _);
            } // if (IsVPer) {
        }
        //
        for (;;)
        {
            dedans = 1;
            Point2D puv = new(u, v);

            if (_tabOrien[1] != -1)
            {
                for (int n = 1; n <= nbtabclass; n++)
                {
                    int cur = (int)_tabClass[n].SiDans_OnMode(puv, tol);
                    if (cur == 1)
                    {
                        if (_tabOrien[n] == 0)
                        {
                            dedans = -1;
                            break;
                        }
                    }
                    else if (cur == -1)
                    {
                        if (_tabOrien[n] == 1)
                        {
                            dedans = -1;
                            break;
                        }
                    }
                    else
                    {
                        dedans = 0;
                        break;
                    }
                }
                if (dedans == 0)
                {
                    status = On;
                }
                if (dedans == 1)
                {
                    status = In;
                }
                if (dedans == -1)
                {
                    status = Out;
                }
            }
            else
            { //-- TabOrien(1)=-1  Wrong  Wire

                _fExplorer ??= new FaceExplorer(_face);

                FClassifier classifier = new();
                classifier.Perform(_fExplorer, puv, tol);
                status = classifier.State();
            }

            if (!recadreOnPeriodic || (!isUPer && !isVPer))
            {
                return status;
            }
            if (status == In || status == On)
            {
                return status;
            }

            if (!urecadre)
            {
                u = uu;
                urecadre = true;
            }
            else if (isUPer)
            {
                u += uperiod;
            }
            if (u > _umax || !isUPer)
            {
                if (!vrecadre)
                {
                    v = vv;
                    vrecadre = true;
                }
                else if (isVPer)
                {
                    v += vperiod;
                }

                u = uu;

                if (v > _vmax || !isVPer)
                {
                    return status;
                }
            }
        } // for (;;)
    }

    // A polygon's tolerance: its sag, widened to the tolerance (as Init widens it)
    private static double Widened(double sag, double tolerance) => sag < tolerance ? tolerance : sag;

    /// <summary>
    /// Kerf (decision 3340): the boxes of a classifier's holes, so that a point is tested only against the polygons it
    /// could be within reach of. A hole's polygon whose points' box, widened by twice its tolerance, the point is
    /// outside, says Outside, exactly: the point and the four it is moved to by the tolerance are then all past every
    /// point of the polygon on one side, so the ray from each crosses it an even number of times (or none) and none is
    /// within the tolerance of a vertex or a side. The box is in the original coordinates and the polygon in its own
    /// normalized ones, so the widening has a margin over both roundings (1e-12 of the coordinates' size). Outside a hole
    /// agrees with the face, so such a polygon decides nothing and is passed over; every other polygon (the outer wire,
    /// an empty one) is visited, all in their order, so the first that disagrees, which decides, is the same.
    /// </summary>
    private sealed class WireIndex
    {
        // The holes in the tree, by their index in the classifier (1-based); every other polygon, in order
        private readonly int[] _holes;
        private readonly int[] _always;
        private readonly BoxIndex _tree;
        private readonly double _size;

        [ThreadStatic]
        private static List<int>? s_tVisit;

        private WireIndex(int[] holes, int[] always, BoxIndex tree, double size)
        {
            (_holes, _always, _tree, _size) = (holes, always, tree, size);
        }

        // The classifier's index, made by its first query where it has many wires and nothing failed in its making; null
        // where there is none (every polygon is then visited)
        public static WireIndex? Of(FaceClassifier2D classifier)
        {
            if (Volatile.Read(ref classifier._wireIndexMade))
            {
                return Volatile.Read(ref classifier._wireIndex);
            }

            WireIndex? made = Make(classifier);
            Volatile.Write(ref classifier._wireIndex, made);
            Volatile.Write(ref classifier._wireIndexMade, true);
            return made;
        }

        private static WireIndex? Make(FaceClassifier2D classifier)
        {
            int count = classifier._tabClass.Length();
            if (count < IndexFrom || count != classifier._sags.Count || count != classifier._tabOrien.Length())
            {
                return null;
            }

            double size = Math.Max(Math.Max(Math.Abs(classifier._umin), Math.Abs(classifier._umax)), Math.Max(Math.Abs(classifier._vmin), Math.Abs(classifier._vmax)));
            var holes = new List<int>();
            var always = new List<int>();
            var lo = new List<double>();
            var hi = new List<double>();
            for (int n = 1; n <= count; n++)
            {
                Class2d polygon = classifier._tabClass[n];
                var (uMin, vMin, uMax, vMax) = polygon.PointsBox;
                var (sagU, sagV) = classifier._sags[n - 1];
                double padU = 2 * sagU, padV = 2 * sagV;
                if (classifier._tabOrien[n] != 0 || polygon.IsEmpty || !double.IsFinite(uMin - padU) || !double.IsFinite(uMax + padU)
                    || !double.IsFinite(vMin - padV) || !double.IsFinite(vMax + padV))
                {
                    always.Add(n);
                    continue;
                }

                holes.Add(n);
                lo.Add(uMin - padU);
                lo.Add(vMin - padV);
                hi.Add(uMax + padU);
                hi.Add(vMax + padV);
                size = Math.Max(size, Math.Max(Math.Max(Math.Abs(uMin), Math.Abs(uMax)), Math.Max(Math.Abs(vMin), Math.Abs(vMax))));
            }

            if (!double.IsFinite(size))
            {
                return null;
            }

            return new WireIndex([.. holes], [.. always], new BoxIndex(2, holes.Count, [.. lo], [.. hi]), size);
        }

        // The polygons to test the point against with the tolerance, in order (a list kept by the thread, valid until its
        // next query); null where every one is (a point not finite)
        public List<int>? Visit(in Point2D p, double tolerance, out int looked)
        {
            looked = 0;
            if (!double.IsFinite(p.X) || !double.IsFinite(p.Y) || !(tolerance >= 0) || !double.IsFinite(tolerance))
            {
                return null;
            }

            List<int> visit = s_tVisit ??= [];
            visit.Clear();
            double reach = (2 * tolerance) + (1e-12 * (1 + Math.Abs(p.X) + Math.Abs(p.Y) + _size));
            Span<double> lo = [p.X - reach, p.Y - reach];
            Span<double> hi = [p.X + reach, p.Y + reach];
            looked = _tree.Overlapping(lo, hi, visit);
            for (int i = 0; i < visit.Count; i++)
            {
                visit[i] = _holes[visit[i]];
            }
            visit.AddRange(_always);
            visit.Sort();
            return visit;
        }
    }
}
