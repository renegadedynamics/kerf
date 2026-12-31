// Port of: src/ModelingAlgorithms/TKTopAlgo/IntCurvesFace/IntCurvesFace_Intersector.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/IntCurvesFace/IntCurvesFace_Intersector.lxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/IntCurvesFace/IntCurvesFace_Intersector.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1996-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Intersection.Polygons;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Geometry.Continuity;
using static Kerf.Geometry.SurfaceKind;
using static Kerf.Topology.Orientation;
using static Kerf.Topology.Containment;

namespace Kerf.Engine.Intersection.CurveSurface;

/// <summary>
/// The intersection of a line or a curve with a face: the points of the curve on the face's surface that are IN or
/// ON the face, sorted along the curve.
/// </summary>
/// <remarks>
/// A working object (decision 21): load a face once, then intersect any number of curves with
/// <see cref="Perform(in Line3D, double, double)"/>. On surfaces other than the elementary ones it keeps a polyhedron
/// of the surface, and the sorted boxes of its triangles, for all the curves. It only reads the face.
/// </remarks>
internal class CurveSurfaceIntersector : Transient
{
    // Kerf (unit 15AR): made when first asked, as most of a solid classifier's intersectors never classify a point of their
    // face or count its samples; it reads only the face and its adaptor, which don't change
    private BrepTopolTool? _topolTool;
    // Kerf (unit 15AR): the 2D tolerances InternalCall works out from the face's and its edges' tolerances, and the largest of
    // these in 3D, kept for a frozen face, whose tolerances never change again
    private (double Min2d, double Max2d, double Max3d)? _tolerances;
    private readonly FaceSurfaceAdaptor _hsurface;
    private readonly double _tol;
    private readonly NCollection_Sequence<CurveSurfaceIntersectionPoint> _seqPnt = new();
    private readonly NCollection_Sequence<int> _seqState = new();
    private bool _done;
    private readonly bool _ready;
    private int _nbpnt;
    private readonly Face _face;
    // Kerf (unit 15D): the polyhedron is built on first use (Polyhedron), not by the constructor, from what it found here
    private ThePolyhedronOfHInter? _polyhedron;
    private readonly bool _hasPolyhedron;
    private readonly bool _polyhedronBySamplePars;
    private readonly int _nbsu, _nbsv;

    // Kerf (decision 2453): the samples along a long face past which its cap is raised, and the cap then
    private const int LongFaceAsks = 20, LongFaceCap = 60;
    // Kerf (unit 15D): the box the polyhedron's box is surely inside (HullBox): 0 not worked out, 1 known, -1 none
    private int _hullBoxState;
    private double _hullXmin, _hullYmin, _hullZmin, _hullXmax, _hullYmax, _hullZmax;
    private BoundSortBox? _bndBounding;
    private bool _useBoundTol;
    private bool _isParallel; // Curve is "parallel" face surface
                               // This case is recognized only for some pairs
                               // of analytical curves and surfaces (plane - line, ...)
    private Box? _faceBox; // Kerf: the face's box, widened (MissesFace)
    // Kerf: one intersection of a curve and the surface, which each Perform resets, not one made for each: a solid's
    // classifier intersects its line with each face it nears, for every point it classifies (unit 13R)
    private HInter? _hics;
    // Kerf: the lines this thread has intersected with a face, for the tests that hold a classification's cost down
    [ThreadStatic]
    internal static int s_linesIntersected;

    private static void ComputeSamplePars(SurfaceAdaptorBase hsurface,
                                          int nbsu,
                                          int nbsv,
                                          out NCollection_HArray1<double> uPars,
                                          out NCollection_HArray1<double> vPars)
    {
        int nbUInts = hsurface.NbUIntervals(C2);
        int nbVInts = hsurface.NbVIntervals(C2);
        var uInts = new NCollection_Array1<double>(1, nbUInts + 1);
        var vInts = new NCollection_Array1<double>(1, nbVInts + 1);
        hsurface.UIntervals(uInts, C2);
        hsurface.VIntervals(vInts, C2);
        //
        var nbUSubInts = new NCollection_Array1<int>(1, nbUInts);
        var nbVSubInts = new NCollection_Array1<int>(1, nbVInts);
        //
        int i, j, ind, nbU, nbV;
        double t, dt;
        t = uInts[nbUInts + 1] - uInts[1];
        t = 1.0 / t;
        nbU = 0;
        for (i = 1; i <= nbUInts; ++i)
        {
            dt = (uInts[i + 1] - uInts[i]);
            nbUSubInts[i] = RealToInt(nbsu * dt * t) + 1;
            nbU += nbUSubInts[i];
        }

        t = vInts[nbVInts + 1] - vInts[1];
        t = 1.0 / t;
        nbV = 0;
        for (i = 1; i <= nbVInts; ++i)
        {
            dt = (vInts[i + 1] - vInts[i]);
            nbVSubInts[i] = RealToInt(nbsv * dt * t) + 1;
            nbV += nbVSubInts[i];
        }

        uPars = new NCollection_HArray1<double>(1, nbU + 1);
        vPars = new NCollection_HArray1<double>(1, nbV + 1);
        //
        ind = 1;
        for (i = 1; i <= nbUInts; ++i)
        {
            uPars.SetValue(ind++, uInts[i]);
            dt = (uInts[i + 1] - uInts[i]) / nbUSubInts[i];
            t = uInts[i];
            for (j = 1; j < nbUSubInts[i]; ++j)
            {
                t += dt;
                uPars.SetValue(ind++, t);
            }
        }

        uPars.SetValue(ind, uInts[nbUInts + 1]);
        //
        ind = 1;
        for (i = 1; i <= nbVInts; ++i)
        {
            vPars.SetValue(ind++, vInts[i]);
            dt = (vInts[i + 1] - vInts[i]) / nbVSubInts[i];
            t = vInts[i];
            for (j = 1; j < nbVSubInts[i]; ++j)
            {
                t += dt;
                vPars.SetValue(ind++, t);
            }
        }

        vPars.SetValue(ind, vInts[nbVInts + 1]);
    }

    /// <summary>The type of the face's surface.</summary>
    public SurfaceKind SurfaceType() => (HSurfaceTool.GetType(_hsurface));

    /// <summary>
    /// Loads the face <paramref name="face"/>. <paramref name="aTol"/> decides whether the first point of a segment
    /// is near the face (the parameter of an intersection may then be negative, above -aTol). With
    /// <paramref name="aRestr"/> the surface is restricted to the face's UV box. With <paramref name="useBToler"/> the
    /// intersection points are classified with the larger of aTol and the tolerances of the face's edges, otherwise
    /// with a null tolerance.
    /// </summary>
    public CurveSurfaceIntersector(in Face face, double aTol, bool aRestr = true, bool useBToler = true)
    {
        _tol = aTol;
        _done = false;
        _ready = false;
        _nbpnt = 0;
        NearGap = double.PositiveInfinity;
        _useBoundTol = useBToler;
        _isParallel = false;

        // C++ initialises a local adaptor and keeps a copy of it; the port keeps the adaptor itself
        var surface = new FaceSurfaceAdaptor();
        _face = face;
        surface.Initialize(face, aRestr);
        _hsurface = surface;

        SurfaceKind surfaceType = HSurfaceTool.GetType(_hsurface);
        if ((surfaceType != Plane) && (surfaceType != SurfaceKind.Cylinder)
            && (surfaceType != SurfaceKind.Cone) && (surfaceType != SurfaceKind.Sphere)
            && (surfaceType != SurfaceKind.Torus))
        {
            int nbsu, nbsv;
            double u0, v0, u1, v1;
            u0 = _hsurface.FirstUParameter();
            u1 = _hsurface.LastUParameter();
            v0 = _hsurface.FirstVParameter();
            v1 = _hsurface.LastVParameter();
            //
            nbsu = TopolTool.NbSamplesU();
            nbsv = TopolTool.NbSamplesV();
            int askU = nbsu, askV = nbsv;
            //
            double uRes = _hsurface.UResolution(1.0);
            double vRes = _hsurface.VResolution(1.0);

            // Checking correlation between number of samples and length of the face along each axis
            const double tresh = 100.0;
            int minSamples = 20;
            const int maxSamples = 40;
            double dU = (u1 - u0) / uRes;
            double dV = (v1 - v0) / vRes;
            if (nbsu < minSamples)
            {
                nbsu = minSamples;
            }

            if (nbsv < minSamples)
            {
                nbsv = minSamples;
            }

            if (nbsu > maxSamples)
            {
                nbsu = maxSamples;
            }

            if (nbsv > maxSamples)
            {
                nbsv = maxSamples;
            }

            if (dU > global::Kerf.Engine.Foundation.Precision.Confusion() && dV > global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                if (Max(dU, dV) > Min(dU, dV) * tresh)
                {
                    // Kerf (unit 15E17, decision 2453; OCCT #1703): a long face whose surface asks for more than 20
                    // samples along it gets a cap of 60 a side, not 40, so that its polyhedron follows what it asks for
                    int cap = Max(askU, askV) > LongFaceAsks ? LongFaceCap : maxSamples;
                    int cap2 = cap * cap;
                    minSamples = 10;
                    nbsu = (int)(Math.Sqrt(dU / dV) * cap);
                    if (nbsu < minSamples)
                    {
                        nbsu = minSamples;
                    }

                    nbsv = cap2 / nbsu;
                    if (nbsv < minSamples)
                    {
                        nbsv = minSamples;
                        nbsu = cap2 / minSamples;
                    }
                }
            }
            else
            {
                return; // surface has no extension along one of directions
            }

            int nbUOnS = _hsurface.NbUIntervals(C2);
            int nbVOnS = _hsurface.NbVIntervals(C2);

            _polyhedronBySamplePars = nbUOnS > 1 || nbVOnS > 1;
            _nbsu = nbsu;
            _nbsv = nbsv;
            _hasPolyhedron = true;
        }

        _ready = true;
    }

    // The polyhedron of the surface, as the constructor built it in OCCT; null for the elementary surfaces
    private ThePolyhedronOfHInter? Polyhedron
    {
        get
        {
            if (_polyhedron is null && _hasPolyhedron)
            {
                if (_polyhedronBySamplePars)
                {
                    ComputeSamplePars(_hsurface, _nbsu, _nbsv, out NCollection_HArray1<double> uPars, out NCollection_HArray1<double> vPars);
                    _polyhedron = new ThePolyhedronOfHInter(_hsurface, uPars.ChangeArray1(), vPars.ChangeArray1());
                }
                else
                {
                    _polyhedron = new ThePolyhedronOfHInter(_hsurface, _nbsu, _nbsv, _hsurface.FirstUParameter(), _hsurface.FirstVParameter(),
                                                            _hsurface.LastUParameter(), _hsurface.LastVParameter());
                }
            }

            return _polyhedron;
        }
    }

    private BrepTopolTool TopolTool => _topolTool ??= new BrepTopolTool(_hsurface);

    private void InternalCall(HInter hics, double parinf, double parsup)
    {
        if (hics.IsDone && hics.PointCount > 0)
        {
            // Calculate tolerance for 2d classifier
            if (_tolerances is not { } tolerances)
            {
                double mintol3d = Tool.Tolerance(_face);
                double maxtol3d0 = mintol3d;
                for (var edges = new Explorer(_face, ShapeKind.Edge); edges.More(); edges.Next())
                {
                    double curtol = Tool.Tolerance(ShapeCasts.Edge(edges.Current()));
                    mintol3d = Min(mintol3d, curtol);
                    maxtol3d0 = Max(maxtol3d0, curtol);
                }

                double minres = Max(_hsurface.UResolution(mintol3d), _hsurface.VResolution(mintol3d));
                double maxres = Max(_hsurface.UResolution(maxtol3d0), _hsurface.VResolution(maxtol3d0));
                tolerances = (Max(minres, _tol), Max(maxres, _tol), maxtol3d0);
                if (_face.TShape() is { IsFrozen: true } && Kerf.Engine.Topology.Tools.WorkingOverlay.Current is null)
                {
                    _tolerances = tolerances;
                }
            }
            (double mintol2d, double maxtol2d, double maxtol3d) = tolerances;
            //
            BrepTopolTool? additionalTool = null;
            for (int index = hics.PointCount; index >= 1; index--)
            {
                CurveSurfaceIntersectionPoint hicsPointindex = hics.Point(index);
                Point2D puv = new(hicsPointindex.U(), hicsPointindex.V());

                // TopAbs_State currentstate = myTopolTool->Classify(Puv,Tol);
                Containment currentstate = TopolTool.Classify(puv, !_useBoundTol ? 0 : mintol2d);
                if (_useBoundTol && currentstate == global::Kerf.Topology.Containment.Out && maxtol2d > mintol2d)
                {
                    additionalTool ??= new BrepTopolTool(_hsurface);

                    currentstate = additionalTool.Classify(puv, maxtol2d);
                    if (currentstate == On)
                    {
                        currentstate = global::Kerf.Topology.Containment.Out;
                        // Find out nearest edge and it's tolerance
                        for (var exp = new Explorer(_face, ShapeKind.Edge); exp.More(); exp.Next())
                        {
                            Edge e = ShapeCasts.Edge(exp.Current());
                            // OCCT gives an edge without a 3D curve (a degenerated edge) to the projection as null, which throws
                            // (occt-issues.md). Kerf measures to its pole (decision 88809)
                            if (Tool.Curve(e, out double f, out double l) is not { } pc)
                            {
                                if (Tool.Degenerated(e) && Exploration.FirstVertex(e) is { IsDefault: false } pole
                                    && Tool.Pnt(pole).DistanceTo(hicsPointindex.Pnt()) <= maxtol3d)
                                {
                                    currentstate = On;
                                    break;
                                }
                                continue;
                            }
                            var proj = new ProjectPointOnCurve(hicsPointindex.Pnt(), pc, f, l);
                            if (proj.NbPoints() > 0)
                            {
                                if (proj.LowerDistance() <= maxtol3d)
                                {
                                    // Nearest edge is found, state is really ON
                                    currentstate = On;
                                    break;
                                }
                            }
                        }
                    }
                }

                if (currentstate == global::Kerf.Topology.Containment.Out && _minding)
                {
                    double off = Math.Abs(hicsPointindex.W());
                    if (off < NearGap && hicsPointindex.W() >= parinf && hicsPointindex.W() <= parsup && ByGap(puv))
                    {
                        NearGap = off;
                    }
                }

                if (currentstate == global::Kerf.Topology.Containment.In || currentstate == On)
                {
                    double hicsw = hicsPointindex.W();
                    if (hicsw >= parinf && hicsw <= parsup)
                    {
                        double u = hicsPointindex.U();
                        double v = hicsPointindex.V();
                        double w = hicsw;
                        TransitionOnCurve transition = hicsPointindex.Transition();
                        Point3D pnt = hicsPointindex.Pnt();
                        //  Modified by skv - Wed Sep  3 16:14:10 2003 OCC578 Begin
                        int intState = (currentstate == global::Kerf.Topology.Containment.In) ? 0 : 1;
                        //  Modified by skv - Wed Sep  3 16:14:11 2003 OCC578 End

                        if (transition != TransitionOnCurve.Tangent && _face.Orientation == Reversed)
                        {
                            if (transition == TransitionOnCurve.In)
                            {
                                transition = TransitionOnCurve.Out;
                            }
                            else
                            {
                                transition = TransitionOnCurve.In;
                            }
                        }

                        //----- Insertion du point
                        if (_nbpnt == 0)
                        {
                            var ppp = new CurveSurfaceIntersectionPoint(pnt, u, v, w, transition);
                            _seqPnt.Append(ppp);
                            //  Modified by skv - Wed Sep  3 16:14:10 2003 OCC578 Begin
                            _seqState.Append(intState);
                            //  Modified by skv - Wed Sep  3 16:14:11 2003 OCC578 End
                        }
                        else
                        {
                            int i = 1;
                            int b = _nbpnt + 1;
                            while (i <= _nbpnt)
                            {
                                CurveSurfaceIntersectionPoint pnti = _seqPnt.Value(i);
                                double wi = pnti.W();
                                if (wi >= w)
                                {
                                    b = i;
                                    i = _nbpnt;
                                }

                                i++;
                            }

                            var ppp = new CurveSurfaceIntersectionPoint(pnt, u, v, w, transition);
                            //  Modified by skv - Wed Sep  3 16:14:10 2003 OCC578 Begin
                            if (b > _nbpnt)
                            {
                                _seqPnt.Append(ppp);
                                _seqState.Append(intState);
                            }
                            else if (b > 0)
                            {
                                _seqPnt.InsertBefore(b, ppp);
                                _seqState.InsertBefore(b, intState);
                            }
                            //  Modified by skv - Wed Sep  3 16:14:11 2003 OCC578 End
                        }

                        _nbpnt++;
                    }
                } //-- classifier state is IN or ON
            } //-- Loop on Intersection points.
        } //-- HICS.IsDone()
        else if (hics.IsDone)
        {
            _isParallel = hics.IsParallel;
        }
    }

    /// <summary>
    /// Intersects the segment [<paramref name="parMin"/>, <paramref name="parMax"/>] of the line
    /// <paramref name="l"/> (they may be ∓RealLast) with the face.
    /// </summary>
    public void Perform(in Line3D l, double parMin, double parMax)
    {
        // Kerf (decision 2701): the flag is this call's, whichever way it returns; see IsParallel
        if (!s_parallelCarriedOver)
        {
            _isParallel = false;
        }
        _done = false;
        if (!_ready)
        {
            return;
        }

        _done = true;
        _seqPnt.Clear();
        _seqState.Clear();
        _nbpnt = 0;
        NearGap = double.PositiveInfinity;

        // Kerf: a segment of the line that passes well clear of the face can meet it nowhere (unit 13A)
        if (!_hasPolyhedron && MissesFace(l, parMin, parMax))
        {
            _isParallel = false;
            return;
        }
        s_linesIntersected++;

        HInter hics = _hics ??= new HInter();
        var geomline = new LineCurve3D(l);
        // C++ builds an adaptor and copies it into a handle: one adaptor here
        var hll = new CurveAdaptor(geomline);
        double parinf = parMin;
        double parsup = parMax;
        //
        if (!_hasPolyhedron)
        {
            hics.Perform(hll, _hsurface);
        }
        else
        {
            // Kerf (unit 15D): a line clear of the box the polyhedron's box is surely inside is clear of the polyhedron's
            // box, where OCCT returns below with nothing, so it returns here without the polyhedron
            if (_polyhedron is null && MissesHullBox(l))
            {
                return;
            }

            ThePolyhedronOfHInter polyhedron = Polyhedron!;
            var bndTool = new PolygonTool();
            Box boxLine = new();
            bndTool.LinBox(l, polyhedron.Bounding(), ref boxLine);
            if (bndTool.SegmentCount == 0)
            {
                return;
            }

            for (int nbseg = 1; nbseg <= bndTool.SegmentCount; nbseg++)
            {
                double pinf = bndTool.BeginParam(nbseg);
                double psup = bndTool.EndParam(nbseg);
                double pppp = 0.05 * (psup - pinf);
                pinf -= pppp;
                psup += pppp;
                if ((psup - pinf) < 1e-10)
                {
                    pinf -= 1e-10;
                    psup += 1e-10;
                }

                if (nbseg == 1)
                {
                    parinf = pinf;
                    parsup = psup;
                }
                else
                {
                    if (parinf > pinf)
                    {
                        parinf = pinf;
                    }

                    if (parsup < psup)
                    {
                        parsup = psup;
                    }
                }
            }

            if (parinf > parMax)
            {
                return;
            }

            if (parsup < parMin)
            {
                return;
            }

            if (parinf < parMin)
            {
                parinf = parMin;
            }

            if (parsup > parMax)
            {
                parsup = parMax;
            }

            if (parinf > (parsup - 1e-9))
            {
                return;
            }

            var polygon = new ThePolygonOfHInter(hll, parinf, parsup, 2);
            // OPTIMISATION is 1 in OCCT: the boxes of the triangles are sorted once for all the curves
            if (_bndBounding is null)
            {
                _bndBounding = new BoundSortBox();
                _bndBounding.Initialize(ThePolyhedronToolOfHInter.Bounding(polyhedron),
                                         ThePolyhedronToolOfHInter.ComponentsBounding(polyhedron));
            }

            hics.Perform(hll, polygon, _hsurface, polyhedron, _bndBounding);
        }

        InternalCall(hics, parinf, parsup);
    }

    /// <summary>
    /// Intersects the part [<paramref name="parMin"/>, <paramref name="parMax"/>] of the curve
    /// <paramref name="hCu"/> (they may be ∓infinite) with the face.
    /// </summary>
    public void Perform(CurveAdaptorBase hCu, double parMin, double parMax)
    {
        // Kerf (decision 2701): the flag is this call's, whichever way it returns; see IsParallel
        if (!s_parallelCarriedOver)
        {
            _isParallel = false;
        }
        _done = false;
        if (!_ready)
        {
            return;
        }

        _done = true;
        _seqPnt.Clear();
        //  Modified by skv - Wed Sep  3 16:14:10 2003 OCC578 Begin
        _seqState.Clear();
        //  Modified by skv - Wed Sep  3 16:14:11 2003 OCC578 End
        _nbpnt = 0;
        NearGap = double.PositiveInfinity;
        HInter hics = _hics ??= new HInter();

        //--
        double parinf = parMin;
        double parsup = parMax;

        if (!_hasPolyhedron)
        {
            hics.Perform(hCu, _hsurface);
        }
        else
        {
            ThePolyhedronOfHInter polyhedron = Polyhedron!;
            parinf = TheHCurveTool.FirstParameter(hCu);
            parsup = TheHCurveTool.LastParameter(hCu);
            if (parinf < parMin)
            {
                parinf = parMin;
            }

            if (parsup > parMax)
            {
                parsup = parMax;
            }

            if (parinf > (parsup - 1e-9))
            {
                return;
            }

            int nbs;
            nbs = TheHCurveTool.NbSamples(hCu, parinf, parsup);

            var polygon = new ThePolygonOfHInter(hCu, parinf, parsup, nbs);
            // OPTIMISATION is 1 in OCCT: the boxes of the triangles are sorted once for all the curves
            if (_bndBounding is null)
            {
                _bndBounding = new BoundSortBox();
                _bndBounding.Initialize(ThePolyhedronToolOfHInter.Bounding(polyhedron),
                                         ThePolyhedronToolOfHInter.ComponentsBounding(polyhedron));
            }

            hics.Perform(hCu, polygon, _hsurface, polyhedron, _bndBounding);
        }

        InternalCall(hics, parinf, parsup);
    }

    /// <summary>True when the intersection has been computed.</summary>
    public bool IsDone => (_done);

    /// <summary>The number of intersection points.</summary>
    public int PntCount => (_nbpnt);

    /// <summary>The U parameter of the <paramref name="i"/>-th point on the surface.</summary>
    public double UParameter(int i) => (_seqPnt.Value(i).U());

    /// <summary>The V parameter of the <paramref name="i"/>-th point on the surface.</summary>
    public double VParameter(int i) => (_seqPnt.Value(i).V());

    /// <summary>The parameter of the <paramref name="i"/>-th point on the line or curve.</summary>
    public double WParameter(int i) => (_seqPnt.Value(i).W());

    /// <summary>The <paramref name="i"/>-th point.</summary>
    public Point3D Pnt(int i) => (_seqPnt.Value(i).Pnt());

    /// <summary>The transition of the line or curve on the surface at the <paramref name="i"/>-th point (taking the face's orientation into account).</summary>
    public TransitionOnCurve Transition(int i) => (_seqPnt.Value(i).Transition());

    /// <summary>The state of the <paramref name="i"/>-th point in the face: IN, or ON its boundary.</summary>
    //  Modified by skv - Wed Sep  3 15:34:18 2003 OCC578 Begin
    public Containment State(int i) => (_seqState.Value(i) == 0) ? global::Kerf.Topology.Containment.In : On;

    /// <summary>
    /// True if the curve of the last <c>Perform</c> is parallel to the surface or lies on it (only recognised for some
    /// analytic pairs, a line and a plane for one).
    /// </summary>
    /// <remarks>
    /// Kerf (decision 2701): each <c>Perform</c> clears it first, so it is that call's alone. OCCT sets it only where it
    /// intersects and finds no point, so a flag from an earlier curve carried over a call that returned early, and a solid
    /// classifier read it after a later line (unit 15C2 cleared every face's before each point for that). A classifier that
    /// leaves out the faces a line can't reach would read a different stale flag from one that asks them all.
    /// </remarks>
    public bool IsParallel => _isParallel;

    /// <summary>
    /// For the tests that compare the flag's old handling with the new (decision 2701): on this thread, <c>Perform</c>
    /// leaves the flag as OCCT does, and the solid classifier clears every face's before each point, as unit 15C2 did.
    /// </summary>
    [ThreadStatic]
    internal static bool s_parallelCarriedOver;

    /// <summary>
    /// Kerf (unit 15C): the flag of a line found parallel set back to a new intersector's, only where
    /// <see cref="s_parallelCarriedOver"/> keeps OCCT's handling of it, for the tests.
    /// </summary>
    internal void ForgetParallel() => _isParallel = false;

    /// <summary>The face.</summary>
    public Face Face() => (_face);

    // Kerf (decision 98105): whether crossings off the face are asked after the gap in its outline, that gap (below 0, not measured yet),
    // and how near the last line's start one was dropped within it
    private bool _minding;
    private double _gap = -1;

    /// <summary>This intersector, noting the crossings it drops by a gap in the face's outline (<see cref="NearGap"/>), as a solid's classifier needs.</summary>
    internal CurveSurfaceIntersector MindingGaps()
    {
        _minding = true;
        return this;
    }

    /// <summary>
    /// Kerf (decision 98105): the least distance along the last line, from its start, of a crossing left out as off the face though
    /// <see cref="ByGap"/>, or infinity.
    /// </summary>
    internal double NearGap { get; private set; } = double.PositiveInfinity;

    /// <summary>
    /// Kerf (decision 98105): whether a point off the face in its parameters is no further from its outline than the widest gap there from
    /// one edge's curve to the next's: the outline's polygon, which tells inside from outside, leaves each curve's first point out as a
    /// copy of the last one's end, so at a gap it cuts across, off the curve all along a straight side.
    /// </summary>
    internal bool ByGap(in Point2D puv)
    {
        if (_gap < 0)
        {
            _gap = OutlineGap();
        }

        return _gap > 0 && TopolTool.IsWithin(puv, _gap);
    }

    // The widest gap in the outline worth asking about: above the tolerance points are told by, 1e-7, and well under the face's own range (a
    // jump of a period along a seam, or over a pole with no edge, is no gap). 0 where there is none
    private double OutlineGap()
    {
        double widest = 0;
        for (var wires = new Explorer(_face, ShapeKind.Wire); wires.More(); wires.Next())
        {
            Point2D? first = null;
            Point2D last = default;
            for (var edges = new WireExplorer(ShapeCasts.Wire(wires.Current()), _face); edges.More(); edges.Next())
            {
                Edge edge = edges.Current();
                if (Tool.CurveOnSurface(edge, _face, out double from, out double to) is not { } curve)
                {
                    continue;
                }

                (Point2D start, Point2D end) = (curve.Value(from), curve.Value(to));
                if (edge.Orientation == Reversed)
                {
                    (start, end) = (end, start);
                }

                if (first is null)
                {
                    first = start;
                }
                else
                {
                    Widen(last, start);
                }

                last = end;
            }

            if (first is { } opening)
            {
                Widen(last, opening);
            }
        }

        return widest;

        void Widen(in Point2D end, in Point2D start)
        {
            double u = Math.Abs(end.X - start.X), v = Math.Abs(end.Y - start.Y);
            if (Max(u, v) > 1e-7 && u < 0.01 * (_hsurface.LastUParameter() - _hsurface.FirstUParameter()) && v < 0.01 * (_hsurface.LastVParameter() - _hsurface.FirstVParameter()))
            {
                widest = Max(widest, Max(u, v));
            }
        }
    }

    /// <summary>The state of the point <paramref name="puv"/> of the face's parameter space (tolerance 1e-7).</summary>
    public Containment ClassifyUVPoint(in Point2D puv)
    {
        Containment state = TopolTool.Classify(puv, 1e-7);
        return state;
    }

    // Kerf (unit 13A): whether the part [parMin, parMax] of the line passes clear of the face's box, widened past anything the
    // intersection could keep. On an elementary surface the line meets the whole surface, and InternalCall keeps a point only
    // if it's in the face or on its boundary, within the edges' tolerances in 3D or the 2D tolerance in the parameters, and its
    // parameter is in [parMin, parMax]; such a point is in the face's box (its edges or surface, each widened by its tolerance)
    // widened by those tolerances. So the line meets no such point, and what Perform gives is the same, nothing. A solid's
    // classifier intersects its ray with every face, and on a part most are far from the ray: a point classified in a door of
    // 52 faces was about 60 KB of curves, adaptors and lists, most of them for faces the ray never came near.
    // IsParallel is left false: a parallel line found nothing either, and the classifier asks it only to see whether its
    // point is within the tolerance of the surface inside the face, which a point outside the widened box isn't
    // Kerf (decision 2702): the face index (Classification.FaceIndex) leaves a face out of a line's walk only where this
    // test, the first Perform makes, says the line misses it: internal for that, and its box read by the index from FaceBox
    internal bool MissesFace(in Line3D l, double parMin, double parMax)
    {
        Box box = FaceBox();
        if (box.IsVoid || box.IsOpen)
        {
            return false;
        }

        box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        Point3D o = l.Origin;
        Direction3D d = l.Direction;
        double from = parMin, to = parMax;
        return !Slab(o.X, d.X, x0, x1, ref from, ref to) || !Slab(o.Y, d.Y, y0, y1, ref from, ref to) || !Slab(o.Z, d.Z, z0, z1, ref from, ref to);
    }

    // The widened box of MissesFace, worked out when first asked and kept: void for a torus or a face whose box can't be had
    private Box FaceBox()
    {
        if (_faceBox is not { } box)
        {
            box = new Box();
            if (s_boxUnknown?.Invoke(_face) == true)
            {
                box = box.WithWhole(BoxOpening.Fallback("a test's face whose box can't be had"));
                _faceBox = box;
                return box;
            }
            // Not a torus: its box can be short of the face where the tube is wider than the ring (OCC620a.brep's)
            if (HSurfaceTool.GetType(_hsurface) is Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere)
            {
                Measurement.Bounds.Add(_face, ref box, false);
            }
            if (!box.IsVoid && !box.IsOpen)
            {
                double tol3d = Tool.Tolerance(_face);
                for (var exp = new Explorer(_face, ShapeKind.Edge); exp.More(); exp.Next())
                {
                    tol3d = Max(tol3d, Tool.Tolerance(ShapeCasts.Edge(exp.Current())));
                }
                // The 2D tolerance InternalCall may use, in 3D: a parameter's length on the surface is at most 1 / resolution
                double tol2d = Max(Max(_hsurface.UResolution(tol3d), _hsurface.VResolution(tol3d)), _tol);
                double perParameter = Max(1 / _hsurface.UResolution(1.0), 1 / _hsurface.VResolution(1.0));
                box.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
                double size = Math.Sqrt(((xmax - xmin) * (xmax - xmin)) + ((ymax - ymin) * (ymax - ymin)) + ((zmax - zmin) * (zmax - zmin)));
                double widen = (10 * tol3d) + (10 * tol2d * perParameter) + (1e-3 * size) + global::Kerf.Engine.Foundation.Precision.Confusion();
                if (double.IsFinite(widen))
                {
                    box.Enlarge(widen);
                }
                else
                {
                    box = new Box();
                }
            }
            _faceBox = box;
        }

        return box;
    }

    /// <summary>
    /// For the tests of the face index (decision 2702): on this thread, a face this picks out has the whole space for its box
    /// when its intersector first works the box out, as a face whose box can't be had has (decision 2977's fallback).
    /// </summary>
    [ThreadStatic]
    internal static Func<Face, bool>? s_boxUnknown;

    /// <summary>What a face index may leave this face out of a line for (decision 2702).</summary>
    internal enum ReachKind
    {
        /// <summary>Nothing: every line asks the face (not ready, a torus, another surface with no hull, a box that can't be
        /// had or reaches infinity).</summary>
        Always,

        /// <summary>A part of a line clear of the box, by <see cref="MissesFace"/>.</summary>
        Segment,

        /// <summary>A whole line clear of the box, by <see cref="MissesHullBox"/>.</summary>
        Line,
    }

    /// <summary>
    /// Kerf (decision 2702): the box of the test <see cref="Perform(in Line3D, double, double)"/> makes first, past which it
    /// returns with nothing: for an elementary surface but a torus, <see cref="MissesFace"/>'s widened box of the face, for a
    /// part of a line; for a spline face whose poles bound it, <see cref="MissesHullBox"/>'s box, for a whole line (the
    /// polyhedron's box is inside it, unit 15D, so a polyhedron already built is missed too); otherwise none.
    /// </summary>
    internal ReachKind Reach(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax)
    {
        xmin = ymin = zmin = xmax = ymax = zmax = 0;
        if (!_ready)
        {
            // Perform isn't done, which the classifier reads as a failure (state 1): asked always, as now
            return ReachKind.Always;
        }

        if (!_hasPolyhedron)
        {
            Box box = FaceBox();
            if (box.IsVoid || box.IsOpen)
            {
                return ReachKind.Always;
            }
            box.Get(out xmin, out ymin, out zmin, out xmax, out ymax, out zmax);
            return ReachKind.Segment;
        }

        if (_hullBoxState == 0)
        {
            _hullBoxState = HullBox() ? 1 : -1;
        }
        if (_hullBoxState < 0)
        {
            return ReachKind.Always;
        }
        (xmin, ymin, zmin, xmax, ymax, zmax) = (_hullXmin, _hullYmin, _hullZmin, _hullXmax, _hullYmax, _hullZmax);
        return ReachKind.Line;
    }

    /// <summary>
    /// Kerf (unit 15D): true if the whole line <paramref name="l"/> is surely clear of the box of the polyhedron of the
    /// surface, so that <see cref="Perform(in Line3D, double, double)"/> finds nothing, over any part of it, and changes
    /// nothing but clearing its points; false if that isn't known, or the surface is an elementary one.
    /// </summary>
    internal bool SurelyMissesPolyhedron(in Line3D l) => _hasPolyhedron && _polyhedron is null && MissesHullBox(l);

    // Kerf (unit 15D): whether the line is clear of a box the polyhedron's box is surely inside, worked out from the poles
    // without building the polyhedron. A solid's classifier makes an intersector for each face, and on a part with engraved
    // text, whose letters' sides are extrusions of Béziers, building each one's polyhedron for every classifier was a tenth
    // of the bytes of its Booleans, where most faces are far from the classifier's line. The polyhedron's box is that of its
    // points, which are on the surface over [FirstU, LastU] x [FirstV, LastV], enlarged by its deflection: the largest
    // distance of a surface point (at a triangle's middle parameters) from the plane of the triangle, at least 1e-4, times
    // 1.2. The surface's points over that range are inside the convex hull of its poles (of the basis curve's, swept along
    // the extrusion's direction from FirstV to LastV, for an extrusion; positive weights keep a rational one inside it), so
    // inside the box of the hull, and such a distance is at most the box's diagonal. So the polyhedron's box is inside the
    // hull's box enlarged by 1.2 times its diagonal and 1e-4, and a margin for rounding. Only for an extrusion of a Bézier
    // or B-spline curve and a Bézier or B-spline surface, over a range inside the curve's or surface's own; anything else
    // builds the polyhedron, as before
    // Kerf (decision 2702): internal for the face index, which leaves a spline face out of a line only where this says so
    internal bool MissesHullBox(in Line3D l)
    {
        if (_hullBoxState == 0)
        {
            _hullBoxState = HullBox() ? 1 : -1;
        }

        if (_hullBoxState < 0)
        {
            return false;
        }

        Point3D o = l.Origin;
        Direction3D d = l.Direction;
        double from = double.NegativeInfinity, to = double.PositiveInfinity;
        return !Slab(o.X, d.X, _hullXmin, _hullXmax, ref from, ref to) || !Slab(o.Y, d.Y, _hullYmin, _hullYmax, ref from, ref to)
            || !Slab(o.Z, d.Z, _hullZmin, _hullZmax, ref from, ref to);
    }

    private bool HullBox()
    {
        Surface? surface = Tool.Surface(_face, out Placement location);
        if (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }

        double u0 = _hsurface.FirstUParameter(), u1 = _hsurface.LastUParameter();
        double v0 = _hsurface.FirstVParameter(), v1 = _hsurface.LastVParameter();
        if (!double.IsFinite(u0) || !double.IsFinite(u1) || !double.IsFinite(v0) || !double.IsFinite(v1))
        {
            return false;
        }

        Transform3D trsf = location.Transform;
        double xmin = double.PositiveInfinity, ymin = double.PositiveInfinity, zmin = double.PositiveInfinity;
        double xmax = double.NegativeInfinity, ymax = double.NegativeInfinity, zmax = double.NegativeInfinity;
        void Add(in Point3D p)
        {
            xmin = Min(xmin, p.X);
            ymin = Min(ymin, p.Y);
            zmin = Min(zmin, p.Z);
            xmax = Max(xmax, p.X);
            ymax = Max(ymax, p.Y);
            zmax = Max(zmax, p.Z);
        }

        if (surface is ExtrusionSurface extrusion)
        {
            Curve3D basis = extrusion.BasisCurve;
            if (basis is TrimmedCurve3D trimmedCurve)
            {
                basis = trimmedCurve.BasisCurve;
            }

            if (u0 < basis.FirstParameter || u1 > basis.LastParameter)
            {
                return false;
            }

            Vector3D along = new Vector3D(extrusion.Direction).Transformed(trsf);
            Vector3D first = along.Multiplied(v0), last = along.Multiplied(v1);
            NCollection_Array1<Point3D> poles;
            if (basis is BezierCurve3D bezier)
            {
                poles = bezier.InternalPoles();
            }
            else if (basis is BSplineCurve3D bspline)
            {
                poles = bspline.InternalPoles();
            }
            else
            {
                return false;
            }

            for (int i = poles.Lower(); i <= poles.Upper(); i++)
            {
                Point3D p = poles[i].Transformed(trsf);
                Add(p.Translated(first));
                Add(p.Translated(last));
            }
        }
        else if (surface is Kerf.Geometry.BezierSurface or Kerf.Geometry.BSplineSurface)
        {
            surface.ParameterBounds(out double su0, out double su1, out double sv0, out double sv1);
            if (u0 < su0 || u1 > su1 || v0 < sv0 || v1 > sv1)
            {
                return false;
            }

            NCollection_Array2<Point3D> poles = surface is Kerf.Geometry.BezierSurface bezier ? bezier.InternalPoles() : ((Kerf.Geometry.BSplineSurface)surface).InternalPoles();
            for (int i = poles.LowerRow(); i <= poles.UpperRow(); i++)
            {
                for (int j = poles.LowerCol(); j <= poles.UpperCol(); j++)
                {
                    Add(poles[i, j].Transformed(trsf));
                }
            }
        }
        else
        {
            return false;
        }

        double diagonal = Math.Sqrt(((xmax - xmin) * (xmax - xmin)) + ((ymax - ymin) * (ymax - ymin)) + ((zmax - zmin) * (zmax - zmin)));
        double size = Max(Max(Max(Math.Abs(xmin), Math.Abs(xmax)), Max(Math.Abs(ymin), Math.Abs(ymax))), Max(Math.Abs(zmin), Math.Abs(zmax)));
        double widen = (1.2 * diagonal) + 1e-4 + (1e-9 * (diagonal + size)) + 1e-12;
        if (!double.IsFinite(widen))
        {
            return false;
        }

        (_hullXmin, _hullYmin, _hullZmin) = (xmin - widen, ymin - widen, zmin - widen);
        (_hullXmax, _hullYmax, _hullZmax) = (xmax + widen, ymax + widen, zmax + widen);
        return true;
    }

    // Narrows [from, to] to the parameters where the line is between low and high on one axis; false if none are
    // Kerf (decision 2702): shared with the face index's trees, whose nodes' boxes hold their faces', so that a line clear of
    // a node's box is clear of every face's below it: the interval a box gives is monotone in its sides, rounding and all
    internal static bool Slab(double origin, double direction, double low, double high, ref double from, ref double to)
    {
        if (Math.Abs(direction) < 1e-300)
        {
            return origin >= low && origin <= high;
        }
        double t0 = (low - origin) / direction, t1 = (high - origin) / direction;
        if (t0 > t1)
        {
            (t0, t1) = (t1, t0);
        }
        from = Max(from, t0);
        to = Min(to, t1);
        return from <= to;
    }

    /// <summary>The box of the polyhedron of the surface; a void box for the elementary surfaces.</summary>
    public Box Bounding()
    {
        if (_hasPolyhedron)
        {
            return Polyhedron!.Bounding();
        }
        else
        {
            Box b = new();
            return b;
        }
    }

    /// <summary>Sets whether the points are classified with the tolerances of the face's edges.</summary>
    public void SetUseBoundToler(bool useBToler) => _useBoundTol = useBToler;

    /// <summary>True if the points are classified with the tolerances of the face's edges.</summary>
    public bool GetUseBoundToler() => _useBoundTol;
}
