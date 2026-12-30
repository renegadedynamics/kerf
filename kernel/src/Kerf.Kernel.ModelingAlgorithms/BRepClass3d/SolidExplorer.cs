// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass3d/BRepClass3d_SolidExplorer.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass3d/BRepClass3d_SolidExplorer.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1994-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Extrema;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Engine.Extrema.ExtFlag;
using static Kerf.Topology.Orientation;
using static Kerf.Topology.Containment;

namespace Kerf.Engine.Classification;

/// <summary>
/// The exploration of a shape for the classification of points in it: the lines from the point towards its faces,
/// the shells and their faces with an intersector each, and a tree of the boxes of its edges and vertices.
/// </summary>
/// <remarks>
/// A working object (decision 21). It only reads the shape. Its arguments that OCCT may leave unwritten are
/// <c>ref</c> (decision 57): the point, parameters and derivatives of the FindAPointInTheFace and PointInTheFace
/// overloads, and the line and parameter of <see cref="Segment"/> and <see cref="OtherSegment"/>.
/// </remarks>
internal class SolidExplorer
{
    private Shape _shape = new();
    private bool _reject;
    private int _firstFace;
    private double _paramOnEdge;
    private Explorer _shellExplorer = new();
    private Explorer _faceExplorer = new();
    private readonly Dictionary<Shape, CurveSurfaceIntersector?> _mapOfInter =
        new(ShapeHasher.Instance);
    private readonly SpatialTree<int, Box> _tree = new();
    private readonly IndexedSet<Shape> _mapEV = new(ShapeHasher.Instance);
    // Kerf: whether the edges and vertices and their tree are filled; see InitShape
    private bool _treeFilled;
    // Kerf: the faces of each edge of a frozen shape, which every point classified asks for (unit 12Y); see GetMapEF
    private IndexedMap<Shape, NCollection_List<Shape>>? _mapEF;
    // Kerf: the faces whose intersectors OtherSegment replaced by unrestricted ones, with the one each had (unit 15C2)
    private Dictionary<Shape, CurveSurfaceIntersector?>? _restricted;
    // Kerf (unit 15E17): the shape's box, and whether it bounds a finite region; see IsOutsideFiniteBounds
    private Box? _bounds;
    private bool? _finite;
    // Kerf (unit 15E17): for a shape placed with a scale, an explorer of it without its placement; see Unscaled
    private SolidExplorer? _unscaled;
    private bool _unscaledAsked;
    // Kerf (Swarf's request 43): each B-spline or Bézier face's patches, made when a ray first needs them; see Patches
    private Dictionary<Shape, SplinePatches?>? _patches;
    // Kerf (decision 78002): see OtherFaces
    private List<(Face Face, ILineProof? Proof)>? _otherFaces;
    // Kerf (decision 78003): the loosest tolerance of an edge or a vertex, or -1 not yet asked
    private double _loosest = -1;
    private Dictionary<Shape, bool>? _reachesPast;
    private Dictionary<Shape, Box>? _faceBoxes;

    /// <summary>For tests (decision 3464): on this thread no face has patches, as where none could be cut.</summary>
    [ThreadStatic]
    internal static bool s_noPatches;
    // Kerf (decision 2702): the faces a line can reach, made when a line first asks, and how many faces the walk meets
    // (-1 not yet counted); see IndexForALine
    private FaceIndex? _faceIndex;
    private int _walked = -1;
    // Kerf (decision 2745): OtherSegment's point-surface extrema of each face, by the face's place in the shape's faces
    // (from 1), the nodes of their sample grids, and the process's budget they are taken from (ExtremaBudget); see Extrema
    private ExtPS?[]? _extrema;
    private long _extremaNodes;
    private ExtremaBudget? _extremaBudget;
    private ExtremaBudget.Charge? _extremaCharge;
    // Kerf (decision 3028): where the faces' intersectors come from, shared with other explorers; null for its own
    private readonly FaceIntersectors? _intersectors;

    /// <summary>
    /// A point <paramref name="APoint_"/> in the face <paramref name="_face"/>: <paramref name="param_"/>, in ]0, 1[,
    /// initialises the search; different values give different points.
    /// </summary>
    public static bool FindAPointInTheFace(in Face _face, ref Point3D APoint_, ref double param_)
    {
        double u = 0.0, v = 0.0;
        bool r = FindAPointInTheFace(_face, ref APoint_, ref u, ref v, ref param_);
        return r;
    }

    /// <summary>A point <paramref name="APoint_"/> in the face, with its parameters (see the other overloads).</summary>
    public static bool FindAPointInTheFace(in Face _face,
                                           ref Point3D APoint_,
                                           ref double u_,
                                           ref double v_,
                                           ref double param_)
    {
        Vector3D vecD1U = new(), vecD1V = new();
        return FindAPointInTheFace(_face, ref APoint_, ref u_, ref v_, ref param_, ref vecD1U, ref vecD1V);
    }

    /// <summary>
    /// A point <paramref name="APoint_"/> in the face, with its parameters and the surface's first derivatives there:
    /// a point a little inside an edge, moved towards the nearest other edge, where the surface isn't singular. The
    /// outputs are unchanged when none is found.
    /// </summary>
    public static bool FindAPointInTheFace(in Face _face,
                                           ref Point3D APoint_,
                                           ref double u_,
                                           ref double v_,
                                           ref double param_,
                                           ref Vector3D vecD1U,
                                           ref Vector3D vecD1V)
    {
        Face face = _face;
        face.Orient(Forward);

        Vector2D t;
        Point2D p;

        for (var faceexplorer = new Explorer(face, ShapeKind.Edge); faceexplorer.More(); faceexplorer.Next())
        {
            Edge edge = ShapeCasts.Edge(faceexplorer.Current());
            var c = new EdgeCurve2DAdaptor(edge, face);
            if (c.Curve() is null)
            {
                continue;
            }

            c.D1((c.LastParameter() - c.FirstParameter()) * param_ + c.FirstParameter(), out p, out t);

            double x = t.X;
            double y = t.Y;
            if (edge.Orientation == Forward)
            {
                t = t.WithCoord(-y, x);
            }
            else
            {
                t = t.WithCoord(y, -x);
            }

            double paramInit = global::Kerf.Engine.Foundation.Precision.Infinite();
            double tolInit = 0.00001;
            bool aPointExist = false;

            var fClassifier = new FacePassiveClassifier();

            t = t.Normalized();
            p = p.WithCoord(p.X + tolInit * t.X, p.Y + tolInit * t.Y);
            fClassifier.Reset(new Line2D(p, new Direction2D(t)), paramInit, RealEpsilon()); //-- Length and Tolerance #######

            var otherfaceexplorer = new Explorer();
            int nbEdges = 0;
            for (otherfaceexplorer.Init(face, global::Kerf.Topology.ShapeKind.Edge); otherfaceexplorer.More();
                 otherfaceexplorer.Next(), ++nbEdges)
            {
                Edge otherEdge = ShapeCasts.Edge(otherfaceexplorer.Current());
                if (otherEdge.Orientation != External && otherEdge != edge)
                {
                    var aEdge = new ClassifierEdge(otherEdge, face);
                    fClassifier.Compare(aEdge, otherEdge.Orientation);
                    if (fClassifier.ClosestIntersection() != 0)
                    {
                        if (paramInit > fClassifier.Parameter())
                        {
                            paramInit = fClassifier.Parameter();
                            aPointExist = true;
                        }
                    }
                }
            }

            if (nbEdges == 1)
            {
                var aEdge = new ClassifierEdge(edge, face);
                fClassifier.Compare(aEdge, edge.Orientation);
                if (fClassifier.ClosestIntersection() != 0)
                {
                    if (paramInit > fClassifier.Parameter())
                    {
                        paramInit = fClassifier.Parameter();
                        aPointExist = true;
                    }
                }
            }

            while (aPointExist)
            {
                paramInit *= 0.41234;
                u_ = p.X + paramInit * t.X;
                v_ = p.Y + paramInit * t.Y;

                // Additional check
                var classifier = new FClass2d(face, global::Kerf.Engine.Foundation.Precision.Confusion());
                Point2D pnt2d = new(u_, v_);
                Containment stateOfResultingPoint = classifier.Perform(pnt2d);
                if (stateOfResultingPoint != In)
                {
                    return false;
                }

                var s = new FaceSurfaceAdaptor();
                s.Initialize(face, false);
                s.D1(u_, v_, out APoint_, out vecD1U, out vecD1V);

                if (vecD1U.CrossMagnitude(vecD1V) > Constants.Resolution())
                {
                    return true;
                }

                if (paramInit < global::Kerf.Engine.Foundation.Precision.PConfusion())
                {
                    return false;
                }
            }
        }

        return false;
    }

    /// <summary>A point in the face, searched on a grid of the given UV bounds of <paramref name="surf"/> (see the overload with derivatives).</summary>
    public bool PointInTheFace(in Face face,
                               ref Point3D APoint_,
                               ref double u_,
                               ref double v_,
                               ref double param_,
                               ref int indexPoint,
                               FaceSurfaceAdaptor surf,
                               double u1,
                               double v1,
                               double u2,
                               double v2)
    {
        Vector3D vecD1U = new(), vecD1V = new();
        return PointInTheFace(face,
                              ref APoint_,
                              ref u_,
                              ref v_,
                              ref param_,
                              ref indexPoint,
                              surf,
                              u1,
                              v1,
                              u2,
                              v2,
                              ref vecD1U,
                              ref vecD1V);
    }

    // OCCT's order, for the tests that compare the two
    [ThreadStatic]
    internal static bool s_edgesFirst;

    // The points the 2D classifier has been asked about on this thread, for the tests that count them
    [ThreadStatic]
    internal static int s_classified;

    // The turns of its surface a face may lie over and still have its points asked of the 2D classifier first
    private const double FewTurns = 4;

    private Dictionary<Shape, bool>? _liesFar;

    // Kerf (decision 95451): whether the 2D classifier may step over more than a few periods of the surface for a point of the
    // grid u1..u2, v1..v2. It steps from the point to the start of its range, then tries the point at every period of the range
    // in U for every one in V. That range is what the face's own curves reach, and 0; so all its steps are within the box of
    // the curves, 0 and the grid. Told once for each face, without making its 2D classifier; a range that isn't a number is far
    private bool LiesFar(in Face face, FaceSurfaceAdaptor surf, double u1, double v1, double u2, double v2)
    {
        bool isUPeriodic = surf.IsUPeriodic, isVPeriodic = surf.IsVPeriodic;
        if (!isUPeriodic && !isVPeriodic)
        {
            return false;
        }
        _liesFar ??= new Dictionary<Shape, bool>(ShapeHasher.Instance);
        if (!_liesFar.TryGetValue(face, out bool liesFar))
        {
            BrepTools.PcurvesReach(face, out double uMin, out double uMax, out double vMin, out double vMax);
            double turns = (isUPeriodic ? Turns(uMin, uMax, u1, u2, surf.UPeriod()) : 1) * (isVPeriodic ? Turns(vMin, vMax, v1, v2, surf.VPeriod()) : 1);
            _liesFar[face] = liesFar = !(turns <= FewTurns);
        }
        return liesFar;

        static double Turns(double min, double max, double from, double to, double period) =>
            Max(1, (Max(Max(max, to), 0) - Math.Min(Math.Min(min, from), 0)) / period);
    }

    // Kerf (decision 95451): how many points of a face's coarse grid have been asked, in OCCT's order, how many of them count, and
    // how many of those are by an edge. Such a point costs the 2D classifier's answer for nothing where that is asked first. Any
    // other costs it in both orders, so were fewer than one in three of all points by an edge, the new order would ask it at most
    // half as often again. The coarse grid can't promise that: it stands for the rest, and a face can have its edges everywhere
    // but there. With one in three or more of the coarse grid by an edge, the face keeps OCCT's order. The 16 points inside the
    // range count: where the grid's third step falls short of the range's end by rounding, as it does in every few ranges, it has
    // points on the rim too
    private sealed class CoarseGrid
    {
        public int Asked, Inner, ByAnEdge;
        public bool IsTold, IsByEdges;
    }
    private Dictionary<Shape, CoarseGrid>? _coarseGrids;
    private const int OneIn = 3;

    /// <summary>Whether a UV point is in a face and further than their tolerances from every edge and vertex of the solid.</summary>
    /// <remarks>
    /// Kerf (decision 95451): the 2D classifier is asked first and the edges only of a point it finds In. OCCT asks them the
    /// other way about, for a state (ON near an edge or vertex) that <see cref="PointInTheFace(in Face, ref Point3D, ref double, ref double, ref double, ref int, FaceSurfaceAdaptor, double, double, double, double, ref Vector3D, ref Vector3D)"/>,
    /// the only caller, compares with IN alone; and most points of its grid over a narrow face are outside the face, each
    /// asked of every spline edge near it. With <paramref name="edgesFirst"/>, OCCT's order: for the point found last, which is
    /// most often in, for a face over many turns of its surface, at each of which the 2D classifier tries a point, and for one
    /// with a third or more of its coarse grid by its edges. Where the 2D classifier throws, a point near an
    /// edge is still not in, as in OCCT's order.
    /// </remarks>
    private bool IsUVPointInside(CurveSurfaceIntersector intersector, FaceSurfaceAdaptor surf, bool edgesFirst, in Point2D p2d)
    {
        // Evaluated for every point, as in OCCT's order, so the adaptor is left as it was
        Point3D p3d = surf.Value(p2d.X, p2d.Y);
        if (edgesFirst)
        {
            return !IsByAnEdge(p3d) && Classified(intersector, p2d) == In;
        }
        try
        {
            if (Classified(intersector, p2d) != In)
            {
                return false;
            }
        }
        catch (Exception caught) when (caught is not OutOfMemoryException and not OperationCanceledException)
        {
            if (IsByAnEdge(p3d))
            {
                return false;
            }
            throw;
        }
        return !IsByAnEdge(p3d);
    }

    private static Containment Classified(CurveSurfaceIntersector intersector, in Point2D p2d)
    {
        s_classified++;
        return intersector.ClassifyUVPoint(p2d);
    }

    // Whether the point is within the tolerance of an edge or vertex
    private bool IsByAnEdge(in Point3D p3d)
    {
        var selectorPoint = new BndBoxTreeSelectorPoint(GetMapEV());
        selectorPoint.SetCurrentPoint(p3d);
        return GetTree().Select(selectorPoint) > 0;
    }

    /// <summary>
    /// A point in the face, searched on a grid of the given UV bounds of <paramref name="surf"/> from the point of
    /// index <paramref name="indexPoint"/>, which returns the index of the point found; then by
    /// <see cref="FindAPointInTheFace(in Face, ref Point3D, ref double, ref double, ref double, ref Vector3D, ref Vector3D)"/>.
    /// </summary>
    public bool PointInTheFace(in Face face,
                               ref Point3D APoint_,
                               ref double u_,
                               ref double v_,
                               ref double param_,
                               ref int indexPoint,
                               FaceSurfaceAdaptor surf,
                               double u1,
                               double v1,
                               double u2,
                               double v2,
                               ref Vector3D vecD1U,
                               ref Vector3D vecD1V)
    {
        double u, du = (u2 - u1) / 6.0;
        double v, dv = (v2 - v1) / 6.0;
        if (du < 1e-12)
        {
            du = 1e-12;
        }

        if (dv < 1e-12)
        {
            dv = 1e-12;
        }

        bool isNotUper = !surf.IsUPeriodic, isNotVper = !surf.IsVPeriodic;
        int nbPntCalc = 0;
        if (_mapOfInter.ContainsKey(face))
        {
            CurveSurfaceIntersector? ptr = _mapOfInter.GetValue(face);
            bool isInside = true;
            if (isNotUper)
            {
                isInside = (u_ >= u1) && (u_ <= u2);
            }

            if (isNotVper)
            {
                isInside &= (v_ >= v1) && (v_ <= v2);
            }

            if (ptr is not null)
            {
                CurveSurfaceIntersector theIntersector = ptr;
                bool edgesFirst = s_edgesFirst || LiesFar(face, surf, u1, v1, u2, v2);
                // Check if the point is already in the face
                if (isInside && IsUVPointInside(theIntersector, surf, true, new Point2D(u_, v_)))
                {
                    surf.D1(u_, v_, out Point3D pnt, out vecD1U, out vecD1V);
                    if (pnt.DistanceSquaredTo(APoint_) < global::Kerf.Engine.Foundation.Precision.Confusion() * global::Kerf.Engine.Foundation.Precision.Confusion())
                    {
                        return true;
                    }
                }

                // The coarse grid is asked in OCCT's order until all of it has been, which tells the order the face is asked in
                if (!(_coarseGrids ??= new Dictionary<Shape, CoarseGrid>(ShapeHasher.Instance)).TryGetValue(face, out CoarseGrid? coarse))
                {
                    _coarseGrids[face] = coarse = new CoarseGrid();
                }
                edgesFirst |= coarse.IsByEdges;

                // Each point is counted once, in its turn: a search that finds one leaves the rest of the grid to the next
                bool IsCoarsePointInside(in Point2D p2d)
                {
                    if (coarse.IsTold)
                    {
                        return IsUVPointInside(theIntersector, surf, edgesFirst, p2d);
                    }
                    bool isByAnEdge = IsByAnEdge(surf.Value(p2d.X, p2d.Y));
                    if (nbPntCalc == coarse.Asked + 1)
                    {
                        coarse.Asked++;
                        // Two steps of a sixth from the middle, not three
                        if (Math.Abs(p2d.X - (u1 + u2) * 0.5) < (u2 - u1) * 2.5 / 6 && Math.Abs(p2d.Y - (v1 + v2) * 0.5) < (v2 - v1) * 2.5 / 6)
                        {
                            coarse.Inner++;
                            coarse.ByAnEdge += isByAnEdge ? 1 : 0;
                        }
                    }
                    return !isByAnEdge && Classified(theIntersector, p2d) == In;
                }

                //-- Take 4 points in each Quarter of surface
                //-- -> Index : 1 -> 16
                //--
                //--
                //--  Then take a matrix of points on a tight grid
                //--
                for (u = du + (u1 + u2) * 0.5; u < u2; u = StepLimit.Moved(u, u + du))
                {
                    //--  0  X    u increases
                    for (v = dv + (v1 + v2) * 0.5; v < v2; v = StepLimit.Moved(v, v + dv))
                    {
                        //--  0  0    v increases
                        if (++nbPntCalc >= indexPoint)
                        {
                            if (IsCoarsePointInside(new Point2D(u, v)))
                            {
                                u_ = u;
                                v_ = v;
                                surf.D1(u, v, out APoint_, out vecD1U, out vecD1V);
                                indexPoint = nbPntCalc;
                                return (true);
                            }
                        }
                    }
                }

                for (u = -du + (u1 + u2) * 0.5; u > u1; u = StepLimit.Moved(u, u - du))
                {
                    //--  0  0    u decreases
                    for (v = -dv + (v1 + v2) * 0.5; v > v1; v = StepLimit.Moved(v, v - dv))
                    {
                        //--  X  0    v decreases
                        if (++nbPntCalc >= indexPoint)
                        {
                            if (IsCoarsePointInside(new Point2D(u, v)))
                            {
                                u_ = u;
                                v_ = v;
                                surf.D1(u, v, out APoint_, out vecD1U, out vecD1V);
                                indexPoint = nbPntCalc;
                                return (true);
                            }
                        }
                    }
                }

                for (u = -du + (u1 + u2) * 0.5; u > u1; u = StepLimit.Moved(u, u - du))
                {
                    //--  X  0    u decreases
                    for (v = dv + (v1 + v2) * 0.5; v < v2; v = StepLimit.Moved(v, v + dv))
                    {
                        //--  0  0    v increases
                        if (++nbPntCalc >= indexPoint)
                        {
                            if (IsCoarsePointInside(new Point2D(u, v)))
                            {
                                u_ = u;
                                v_ = v;
                                surf.D1(u, v, out APoint_, out vecD1U, out vecD1V);
                                indexPoint = nbPntCalc;
                                return (true);
                            }
                        }
                    }
                }

                for (u = du + (u1 + u2) * 0.5; u < u2; u = StepLimit.Moved(u, u + du))
                {
                    //--  0  0     u increases
                    for (v = -dv + (v1 + v2) * 0.5; v > v1; v = StepLimit.Moved(v, v - dv))
                    {
                        //--  0  X     v decreases
                        if (++nbPntCalc >= indexPoint)
                        {
                            if (IsCoarsePointInside(new Point2D(u, v)))
                            {
                                u_ = u;
                                v_ = v;
                                surf.D1(u, v, out APoint_, out vecD1U, out vecD1V);
                                indexPoint = nbPntCalc;
                                return (true);
                            }
                        }
                    }
                }

                if (!coarse.IsTold && coarse.Asked == nbPntCalc)
                {
                    coarse.IsTold = true;
                    coarse.IsByEdges = OneIn * coarse.ByAnEdge >= coarse.Inner;
                    edgesFirst |= coarse.IsByEdges;
                }

                //-- the remainder
                du = (u2 - u1) / 37.0;
                dv = (v2 - v1) / 37.0;
                if (du < 1e-12)
                {
                    du = 1e-12;
                }

                if (dv < 1e-12)
                {
                    dv = 1e-12;
                }

                for (u = du + u1; u < u2; u = StepLimit.Moved(u, u + du))
                {
                    for (v = dv + v1; v < v2; v = StepLimit.Moved(v, v + dv))
                    {
                        if (++nbPntCalc >= indexPoint)
                        {
                            if (IsUVPointInside(theIntersector, surf, edgesFirst, new Point2D(u, v)))
                            {
                                u_ = u;
                                v_ = v;
                                surf.D1(u, v, out APoint_, out vecD1U, out vecD1V);
                                indexPoint = nbPntCalc;
                                return (true);
                            }
                        }
                    }
                }

                u = (u1 + u2) * 0.5;
                v = (v1 + v2) * 0.5;
                if (++nbPntCalc >= indexPoint)
                {
                    if (IsUVPointInside(theIntersector, surf, edgesFirst, new Point2D(u, v)))
                    {
                        u_ = u;
                        v_ = v;
                        surf.D1(u, v, out APoint_, out vecD1U, out vecD1V);
                        indexPoint = nbPntCalc;
                        return (true);
                    }
                }
            }

            indexPoint = nbPntCalc;
        }
        else
        {
            // printf("BRepClass3d_SolidExplorer Face not found ds the map \n");
        }

        return FindAPointInTheFace(face,
                                   ref APoint_,
                                   ref u_,
                                   ref v_,
                                   ref param_,
                                   ref vecD1U,
                                   ref vecD1V);
    }

    private static void LimitInfiniteUV(ref double u1, ref double v1, ref double u2, ref double v2)
    {
        bool infU1 = global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(u1), infV1 = global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(v1),
             infU2 = global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(u2), infV2 = global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(v2);

        if (infU1)
        {
            u1 = -1e10;
        }

        if (infV1)
        {
            v1 = -1e10;
        }

        if (infU2)
        {
            u2 = 1e10;
        }

        if (infV2)
        {
            v2 = 1e10;
        }
    }

    private static int IsInfiniteUV(double u1, double v1, double u2, double v2)
    {
        int val = 0;

        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(u1))
        {
            val |= 1;
        }

        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(v1))
        {
            val |= 2;
        }

        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(u2))
        {
            val |= 4;
        }

        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(v2))
        {
            val |= 8;
        }

        return val;
    }

    /// <summary>
    /// A line <paramref name="l"/> from <paramref name="p"/> that meets the shape's boundary, with in
    /// <paramref name="_Par"/> the parameter up to which to intersect: the first call aims at a point of the first
    /// face, the next at the second face, and so on. Returns 0 for a line, 1 if the point is on a face (or the face
    /// is infinite), 2 for a degenerate face (from a bad shell), 3 if the point is on the surface but outside the face.
    /// </summary>
    public int OtherSegment(in Point3D p, ref Line3D l, ref double _Par)
    {
        double tolU = global::Kerf.Engine.Foundation.Precision.PConfusion();
        double tolV = tolU;

        Face face;
        var faceexplorer = new Explorer();
        Point3D aPoint = new();
        Vector3D vecD1U = new(), vecD1V = new();
        double maxscal = 0;
        bool ptfound = false;
        double par;
        double _u, _v;
        int indexPoint = 0;
        int nbPointsOK = 0;
        int nbFacesInSolid = 0;
        bool restr = true;
        bool testInvert = false;

        for (;;)
        {
            _firstFace++;
            faceexplorer.Init(_shape, ShapeKind.Face);
            // look for point on face starting from myFirstFace
            //  Modified by skv - Thu Sep  4 14:31:12 2003 OCC578 Begin
            //     while (faceexplorer.More()) {
            nbFacesInSolid = 0;
            for (; faceexplorer.More(); faceexplorer.Next())
            {
                //  Modified by skv - Thu Sep  4 14:31:12 2003 OCC578 End
                nbFacesInSolid++;
                // Kerf (decision 3467): each face's extrema may be made here, for every point: the caller's cancellation is
                // honoured face by face
                Cancellation.ThrowIfRequested();
                if (_firstFace > nbFacesInSolid)
                {
                    continue;
                }

                face = ShapeCasts.Face(faceexplorer.Current());

                var surf = new FaceSurfaceAdaptor();
                if (testInvert)
                {
                    var aClass = new FClass2d(face, global::Kerf.Engine.Foundation.Precision.Confusion());
                    if (aClass.PerformInfinitePoint() == In)
                    {
                        restr = false;
                        if (_mapOfInter.TryGetValue(face, out CurveSurfaceIntersector? restricted))
                        {
                            // Kerf: the first kept, for the next point (ForANewPoint)
                            (_restricted ??= new(ShapeHasher.Instance)).TryAdd(face, restricted);
                            var ptr = new CurveSurfaceIntersector(face, global::Kerf.Engine.Foundation.Precision.Confusion(), restr, false).MindingGaps();
                            PutIntersector(face, ptr);
                        }
                    }
                    else
                    {
                        restr = true;
                    }
                }

                surf.Initialize(face, restr);
                double u1, v1, u2, v2;
                u1 = surf.FirstUParameter();
                v1 = surf.FirstVParameter();
                u2 = surf.LastUParameter();
                v2 = surf.LastVParameter();
                face.Orient(Forward);
                //
                // avoid process faces from uncorrected shells
                double eps = global::Kerf.Engine.Foundation.Precision.PConfusion();
                double epsU = Max(eps * Max(Math.Abs(u2), Math.Abs(u1)), eps);
                double epsV = Max(eps * Max(Math.Abs(v2), Math.Abs(v1)), eps);
                if (Math.Abs(u2 - u1) < epsU || Math.Abs(v2 - v1) < epsV)
                {
                    return 2;
                }

                //
                double svmyparam = _paramOnEdge;
                //
                // Check if the point is on the face or the face is infinite.
                int infFlag = IsInfiniteUV(u1, v1, u2, v2);
                // default values
                _u = (u1 + u2) * 0.5;
                _v = (v1 + v2) * 0.5;

                ExtPS ext = Extrema(nbFacesInSolid, face, p, tolU, tolV);
                //
                if (ext.IsDone && ext.ExtCount > 0)
                {
                    int i, iNear, iEnd;
                    double ux, vx, dist2, dist2Min;
                    POnSurf px;
                    //
                    iNear = 1;
                    dist2Min = ext.SquareDistance(1);
                    // Kerf (decision 3482): OCCT's extrema alone, without the nearer foot the sampled search adds after them
                    // (decision 3479). The foot only aims the ray, which any point of the face would do; aimed at the added
                    // foot, a point 1.87 inside the jacket of BooleanVolumeTests' cut, cleaned, read OUT (a crossing with a face
                    // across its periodic surface's seam missed and not proved, mended by decision 3464), so the ray is OCCT's,
                    // as before
                    iEnd = ext.ExtCount - ext.AddedCount;
                    for (i = 2; i <= iEnd; i++)
                    {
                        px = ext.Point(i);
                        px.Parameter(out ux, out vx);
                        if (ux >= u1 && ux <= u2 && vx >= v1 && vx <= v2)
                        {
                            dist2 = ext.SquareDistance(i);
                            if (dist2 < dist2Min)
                            {
                                dist2Min = dist2;
                                iNear = i;
                            }
                        }
                    }

                    //
                    double dist2Tresh = 1.0e-24;
                    //
                    if (dist2Min < dist2Tresh)
                    {
                        if (infFlag != 0)
                        {
                            return 1;
                        }
                        else
                        {
                            var classifier2d = new FaceClassifier();
                            (ext.Point(iNear)).Parameter(out double u, out double aV);

                            Point2D puv = new(u, aV);

                            classifier2d.Perform(face, puv, global::Kerf.Engine.Foundation.Precision.PConfusion());

                            Containment state = classifier2d.State();

                            if (state == In || state == On)
                            {
                                return 1;
                            }
                            else
                            {
                                return 3; // skv - the point is on surface but outside face.
                            }
                        }
                    }

                    if (infFlag != 0)
                    {
                        aPoint = (ext.Point(iNear)).Value();
                        Vector3D v = new(p, aPoint);
                        _Par = v.Magnitude;
                        l = new Line3D(p, new Direction3D(v));
                        ptfound = true;
                        return 0;
                    }

                    // set the parameters found by extrema
                    px = ext.Point(iNear);
                    px.Parameter(out _u, out _v);
                    aPoint = px.Value();
                }

                // The point is not ON the face or surface. The face is restricted.
                //  find point in a face not too far from a projection of P on face
                do
                {
                    ++indexPoint;
                    if (PointInTheFace(face,
                                       ref aPoint,
                                       ref _u,
                                       ref _v,
                                       ref _paramOnEdge,
                                       ref indexPoint,
                                       surf,
                                       u1,
                                       v1,
                                       u2,
                                       v2,
                                       ref vecD1U,
                                       ref vecD1V))
                    {
                        ++nbPointsOK;
                        Vector3D v = new(p, aPoint);
                        par = v.Magnitude;
                        if (par > Constants.Resolution() && vecD1U.Magnitude > Constants.Resolution()
                            && vecD1V.Magnitude > Constants.Resolution())
                        {
                            Vector3D norm = vecD1U.Cross(vecD1V);
                            double tt = norm.Magnitude;
                            if (tt > Constants.Resolution())
                            {
                                tt = Math.Abs(norm.Dot(v)) / (tt * par);
                                if (tt > maxscal)
                                {
                                    maxscal = tt;
                                    l = new Line3D(p, new Direction3D(v));
                                    _Par = par;
                                    ptfound = true;
                                    if (maxscal > 0.2)
                                    {
                                        _paramOnEdge = svmyparam;
                                        return 0;
                                    }
                                }
                            }
                        }
                    }
                } while (indexPoint < 200 && nbPointsOK < 16);

                _paramOnEdge = svmyparam;
                if (maxscal > 0.2)
                {
                    return 0;
                }

                //  Modified by skv - Thu Sep  4 14:32:14 2003 OCC578 Begin
                // Next is done in the main for(..) loop.
                //       faceexplorer.Next();
                //  Modified by skv - Thu Sep  4 14:32:14 2003 OCC578 End
                indexPoint = 0;

                bool encoreuneface = faceexplorer.More();
                if (!ptfound && !encoreuneface)
                {
                    if (_paramOnEdge < 0.0001)
                    {
                        //-- This case takes place when the point is on the solid
                        //-- and this solid is reduced to a face
                        Point3D pBidon = new(p.X + 1.0, p.Y, p.Z);
                        Vector3D v = new(p, pBidon);
                        par = 1.0;
                        _Par = par;
                        l = new Line3D(p, new Direction3D(v));
                        return 0;
                    }
                }
            } //-- Exploration of the faces

            if (nbFacesInSolid == 0)
            {
                _Par = 0.0;
                _reject = true;
                return 0;
            }

            if (ptfound)
            {
                return 0;
            }

            _firstFace = 0;
            if (_paramOnEdge == 0.512345)
            {
                _paramOnEdge = 0.4;
            }
            else if (_paramOnEdge == 0.4)
            {
                _paramOnEdge = 0.6;
            }
            else if (_paramOnEdge == 0.6)
            {
                _paramOnEdge = 0.3;
            }
            else if (_paramOnEdge == 0.3)
            {
                _paramOnEdge = 0.7;
            }
            else if (_paramOnEdge == 0.7)
            {
                _paramOnEdge = 0.2;
            }
            else if (_paramOnEdge == 0.2)
            {
                _paramOnEdge = 0.8;
            }
            else if (_paramOnEdge == 0.8)
            {
                _paramOnEdge = 0.1;
            }
            else if (_paramOnEdge == 0.1)
            {
                _paramOnEdge = 0.9;
                //
            }
            else
            {
                _paramOnEdge *= 0.5;
                if (_paramOnEdge < 0.0001)
                {
                    Point3D pBidon = new(p.X + 1.0, p.Y, p.Z);
                    Vector3D v = new(p, pBidon);
                    par = 1.0;
                    _Par = par;
                    l = new Line3D(p, new Direction3D(v));
                    return 0;
                }
            }

            testInvert = true;
        } //-- for(;;) { ...  }
    }

    //  Modified by skv - Thu Sep  4 12:30:14 2003 OCC578 Begin

    /// <summary>The index of the face the last line was computed for.</summary>
    public int GetFaceSegmentIndex() => _firstFace;

    //  Modified by skv - Thu Sep  4 12:30:14 2003 OCC578 End

    /// <summary>A point in the face, searched on a grid of its whole surface (infinite bounds limited to 1e10).</summary>
    public bool PointInTheFace(in Face _face,
                               ref Point3D APoint_,
                               ref double u_,
                               ref double v_,
                               ref double param_,
                               ref int indexPoint)
    {
        Face face = _face;
        face.Orient(Forward);
        var surf = new FaceSurfaceAdaptor();
        surf.Initialize(face);
        double u1, v1, u2, v2; //,u,v;
        u1 = surf.FirstUParameter();
        v1 = surf.FirstVParameter();
        u2 = surf.LastUParameter();
        v2 = surf.LastVParameter();
        LimitInfiniteUV(ref u1, ref v1, ref u2, ref v2);
        return (PointInTheFace(face, ref APoint_, ref u_, ref v_, ref param_, ref indexPoint, surf, u1, v1, u2, v2));
    }

    /// <summary>A point in the face with its parameters, the search initialised with 0.1.</summary>
    public static bool FindAPointInTheFace(in Face _face, ref Point3D APoint_, ref double u_, ref double v_)
    {
        double param = 0.1;
        bool r = FindAPointInTheFace(_face, ref APoint_, ref u_, ref v_, ref param);
        return r;
    }

    /// <summary>A point in the face, the search initialised with 0.1.</summary>
    public static bool FindAPointInTheFace(in Face _face, ref Point3D APoint_)
    {
        double u = 0.0, v = 0.0;
        bool r = FindAPointInTheFace(_face, ref APoint_, ref u, ref v);
        return r;
    }

    /// <summary>The parameters of a point in the face, the search initialised with 0.1.</summary>
    public static bool FindAPointInTheFace(in Face _face, ref double u_, ref double v_)
    {
        Point3D aPoint = new();
        bool r = FindAPointInTheFace(_face, ref aPoint, ref u_, ref v_);
        return r;
    }

    /// <summary>An empty explorer.</summary>
    public SolidExplorer()
    {
        _reject = true;
        _firstFace = 0;
        _paramOnEdge = 0.0;
    }

    /// <summary>An explorer of the shape <paramref name="s"/>.</summary>
    public SolidExplorer(in Shape s)
    {
        InitShape(s);
    }

    /// <summary>
    /// Kerf (decision 3028): an explorer of the shape <paramref name="s"/> whose faces' intersectors come from
    /// <paramref name="intersectors"/>, shared with the other explorers made with it, which must be used on one thread at a
    /// time (<see cref="FaceIntersectors"/>). Each point gets what an explorer of its own intersectors gives it.
    /// </summary>
    internal SolidExplorer(in Shape s, FaceIntersectors intersectors)
    {
        _intersectors = intersectors;
        InitShape(s);
    }

    /// <summary>
    /// An explorer of <paramref name="s"/> for a classifier that only classifies the point at infinity, which reads
    /// only the faces' intersectors: the edges and vertices and their tree are left until something asks for them.
    /// </summary>
    /// <remarks>
    /// Kerf: they were half of a shell's orientation in shape healing (performance.md, "The perf search"). Filled then, they
    /// are what they would have been, as long as the shape hasn't changed since, which is why only a classifier that's used
    /// at once and dropped is made this way (<see cref="SolidClassifier.InfinitePointState"/>).
    /// </remarks>
    internal SolidExplorer(in Shape s, bool fillTree)
    {
        InitShape(s, fillTree);
    }

    /// <summary>Forgets the faces' intersectors (OCCT's Destroy, also called by its destructor).</summary>
    public void Destroy()
    {
        ForgetIntersectors();
        _restricted?.Clear();
        _walked = -1;
        ForgetExtrema();
    }

    /// <summary>
    /// Loads the shape <paramref name="s"/>: an intersector for each face, and the tree of the boxes of the edges
    /// and vertices of its FORWARD and REVERSED faces and edges (degenerated edges left out).
    /// </summary>
    public void InitShape(in Shape s) => InitShape(s, true);

    private void InitShape(in Shape s, bool fillTree)
    {
        _mapEV.Clear();
        _tree.Clear();
        _treeFilled = false;
        _mapEF = null;

        _shape = s;
        _firstFace = 0;
        _paramOnEdge = 0.512345;
        //-- Exploring of the Map and removal of allocated objects

        ForgetIntersectors();
        _restricted?.Clear();
        _walked = -1;
        ForgetExtrema();
        _bounds = null;
        _finite = null;
        _unscaled = null;
        _unscaledAsked = false;

        _reject = true; //-- case of infinite solid (without any face)

        var expl = new Explorer();
        for (expl.Init(s, ShapeKind.Face); expl.More(); expl.Next())
        {
            Face face = ShapeCasts.Face(expl.Current());
            CurveSurfaceIntersector ptr = _intersectors?.Of(face) ?? NewIntersector(face);
            PutIntersector(face, ptr);
            _reject = false; //-- at least one face in the solid
        }

        if (fillTree)
        {
            FillTree();
        }
    }

    // The map of the edges and vertices and the tree of their boxes, as OCCT's InitShape fills them
    private void FillTree()
    {
        _treeFilled = true;

        // since the internal/external parts should be avoided in tree filler,
        // there is no need to add these parts in the EV map as well
        var expF = new Explorer(_shape, ShapeKind.Face);
        for (; expF.More(); expF.Next())
        {
            Shape f = expF.Current();
            //
            Orientation orF = f.Orientation;
            if (orF == Internal || orF == External)
            {
                continue;
            }

            //
            var expE = new Explorer(f, ShapeKind.Edge);
            for (; expE.More(); expE.Next())
            {
                Shape e = expE.Current();
                //
                Orientation orE = e.Orientation;
                if (orE == Internal || orE == External)
                {
                    continue;
                }

                //
                if (Tool.Degenerated(ShapeCasts.Edge(e)))
                {
                    continue;
                }

                // Kerf (unit 15AR): an edge already mapped, from the face on its other side, is there with its vertices, as the
                // map compares shapes by IsSame: mapping it again adds nothing
                if (_mapEV.Contains(e))
                {
                    continue;
                }

                //
                Exploration.MapShapes(e, _mapEV);
            }
        }

        //
        // Fill mapEV with vertices and edges from shape
        var treeFiller = new SpatialTreeFiller<int, Box>(_tree);
        //
        int i, nbEV = _mapEV.Count;
        for (i = 1; i <= nbEV; ++i)
        {
            Shape aS = _mapEV[i - 1];
            //
            Box box = new();
            Bounds.Add(aS, ref box);
            treeFiller.Add(i, box);
        }

        treeFiller.Fill();
    }

    /// <summary>True if the point is outside a bounding volume of the shape: true only for a shape without faces.</summary>
    public virtual bool Reject(in Point3D p) => (_reject); // case of solid without face

    /// <summary>Starts an exploration of the shells.</summary>
    public void InitShell() => _shellExplorer.Init(_shape, ShapeKind.Shell);

    /// <summary>True if there is a current shell.</summary>
    public bool MoreShell() => (_shellExplorer.More());

    /// <summary>Moves to the next shell.</summary>
    public void NextShell() => _shellExplorer.Next();

    /// <summary>The current shell.</summary>
    public Shell CurrentShell() => (ShapeCasts.Shell(_shellExplorer.Current()));

    /// <summary>True if the shell is rejected: always false.</summary>
    public virtual bool RejectShell(in Line3D l) => (false);

    /// <summary>Starts an exploration of the faces of the current shell.</summary>
    public void InitFace() => _faceExplorer.Init(ShapeCasts.Shell(_shellExplorer.Current()), ShapeKind.Face);

    /// <summary>True if there is a current face in the current shell.</summary>
    public bool MoreFace() => (_faceExplorer.More());

    /// <summary>Moves to the next face of the current shell.</summary>
    public void NextFace() => _faceExplorer.Next();

    /// <summary>The current face.</summary>
    public Face CurrentFace() => (ShapeCasts.Face(_faceExplorer.Current()));

    /// <summary>True if the face is rejected: always false.</summary>
    public virtual bool RejectFace(in Line3D l) => (false);

    /// <summary>A line from <paramref name="p"/> to the boundary, starting again from the first face (see <see cref="OtherSegment"/>).</summary>
    public int Segment(in Point3D p, ref Line3D l, ref double par)
    {
        int bRetFlag;
        _firstFace = 0;
        bRetFlag = OtherSegment(p, ref l, ref par);
        return bRetFlag;
    }

    /// <summary>
    /// Kerf (units 15C and 15C2): the choice of face and of where on an edge to aim set back to what
    /// <see cref="InitShape(in Shape)"/> leaves, each face's intersector that <see cref="OtherSegment"/> replaced by an
    /// unrestricted one put back (each intersector's flag of a line found parallel is now its last call's alone, decision
    /// 41101): all a classification leaves in the explorer that the next one can read before setting it itself. Every classification of a
    /// point starts here (<see cref="SClassifier.Perform(SolidExplorer, in Point3D, double)"/>), so it gives what a new
    /// classifier would; OCCT carries them over.
    /// </summary>
    internal void ForANewPoint()
    {
        _firstFace = 0;
        _paramOnEdge = 0.512345;
        if (_restricted is { Count: > 0 })
        {
            foreach ((Shape face, CurveSurfaceIntersector? restricted) in _restricted)
            {
                PutIntersector(face, restricted);
            }
            _restricted.Clear();
        }
        // Kerf (decision 2701): each Perform now clears its intersector's flag of a line found parallel, so nothing of it
        // carries over; the old handling, kept for the tests that compare the two, cleared every face's here
        if (CurveSurfaceIntersector.s_parallelCarriedOver)
        {
            foreach (CurveSurfaceIntersector? intersector in _mapOfInter.Values)
            {
                intersector?.ForgetParallel();
            }
        }
    }

    /// <summary>The faces a shape needs before its classifier's lines ask only the faces they can reach (decision 2702).</summary>
    internal const int IndexFrom = 32;

    /// <summary>For the tests: on this thread, the faces a shape needs for its index, where positive.</summary>
    [ThreadStatic]
    internal static int s_indexFrom;

    /// <summary>
    /// Kerf (decision 2702): the index of the faces a line can reach, for the classifier's walks of the faces; null where
    /// every face is to be walked. Made when first asked and kept, only for a frozen shape outside a working overlay
    /// (<see cref="GetMapEF"/>'s rule: an algorithm may still change a shape that isn't frozen between points, and inside an
    /// overlay a frozen TShape can read as its working copy), of <see cref="IndexFrom"/> faces or more, for an explorer of
    /// this class (whose shells and faces are never rejected), and while no face's intersector is an unrestricted one
    /// <see cref="OtherSegment"/> put in for the rest of a point, whose reach is the whole surface's.
    /// </summary>
    internal FaceIndex? IndexForALine()
    {
        if (GetType() != typeof(SolidExplorer) || _restricted is { Count: > 0 }
            || _shape.TShape() is not { IsFrozen: true } || Kerf.Engine.Topology.Tools.WorkingOverlay.Current is not null)
        {
            return null;
        }

        if (_walked < 0)
        {
            int walked = 0;
            for (InitShell(); MoreShell(); NextShell())
            {
                for (InitFace(); MoreFace(); NextFace())
                {
                    walked++;
                }
            }
            _walked = walked;
        }

        if (_walked < (s_indexFrom > 0 ? s_indexFrom : IndexFrom))
        {
            return null;
        }

        return _faceIndex ??= FaceIndex.Build(this);
    }

    // Kerf (decision 2702): the only writes to the faces' intersectors. The face index holds the intersectors it was made
    // with and tests their boxes, so it is dropped wherever a face is given any other intersector (OtherSegment's unrestricted
    // one): an index can't outlive the intersectors it describes. Putting back the one it holds (ForANewPoint) keeps it
    /// <summary>
    /// The intersector an explorer makes for a face of its shape (OCCT's InitShape: the confusion, restricted to the face,
    /// without the edges' tolerances): the one place its arguments are written, for this and the check's shared sets
    /// (<see cref="FaceIntersectors"/>, decision 3028), which must make the same.
    /// </summary>
    internal static CurveSurfaceIntersector NewIntersector(in Face face) =>
        new CurveSurfaceIntersector(face, global::Kerf.Engine.Foundation.Precision.Confusion(), true, false).MindingGaps();

    private void PutIntersector(in Shape face, CurveSurfaceIntersector? intersector)
    {
        if (_faceIndex is { } index && !index.Holds(face, intersector))
        {
            _faceIndex = null;
        }
        _mapOfInter[face] = intersector;
    }

    private void ForgetIntersectors()
    {
        _otherFaces = null;
        _liesFar = null;
        _mapOfInter.Clear();
        _faceIndex = null;
    }

    /// <summary>The intersector of the face <paramref name="f"/>.</summary>
    /// <exception cref="NoSuchObjectException">The face is not in the shape.</exception>
    public CurveSurfaceIntersector Intersector(in Face f)
    {
        CurveSurfaceIntersector? ptr = _mapOfInter.GetValue(f);
        CurveSurfaceIntersector curr = ptr!;
        return curr;
    }

    /// <summary>
    /// Kerf (Swarf's request 43): the Bézier patches of the face <paramref name="f"/>'s B-spline or Bézier surface, for
    /// <see cref="RayProof"/>; null for any other face, or one whose surface can't be cut into patches. Made when first
    /// asked, and kept: a function of the face alone, so a kept classifier gives each point what a new one would.
    /// </summary>
    /// <summary>Kerf (decision 3465): whether the face's patches are carried on past its surface's range, kept per face.</summary>
    internal bool ReachesPast(in Face f)
    {
        _reachesPast ??= new Dictionary<Shape, bool>(ShapeHasher.Instance);
        if (!_reachesPast.TryGetValue(f, out bool past))
        {
            past = SplinePatches.ReachesPast(f);
            _reachesPast[f] = past;
        }

        return past;
    }

    /// <summary>
    /// Kerf (decision 3465): false where the line keeps clear of the face's box (its surface over the face's parameters, kept
    /// per face): for a face past its surface's range that has no patches, where only a line that may reach it is unproved.
    /// </summary>
    internal bool MayReach(in Face f, in Line3D l)
    {
        Box box = FaceBox(f);
        return box.IsVoid || !box.IsOut(l);
    }

    /// <summary>
    /// Kerf (decision 3467): true where every line from <paramref name="p"/> is unproved by the face
    /// <paramref name="f"/> alone: a face past its surface's range that has no patches, whose box (the one
    /// <see cref="MayReach"/> reads) holds the point or is the whole space, so every line through the point may reach it.
    /// </summary>
    internal bool UnprovedEveryLine(in Face f, in Point3D p)
    {
        if (!ReachesPast(f) || Patches(f) is not null)
        {
            return false;
        }

        Box box = FaceBox(f);
        return box.IsVoid || box.IsWhole || !box.IsOut(p);
    }

    // The box of the face's surface over its parameters, kept per face (decision 3465)
    private Box FaceBox(in Face f)
    {
        _faceBoxes ??= new Dictionary<Shape, Box>(ShapeHasher.Instance);
        if (!_faceBoxes.TryGetValue(f, out Box box))
        {
            box = new Box();
            Bounds.Add(f, ref box, false);
            _faceBoxes[f] = box;
        }

        return box;
    }

    /// <summary>
    /// Kerf (decision 78002): the faces, in the walk's order, whose surface is neither elementary, so met in closed form, nor
    /// a B-spline or Bézier surface, which <see cref="RayProof"/> searches: each with its proof along its swept curve or by the patches it is offset from, or
    /// null where nothing proves its crossings. Made when first asked, and kept.
    /// </summary>
    internal List<(Face Face, ILineProof? Proof)> OtherFaces()
    {
        if (_otherFaces is { } known)
        {
            return known;
        }

        var others = new List<(Face, ILineProof?)>();
        for (InitShell(); MoreShell(); NextShell())
        {
            for (InitFace(); MoreFace(); NextFace())
            {
                Face face = CurrentFace();
                if (Intersector(face).SurfaceType() is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus
                    || RayProof.IsSpline(face))
                {
                    continue;
                }

                ILineProof? proof;
                try
                {
                    proof = SweptProof.Of(face) ?? (ILineProof?)OffsetProof.Of(face);
                }
                catch (FailureException)
                {
                    proof = null;
                }

                others.Add((face, proof));
            }
        }

        return _otherFaces = others;
    }

    /// <summary>Kerf (decision 78002): false where the line over [<paramref name="from"/>, <paramref name="to"/>] keeps clear of the face's box.</summary>
    internal bool MayReachBetween(in Face f, in Line3D l, double from, double to)
    {
        Box box = FaceBox(f);
        if (box.IsVoid || box.IsWhole)
        {
            return true;
        }

        box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        return CurveSurfaceIntersector.Slab(l.Origin.X, l.Direction.X, x0, x1, ref from, ref to)
               && CurveSurfaceIntersector.Slab(l.Origin.Y, l.Direction.Y, y0, y1, ref from, ref to)
               && CurveSurfaceIntersector.Slab(l.Origin.Z, l.Direction.Z, z0, z1, ref from, ref to);
    }

    internal SplinePatches? Patches(in Face f)
    {
        if (s_noPatches)
        {
            return null;
        }

        _patches ??= new Dictionary<Shape, SplinePatches?>(ShapeHasher.Instance);
        if (!_patches.TryGetValue(f, out SplinePatches? patches))
        {
            patches = SplinePatches.Of(f);
            _patches[f] = patches;
        }

        return patches;
    }

    /// <summary>
    /// The most nodes of sample grids an explorer keeps for <see cref="OtherSegment"/> (decision 2745): 32 MiB at 64 bytes a
    /// node. A B-spline face's grid has a node for each of its degree's steps in each knot span, 44 by 44 at least; the
    /// perf repros' faces hold 6,762 to 10,074, and a loft of 1,136 knots by 25 about 270,000.
    /// </summary>
    internal const long ExtremaNodesKept = 1L << 19;

    /// <summary>For the tests: on this thread, the most nodes kept where positive; where negative none is kept, as before.</summary>
    /// <remarks>
    /// Thread-static, so it reaches only the explorers asked on the thread that sets it: the workers of a Boolean check's
    /// parallel proof (<c>BooleanVolumes.InParallel</c>) and of anything else run on other threads keep their extrema as by
    /// default. A test that compares kept and none kept classifies on its own thread (<c>ClassifierSweep</c>).
    /// </remarks>
    [ThreadStatic]
    internal static long s_extremaNodesKept;

    /// <summary>
    /// For the tests: on this thread, the budget an explorer takes its nodes from when it first keeps a grid, in place of
    /// <see cref="ExtremaBudget.Shared"/>; thread-static, as <see cref="s_extremaNodesKept"/> is.
    /// </summary>
    [ThreadStatic]
    internal static ExtremaBudget? s_extremaBudget;

    /// <summary>For the tests: on this thread, the points whose extrema came from a kept algorithm.</summary>
    [ThreadStatic]
    internal static int s_extremaReused;

    /// <summary>
    /// Kerf (decision 2745): the extrema of the distance from <paramref name="p"/> to the surface of the face
    /// <paramref name="index"/>th among the shape's faces, as OCCT's <c>OtherSegment</c> makes them,
    /// <c>Extrema_ExtPS(P, GeomAdaptor_Surface(surface), tolU, tolV, Extrema_ExtFlag_MIN)</c>, for every face and point.
    /// The algorithm is kept for the face's next point: its sample grid of the whole surface depends on the face alone,
    /// and <see cref="ExtPS.Perform"/> sets everything else afresh, so it gives the same, bit for bit, as a new one.
    /// </summary>
    /// <remarks>
    /// Kept only for a frozen shape outside a working overlay (<see cref="GetMapEF"/>'s rule: an algorithm may still change
    /// a shape that isn't frozen between points), and only while the grids this explorer keeps hold no more than
    /// <see cref="ExtremaNodesKept"/> nodes and the grids every explorer keeps fit the process's budget
    /// (<see cref="ExtremaBudget.Shared"/>); a face past either is given a new algorithm for each point, as before. An
    /// algorithm that throws is dropped. Like the rest of the explorer, not for two threads at once.
    /// </remarks>
    private ExtPS Extrema(int index, in Face face, in Point3D p, double tolU, double tolV)
    {
        bool keep = _shape.TShape() is { IsFrozen: true } && Kerf.Engine.Topology.Tools.WorkingOverlay.Current is null;
        if (keep && _extrema is { } extrema && index <= extrema.Length && extrema[index - 1] is { } kept)
        {
            try
            {
                kept.Perform(p);
            }
            catch
            {
                extrema[index - 1] = null;
                _extremaNodes -= kept.GridNodes;
                _extremaBudget?.Give(_extremaCharge, kept.GridNodes);
                // Nothing reads this after the nodes are given back, so the collector could take it while they're being given,
                // and the budget's sweep give its charge back a second time (review 2 of lane P10, R2-2)
                GC.KeepAlive(this);
                throw;
            }
            s_extremaReused++;
            return kept;
        }

        var ext = new ExtPS(p, new SurfaceAdaptor(Tool.Surface(face)!), tolU, tolV, ExtFlag_MIN);
        long most = s_extremaNodesKept switch { 0 => ExtremaNodesKept, < 0 => -1, var n => n };
        if (keep && _extremaNodes + ext.GridNodes <= most
            && (_extremaBudget ??= s_extremaBudget ?? ExtremaBudget.Shared) is { } budget
            && budget.TryTake(this, ref _extremaCharge, ext.GridNodes, KeptForLater ? budget.Most / 2 : budget.Most))
        {
            if (_extrema is null || index > _extrema.Length)
            {
                Array.Resize(ref _extrema, Math.Max(index, _extrema is null ? 16 : 2 * _extrema.Length));
            }
            _extrema[index - 1] = ext;
            _extremaNodes += ext.GridNodes;
        }

        return ext;
    }

    /// <summary>
    /// Kerf (decision 3023): whether this explorer is kept with its shape for points asked later (<see cref="KeptClassifiers"/>),
    /// which may live as long as the shape. Its grids are kept only while every explorer's together hold less than half the
    /// budget, so the Boolean check's own explorers, short-lived and where keeping them gains most, always have half to keep
    /// theirs in (review 2 of lane P10, R2-3). Which grids are kept never changes a result.
    /// </summary>
    internal bool KeptForLater { get; set; }

    // Kerf (decision 2745): the extrema kept dropped, with the shape they were made for, and their nodes given back
    private void ForgetExtrema()
    {
        _extremaBudget?.Give(_extremaCharge, _extremaNodes);
        _extrema = null;
        _extremaNodes = 0;
    }

    /// <summary>Does nothing (OCCT's debug output).</summary>
    public virtual void DumpSegment(in Point3D p, in Line3D l, double par, Containment s)
    {
    }

    /// <summary>The shape.</summary>
    public Shape GetShape() => (_shape);

    /// <summary>
    /// Kerf (unit 15E17, decision 2452): for a shape whose own placement has a scale, and nothing placed with a scale below
    /// it, an explorer of the shape without that placement, in which a point is classified by its image under the
    /// placement's inverse; null for any other shape. The ray's crossings aren't the geometry's under a scale: a point
    /// inside a scaled box by its corner read OUT. Made when first asked, and kept.
    /// </summary>
    internal SolidExplorer? Unscaled(out Placement placement)
    {
        placement = _shape.Placement;
        if (!_unscaledAsked)
        {
            _unscaledAsked = true;
            if (placement.Transform.ScaleFactor != 1.0)
            {
                Shape inner = _shape.Located(new Placement());
                if (!IsScaled(inner))
                {
                    _unscaled = new SolidExplorer(inner);
                }
            }
        }

        return _unscaled;
    }

    // Whether a face of the shape is placed with a scale
    private static bool IsScaled(in Shape shape)
    {
        for (var exp = new Explorer(shape, ShapeKind.Face); exp.More(); exp.Next())
        {
            if (exp.Current().Placement.Transform.ScaleFactor != 1.0)
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// Kerf (decision 2796): the shape explored, for the classifier's fallback lines.
    /// </summary>
    internal Shape ExploredShape => _shape;

    /// <summary>Kerf (decision 2796): the diagonal of the shape's box, or 0 for a shape without one.</summary>
    internal double BoxDiagonal()
    {
        Box bounds = EnsureBounds();
        if (bounds.IsVoid || bounds.IsWhole)
        {
            return 0;
        }

        bounds.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
        return Math.Sqrt((xmax - xmin) * (xmax - xmin) + (ymax - ymin) * (ymax - ymin) + (zmax - zmin) * (zmax - zmin));
    }

    private Box EnsureBounds()
    {
        if (_bounds is null)
        {
            Box box = new();
            Bounds.Add(_shape, ref box, false);
            _bounds = box;
        }
        return _bounds.Value;
    }

    /// <summary>
    /// Kerf (decision 3691): true where the shape's box, open in no direction, reaches past the kernel's infinity
    /// (<see cref="global::Kerf.Engine.Foundation.Precision.Infinite"/>, 2e100) on some side: a face damaged out of
    /// proportion. An open box (an infinite face's) gives 1e100 on its open sides and is never past it.
    /// </summary>
    internal bool BoxPastInfinity()
    {
        Box box = EnsureBounds();
        if (box.IsVoid || box.IsOpen)
        {
            return false;
        }

        box.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
        double at = global::Kerf.Engine.Foundation.Precision.Infinite();
        return !(Math.Abs(xmin) < at && Math.Abs(ymin) < at && Math.Abs(zmin) < at
                 && Math.Abs(xmax) < at && Math.Abs(ymax) < at && Math.Abs(zmax) < at);
    }

    /// <summary>
    /// Kerf (unit 15E17, decision 2447): true if <paramref name="p"/> is farther than <paramref name="tol"/> outside the
    /// shape's box and the shape bounds a finite region (it isn't reversed, its shells are closed, no face is placed with a
    /// scale, and its point at infinity
    /// is OUT): then the point is outside it. The box and the region's finiteness are made when first asked, and kept.
    /// </summary>
    internal bool IsOutsideFiniteBounds(in Point3D p, double tol)
    {
        if (_reject)
        {
            return false;
        }

        Box bounds = FiniteBounds();
        if (bounds.IsVoid || !bounds.Enlarged(tol).IsOut(p))
        {
            return false;
        }

        // A box flat in a direction isn't a solid's: OCCT's bug26609_z, an invalid solid of five faces whose box is 2e-7
        // thick, holds the point its test asks for, by the ray, 30 below that box
        bounds.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
        if (Math.Min(xmax - xmin, Math.Min(ymax - ymin, zmax - zmin)) <= FlatBelow(tol))
        {
            return false;
        }

        return BoundsFiniteRegion(tol);
    }

    /// <summary>Kerf (decision 3425): the shape's box, as <see cref="IsOutsideFiniteBounds"/> reads it: void for a shape
    /// rejected (no face). Made when first asked, and kept.</summary>
    internal Box FiniteBounds()
    {
        if (_reject)
        {
            return new Box();
        }
        if (_bounds is null)
        {
            Box box = new();
            Bounds.Add(_shape, ref box, false);
            _bounds = box;
        }
        return _bounds.Value;
    }

    /// <summary>Kerf (decision 3425): the extent at or below which <see cref="IsOutsideFiniteBounds"/> takes a box as flat,
    /// for the tolerance <paramref name="tol"/>.</summary>
    internal static double FlatBelow(double tol) => 10 * Kerf.Engine.Foundation.Precision.Confusion() + 2 * tol;

    /// <summary>Kerf (decision 3425): whether the shape bounds a finite region, as <see cref="IsOutsideFiniteBounds"/>
    /// judges it: not rejected, not reversed, its shells closed, no face placed with a scale, and its point at infinity OUT
    /// (asked with <paramref name="tol"/> the first time, and kept).</summary>
    internal bool BoundsFiniteRegion(double tol)
    {
        // Kerf (decision 3691): a box past the kernel's infinity (a face damaged out of proportion) isn't known to bound a
        // finite region: its point at infinity can't be classified (a face's normal there overflows and threw a zero-norm
        // direction), so a point outside its box is left to the ray, which says UNKNOWN for it
        if (_reject || BoxPastInfinity())
        {
            return false;
        }
        _finite ??= _shape.Orientation != Reversed && IsClosedUnscaled(_shape) && SolidClassifier.InfinitePointState(_shape, tol) == Out;
        return _finite.Value;
    }

    // Whether every shell of the shape is closed and no face is placed with a scale. An open shell, a half-space's face
    // among them, bounds no finite region, whatever its point at infinity reads. A shape placed with a scale is classified
    // in its unscaled frame (Unscaled); one with a scale below its own placement is left to the ray
    private static bool IsClosedUnscaled(in Shape shape)
    {
        bool hasShell = false;
        for (var exp = new Explorer(shape, ShapeKind.Shell); exp.More(); exp.Next())
        {
            hasShell = true;
            if (!Tool.IsClosed(exp.Current()))
            {
                return false;
            }
        }

        if (!hasShell)
        {
            return false;
        }

        return !IsScaled(shape);
    }

    /// <summary>
    /// Kerf (decision 78003): whether <paramref name="point"/> is within the tolerance of an edge or a vertex looser than
    /// <paramref name="looserThan"/>.
    /// </summary>
    internal bool ByLooseEdge(in Point3D point, double looserThan)
    {
        if (_loosest < 0)
        {
            double loosest = 0;
            foreach (Shape shape in GetMapEV())
            {
                loosest = Math.Max(loosest, shape.Type == ShapeKind.Edge ? Tool.Tolerance(ShapeCasts.Edge(shape)) : Tool.Tolerance(ShapeCasts.Vertex(shape)));
            }

            _loosest = loosest;
        }

        if (_loosest <= looserThan)
        {
            return false;
        }

        var selector = new BndBoxTreeSelectorPoint(GetMapEV()) { LooserThan = looserThan };
        selector.SetCurrentPoint(point);
        return GetTree().Select(selector) > 0;
    }

    /// <summary>The tree of the boxes of the edges and vertices (objects are indices in <see cref="GetMapEV"/>).</summary>
    public SpatialTree<int, Box> GetTree()
    {
        if (!_treeFilled)
        {
            FillTree();
        }

        return _tree;
    }

    /// <summary>
    /// The faces of each edge of the shape, as <c>BRepClass3d_SClassifier::Perform</c> maps them for each point. A frozen
    /// shape's are kept (unit 12Y): its TShapes never change again, so the map made again would be the same, in the same
    /// order. Made afresh for a shape that isn't frozen, which an algorithm may change between points, and inside an open
    /// working overlay, where a frozen TShape can read as its working copy; and never kept from there.
    /// </summary>
    public IndexedMap<Shape, NCollection_List<Shape>> GetMapEF()
    {
        bool keep = _shape.TShape() is { IsFrozen: true } && Kerf.Engine.Topology.Tools.WorkingOverlay.Current is null;
        if (keep && Volatile.Read(ref _mapEF) is { } kept)
        {
            return kept;
        }

        var mapEF = new IndexedMap<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);
        Exploration.MapShapesAndAncestors(_shape, ShapeKind.Edge, ShapeKind.Face, mapEF);
        if (keep)
        {
            Volatile.Write(ref _mapEF, mapEF);
        }

        return mapEF;
    }

    /// <summary>The edges and vertices of the shape.</summary>
    public IndexedSet<Shape> GetMapEV()
    {
        if (!_treeFilled)
        {
            FillTree();
        }

        return _mapEV;
    }
}
