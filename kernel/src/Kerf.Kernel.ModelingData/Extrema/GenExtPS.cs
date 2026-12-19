// Port of: src/ModelingData/TKGeomBase/Extrema/Extrema_GenExtPS.hxx
// Port of: src/ModelingData/TKGeomBase/Extrema/Extrema_GenExtPS.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1995-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Evaluation.Grid;
using Kerf.Engine.Numerics;
using Kerf.Geometry;
using static Kerf.Engine.Extrema.ElementType;
using static Kerf.Engine.Extrema.ExtAlgo;
using static Kerf.Engine.Extrema.ExtFlag;
using static Kerf.Geometry.CurveKind;
using static Kerf.Engine.Geometry.IsoType;
using static Kerf.Geometry.SurfaceKind;

namespace Kerf.Engine.Extrema;

/// <summary>
/// All the extrema of the distance between a point and a surface, found by sampling: starting from the extrema of the
/// distance to a grid of points (a mesh of nodes, edges and faces, or a tree of spheres), each is refined on the
/// surface with math_FunctionSetRoot.
/// </summary>
/// <remarks>
/// The sampling must be fine enough that if there are N extrema on the surface, there are N extrema on the grid. The
/// surface adaptor is kept, as OCCT keeps a pointer: it must outlive the algorithm. The grid (or the tree) is built
/// once and reused for the next points, until <see cref="Initialize(SurfaceAdaptorBase, int, int, double, double)"/>
/// or a change of algorithm.
/// </remarks>
internal class GenExtPS
{
    // The selectors of the sphere tree (Extrema_GenExtPS.cxx). OCCT keeps references to the sphere array and to the
    // caller's solution; the port keeps the array and the solution itself, which Sphere() returns.
    private abstract class Bnd_SphereUBTreeSelector : SpatialTree<int, BoundingSphere>.Selector
    {
        protected Point3D _xyz;
        protected readonly NCollection_HArray1<BoundingSphere> _sphereArray;
        protected BoundingSphere _sol;

        protected Bnd_SphereUBTreeSelector(NCollection_HArray1<BoundingSphere> sphereArray, in BoundingSphere sol)
        {
            _xyz = new Point3D(0, 0, 0);
            _sphereArray = sphereArray;
            _sol = sol;
        }

        public void DefineCheckPoint(in Point3D xyz) => _xyz = xyz;

        public BoundingSphere Sphere() => _sol;
    }

    private sealed class Bnd_SphereUBTreeSelectorMin : Bnd_SphereUBTreeSelector
    {
        private double _minDist;

        public Bnd_SphereUBTreeSelectorMin(NCollection_HArray1<BoundingSphere> sphereArray, in BoundingSphere sol)
            : base(sphereArray, sol)
        {
            _minDist = RealLast();
        }

        public void SetMinDist(double minDist) => _minDist = minDist;

        public double MinDist() => _minDist;

        public override bool Reject(in BoundingSphere bnd)
        {
            // myMinDist is decreased each time a nearer object is found
            return bnd.IsOut(_xyz.XYZ(), ref _minDist);
        }

        public override bool Accept(in int ind)
        {
            BoundingSphere sph = _sphereArray.Value(ind);
            double curDist;

            //    if ( (aCurDist = aSph.SquareDistance(myXYZ.XYZ())) < mySol.SquareDistance(myXYZ.XYZ()) )
            if ((curDist = sph.Distance(_xyz.XYZ())) < _sol.Distance(_xyz.XYZ()))
            {
                _sol = sph;
                if (curDist < _minDist)
                {
                    _minDist = curDist;
                }

                return true;
            }

            return false;
        }
    }

    private sealed class Bnd_SphereUBTreeSelectorMax : Bnd_SphereUBTreeSelector
    {
        private double _maxDist;

        public Bnd_SphereUBTreeSelectorMax(NCollection_HArray1<BoundingSphere> sphereArray, in BoundingSphere sol)
            : base(sphereArray, sol)
        {
            // OCCT: Reject reads this as a maximal distance (Bnd_Sphere::IsOut), so with 0 every sphere is rejected
            // and the search for the maximum starts from the first grid node
            _maxDist = 0;
        }

        public void SetMaxDist(double maxDist) => _maxDist = maxDist;

        public double MaxDist() => _maxDist;

        public override bool Reject(in BoundingSphere bnd)
        {
            // myMaxDist is decreased each time a nearer object is found
            return bnd.IsOut(_xyz.XYZ(), ref _maxDist);
        }

        public override bool Accept(in int ind)
        {
            BoundingSphere sph = _sphereArray.Value(ind);
            double curDist;

            //    if ( (aCurDist = aSph.SquareDistance(myXYZ.XYZ())) > mySol.SquareDistance(myXYZ.XYZ()) )
            if ((curDist = sph.Distance(_xyz.XYZ())) > _sol.Distance(_xyz.XYZ()))
            {
                _sol = sph;
                if (curDist > _maxDist)
                {
                    _maxDist = curDist;
                }

                return true;
            }

            return false;
        }
    }

    private bool _done;
    private bool _init;
    private double _myumin;
    private double _myusup;
    private double _myvmin;
    private double _myvsup;
    private int _myusample;
    private int _myvsample;
    private double _mytolu;
    private double _mytolv;

    private readonly NCollection_Array2<POnSurfParams> _points = new();
    private SpatialTree<int, BoundingSphere>? _sphereUBTree;
    private NCollection_HArray1<BoundingSphere>? _sphereArray;
    private readonly FuncPSNorm _f;
    private SurfaceAdaptorBase? _s;
    private ExtFlag _flag;
    private ExtAlgo _algo;
    private NCollection_HArray1<double>? _uParams;
    private NCollection_HArray1<double>? _vParams;
    private static readonly NCollection_Array2<POnSurfParams> s_noGrid = new();
    // Filled again by each search, and only read in it: a thread's set while a search runs (WorkGrids), or none
    private NCollection_Array2<POnSurfParams> _facePntParams = s_noGrid;
    private NCollection_Array2<POnSurfParams> _uEdgePntParams = s_noGrid;
    private NCollection_Array2<POnSurfParams> _vEdgePntParams = s_noGrid;
    private WorkGrids? _workGrids;

    /*-----------------------------------------------------------------------------
    Function:
       Find all extremum distances between point P and surface
      S using sampling (NbU,NbV).

    Method:
       The algorithm bases on the hypothesis that sampling is precise enough,
      if there exist N extreme distances between the point and the surface,
      so there also exist N extrema between the point and the grid.
      So, the algorithm consists in starting from extrema of the grid to find the
      extrema of the surface.
      The extrema are calculated by the algorithm math_FunctionSetRoot with the
      following arguments:
      - F: Extrema_FuncExtPS created from P and S,
      - UV: math_Vector the components which of are parameters of the extremum on the
        grid,
      - Tol: std::min(TolU,TolV), (Prov.:math_FunctionSetRoot does not authorize a vector)
      - UVinf: math_Vector the components which of are lower limits of u and v,
      - UVsup: math_Vector the components which of are upper limits of u and v.
    -----------------------------------------------------------------------------*/

    /// <summary>An empty algorithm (<see cref="Initialize(SurfaceAdaptorBase, int, int, double, double)"/> sets the surface).</summary>
    public GenExtPS()
    {
        _myumin = 0.0;
        _myusup = 0.0;
        _myvmin = 0.0;
        _myvsup = 0.0;
        _myusample = 0;
        _myvsample = 0;
        _mytolu = 0.0;
        _mytolv = 0.0;
        _s = null;
        _f = new FuncPSNorm();
        _done = false;
        _init = false;
        _flag = ExtFlag_MINMAX;
        _algo = ExtAlgo_Grad;
    }

    /// <summary>
    /// Computes all the extrema of the distance between P and S on S's whole range, starting from a sampling NbU x NbV;
    /// TolU and TolV stop the iterations.
    /// </summary>
    public GenExtPS(in Point3D p, SurfaceAdaptorBase s, int nbU, int nbV, double tolU, double tolV,
        ExtFlag f = ExtFlag_MINMAX, ExtAlgo a = ExtAlgo_Grad)
    {
        _f = new FuncPSNorm(p, s);
        _flag = f;
        _algo = a;
        Initialize(s, nbU, nbV, tolU, tolV);
        Perform(p);
    }

    /// <summary>
    /// Computes all the extrema of the distance between P and S on [Umin, Usup] x [Vmin, Vsup], starting from a
    /// sampling NbU x NbV; TolU and TolV stop the iterations.
    /// </summary>
    public GenExtPS(in Point3D p, SurfaceAdaptorBase s, int nbU, int nbV, double umin, double usup, double vmin,
        double vsup, double tolU, double tolV, ExtFlag f = ExtFlag_MINMAX,
        ExtAlgo a = ExtAlgo_Grad)
    {
        _f = new FuncPSNorm(p, s);
        _flag = f;
        _algo = a;
        Initialize(s, nbU, nbV, umin, usup, vmin, vsup, tolU, tolV);
        Perform(p);
    }

    public void Initialize(SurfaceAdaptorBase s, int nbU, int nbV, double tolU, double tolV)
    {
        _myumin = s.FirstUParameter();
        _myusup = s.LastUParameter();
        _myvmin = s.FirstVParameter();
        _myvsup = s.LastVParameter();
        Initialize(s, nbU, nbV, _myumin, _myusup, _myvmin, _myvsup, tolU, tolV);
    }

    public void Initialize(SurfaceAdaptorBase s, int nbU, int nbV, double umin, double usup, double vmin, double vsup,
        double tolU, double tolV)
    {
        _s = s;
        _myusample = nbU;
        _myvsample = nbV;
        _mytolu = tolU;
        _mytolv = tolV;
        _myumin = umin;
        _myusup = usup;
        _myvmin = vmin;
        _myvsup = vsup;

        if ((_myusample < 2) || (_myvsample < 2))
        {
            throw new OutOfRangeException();
        }

        _f.Initialize(s);

        _sphereUBTree = null;
        _uParams = null;
        _vParams = null;
        _init = false;
    }

    private static void FillParams(NCollection_Array1<double> knots, int degree, double parMin,
        double parMax, ref NCollection_HArray1<double>? theParams, int sample)
    {
        List<double> aParams = new();
        int i = 1;
        double prevPar = parMin;
        aParams.Add(prevPar);
        // calculation the array of parametric points depending on the knots array variation and degree of
        // given surface
        for (; i < knots.Length() && knots[i] < (parMax - global::Kerf.Engine.Foundation.Precision.PConfusion()); i++)
        {
            if (knots[i + 1] < parMin + global::Kerf.Engine.Foundation.Precision.PConfusion())
            {
                continue;
            }

            double step = (knots[i + 1] - knots[i]) / Max(degree, 2);
            int k = 1;
            for (; k <= degree; k++)
            {
                double par = knots[i] + k * step;
                if (par > parMax - global::Kerf.Engine.Foundation.Precision.PConfusion())
                {
                    break;
                }
                if (par > prevPar + global::Kerf.Engine.Foundation.Precision.PConfusion())
                {
                    aParams.Add(par);
                    prevPar = par;
                }
            }
        }
        aParams.Add(parMax);
        int nbPar = aParams.Count;
        // in case of an insufficient number of points the grid will be built later
        if (nbPar < sample)
        {
            return;
        }
        theParams = new NCollection_HArray1<double>(1, nbPar);
        for (i = 0; i < nbPar; i++)
        {
            theParams.SetValue(i + 1, aParams[i]);
        }
    }

    // Selection of points to build the grid, depending on the type of surface.
    private void GetGridPoints(SurfaceAdaptorBase surf)
    {
        // creation parametric points for BSpline and Bezier surfaces
        // with taking into account of Degree and NbKnots of BSpline or Bezier geometry
        if (surf.GetType() == SurfaceKind.OffsetSurface)
        {
            GetGridPoints(surf.BasisSurface());
        }
        // parametric points for BSpline surfaces
        else if (surf.GetType() == SurfaceKind.BSplineSurface)
        {
            global::Kerf.Geometry.BSplineSurface? bspl = surf.BSpline();
            if (bspl is not null)
            {
                NCollection_Array1<double> uKnots = bspl.InternalUKnots();
                NCollection_Array1<double> vKnots = bspl.InternalVKnots();
                FillParams(uKnots, bspl.UDegree, _myumin, _myusup, ref _uParams, _myusample);
                FillParams(vKnots, bspl.VDegree, _myvmin, _myvsup, ref _vParams, _myvsample);
            }
        }
        // calculation parametric points for Bezier surfaces
        else if (surf.GetType() == SurfaceKind.BezierSurface)
        {
            global::Kerf.Geometry.BezierSurface? bezier = surf.Bezier();
            if (bezier is null)
            {
                return;
            }

            NCollection_Array1<double> uKnots = new(1, 2);
            NCollection_Array1<double> vKnots = new(1, 2);
            bezier.ParameterBounds(out uKnots[1], out uKnots[2], out vKnots[1], out vKnots[2]);
            FillParams(uKnots, bezier.UDegree, _myumin, _myusup, ref _uParams, _myusample);
            FillParams(vKnots, bezier.VDegree, _myvmin, _myvsup, ref _vParams, _myvsample);
        }
        // creation points for surfaces based on BSpline or Bezier curves
        else if (surf.GetType() == SurfaceOfRevolution || surf.GetType() == SurfaceOfExtrusion)
        {
            NCollection_HArray1<double>? arrKnots = null;
            int degree = 0;
            if (surf.BasisCurve().GetType() == BSplineCurve)
            {
                BSplineCurve3D? bspl = surf.BasisCurve().BSpline();
                if (bspl is not null)
                {
                    arrKnots = new NCollection_HArray1<double>(bspl.InternalKnots());
                    degree = bspl.Degree;
                }
            }
            if (surf.BasisCurve().GetType() == BezierCurve)
            {
                BezierCurve3D? bez = surf.BasisCurve().Bezier();
                if (bez is not null)
                {
                    arrKnots = new NCollection_HArray1<double>(1, 2);
                    arrKnots.SetValue(1, bez.FirstParameter);
                    arrKnots.SetValue(2, bez.LastParameter);
                    degree = bez.Degree;
                }
            }
            if (arrKnots is null)
            {
                return;
            }
            if (surf.GetType() == SurfaceOfRevolution)
            {
                FillParams(arrKnots.Array1(), degree, _myvmin, _myvsup, ref _vParams, _myvsample);
            }
            else
            {
                FillParams(arrKnots.Array1(), degree, _myumin, _myusup, ref _uParams, _myusample);
            }
        }
        // update the number of points in sample
        if (_uParams is not null)
        {
            _myusample = _uParams.Length();
        }
        if (_vParams is not null)
        {
            _myvsample = _vParams.Length();
        }
    }

    // Computes the point on surface parameters on an edge. If it coincides with theParam0 or theParam1, that one is
    // returned. (OCCT returns a reference to theParam0, theParam1 or myGridParam; the callers copy it.)
    // Writes into the grid's element directly: these elements are 64 bytes, and copying them was most of a search's
    // time (decision 1730)
    private void ComputeEdgeParameters(bool isUEdge, in POnSurfParams param0,
        in POnSurfParams param1, in Point3D point, double diffTol, out POnSurfParams result)
    {
        double sqrDist01 = param0.Value().DistanceSquaredTo(param1.Value());

        if (sqrDist01 <= diffTol)
        {
            // The points are confused. Get the first point and change its type.
            result = param0;
        }
        else
        {
            double diffDist = Math.Abs(param0.GetSqrDistance() - param1.GetSqrDistance());

            if (diffDist >= sqrDist01 - diffTol)
            {
                // The shortest distance is one of the nodes.
                if (param0.GetSqrDistance() > param1.GetSqrDistance())
                {
                    // The shortest distance is the point 1.
                    result = param1;
                }
                else
                {
                    // The shortest distance is the point 0.
                    result = param0;
                }
            }
            else
            {
                // The shortest distance is inside the edge.
                Xyz poP = point.XYZ().Subtracted(param0.Value().XYZ());
                Xyz poP1 = param1.Value().XYZ().Subtracted(param0.Value().XYZ());
                double ratio = poP.Dot(poP1) / sqrDist01;

                param0.Parameter(out double u0, out double v0);
                param1.Parameter(out double u1, out double v1);

                double uPar = u0;
                double vPar = v0;

                if (isUEdge)
                {
                    uPar += ratio * (u1 - u0);
                }
                else
                {
                    vPar += ratio * (v1 - v0);
                }

                param0.GetIndices(out int indexU, out int indexV);
                result = new POnSurfParams(uPar, vPar, _s!.Value(uPar, vPar));
                result.SetElementType(isUEdge ? UIsoEdge : VIsoEdge);
                result.SetSqrDistance(point.DistanceSquaredTo(result.Value()));
                result.SetIndices(indexU, indexV);
            }
        }
    }

    // Creation of the grid of parametric points.
    private void BuildGrid(in Point3D point)
    {
        // if grid was already built skip its creation
        if (!_init)
        {
            // build parametric grid in case of a complex surface geometry (BSpline and Bezier surfaces)
            GetGridPoints(_s!);

            // build grid in other cases
            if (_uParams is null)
            {
                double pasU = _myusup - _myumin;
                double u0 = pasU / _myusample / 100.0;
                pasU = (pasU - u0) / (_myusample - 1);
                u0 = u0 / 2.0 + _myumin;
                _uParams = new NCollection_HArray1<double>(1, _myusample);
                double U = u0;
                for (int noU = 1; noU <= _myusample; noU++, U += pasU)
                {
                    _uParams.SetValue(noU, U);
                }
            }

            if (_vParams is null)
            {
                double pasV = _myvsup - _myvmin;
                double v0 = pasV / _myvsample / 100.0;
                pasV = (pasV - v0) / (_myvsample - 1);
                v0 = v0 / 2.0 + _myvmin;

                _vParams = new NCollection_HArray1<double>(1, _myvsample);
                double V = v0;
                for (int noV = 1; noV <= _myvsample; noV++, V += pasV)
                {
                    _vParams.SetValue(noV, V);
                }
            }

            // If flag was changed and extrema not reinitialized Extrema would fail
            _points.Resize(0, _myusample + 1, 0, _myvsample + 1, false);

            SurfaceGrid gridEval = new(_s!);

            // Kerf (decision 2977): a grid evaluator gives an empty grid where a point can't be evaluated; OCCT returned here
            // with the samples unfilled, so a projection ran over default points without a word. It is an undefined value
            NCollection_Array2<Point3D> gridPoints = GridEvaluated.Checked(
                gridEval.EvaluateGrid(_uParams.Array1(), _vParams.Array1()));

            for (int noU = 1; noU <= _myusample; noU++)
            {
                for (int noV = 1; noV <= _myvsample; noV++)
                {
                    Point3D p1 = gridPoints.Value(noU, noV);
                    POnSurfParams param = new(_uParams.Value(noU), _vParams.Value(noV), p1);
                    param.SetElementType(Node);
                    param.SetIndices(noU, noV);
                    _points.SetValue(noU, noV, param);
                }
            }

            // Fill boundary with negative square distance.
            // It is used for computation of Maximum.
            for (int noV = 0; noV <= _myvsample + 1; noV++)
            {
                _points.ChangeValue(0, noV).SetSqrDistance(-1.0);
                _points.ChangeValue(_myusample + 1, noV).SetSqrDistance(-1.0);
            }

            for (int noU = 1; noU <= _myusample; noU++)
            {
                _points.ChangeValue(noU, 0).SetSqrDistance(-1.0);
                _points.ChangeValue(noU, _myvsample + 1).SetSqrDistance(-1.0);
            }

            _init = true;
        }

        // Compute distances to mesh.
        // Step 1. Compute distances to nodes.
        // Kerf: each grid as one span and a row's length, for the loops below (decision 1730). _points' rows and columns
        // start at 0, and it has a border on each side.
        Span<POnSurfParams> nodes = _points.AsSpan();
        int nodeRow = _myvsample + 2;
        for (int noU = 1; noU <= _myusample; noU++)
        {
            for (int noV = 1; noV <= _myvsample; noV++)
            {
                ref POnSurfParams param = ref nodes[noU * nodeRow + noV];

                param.SetSqrDistance(point.DistanceSquaredTo(param.Value()));
            }
        }

        // For search of minimum compute distances to mesh.
        if (_flag == ExtFlag_MIN || _flag == ExtFlag_MINMAX)
        {
            _workGrids = WorkGrids.Rent(_myusample, _myvsample);
            _facePntParams = _workGrids.Face;
            _uEdgePntParams = _workGrids.UEdge;
            _vEdgePntParams = _workGrids.VEdge;

            // This is the tolerance of difference of squared values.
            // No need to set it too small.
            double diffTol = _mytolu + _mytolv;

            // Step 2. Compute distances to edges.
            // Assume UEdge(i, j) = { Point(i, j); Point(i + 1, j    ) }
            // Assume VEdge(i, j) = { Point(i, j); Point(i,     j + 1) }
            // UEdge's rows and columns start at 1, as VEdge's do; VEdge has one column fewer
            Span<POnSurfParams> uEdges = _uEdgePntParams.AsSpan();
            Span<POnSurfParams> vEdges = _vEdgePntParams.AsSpan();
            int uEdgeRow = _myvsample;
            int vEdgeRow = _myvsample - 1;
            for (int noU = 1; noU <= _myusample; noU++)
            {
                for (int noV = 1; noV <= _myvsample; noV++)
                {
                    ref readonly POnSurfParams param0 = ref nodes[noU * nodeRow + noV];

                    if (noU < _myusample)
                    {
                        // Compute parameters to UEdge.
                        ComputeEdgeParameters(true, param0, nodes[(noU + 1) * nodeRow + noV], point, diffTol,
                            out uEdges[(noU - 1) * uEdgeRow + noV - 1]);
                    }

                    if (noV < _myvsample)
                    {
                        // Compute parameters to VEdge.
                        ComputeEdgeParameters(false, param0, nodes[noU * nodeRow + noV + 1], point, diffTol,
                            out vEdges[(noU - 1) * vEdgeRow + noV - 1]);
                    }
                }
            }

            // Step 3. Compute distances to faces.
            // Assume myFacePntParams(i, j) =
            // { Point(i, j); Point(i + 1, j); Point(i + 1, j + 1); Point(i, j + 1) }
            //   Or
            // { UEdge(i, j); VEdge(i + 1, j); UEdge(i, j + 1); VEdge(i, j) }
            double sqrDist01;
            double diffDist;
            bool isOut;
            // Faces' rows and columns start at 0
            Span<POnSurfParams> faces = _facePntParams.AsSpan();
            int faceRow = _myvsample + 1;

            for (int noU = 1; noU < _myusample; noU++)
            {
                for (int noV = 1; noV < _myvsample; noV++)
                {
                    ref readonly POnSurfParams ue0 = ref uEdges[(noU - 1) * uEdgeRow + noV - 1];
                    ref readonly POnSurfParams ue1 = ref uEdges[(noU - 1) * uEdgeRow + noV];
                    ref readonly POnSurfParams ve0 = ref vEdges[(noU - 1) * vEdgeRow + noV - 1];
                    ref readonly POnSurfParams ve1 = ref vEdges[noU * vEdgeRow + noV - 1];

                    sqrDist01 = ue0.Value().DistanceSquaredTo(ue1.Value());
                    diffDist = Math.Abs(ue0.GetSqrDistance() - ue1.GetSqrDistance());
                    isOut = false;

                    if (diffDist >= sqrDist01 - diffTol)
                    {
                        // The projection is outside the face.
                        isOut = true;
                    }
                    else
                    {
                        sqrDist01 = ve0.Value().DistanceSquaredTo(ve1.Value());
                        diffDist = Math.Abs(ve0.GetSqrDistance() - ve1.GetSqrDistance());

                        if (diffDist >= sqrDist01 - diffTol)
                        {
                            // The projection is outside the face.
                            isOut = true;
                        }
                    }

                    if (isOut)
                    {
                        // Get the closest point on an edge.
                        ref readonly POnSurfParams ueMin = ref (ue0.GetSqrDistance() < ue1.GetSqrDistance() ? ref ue0 : ref ue1);
                        ref readonly POnSurfParams veMin = ref (ve0.GetSqrDistance() < ve1.GetSqrDistance() ? ref ve0 : ref ve1);

                        faces[noU * faceRow + noV] = ueMin.GetSqrDistance() < veMin.GetSqrDistance() ? ueMin : veMin;
                    }
                    else
                    {
                        // Find closest point inside the face.
                        double uPar;
                        double vPar;

                        // Compute U parameter.
                        ue0.Parameter(out double u0, out _);
                        ue1.Parameter(out double u1, out _);
                        uPar = 0.5 * (u0 + u1);
                        // Compute V parameter.
                        ve0.Parameter(out _, out double v0);
                        ve1.Parameter(out _, out double v1);
                        vPar = 0.5 * (v0 + v1);

                        ref POnSurfParams param = ref faces[noU * faceRow + noV];

                        param = new POnSurfParams(uPar, vPar, _s!.Value(uPar, vPar));
                        param.SetElementType(Face);
                        param.SetSqrDistance(point.DistanceSquaredTo(param.Value()));
                        param.SetIndices(noU, noV);
                    }
                }
            }

            // Fill boundary with RealLast square distance.
            for (int noV = 0; noV <= _myvsample; noV++)
            {
                faces[noV].SetSqrDistance(RealLast());
                faces[_myusample * faceRow + noV].SetSqrDistance(RealLast());
            }

            for (int noU = 1; noU < _myusample; noU++)
            {
                faces[noU * faceRow].SetSqrDistance(RealLast());
                faces[noU * faceRow + _myvsample].SetSqrDistance(RealLast());
            }
        }
    }

    private static double LengthOfIso(SurfaceAdaptorBase s, IsoType iso, double par1, double par2,
        int nbPnts, double par)
    {
        double len = 0.0;
        int i;
        double dPar = (par2 - par1) / (nbPnts - 1);
        Point3D p1, p2;
        double aPar = par1 + dPar;
        if (iso == IsoU)
        {
            p1 = s.Value(par, par1);
        }
        else
        {
            p1 = s.Value(par1, par);
        }

        for (i = 2; i <= nbPnts; ++i)
        {
            if (iso == IsoU)
            {
                p2 = s.Value(par, aPar);
            }
            else
            {
                p2 = s.Value(aPar, par);
            }
            len += p1.DistanceTo(p2);
            p1 = p2;
            aPar += dPar;
        }
        return len;
    }

    private static void CorrectNbSamples(SurfaceAdaptorBase s, double u1, double u2, ref int nbU,
        double v1, double v2, ref int nbV)
    {
        double minLen = 1.0e-3;
        int nbp = Min(23, nbV);
        double lenU1 = LengthOfIso(s, IsoU, v1, v2, nbp, u1);
        if (lenU1 <= minLen)
        {
            double l = LengthOfIso(s, IsoU, v1, v2, nbp, .7 * u1 + 0.3 * u2);
            lenU1 = Max(l, lenU1);
        }
        double lenU2 = LengthOfIso(s, IsoU, v1, v2, nbp, u2);
        if (lenU2 <= minLen)
        {
            double l = LengthOfIso(s, IsoU, v1, v2, nbp, .3 * u1 + 0.7 * u2);
            lenU2 = Max(l, lenU2);
        }
        nbp = Min(23, nbV);
        double lenV1 = LengthOfIso(s, IsoV, u1, u2, nbp, v1);
        if (lenV1 <= minLen)
        {
            double l = LengthOfIso(s, IsoV, u1, u2, nbp, .7 * v1 + 0.3 * v2);
            lenV1 = Max(l, lenV1);
        }
        double lenV2 = LengthOfIso(s, IsoV, u1, u2, nbp, v2);
        if (lenV2 <= minLen)
        {
            double l = LengthOfIso(s, IsoV, u1, u2, nbp, .3 * v1 + 0.7 * v2);
            lenV2 = Max(l, lenV2);
        }
        //
        double stepV1 = lenU1 / nbV;
        double stepV2 = lenU2 / nbV;
        double stepU1 = lenV1 / nbU;
        double stepU2 = lenV2 / nbU;

        double maxStepV = Max(stepV1, stepV2);
        double maxStepU = Max(stepU1, stepU2);
        //
        double ratio = maxStepV / maxStepU;
        if (ratio > 10.0)
        {
            int mult = RealToInt(Math.Log(ratio));
            if (mult > 1)
            {
                nbV *= mult;
            }
        }
        else if (ratio < 0.1)
        {
            int mult = RealToInt(-Math.Log(ratio));
            if (mult > 1)
            {
                nbV *= mult; // OCCT: multiplies NbV again where NbU was presumably meant
            }
        }
    }

    private void BuildTree()
    {
        // if tree already exists, assume it is already correctly filled
        if (_sphereUBTree is not null)
        {
            return;
        }

        if (_s!.GetType() == SurfaceKind.BSplineSurface)
        {
            global::Kerf.Geometry.BSplineSurface bspl = _s.BSpline();
            int uValue = bspl.UDegree * bspl.UKnotCount;
            int vValue = bspl.VDegree * bspl.VKnotCount;
            // 300 is value, which is used for singular points (see Extrema_ExtPS.cxx::Initialize(...))
            if (uValue > _myusample)
            {
                _myusample = Min(uValue, 300);
            }
            if (vValue > _myvsample)
            {
                _myvsample = Min(vValue, 300);
            }
        }
        //
        CorrectNbSamples(_s, _myumin, _myusup, ref _myusample, _myvmin, _myvsup, ref _myvsample);
        //
        double pasU = _myusup - _myumin;
        double pasV = _myvsup - _myvmin;
        double u0 = pasU / _myusample / 100.0;
        double v0 = pasV / _myvsample / 100.0;
        pasU = (pasU - u0) / (_myusample - 1);
        pasV = (pasV - v0) / (_myvsample - 1);
        u0 = u0 / 2.0 + _myumin;
        v0 = v0 / 2.0 + _myvmin;

        // build grid of parametric points
        _uParams = new NCollection_HArray1<double>(1, _myusample);
        _vParams = new NCollection_HArray1<double>(1, _myvsample);
        int noU, noV;
        double u = u0, v = v0;
        for (noU = 1; noU <= _myusample; noU++, u += pasU)
        {
            _uParams.SetValue(noU, u);
        }
        for (noV = 1; noV <= _myvsample; noV++, v += pasV)
        {
            _vParams.SetValue(noV, v);
        }

        // Build UB-tree with surface points for fast proximity search.
        // Use optimized grid evaluator with span-based caching for B-spline surfaces.
        _sphereUBTree = new SpatialTree<int, BoundingSphere>();
        SpatialTreeFiller<int, BoundingSphere> filler = new(_sphereUBTree);
        int i = 0;

        _sphereArray = new NCollection_HArray1<BoundingSphere>(0, _myusample * _myvsample);

        // Use unified grid evaluator for all surface types (optimized for BSpline, Bezier, etc.)
        SurfaceGrid gridEval = new(_s);

        // Kerf (decision 2977): an empty grid, where a point can't be evaluated, is an undefined value, not an index past it
        NCollection_Array2<Point3D> gridPoints = GridEvaluated.Checked(
            gridEval.EvaluateGrid(_uParams.Array1(), _vParams.Array1()));

        for (noU = 1; noU <= _myusample; noU++)
        {
            for (noV = 1; noV <= _myvsample; noV++)
            {
                Point3D p1 = gridPoints.Value(noU, noV);
                BoundingSphere sph = new(p1.XYZ(), 0 /*mytolu < mytolv ? mytolu : mytolv*/, noU, noV);
                filler.Add(i, sph);
                _sphereArray.SetValue(i, sph);
                i++;
            }
        }
        filler.Fill();
    }

    private void FindSolution(in Point3D p, in POnSurfParams theParams)
    {
        _ = p;
        math_Vector tol = new(1, 2);
        tol[1] = _mytolu;
        tol[2] = _mytolv;

        math_Vector uv = new(1, 2);
        theParams.Parameter(out uv[1], out uv[2]);

        math_Vector uVinf = new(1, 2), uVsup = new(1, 2);
        uVinf[1] = _myumin;
        uVinf[2] = _myvmin;
        uVsup[1] = _myusup;
        uVsup[2] = _myvsup;

        FunctionSetRoot s = new(_f, tol);
        s.Perform(_f, uv, uVinf, uVsup);

        _done = true;
    }

    // Kerf (decision 94801): OCCT refines each sampled minimum with math_FunctionSetRoot, which looks for a zero of the
    // distance's gradient: from a sample near a minimum on the parameters' boundary (where the gradient needn't be zero) it
    // can climb to a saddle or another critical point, or stop at the boundary short of the minimum, and that point is kept
    // as the extremum even when it is further than the sample it started from. A caller taking the nearest extremum as the
    // surface's nearest point then has a far foot: on a corner filling, 1.7e-3 away where the surface passes within 1.5e-11.
    // Where a sample of the surface is nearer than every extremum found by more than Precision.Confusion, the nearest point
    // is looked for again from that sample by a descent that never climbs (projected Gauss-Newton with backtracking, held to
    // the parameters' range), and added as an extremum. Where every extremum is as near as the samples, nothing changes, so
    // results are OCCT's wherever its nearest extremum was right
    private void RecoverNearest(in Point3D p, in POnSurfParams sample)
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

        // Kerf (decision 97401): no extremum at a finite distance (a surface damaged out of doubles, a pole at 1e300, puts
        // every one at an infinite or NaN distance): nothing to measure a sample against, so nothing is added
        if (best == 0)
        {
            return;
        }

        // From the nearest extremum, which a descent leaves where it is a minimum in the range, and moves where the search
        // stopped at a bound short of one; and from the sample where it is nearer
        double confusion = global::Kerf.Engine.Foundation.Precision.Confusion();
        _f.Point(best).Parameter(out double u, out double v);
        (u, v) = Descended(_s!, p, u, v, _myumin, _myusup, _myvmin, _myvsup, _mytolu, _mytolv);
        // A saddle of the distance, which a descent can't leave as its gradient is zero there: off it along the direction
        // the distance falls, then down again
        if (OffSaddle(_s!, p, u, v, _myumin, _myusup, _myvmin, _myvsup) is { } off)
        {
            (u, v) = Descended(_s!, p, off.U, off.V, _myumin, _myusup, _myvmin, _myvsup, _mytolu, _mytolv);
        }
        double reached = p.DistanceSquaredTo(_s!.Value(u, v));
        if (Math.Sqrt(sample.GetSqrDistance()) + confusion < Math.Sqrt(Math.Min(found, reached)))
        {
            sample.Parameter(out double su, out double sv);
            (su, sv) = Descended(_s!, p, su, sv, _myumin, _myusup, _myvmin, _myvsup, _mytolu, _mytolv);
            double fromSample = p.DistanceSquaredTo(_s!.Value(su, sv));
            if (fromSample < reached)
            {
                (u, v, reached) = (su, sv, fromSample);
            }
        }

        if (!(Math.Sqrt(reached) + confusion < Math.Sqrt(found)))
        {
            return;
        }

        // The descent closes on a minimum only linearly where the point is far from the surface (Gauss-Newton leaves out
        // the surface's curvature): OCCT's own root search, started there, closes on it as OCCT's extrema do; kept where
        // it ends nearer
        var polish = new FuncPSNorm(p, _s!);
        math_Vector start = new(1, 2), tol = new(1, 2), lower = new(1, 2), upper = new(1, 2);
        (start[1], start[2], tol[1], tol[2]) = (u, v, _mytolu, _mytolv);
        (lower[1], lower[2], upper[1], upper[2]) = (_myumin, _myvmin, _myusup, _myvsup);
        new FunctionSetRoot(polish, tol).Perform(polish, start, lower, upper);
        for (int n = 1; n <= polish.ExtCount; n++)
        {
            if (polish.SquareDistance(n) < reached)
            {
                polish.Point(n).Parameter(out u, out v);
                reached = polish.SquareDistance(n);
            }
        }

        math_Vector uv = new(1, 2), f = new(1, 2);
        uv[1] = u;
        uv[2] = v;
        _f.Value(uv, f);
        int before = _f.ExtCount;
        _f.GetStateNumber();
        if (_f.ExtCount > before)
        {
            RecoveredFeet++;
            AddedThisPerform++;
        }
    }

    // For the tests: while set on this thread, the extrema are OCCT's alone, as before decision 94801
    [ThreadStatic]
    internal static bool t_asOcct;

    // The extrema the last Perform added after OCCT's, last in the list (decision 94801)
    internal int AddedThisPerform { get; private set; }

    // For the tests: on this projector, the extrema added by RecoverNearest (decision 94801)
    internal int RecoveredFeet { get; private set; }

    // Kerf (decision 94801): a local minimum of the distance from p over the parameters' box, from (u, v), by projected
    // Gauss-Newton steps on |S(u, v) - p|^2: a parameter at a bound that the gradient pushes out of the box is held there,
    // the step is solved for the others, and halved until it lowers the distance. Each step lowers it, so it can't reach a
    // point further than where it starts; it stops when a step is within the tolerances or none lowers it
    internal static (double U, double V) Descended(SurfaceAdaptorBase s, in Point3D p, double u, double v, double uMin, double uMax,
        double vMin, double vMax, double tolU, double tolV)
    {
        u = Math.Clamp(u, uMin, uMax);
        v = Math.Clamp(v, vMin, vMax);
        s.D1(u, v, out Point3D at, out Vector3D su, out Vector3D sv);
        double d2 = p.DistanceSquaredTo(at);
        for (int iteration = 0; iteration < 100 && d2 > 0; iteration++)
        {
            Vector3D r = new(p, at);
            double gu = r.Dot(su), gv = r.Dot(sv);
            bool freeU = !((u <= uMin && gu > 0) || (u >= uMax && gu < 0));
            bool freeV = !((v <= vMin && gv > 0) || (v >= vMax && gv < 0));
            double a = su.Dot(su), b = su.Dot(sv), c = sv.Dot(sv);
            double du = 0, dv = 0;
            if (freeU && freeV)
            {
                double det = a * c - b * b;
                if (det > 1e-12 * a * c)
                {
                    du = -(c * gu - b * gv) / det;
                    dv = -(a * gv - b * gu) / det;
                }
                else
                {
                    // Nearly singular: along the gradient, scaled by the larger second moment
                    double m = Math.Max(a, c);
                    du = m > 0 ? -gu / m : 0;
                    dv = m > 0 ? -gv / m : 0;
                }
            }
            else if (freeU)
            {
                du = a > 0 ? -gu / a : 0;
            }
            else if (freeV)
            {
                dv = c > 0 ? -gv / c : 0;
            }

            if (Math.Abs(du) <= tolU && Math.Abs(dv) <= tolV)
            {
                break;
            }

            // A step a damaged surface's derivatives (infinite or NaN) make no number of: stop where it is (decision 97401)
            if (!double.IsFinite(du) || !double.IsFinite(dv))
            {
                break;
            }

            bool lowered = false;
            double nu = u, nv = v;
            Point3D nat = at;
            double nd2 = d2;
            for (double t = 1; t > 1e-9; t *= 0.5)
            {
                nu = Math.Clamp(u + t * du, uMin, uMax);
                nv = Math.Clamp(v + t * dv, vMin, vMax);
                nat = s.Value(nu, nv);
                nd2 = p.DistanceSquaredTo(nat);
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

            bool small = Math.Abs(nu - u) <= tolU && Math.Abs(nv - v) <= tolV;
            u = nu;
            v = nv;
            d2 = nd2;
            if (small)
            {
                break;
            }
            s.D1(u, v, out at, out su, out sv);
        }

        return (u, v);
    }

    // Kerf (decision 94801): where the distance squared's Hessian at (u, v) (the second derivatives of |S - p|^2) has a
    // negative eigenvalue, a point along its eigenvector, either way, within the range, where the distance is lower; null
    // where the Hessian has none or no such point is found (the step halved from a tenth of the range)
    internal static (double U, double V)? OffSaddle(SurfaceAdaptorBase s, in Point3D p, double u, double v, double uMin,
        double uMax, double vMin, double vMax)
    {
        s.D2(u, v, out Point3D at, out Vector3D su, out Vector3D sv, out Vector3D suu, out Vector3D svv, out Vector3D suv);
        Vector3D r = new(p, at);
        double huu = su.Dot(su) + r.Dot(suu), hvv = sv.Dot(sv) + r.Dot(svv), huv = su.Dot(sv) + r.Dot(suv);
        double mean = 0.5 * (huu + hvv), half = Math.Sqrt(0.25 * (huu - hvv) * (huu - hvv) + huv * huv);
        double lowest = mean - half;
        if (!(lowest < -1e-9 * Math.Max(1.0, Math.Abs(mean) + half)))
        {
            return null;
        }

        // The eigenvector of the lowest eigenvalue, in parameters scaled to the range
        double eu = huv, ev = lowest - huu;
        if (Math.Abs(eu) + Math.Abs(ev) < 1e-300)
        {
            (eu, ev) = (lowest - hvv, huv);
        }
        if (Math.Abs(eu) + Math.Abs(ev) < 1e-300)
        {
            (eu, ev) = huu <= hvv ? (1.0, 0.0) : (0.0, 1.0);
        }
        double norm = Math.Sqrt(eu * eu + ev * ev);
        if (!(norm > 0) || !double.IsFinite(norm))
        {
            return null;
        }
        (eu, ev) = (eu / norm, ev / norm);
        double d2 = p.DistanceSquaredTo(at), step = 0.1 * Math.Max(uMax - uMin, vMax - vMin);
        for (int halving = 0; halving < 40; halving++, step *= 0.5)
        {
            foreach (double sign in (ReadOnlySpan<double>)[1.0, -1.0])
            {
                double nu = Math.Clamp(u + sign * step * eu, uMin, uMax), nv = Math.Clamp(v + sign * step * ev, vMin, vMax);
                if (p.DistanceSquaredTo(s.Value(nu, nv)) < d2)
                {
                    return (nu, nv);
                }
            }
        }
        return null;
    }

    public void SetFlag(ExtFlag f) => _flag = f;

    public void SetAlgo(ExtAlgo a)
    {
        if (_algo != a)
        {
            _init = false;
        }
        _algo = a;
    }

    /// <summary>Computes the extrema for the point P. Throws if the surface has not been initialized.</summary>
    public void Perform(in Point3D p)
    {
        _done = false;
        AddedThisPerform = 0;
        _f.SetPoint(p);

        if (_algo == ExtAlgo_Grad)
        {
            BuildGrid(p);
            int noU, noV;

            if (_flag == ExtFlag_MIN || _flag == ExtFlag_MINMAX)
            {
                ElementType elemType;
                int iU;
                int iV;
                int iU2;
                int iV2;
                bool isMin;
                int i;
                ReadOnlySpan<POnSurfParams> faces = _facePntParams.AsSpan();
                int faceRow = _myvsample + 1;
                if (faces.IsEmpty)
                {
                    throw new OutOfRangeException("NCollection_Array2::Value");
                }

                for (noU = 1; noU < _myusample; noU++)
                {
                    for (noV = 1; noV < _myvsample; noV++)
                    {
                        ref readonly POnSurfParams param = ref faces[noU * faceRow + noV];

                        isMin = false;
                        elemType = param.GetElementType();

                        if (elemType == Face)
                        {
                            isMin = true;
                        }
                        else
                        {
                            // Check if it is a boundary edge or corner vertex.
                            param.GetIndices(out iU, out iV);

                            if (elemType == UIsoEdge)
                            {
                                isMin = (iV == 1 || iV == _myvsample);
                            }
                            else if (elemType == VIsoEdge)
                            {
                                isMin = (iU == 1 || iU == _myusample);
                            }
                            else if (elemType == Node)
                            {
                                isMin = (iU == 1 || iU == _myusample) && (iV == 1 || iV == _myvsample);
                            }

                            if (!isMin)
                            {
                                // This is a middle element.
                                if (elemType == UIsoEdge
                                    || (elemType == Node && (iU == 1 || iU == _myusample)))
                                {
                                    // Check the down face.
                                    ref readonly POnSurfParams downParam = ref faces[noU * faceRow + noV - 1];

                                    if (downParam.GetElementType() == elemType)
                                    {
                                        downParam.GetIndices(out iU2, out iV2);
                                        isMin = (iU == iU2 && iV == iV2);
                                    }
                                }
                                else if (elemType == VIsoEdge
                                         || (elemType == Node && (iV == 1 || iV == _myvsample)))
                                {
                                    // Check the right face.
                                    ref readonly POnSurfParams rightParam = ref faces[(noU - 1) * faceRow + noV];

                                    if (rightParam.GetElementType() == elemType)
                                    {
                                        rightParam.GetIndices(out iU2, out iV2);
                                        isMin = (iU == iU2 && iV == iV2);
                                    }
                                }
                                else if (iU == noU && iV == noV)
                                {
                                    // Check the lower-left node. For this purpose it is necessary
                                    // to check lower-left, lower and left faces.
                                    isMin = true;

                                    for (i = 0; i < 3 && isMin; i++)
                                    {
                                        // Down, lower-left, left
                                        ref readonly POnSurfParams otherParam =
                                            ref faces[(i == 0 ? noU : noU - 1) * faceRow + (i == 2 ? noV : noV - 1)];

                                        if (otherParam.GetElementType() == Node)
                                        {
                                            otherParam.GetIndices(out iU2, out iV2);
                                            isMin = (iU == iU2 && iV == iV2);
                                        }
                                        else
                                        {
                                            isMin = false;
                                        }
                                    }
                                }
                            }
                        }

                        if (isMin)
                        {
                            FindSolution(p, param);
                        }
                    }
                }
            }

            ReturnWorkGrids();

            if (_flag == ExtFlag_MAX || _flag == ExtFlag_MINMAX)
            {
                double dist;
                ReadOnlySpan<POnSurfParams> nodes = _points.AsSpan();
                int row = _myvsample + 2;

                for (noU = 1; noU <= _myusample; noU++)
                {
                    for (noV = 1; noV <= _myvsample; noV++)
                    {
                        int at = noU * row + noV;
                        dist = nodes[at].GetSqrDistance();

                        if ((nodes[at - row - 1].GetSqrDistance() <= dist) && (nodes[at - row].GetSqrDistance() <= dist)
                            && (nodes[at - row + 1].GetSqrDistance() <= dist) && (nodes[at - 1].GetSqrDistance() <= dist)
                            && (nodes[at + 1].GetSqrDistance() <= dist) && (nodes[at + row - 1].GetSqrDistance() <= dist)
                            && (nodes[at + row].GetSqrDistance() <= dist) && (nodes[at + row + 1].GetSqrDistance() <= dist))
                        {
                            // Find maximum.
                            FindSolution(p, nodes[at]);
                        }
                    }
                }
            }

            if (_flag == ExtFlag_MIN || _flag == ExtFlag_MINMAX)
            {
                // Kerf (decision 94801): from the grid's nearest node, where it is nearer than every extremum found; after OCCT's
                // extrema, which keep their order
                ReadOnlySpan<POnSurfParams> nodes = _points.AsSpan();
                int row = _myvsample + 2, nearest = row + 1;
                for (noU = 1; noU <= _myusample; noU++)
                {
                    for (noV = 1; noV <= _myvsample; noV++)
                    {
                        if (nodes[noU * row + noV].GetSqrDistance() < nodes[nearest].GetSqrDistance())
                        {
                            nearest = noU * row + noV;
                        }
                    }
                }
                RecoverNearest(p, nodes[nearest]);
            }
        }
        else
        {
            BuildTree();
            POnSurfParams? minSeed = null;
            if (_flag == ExtFlag_MIN || _flag == ExtFlag_MINMAX)
            {
                BoundingSphere sol = _sphereArray!.Value(0);
                Bnd_SphereUBTreeSelectorMin selector = new(_sphereArray, sol);
                // aSelector.SetMaxDist( RealLast() );
                selector.DefineCheckPoint(p);
                _sphereUBTree!.Select(selector);
                // TODO: check if no solution in binary tree
                BoundingSphere sph = selector.Sphere();
                double u = _uParams!.Value(sph.U());
                double v = _vParams!.Value(sph.V());
                POnSurfParams aParams = new(u, v, _s!.Value(u, v));

                aParams.SetSqrDistance(p.DistanceSquaredTo(aParams.Value()));
                aParams.SetIndices(sph.U(), sph.V());
                FindSolution(p, aParams);
                minSeed = aParams;
            }
            if (_flag == ExtFlag_MAX || _flag == ExtFlag_MINMAX)
            {
                BoundingSphere sol = _sphereArray!.Value(0);
                Bnd_SphereUBTreeSelectorMax selector = new(_sphereArray, sol);
                // aSelector.SetMaxDist( RealLast() );
                selector.DefineCheckPoint(p);
                _sphereUBTree!.Select(selector);
                // TODO: check if no solution in binary tree
                BoundingSphere sph = selector.Sphere();
                double u = _uParams!.Value(sph.U());
                double v = _vParams!.Value(sph.V());
                POnSurfParams aParams = new(u, v, _s!.Value(u, v));
                aParams.SetSqrDistance(p.DistanceSquaredTo(aParams.Value()));
                aParams.SetIndices(sph.U(), sph.V());

                FindSolution(p, aParams);
            }

            // Kerf (decision 94801): from the sample the search started from, where it is nearer than what the search
            // found; after OCCT's extrema, which keep their order
            if (minSeed is { } seed)
            {
                RecoverNearest(p, seed);
            }
        }
    }

    private void ReturnWorkGrids()
    {
        if (_workGrids is not null)
        {
            WorkGrids.Return(_workGrids);
            _workGrids = null;
            _facePntParams = _uEdgePntParams = _vEdgePntParams = s_noGrid;
        }
    }

    // The distances to the grid's faces and edges: one set kept by each thread for the size it last used, as an extrema
    // object has no end of life to give them back at, and a large grid can reach the large object heap. Each search writes
    // every element it reads, but the faces' border, which holds new elements and has only its distances set.
    private sealed class WorkGrids
    {
        // Kerf (unit 15AL): ExtPS samples a B-spline or Bezier surface 44 by 44, and that set (372 kB) is held, as 32 by 32
        // is. Held weakly, it went whenever a collection found it out of use: the reference's target is this small object,
        // not its arrays, so a collection of generation 0 or 1 frees it (bug32444: about 690 sets of about 4,000 made
        // again, 9% of the case's bytes)
        private const int LargestHeld = 44 * 44;

        [ThreadStatic]
        private static WorkGrids? t_spare;

        // A larger set is only held weakly, so a thread never pins megabytes for its life: a collection of its generation frees it
        [ThreadStatic]
        private static WeakReference<WorkGrids>? t_largeSpare;

        public readonly int NbU;
        public readonly int NbV;
        public readonly NCollection_Array2<POnSurfParams> Face;
        public readonly NCollection_Array2<POnSurfParams> UEdge;
        public readonly NCollection_Array2<POnSurfParams> VEdge;

        private WorkGrids(int nbU, int nbV)
        {
            NbU = nbU;
            NbV = nbV;
            Face = new();
            UEdge = new();
            VEdge = new();
            Face.Resize(0, nbU, 0, nbV, false);
            UEdge.Resize(1, nbU - 1, 1, nbV, false);
            VEdge.Resize(1, nbU, 1, nbV - 1, false);
        }

        public static WorkGrids Rent(int nbU, int nbV)
        {
            WorkGrids? work;
            if (nbU * nbV <= LargestHeld)
            {
                work = t_spare;
                t_spare = null; // A search inside a search takes its own
            }
            else
            {
                work = null;
                if (t_largeSpare is not null && t_largeSpare.TryGetTarget(out work))
                {
                    t_largeSpare.SetTarget(null!);
                }
            }
            return work is not null && work.NbU == nbU && work.NbV == nbV ? work : new WorkGrids(nbU, nbV);
        }

        public static void Return(WorkGrids work)
        {
            if (work.NbU * work.NbV <= LargestHeld)
            {
                t_spare = work;
            }
            else if (t_largeSpare is null)
            {
                t_largeSpare = new WeakReference<WorkGrids>(work);
            }
            else
            {
                t_largeSpare.SetTarget(work);
            }
        }
    }

    /// <summary>
    /// Kerf (decision 2745): the nodes of the sample grid kept for the next point, its border among them; 0 until the
    /// first <see cref="Perform"/> with the gradient algorithm builds it. For a caller that keeps the algorithm and
    /// bounds what it holds.
    /// </summary>
    internal int GridNodes => _init && _algo == ExtAlgo_Grad ? (_myusample + 2) * (_myvsample + 2) : 0;

    /// <summary>True if the distances are found.</summary>
    public bool IsDone => _done;

    /// <summary>The number of extremum distances.</summary>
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

    /// <summary>The Nth square distance.</summary>
    public double SquareDistance(int n)
    {
        if ((n < 1) || (n > ExtCount))
        {
            throw new OutOfRangeException();
        }

        return _f.SquareDistance(n);
    }

    /// <summary>The point of the Nth distance.</summary>
    public POnSurf Point(int n)
    {
        if ((n < 1) || (n > ExtCount))
        {
            throw new OutOfRangeException();
        }

        return _f.Point(n);
    }
}
