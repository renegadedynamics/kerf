// Port of: src/ModelingAlgorithms/TKShHealing/ShapeUpgrade/ShapeUpgrade_UnifySameDomain.cxx (the unification of
// edges: MergeEdges, MergeSeq, MergeSubSeq, UnionPCurves and their file-static functions; the class is in
// ShapeUpgrade_UnifySameDomain.cs)
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2012-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Curves;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Engine.Healing.Analysis;
using Kerf.Engine.Healing.Construct;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Geometry.CurveKind;
using static Kerf.Geometry.SurfaceKind;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Healing.Upgrade;

internal partial class UnifySameDomain
{
    /// <summary>A chain of edges that can be merged, and the edge they are merged into (null if not merged).</summary>
    protected sealed class SubSequenceOfEdges
    {
        /// <summary>The edges of the chain.</summary>
        public NCollection_Sequence<Shape> SeqsEdges = new();
        /// <summary>The edge they are merged into.</summary>
        public Edge UnionEdges = new();
    }

    // Kerf: frozen. A curve OCCT edits in place that may have been handed out frozen (a basis curve read through
    // BasisCurve(), which freezes it): the edit is made on a copy. OCCT edits curves it made itself at these sites.
    private static T Owned<T>(T curve) where T : ITransient
        => curve.IsFrozen ? (T)(object)CopyOf(curve) : curve;

    private static object CopyOf(ITransient curve) => curve switch
    {
        Geometry2D g2d => g2d.Copy(),
        Geometry3D g => g.Copy(),
        _ => throw new ProgramErrorException("ShapeUpgrade_UnifySameDomain: not a geometry"),
    };

    // Kerf (decision 2654): the edges glued from chains of spline curves, whose curves on their faces the face fix makes
    private readonly HashSet<Shape> _gluedEdges = new(ShapeHasher.Instance);

    // Kerf (decision 2654): the face fix makes a glued edge's curves on its faces and sets its tolerance from their
    // distance to its new curve at sample points, and between them they can be further: on the cut of a threaded rod's
    // flats, edges of tolerance 1e-7 were up to 1e-5 off a face, invalid to the exact check. Once the unifying is done,
    // each glued edge's tolerance is raised to its largest distance from each face, measured as the exact check does,
    // with ValidateEdge's relative 1e-5 over it, where that's more. OCCT leaves them.
    private void CoverGluedEdges()
    {
        if (_gluedEdges.Count == 0)
        {
            return;
        }
        // Kerf (decision 3363): each glued edge as it is now. The face fix that makes its curves on its faces copies it in
        // the context (safe input mode), so the edge in the shape is no longer the one glued: looked up as glued, it was
        // never covered, and a hole's sliver of wall kept a glued edge 5e-5 off its faces at a tolerance of 1e-7
        var glued = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Shape edge in _gluedEdges)
        {
            glued.Add(edge);
            for (var now = new Explorer(_context.InternalApply(edge), ShapeKind.Edge); now.More(); now.Next())
            {
                glued.Add(now.Current());
            }
        }
        var builder = new BrepBuilder();
        for (var faces = new Explorer(_shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face face = ShapeCasts.Face(faces.Current());
            for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
            {
                Edge edge = ShapeCasts.Edge(edges.Current());
                if (glued.Contains(edge)
                    && global::Kerf.Engine.Booleans.Tools.AlgoTools.ComputeTolerance(face, edge, out double off, out _)
                    && off * 1.00001 > Tool.Tolerance(edge))
                {
                    builder.UpdateEdge(edge, off * 1.00001);
                }
            }
        }
    }

    // Kerf (decision 3364): OCCT glues a chain of spline edges into an edge with a curve in space only, and the face fix then
    // projects that curve on each face: on the sliver of a hole's wall where it meets a bore tangentially, the projection was
    // 5e-5 off its curve where the chain's own curves on the face were within 3e-8, and whether the result was valid hung on
    // the last bit of a cosine (Swarf's request 77: macOS arm64 refused to clean what Windows x64 cleaned). The chain's curves
    // on the faces joined are as good as the chain's; they are kept only where, made to run with the glued curve, each is
    // within the chain's tolerance of it, so a join that comes out worse is the face fix's as before.
    private Edge WithChainsCurvesOnFaces(NCollection_Sequence<Shape> chain, Edge glued, in Vertex first, in Vertex last,
                                         double firstTolerance, double lastTolerance)
    {
        double within = Tool.Tolerance(glued);
        for (int i = 1; i <= chain.Length(); i++)
        {
            within = Max(within, Tool.Tolerance(ShapeCasts.Edge(chain.Value(i))));
        }
        Edge edge = glued;
        UnionPCurves(chain, ref edge);
        new BrepBuilder().SameParameter(edge, false);
        BrepLibrary.SameParameter(edge, Tool.Tolerance(edge));
        bool any = false;
        double reach = 0.0;
        for (var reps = new NCollection_List<Shape>.Iterator(_eFmap.GetValue(ShapeCasts.Edge(chain.Value(1)))); reps.More(); reps.Next())
        {
            Face face = ShapeCasts.Face(reps.Value());
            if (_faceNewFace.ContainsKey(face))
            {
                face = ShapeCasts.Face(_faceNewFace.GetValue(face));
            }
            if (Tool.CurveOnSurface(edge, face, out _, out _) is null)
            {
                continue;
            }
            any = true;
            if (!global::Kerf.Engine.Booleans.Tools.AlgoTools.ComputeTolerance(face, edge, out double off, out _) || off > within
                || Tool.Tolerance(edge) > within)
            {
                return GlueExactly(chain, first, last, within, firstTolerance, lastTolerance) ?? GlueEdgesWith3DCurves(chain, first, last);
            }
            reach = Max(reach, off);
        }
        // Kerf (decision 3366): SameParameter set the edge's tolerance from sample points; it covers the curves kept as the
        // exact check measures them, so the keep doesn't lean on decision 2654's cover
        if (any && reach > Tool.Tolerance(edge))
        {
            new BrepBuilder().UpdateEdge(edge, reach * 1.00001);
        }
        return any ? edge : glued;
    }

    // Kerf (decision 3449): OCCT's glue makes the chain C1 (GeomConvert's ConcatC1): each piece is scaled in parameter by
    // the ratio of the speeds at its joint, and where a piece isn't parametrically C1 at its own knots (a rational circle
    // whose weights are scaled by c^i, G1 at its quarters with speeds c^2 apart) it is cut there and each part scaled
    // again. The curve in space stays exact, but its parameter is then piecewise linear in the faces' with kinks, and the
    // curves on the faces, joined as lines and run with it by SameParameter (samples at 22 even points and the joined line's
    // C1 breaks, of which it has none, a fit accepted when 45 even points are within 250 times the tolerance asked), were
    // up to 0.0917 out of step with it between the samples on a reparametrised tube's cap; decision 2654 raised the
    // edge's tolerance to cover that. Where the chain's own curves on the faces don't come within its tolerance so, the
    // chain is glued exactly instead: each piece's curve in space and on each face (not a plane's, computed from the
    // curve in space) shifted in parameter by the same amount, its weights scaled to meet the last piece's, joined C0 with
    // the joint knot kept, so each curve on a face runs with the curve in space as the piece's did. Null (the old glue
    // and the face fix) where a piece isn't SameParameter, a curve can't be converted keeping its parameter, a face is
    // closed along the chain (a seam), or the glued edge isn't within the chain's tolerance of a face as the exact check
    // measures it.
    private Edge? GlueExactly(NCollection_Sequence<Shape> chain, in Vertex firstVertex, in Vertex lastVertex, double within,
                              double firstTolerance, double lastTolerance)
    {
        var faces = new List<Face>();
        for (var reps = new NCollection_List<Shape>.Iterator(_eFmap.GetValue(ShapeCasts.Edge(chain.Value(1)))); reps.More(); reps.Next())
        {
            Face face = ShapeCasts.Face(reps.Value());
            if (_faceNewFace.ContainsKey(face))
            {
                face = ShapeCasts.Face(_faceNewFace.GetValue(face));
            }
            face = ShapeCasts.Face(face.Oriented(Forward));
            if (new FaceSurfaceAdaptor(face, false).GetType() != Plane && !faces.Any(f => f.IsSame(face)))
            {
                faces.Add(face);
            }
        }

        var curve = new ExactJoin3D();
        var onFaces = faces.Select(_ => new ExactJoin2D()).ToArray();
        Vertex prevVertex = firstVertex;
        for (int i = 1; i <= chain.Length(); i++)
        {
            Edge edge = ShapeCasts.Edge(chain.Value(i));
            if (!Tool.SameParameter(edge) || !Tool.SameRange(edge) || Tool.Degenerated(edge))
            {
                return null;
            }
            Exploration.Vertices(edge, out Vertex edgeFirst, out Vertex edgeLast);
            bool toReverse = !edgeFirst.IsSame(prevVertex);
            Curve3D? c3d = Tool.Curve(edge, out Placement location, out double first, out double last);
            if (c3d is null || !(last > first))
            {
                return null;
            }
            if (!location.IsIdentity)
            {
                c3d = (Curve3D)c3d.Transformed(location.Transform);
            }
            BSplineCurve3D? piece = KeepingParameter(c3d, first, last);
            if (piece is null || !curve.Add(piece, toReverse))
            {
                return null;
            }
            for (int j = 0; j < faces.Count; j++)
            {
                Curve2D? pc = Tool.CurveOnSurface(ShapeCasts.Edge(edge.Oriented(Forward)), faces[j], out double pf, out double pl);
                if (pc is null || Tool.IsClosed(edge, faces[j]) || Math.Abs(pf - first) > 1e-9 * Max(1.0, Math.Abs(first))
                    || Math.Abs(pl - last) > 1e-9 * Max(1.0, Math.Abs(last)))
                {
                    return null;
                }
                BSplineCurve2D? piece2d = KeepingParameter(pc, pf, pl);
                if (piece2d is null || !onFaces[j].Add(piece2d, toReverse))
                {
                    return null;
                }
            }
            prevVertex = toReverse ? edgeFirst : edgeLast;
        }

        BSplineCurve3D joined = curve.Result()!;
        Edge result = new LibraryMakeEdge(joined, firstVertex, lastVertex, joined.FirstParameter, joined.LastParameter).InternalEdge();
        var builder = new BrepBuilder();
        double chainTolerance = 0.0;
        for (int i = 1; i <= chain.Length(); i++)
        {
            chainTolerance = Max(chainTolerance, Tool.Tolerance(ShapeCasts.Edge(chain.Value(i))));
        }
        builder.UpdateEdge(result, Max(Tool.Tolerance(result), chainTolerance));
        for (int j = 0; j < faces.Count; j++)
        {
            builder.UpdateEdge(result, onFaces[j].Result()!, faces[j], Tool.Tolerance(result));
        }
        builder.Range(result, joined.FirstParameter, joined.LastParameter);
        builder.SameRange(result, true);
        builder.SameParameter(result, true);
        double reach = 0.0;
        foreach (Face face in faces)
        {
            if (!global::Kerf.Engine.Booleans.Tools.AlgoTools.ComputeTolerance(face, result, out double off, out _) || off > within)
            {
                return null;
            }
            reach = Max(reach, off);
        }
        if (reach * 1.00001 > Tool.Tolerance(result))
        {
            builder.UpdateEdge(result, reach * 1.00001);
        }
        // Kerf (decision 3453): OCCT's glue and SameParameter, run before, raised the chain's end vertices to cover their
        // own edge (Q1's to 2.1e-3 for an edge of 5e-4); the exact edge ends where the chain did, so each vertex goes back
        // to its tolerance before them, or to its distance from the edge's ends in space and on its faces if that's more
        RestoreTolerance(firstVertex, firstTolerance, result, faces, joined.FirstParameter);
        RestoreTolerance(lastVertex, lastTolerance, result, faces, joined.LastParameter);
        return result;
    }

    private static void RestoreTolerance(in Vertex vertex, double before, in Edge edge, List<Face> faces, double at)
    {
        Point3D p = Tool.Pnt(vertex);
        Curve3D c3d = Tool.Curve(edge, out _, out _)!;
        double needed = p.DistanceTo(c3d.Value(at));
        foreach (Face face in faces)
        {
            Curve2D? pc = Tool.CurveOnSurface(edge, face, out _, out _);
            if (pc is not null)
            {
                Point2D uv = pc.Value(at);
                needed = Max(needed, p.DistanceTo(Tool.Surface(face)!.Value(uv.X, uv.Y)));
            }
        }
        double tolerance = Max(before, needed * 1.00001);
        if (tolerance < Tool.Tolerance(vertex))
        {
            ((BrepTVertex)vertex.TShape()!).Tolerance(tolerance);
        }
    }

    // The curve between first and last as a non-periodic B-spline with the same parameter, or null where converting it
    // would change the parameter (a conic, an offset curve)
    internal static BSplineCurve3D? KeepingParameter(Curve3D curve, double first, double last)
    {
        Curve3D basis = curve is TrimmedCurve3D trimmed ? trimmed.BasisCurve : curve;
        if (basis is not (BSplineCurve3D or BezierCurve3D))
        {
            return null;
        }
        BSplineCurve3D piece;
        try
        {
            piece = Owned(global::Kerf.Engine.Geometry.Conversion.GeomConvert.CurveToBSplineCurve(new TrimmedCurve3D(basis, first, last)));
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return null;
        }
        if (piece.IsPeriodic)
        {
            piece.SetNotPeriodic();
        }
        if (piece.Multiplicity(1) != piece.Degree + 1 || piece.Multiplicity(piece.KnotCount) != piece.Degree + 1)
        {
            return null;
        }
        double span = last - first;
        return Math.Abs(piece.FirstParameter - first) <= 1e-12 * Max(span, Math.Abs(first))
               && Math.Abs(piece.LastParameter - last) <= 1e-12 * Max(span, Math.Abs(last)) ? piece : null;
    }

    internal static BSplineCurve2D? KeepingParameter(Curve2D curve, double first, double last)
    {
        Curve2D basis = curve is TrimmedCurve2D trimmed ? trimmed.BasisCurve : curve;
        if (basis is not (BSplineCurve2D or BezierCurve2D or LineCurve2D))
        {
            return null;
        }
        BSplineCurve2D piece;
        try
        {
            piece = Owned(Geom2dConvert2D.CurveToBSplineCurve(new TrimmedCurve2D(basis, first, last)));
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return null;
        }
        if (piece.IsPeriodic)
        {
            piece.SetNotPeriodic();
        }
        if (piece.Multiplicity(1) != piece.Degree + 1 || piece.Multiplicity(piece.KnotCount) != piece.Degree + 1)
        {
            return null;
        }
        double span = last - first;
        return Math.Abs(piece.FirstParameter - first) <= 1e-12 * Max(span, Math.Abs(first))
               && Math.Abs(piece.LastParameter - last) <= 1e-12 * Max(span, Math.Abs(last)) ? piece : null;
    }

    // Joins B-splines end to end keeping each one's parameter up to a shift: the knots of each piece moved to start where
    // the last ended, its weights scaled to meet the last's at the joint (both exact), the joint knot of multiplicity the
    // degree, its pole the new piece's first
    private sealed class ExactJoin3D
    {
        private readonly List<Point3D> _poles = [];
        private readonly List<double> _weights = [], _knots = [];
        private readonly List<int> _mults = [];
        private readonly List<BSplineCurve3D> _pieces = [];

        public bool Add(BSplineCurve3D piece, bool reverse)
        {
            if (reverse)
            {
                piece.Reverse();
            }
            _pieces.Add(piece);
            return true;
        }

        public BSplineCurve3D? Result()
        {
            int degree = _pieces.Max(p => p.Degree);
            double end = 0.0, weight = 1.0;
            for (int i = 0; i < _pieces.Count; i++)
            {
                BSplineCurve3D piece = _pieces[i];
                if (piece.Degree < degree)
                {
                    piece.IncreaseDegree(degree);
                }
                double shift = i == 0 ? 0.0 : end - piece.Knot(1);
                double scale = i == 0 ? 1.0 : weight / piece.Weight(1);
                int firstPole = i == 0 ? 1 : 2;
                if (i > 0)
                {
                    _poles[^1] = piece.Pole(1);
                    _mults[^1] = degree;
                }
                for (int k = firstPole; k <= piece.ControlPointCount; k++)
                {
                    _poles.Add(piece.Pole(k));
                    _weights.Add(scale * piece.Weight(k));
                }
                for (int k = i == 0 ? 1 : 2; k <= piece.KnotCount; k++)
                {
                    _knots.Add(piece.Knot(k) + shift);
                    _mults.Add(piece.Multiplicity(k));
                }
                end = _knots[^1];
                weight = _weights[^1];
            }
            return new BSplineCurve3D(NCollection_Array1<Point3D>.From(_poles.ToArray()), NCollection_Array1<double>.From(_weights.ToArray()),
                                      NCollection_Array1<double>.From(_knots.ToArray()), NCollection_Array1<int>.From(_mults.ToArray()), degree);
        }
    }

    private sealed class ExactJoin2D
    {
        private readonly List<BSplineCurve2D> _pieces = [];

        public bool Add(BSplineCurve2D piece, bool reverse)
        {
            if (reverse)
            {
                piece.Reverse();
            }
            _pieces.Add(piece);
            return true;
        }

        public BSplineCurve2D? Result()
        {
            int degree = _pieces.Max(p => p.Degree);
            var poles = new List<Point2D>();
            var weights = new List<double>();
            var knots = new List<double>();
            var mults = new List<int>();
            double end = 0.0, weight = 1.0;
            for (int i = 0; i < _pieces.Count; i++)
            {
                BSplineCurve2D piece = _pieces[i];
                if (piece.Degree < degree)
                {
                    piece.IncreaseDegree(degree);
                }
                double shift = i == 0 ? 0.0 : end - piece.Knot(1);
                double scale = i == 0 ? 1.0 : weight / piece.Weight(1);
                if (i > 0)
                {
                    poles[^1] = piece.Pole(1);
                    mults[^1] = degree;
                }
                for (int k = i == 0 ? 1 : 2; k <= piece.ControlPointCount; k++)
                {
                    poles.Add(piece.Pole(k));
                    weights.Add(scale * piece.Weight(k));
                }
                for (int k = i == 0 ? 1 : 2; k <= piece.KnotCount; k++)
                {
                    knots.Add(piece.Knot(k) + shift);
                    mults.Add(piece.Multiplicity(k));
                }
                end = knots[^1];
                weight = weights[^1];
            }
            return new BSplineCurve2D(NCollection_Array1<Point2D>.From(poles.ToArray()), NCollection_Array1<double>.From(weights.ToArray()),
                                      NCollection_Array1<double>.From(knots.ToArray()), NCollection_Array1<int>.From(mults.ToArray()), degree);
        }
    }

    // Glues 3d curves of the sequence of edges
    private static Edge GlueEdgesWith3DCurves(NCollection_Sequence<Shape> aChain,
                                                     in Vertex                   firstVertex,
                                                     in Vertex                   lastVertex)
    {
        // number of curves
        int curveCount = aChain.Length();

        Edge   prevEdge     = ShapeCasts.Edge(aChain[1]);
        Vertex prevVertex   = firstVertex;
        double        maxTolerance = 0.0;
        // array of the curves converted to BSpline
        var bSplines = new NCollection_Array1<BSplineCurve3D>(0, curveCount - 1);
        // array of the tolerances at the vertices
        var verticesTolerances = new NCollection_Array1<double>(0, curveCount - 1);
        for (int i = 1; i <= curveCount; ++i)
        {
            Edge currentEdge = ShapeCasts.Edge(aChain[i]);
            Exploration.Vertices(currentEdge, out Vertex currentFirstVertex, out Vertex currentLastVertex);
            bool toReverse = !currentFirstVertex.IsSame(prevVertex);

            maxTolerance = Max(Max(maxTolerance, Tool.Tolerance(currentFirstVertex)),
                                Tool.Tolerance(currentLastVertex));
            if (i > 1)
            {
                var commonVertex = new Vertex();
                Exploration.CommonVertex(prevEdge, currentEdge, ref commonVertex);
                verticesTolerances[i - 2] = Tool.Tolerance(commonVertex);
            }

            Curve3D currentCurve = Tool.Curve(currentEdge, out double firstParam, out double lastParam)!;
            var        trimmedCurve = new TrimmedCurve3D(currentCurve, firstParam, lastParam);
            bSplines[i - 1] = global::Kerf.Engine.Geometry.Conversion.GeomConvert.CurveToBSplineCurve(trimmedCurve);
            global::Kerf.Engine.Geometry.Conversion.GeomConvert.C0BSplineToC1BSplineCurve(ref bSplines[i - 1], global::Kerf.Engine.Foundation.Precision.Confusion());
            if (toReverse)
            {
                bSplines[i - 1] = Owned(bSplines[i - 1]);
                bSplines[i - 1].Reverse();
            }

            prevVertex = toReverse ? currentFirstVertex : currentLastVertex;
            prevEdge   = currentEdge;
        }

        // Array of the concatenated curves.
        // Array of the remaining Vertex, effectively ignored here.
        // Flag of closedness of the concatenated curve, effectively ignored here.
        bool closedFlag = false;
        global::Kerf.Engine.Geometry.Conversion.GeomConvert.ConcatC1(bSplines,
                             verticesTolerances,
                             out NCollection_HArray1<int> _,
                             out NCollection_HArray1<BSplineCurve3D> concatCurves,
                             ref closedFlag,
                             global::Kerf.Engine.Foundation.Precision.Confusion()); // C1 concatenation

        if (concatCurves.Length() > 1)
        {
            var concat = new CompCurveToBSplineCurve(concatCurves.Value(concatCurves.Lower()));

            for (int i = concatCurves.Lower() + 1; i <= concatCurves.Upper(); ++i)
            {
                concat.Add(concatCurves.Value(i), maxTolerance, true);
            }

            concatCurves.SetValue(concatCurves.Lower(), concat.InternalBSplineCurve()!);
        }

        BSplineCurve3D resCurve = concatCurves.Value(concatCurves.Lower());
        Edge resEdge = new LibraryMakeEdge(resCurve,
                                                    firstVertex,
                                                    lastVertex,
                                                    resCurve.FirstParameter,
                                                    resCurve.LastParameter).InternalEdge();
        var builder = new BrepBuilder();
        builder.SameRange(resEdge, false);
        builder.SameParameter(resEdge, false);
        BrepLibrary.SameParameter((Shape)resEdge, maxTolerance, true);
        return resEdge;
    }

    /// <summary>Unifies the pcurves of the chain into one pcurve of the edge.</summary>
    protected void UnionPCurves(NCollection_Sequence<Shape> chain, ref Edge edge)
    {
        Curve3D? curve   = Tool.Curve(edge, out double first3d, out double last3d);
        double      tolEdge = Tool.Tolerance(edge);
        double      maxTol  = tolEdge;

        var faceSeq = new NCollection_Sequence<Shape>();

        Edge                    firstEdge = ShapeCasts.Edge(chain.Value(1));
        NCollection_List<Shape> faceList  = _eFmap.GetValue(firstEdge);
        var                            itl      = new NCollection_List<Shape>.Iterator(faceList);
        for (; itl.More(); itl.Next())
        {
            Face face = ShapeCasts.Face(itl.Value());
            if (_facePlaneMap.ContainsKey(face))
            {
                continue;
            }

            if (_faceNewFace.ContainsKey(face))
            {
                face = ShapeCasts.Face(_faceNewFace.GetValue(face));
            }

            face.Orient(Forward); // to get proper pcurves of seam edges

            var bAsurf = new FaceSurfaceAdaptor(face, false);
            if (bAsurf.GetType() == Plane)
            {
                continue;
            }

            Surface? surf   = Tool.Surface(face, out Placement loc);
            bool          isFound = false;
            for (int ii = 1; ii <= faceSeq.Length(); ii++)
            {
                Surface? prevSurf = Tool.Surface(ShapeCasts.Face(faceSeq[ii]), out Placement prevLoc);
                if (ReferenceEquals(prevSurf, surf) && prevLoc.IsEqual(loc))
                {
                    isFound = true;
                    break;
                }
            }
            if (isFound)
            {
                continue;
            }

            faceSeq.Append(face);
        }

        var         resPCurves = new NCollection_Sequence<Curve2D>();
        var         resFirsts  = new NCollection_Sequence<double>();
        var         resLasts   = new NCollection_Sequence<double>();
        var         tolVerSeq = new NCollection_Sequence<double>();
        var         prevEdge  = new Edge();
        bool        isSeam   = false;

        for (int j = 1; j <= faceSeq.Length(); j++)
        {
            var               pCurveSeq   = new NCollection_Sequence<Curve2D>();
            var               firstsSeq   = new NCollection_Sequence<double>();
            var               lastsSeq    = new NCollection_Sequence<double>();
            var               forwardsSeq = new NCollection_Sequence<bool>();
            CurveKind currentType = OtherCurve;

            double first, last;
            for (int i = 1; i <= chain.Length(); i++)
            {
                Edge anEdge    = ShapeCasts.Edge(chain.Value(i));
                bool        isForward = (anEdge.Orientation != Reversed);

                if (isSeam && j == 2)
                { // second pass
                    anEdge.Reverse();
                }

                Curve2D? pCurve = Tool.CurveOnSurface(anEdge, ShapeCasts.Face(faceSeq[j]), out first, out last);
                if (pCurve is null)
                {
                    continue;
                }

                if (faceSeq.Length() == 1)
                {
                    Edge reversedEdge = anEdge;
                    reversedEdge.Reverse();
                    Curve2D? pCurve2 =
                      Tool.CurveOnSurface(reversedEdge, ShapeCasts.Face(faceSeq[j]), out first, out last);
                    if (!ReferenceEquals(pCurve, pCurve2))
                    {
                        isSeam = true;
                        faceSeq.Append(faceSeq[j]);
                    }
                }

                var               adaptor = new CurveAdaptor2D(pCurve);
                CurveKind type     = adaptor.GetType();

                LineCurve2D? line = null;
                if (type == BSplineCurve || type == BezierCurve)
                {
                    TryMakeLine(pCurve, first, last, ref line);
                }
                if (line is not null)
                {
                    pCurve = line;
                    adaptor.Load(pCurve);
                    type = Line;
                }

                if (pCurveSeq.IsEmpty())
                {
                    var copyPCurve = (Curve2D)pCurve.Copy();
                    if (copyPCurve is TrimmedCurve2D copyTrimmed)
                    {
                        copyPCurve = copyTrimmed.BasisCurve;
                    }

                    pCurveSeq.Append(copyPCurve);
                    firstsSeq.Append(first);
                    lastsSeq.Append(last);
                    forwardsSeq.Append(isForward);
                    currentType = type;
                    prevEdge    = anEdge;
                    continue;
                }

                bool   isSameCurve = false;
                double newF       = first;
                double newL       = last;
                if (ReferenceEquals(pCurve, pCurveSeq.Last()))
                {
                    isSameCurve = true;
                }
                else if (type == currentType)
                {
                    var prevAdaptor = new CurveAdaptor2D(pCurveSeq.Last());
                    switch (type)
                    {
                        case Line:
                        {
                            Line2D prevLin  = prevAdaptor.Line();
                            Point2D firstP2d = pCurve.Value(first);
                            Point2D lastP2d  = pCurve.Value(last);
                            if (prevLin.Contains(firstP2d, global::Kerf.Engine.Foundation.Precision.Confusion())
                                && prevLin.Contains(lastP2d, global::Kerf.Engine.Foundation.Precision.Confusion()))
                            {
                                isSameCurve = true;
                                Point2D p1 = adaptor.Value(first);
                                Point2D p2 = adaptor.Value(last);
                                newF = global::Kerf.Engine.Geometry.ElCLib.Parameter(prevLin, p1);
                                newL = global::Kerf.Engine.Geometry.ElCLib.Parameter(prevLin, p2);
                                if (newF > newL)
                                {
                                    double tmp = newF;
                                    newF       = newL;
                                    newL       = tmp;
                                }
                            }
                            break;
                        }
                        case Circle:
                        {
                            Circle2D circ     = adaptor.Circle();
                            Circle2D prevCirc = prevAdaptor.Circle();
                            if (circ.Origin.DistanceTo(prevCirc.Origin) <= global::Kerf.Engine.Foundation.Precision.Confusion()
                                && Math.Abs(circ.Radius - prevCirc.Radius) <= global::Kerf.Engine.Foundation.Precision.Confusion())
                            {
                                isSameCurve = true;
                                Point2D p1 = adaptor.Value(first);
                                Point2D p2 = adaptor.Value(last);
                                newF = global::Kerf.Engine.Geometry.ElCLib.Parameter(prevCirc, p1);
                                newL = global::Kerf.Engine.Geometry.ElCLib.Parameter(prevCirc, p2);
                                if (newF > newL)
                                {
                                    double tmp = newF;
                                    newF       = newL;
                                    newL       = tmp;
                                }
                            }
                            break;
                        }
                        default:
                            break;
                    }
                }
                if (isSameCurve)
                {
                    if (forwardsSeq.Last())
                    {
                        lastsSeq.ChangeLast() = newL;
                    }
                    else
                    {
                        firstsSeq.ChangeLast() = newF;
                    }
                }
                else
                {
                    var copyPCurve = (Curve2D)pCurve.Copy();
                    if (copyPCurve is TrimmedCurve2D copyTrimmed)
                    {
                        copyPCurve = copyTrimmed.BasisCurve;
                    }

                    pCurveSeq.Append(copyPCurve);
                    firstsSeq.Append(first);
                    lastsSeq.Append(last);
                    forwardsSeq.Append(isForward);
                    currentType = type;
                    var v = new Vertex();
                    Exploration.CommonVertex(prevEdge, anEdge, ref v);
                    double tol = Tool.Tolerance(v);
                    tolVerSeq.Append(tol);
                }
                prevEdge = anEdge;
            }

            Curve2D resPCurve;
            double       resFirst, resLast;
            if (pCurveSeq.Length() == 1)
            {
                resPCurve = pCurveSeq.Last();
                resFirst  = firstsSeq.Last();
                resLast   = lastsSeq.Last();
                if (!forwardsSeq.Last())
                {
                    double newLast  = resPCurve.ReversedParameter(resFirst);
                    double newFirst = resPCurve.ReversedParameter(resLast);
                    // the basis of a copied trimmed curve, frozen by BasisCurve()
                    resPCurve = Owned(resPCurve);
                    resPCurve.Reverse();
                    resFirst = newFirst;
                    resLast  = newLast;
                }
            }
            else
            {
                // C1 concatenation for PCurveSeq
                var tab_c2d = new NCollection_Array1<BSplineCurve2D>(0, pCurveSeq.Length() - 1);
                for (int i = 1; i <= pCurveSeq.Length(); i++)
                {
                    var trPCurve = new TrimmedCurve2D(pCurveSeq[i], firstsSeq[i], lastsSeq[i]);
                    if (!forwardsSeq[i])
                    {
                        trPCurve.Reverse();
                    }
                    tab_c2d[i - 1] = Geom2dConvert2D.CurveToBSplineCurve(trPCurve);
                    Geom2dConvert2D.C0BSplineToC1BSplineCurve(ref tab_c2d[i - 1], global::Kerf.Engine.Foundation.Precision.Confusion());
                }

                var tabtolvertex = new NCollection_Array1<double>(0, tolVerSeq.Length() - 1);
                for (int i = 1; i <= tolVerSeq.Length(); i++)
                {
                    double tol = tolVerSeq[i];
                    tabtolvertex[i - 1] = tol;
                    if (tol > maxTol)
                    {
                        maxTol = tol;
                    }
                }

                bool closedFlag = false;
                Geom2dConvert2D.ConcatC1(tab_c2d,
                                       tabtolvertex,
                                       out NCollection_HArray1<int> _,                     // array of the remaining Vertex
                                       out NCollection_HArray1<BSplineCurve2D> concatc2d, // array of the concatenated curves
                                       ref closedFlag,
                                       global::Kerf.Engine.Foundation.Precision.Confusion()); // C1 concatenation

                // Two arcs making a loop come back half a turn out, as OCCT's Add prepends where both ends join. If that
                // leaves the pcurve starting away from the 3D curve, as in a box cut by a sphere, keep their order instead
                // (#1541; decision 1831). OCCT leaves it, and the face is lost.
                if (concatc2d.Length() == 1 && curve is not null
                    && Tool.Surface(ShapeCasts.Face(faceSeq[resPCurves.Length() + 1])) is { } faceSurface)
                {
                    Point2D loopStart = concatc2d.Value(concatc2d.Lower()).StartPoint;
                    if (faceSurface.Value(loopStart.X, loopStart.Y).DistanceTo(curve.Value(first3d))
                        > 10.0 * Max(maxTol, global::Kerf.Engine.Foundation.Precision.Confusion()))
                    {
                        closedFlag = false;
                        Geom2dConvert2D.ConcatC1(tab_c2d,
                                               tabtolvertex,
                                               out NCollection_HArray1<int> _,
                                               out concatc2d,
                                               ref closedFlag,
                                               global::Kerf.Engine.Foundation.Precision.Confusion(),
                                               keepLoopOrder: true);
                    }
                }

                if (concatc2d.Length() > 1)
                {
                    var concat2d = new CompCurveToBSplineCurve2D(concatc2d.Value(concatc2d.Lower()));

                    for (int i = concatc2d.Lower() + 1; i <= concatc2d.Upper(); i++)
                    {
                        concat2d.Add(concatc2d.Value(i), maxTol, true);
                    }

                    concatc2d.SetValue(concatc2d.Lower(), concat2d.InternalBSplineCurve()!);
                }
                BSplineCurve2D bSplineCurve = concatc2d.Value(concatc2d.Lower());
                resPCurve = bSplineCurve;
                resFirst  = bSplineCurve.FirstParameter;
                resLast   = bSplineCurve.LastParameter;
            }
            resPCurves.Append(resPCurve);
            resFirsts.Append(resFirst);
            resLasts.Append(resLast);
        }

        var builder = new BrepBuilder();

        // Check the results for consistency
        bool   isBadRange = false;
        double range3d   = last3d - first3d;
        for (int ii = 1; ii <= resPCurves.Length(); ii++)
        {
            double range = resLasts[ii] - resFirsts[ii];
            if (Math.Abs(range3d - range) > maxTol)
            {
                isBadRange = true;
            }
        }

        if (isBadRange)
        {
            for (int ii = 1; ii <= resPCurves.Length(); ii++)
            {
                Face face     = ShapeCasts.Face(faceSeq[ii]);
                Surface? surf   = Tool.Surface(face);
                var         sas      = new SurfaceAnalysis(surf);
                var         toolProj = new ProjectCurveOnSurface();
                toolProj.Init(sas, global::Kerf.Engine.Foundation.Precision.Confusion());
                if (toolProj.InternalPerform(curve, first3d, last3d, out Curve2D? newPCurve))
                {
                    resPCurves[ii] = newPCurve!;
                }
                else
                {
                    // Reparametrize pcurve
                    var trPCurve = new TrimmedCurve2D(resPCurves[ii], resFirsts[ii], resLasts[ii]);
                    BSplineCurve2D bSplinePCurve = Owned(Geom2dConvert2D.CurveToBSplineCurve(trPCurve));
                    var knots = new NCollection_Array1<double>(bSplinePCurve.InternalKnots());
                    global::Kerf.Engine.Geometry.Splines.BSplCLib.Reparametrize(first3d, last3d, knots);
                    bSplinePCurve.SetKnots(knots);
                    resPCurves[ii] = bSplinePCurve;
                }
                resFirsts[ii] = first3d;
                resLasts[ii]  = last3d;
            }
        }

        // Reparametrize pcurves if needed
        if (!resPCurves.IsEmpty())
        {
            for (int ii = 1; ii <= resPCurves.Length(); ii++)
            {
                if (Math.Abs(first3d - resFirsts[ii]) > maxTol || Math.Abs(last3d - resLasts[ii]) > maxTol)
                {
                    var               gAcurve = new CurveAdaptor2D(resPCurves[ii]);
                    CurveKind type    = gAcurve.GetType();
                    if (type == Line)
                    {
                        Line2D lin2d   = gAcurve.Line();
                        Direction2D dir2d   = lin2d.Direction;
                        Point2D pnt2d   = gAcurve.Value(resFirsts[ii]);
                        Vector2D offset = -new Vector2D(dir2d);
                        offset *= first3d;
                        pnt2d = pnt2d.Translated(offset);
                        var newLine2d = new LineCurve2D(pnt2d, dir2d);
                        resPCurves[ii] = newLine2d;
                    }
                    else if (type == Circle)
                    {
                        Circle2D circ2d   = gAcurve.Circle();
                        double    radius   = circ2d.Radius;
                        Frame2D  position = circ2d.Frame;
                        Point2D  location = circ2d.Origin;
                        double    offset  = resFirsts[ii] - first3d;
                        position = position.Rotated(location, offset);
                        var newCircle2d = new CircleCurve2D(position, radius);
                        resPCurves[ii] = newCircle2d;
                    }
                    else // general case
                    {
                        var trPCurve = new TrimmedCurve2D(resPCurves[ii], resFirsts[ii], resLasts[ii]);
                        BSplineCurve2D bSplinePCurve = Owned(Geom2dConvert2D.CurveToBSplineCurve(trPCurve));
                        var knots = new NCollection_Array1<double>(bSplinePCurve.InternalKnots());
                        global::Kerf.Engine.Geometry.Splines.BSplCLib.Reparametrize(first3d, last3d, knots);
                        bSplinePCurve.SetKnots(knots);
                        resPCurves[ii] = bSplinePCurve;
                    }
                    resFirsts[ii] = first3d;
                    resLasts[ii]  = last3d;
                } // if ranges > aMaxTol
            } // for (int ii = 1; ii <= ResPCurves.Length(); ii++)
        }

        // Kerf (decision 2363): each curve ends where the chain's did, unless that takes the edge further from its curve
        // on the face than its tolerance and its vertices' allow
        if (isSeam)
        {
            Face    onFace = ShapeCasts.Face(faceSeq[1]);
            Curve2D own1   = EndingWhereItsChainDoes(chain, resPCurves[1], first3d, last3d, onFace, true);
            Curve2D own2   = EndingWhereItsChainDoes(chain, resPCurves[2], first3d, last3d, onFace, true);
            builder.UpdateEdge(edge, own1, own2, onFace, tolEdge);
            if (!ReferenceEquals(own1, resPCurves[1]) || !ReferenceEquals(own2, resPCurves[2]))
            {
                double worst = double.MaxValue;
                if (global::Kerf.Engine.Booleans.Tools.AlgoTools.ComputeTolerance(onFace, edge, out double off, out _)
                    && global::Kerf.Engine.Booleans.Tools.AlgoTools.ComputeTolerance(onFace, ShapeCasts.Edge(edge.Reversed()), out double off2, out _))
                {
                    worst = Max(off, off2);
                }
                if (worst > Max(tolEdge, ChainReach(chain)))
                {
                    builder.UpdateEdge(edge, resPCurves[1], resPCurves[2], onFace, tolEdge);
                }
                else if (worst > Tool.Tolerance(edge))
                {
                    builder.UpdateEdge(edge, worst);
                }
            }
        }
        else
        {
            for (int j = 1; j <= resPCurves.Length(); j++)
            {
                Face    onFace = ShapeCasts.Face(faceSeq[j]);
                Curve2D own    = EndingWhereItsChainDoes(chain, resPCurves[j], first3d, last3d, onFace, false);
                builder.UpdateEdge(edge, own, onFace, tolEdge);
                if (!ReferenceEquals(own, resPCurves[j]))
                {
                    if (!global::Kerf.Engine.Booleans.Tools.AlgoTools.ComputeTolerance(onFace, edge, out double off, out _)
                        || off > Max(tolEdge, ChainReach(chain)))
                    {
                        builder.UpdateEdge(edge, resPCurves[j], onFace, tolEdge);
                    }
                    else if (off > Tool.Tolerance(edge))
                    {
                        builder.UpdateEdge(edge, off);
                    }
                }
            }
        }
    }

    // The lesser tolerance of a chain's two end vertices: what the merged edge's own may be raised to
    private static double ChainReach(NCollection_Sequence<Shape> chain)
    {
        var sae = new EdgeAnalysis();
        return Min(Tool.Tolerance(sae.FirstVertex(ShapeCasts.Edge(chain.First()))), Tool.Tolerance(sae.LastVertex(ShapeCasts.Edge(chain.Last()))));
    }

    /// <summary>
    /// Kerf (decision 2363): the merged edge's curve on a face ends where its chain's did. The curves of the chain's
    /// edges on a face can end at other points of their vertices than the edges do in space, where a vertex is wider than
    /// the default: a Boolean brings each to where the face's other edges end, so that the face's boundary is closed in
    /// its parameters (decisions 2285 and 2289). Where the merged curve is made again from the edge's curve in space it
    /// ends where that does, and the boundary is open there inside the vertex; and lines are merged into the first of them
    /// carried on, which over a chain much longer than its first edge ends off the last. So a B-spline whose end is off
    /// the chain's by more than the default tolerance has its end pole moved there, and a line is given as the B-spline
    /// of degree one between the two ends. The caller measures what that does to the edge, and puts it back if it's too much.
    /// </summary>
    private static Curve2D EndingWhereItsChainDoes(NCollection_Sequence<Shape> chain, Curve2D merged, double first, double last, in Face face,
                                                   bool ofSeam)
    {
        if (merged is not (BSplineCurve2D or LineCurve2D) || !(last > first) || Tool.Surface(face) is not { } surface)
        {
            return merged;
        }

        var    sae       = new EdgeAnalysis();
        Edge   firstEdge = ShapeCasts.Edge(chain.First()), lastEdge = ShapeCasts.Edge(chain.Last());
        Vertex from      = sae.FirstVertex(firstEdge), to = sae.LastVertex(lastEdge);
        if (from.IsDefault || to.IsDefault || from.IsSame(to))
        {
            return merged;
        }

        Point2D mergedStart = merged.Value(first), mergedEnd = merged.Value(last);
        // A seam's edges have two curves on the face, over the same ranges the same way round; the merged one goes with
        // whichever of the chain's is on its side of the seam
        Point2D start = default, end = default;
        double  nearest = double.MaxValue;
        for (int side = 0; side < (ofSeam ? 2 : 1); ++side)
        {
            Curve2D? onFirst = Tool.CurveOnSurface(side == 1 ? ShapeCasts.Edge(firstEdge.Reversed()) : firstEdge, face, out double first1, out double last1);
            Curve2D? onLast  = Tool.CurveOnSurface(side == 1 ? ShapeCasts.Edge(lastEdge.Reversed()) : lastEdge, face, out double first2, out double last2);
            if (onFirst is null || onLast is null)
            {
                return merged;
            }

            Point2D startOn = onFirst.Value(firstEdge.Orientation == Reversed ? last1 : first1);
            Point2D endOn   = onLast.Value(lastEdge.Orientation == Reversed ? first2 : last2);
            double  away    = startOn.DistanceTo(mergedStart) + endOn.DistanceTo(mergedEnd);
            if (away < nearest)
            {
                (start, end, nearest) = (startOn, endOn, away);
            }
        }

        bool    moveStart = EndsApart(surface, mergedStart, start);
        bool    moveEnd   = EndsApart(surface, mergedEnd, end);
        if (!moveStart && !moveEnd)
        {
            return merged;
        }

        try
        {
            if (merged is not BSplineCurve2D spline)
            {
                // A line goes on at the speed and the heading of the chain's first, so it's a B-spline of degree one instead
                var poles = new NCollection_Array1<Point2D>(1, 2);
                poles.SetValue(1, moveStart ? start : mergedStart);
                poles.SetValue(2, moveEnd ? end : mergedEnd);
                var knots = new NCollection_Array1<double>(1, 2);
                knots.SetValue(1, first);
                knots.SetValue(2, last);
                var mults = new NCollection_Array1<int>(1, 2);
                mults.SetValue(1, 2);
                mults.SetValue(2, 2);
                return new BSplineCurve2D(poles, knots, mults, 1);
            }

            var own = (BSplineCurve2D)spline.Copy();
            own.Segment(first, last);
            double near = 2.0 * global::Kerf.Engine.Foundation.Precision.PConfusion();
            if (Math.Abs(own.FirstParameter - first) > near || Math.Abs(own.LastParameter - last) > near)
            {
                return merged;
            }

            if (moveStart)
            {
                own.SetPole(1, start);
            }
            if (moveEnd)
            {
                own.SetPole(own.ControlPointCount, end);
            }
            return own;
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return merged;
        }
    }

    // Two points of a surface's parameters further apart in space than the default tolerance, with the point midway between
    // them no further from either: not the two sides of a seam
    private static bool EndsApart(Surface surface, in Point2D a, in Point2D b)
    {
        Point3D pa       = surface.Value(a.X, a.Y), pb = surface.Value(b.X, b.Y);
        double  distance = pa.DistanceTo(pb);
        return distance > global::Kerf.Engine.Foundation.Precision.Confusion()
               && surface.Value(0.5 * (a.X + b.X), 0.5 * (a.Y + b.Y)).DistanceTo(pa) <= distance;
    }

    // Where a merged edge ends at one of its chain's end vertices (decision 2362): the vertex's own point, as OCCT has
    // it, unless the chain's edge ends at another point of the vertex, more than the default tolerance away, and that
    // point is nearer than the vertex's to where every other edge at the vertex ends
    private static Point3D EndOnItsEdge(Vertex vertex, Edge edge, NCollection_Sequence<Shape> chain,
                                        IndexedMap<Shape, NCollection_List<Shape>> vFmap)
    {
        Point3D own = Tool.Pnt(vertex);
        Point3D end = new EdgeCurveAdaptor(edge).Value(Tool.Parameter(vertex, edge));
        if (!(own.DistanceTo(end) > global::Kerf.Engine.Foundation.Precision.Confusion()) || !vFmap.ContainsKey(vertex))
        {
            return own;
        }

        double fromOwn = -1.0, fromEnd = -1.0;
        var    seen    = new HashSet<Shape>(ShapeHasher.Instance);
        for (var faces = new NCollection_List<Shape>.Iterator(vFmap.GetValue(vertex)); faces.More(); faces.Next())
        {
            for (var edges = new Explorer(faces.Value(), ShapeKind.Edge); edges.More(); edges.Next())
            {
                Edge other = ShapeCasts.Edge(edges.Current());
                if (!seen.Add(other) || Tool.Degenerated(other) || InChain(other, chain) || Tool.Curve(other, out _, out _) is null)
                {
                    continue;
                }

                var curve = new EdgeCurveAdaptor(other);
                for (var ends = new Explorer(other.Oriented(Forward), ShapeKind.Vertex); ends.More(); ends.Next())
                {
                    Vertex at = ShapeCasts.Vertex(ends.Current());
                    if (at.IsSame(vertex) && (at.Orientation == Forward || at.Orientation == Reversed))
                    {
                        Point3D there = curve.Value(Tool.Parameter(at, ShapeCasts.Edge(other.Oriented(Forward))));
                        fromOwn = Max(fromOwn, own.DistanceTo(there));
                        fromEnd = Max(fromEnd, end.DistanceTo(there));
                    }
                }
            }
        }
        return fromEnd >= 0.0 && fromEnd < fromOwn ? end : own;

        static bool InChain(Edge edge, NCollection_Sequence<Shape> chain)
        {
            for (int i = 1; i <= chain.Length(); ++i)
            {
                if (chain.Value(i).IsSame(edge))
                {
                    return true;
                }
            }
            return false;
        }
    }

    /// <summary>Merges a sequence of edges into one edge if possible.</summary>
    protected bool MergeSubSeq(NCollection_Sequence<Shape>                                       chain,
                               IndexedMap<Shape, NCollection_List<Shape>> vFmap,
                               ref Edge                                                          outEdge)
    {
        var sae = new EdgeAnalysis();
        var b   = new BrepBuilder();
        // union edges in chain
        int         j;
        double      fp1, lp1;
        bool        isUnionOfLinesPossible   = true;
        bool        isUnionOfCirclesPossible = true;
        Curve3D? c3d1, c3d2;
        for (j = 1; j < chain.Length(); j++)
        {
            Edge edge1 = ShapeCasts.Edge(chain.Value(j));
            Edge edge2 = ShapeCasts.Edge(chain.Value(j + 1));

            if (Tool.Degenerated(edge1) && Tool.Degenerated(edge2))
            {
                // Find the closest points in 2d
                Edge        edgeFirst    = ShapeCasts.Edge(chain.First());
                Edge        edgeLast     = ShapeCasts.Edge(chain.Last());
                var                commonFace   = new Face();
                double             minSqDist    = 0.0;
                Orientation orOfE1OnFace = Forward, orOfE2OnFace = Forward;
                int                indOnE1      = 0, indOnE2 = 0;
                Span<Point2D>     pointsOnEdge1 = [new Point2D(), new Point2D()];
                Span<Point2D>     pointsOnEdge2 = [new Point2D(), new Point2D()];
                if (!FindClosestPoints(edgeFirst,
                                       edgeLast,
                                       vFmap,
                                       ref commonFace,
                                       ref minSqDist,
                                       ref orOfE1OnFace,
                                       ref orOfE2OnFace,
                                       ref indOnE1,
                                       ref indOnE2,
                                       pointsOnEdge1,
                                       pointsOnEdge2))
                {
                    return false;
                }

                // Two pole edges with a seam between them don't touch on the surface: merging them, as OCCT 8.0.1 does,
                // gives one that crosses the face the wrong way (decision 1816)
                double aTouching = global::Kerf.Engine.Foundation.Precision.Confusion();
                if (minSqDist > aTouching * aTouching)
                {
                    return false;
                }

                // Define indices corresponding to extremities of future edge
                indOnE1 = 1 - indOnE1;
                indOnE2 = 1 - indOnE2;

                // Construct new degenerated edge
                Point2D startPoint = pointsOnEdge1[indOnE1];
                Point2D endPoint   = pointsOnEdge2[indOnE2];
                if ((orOfE1OnFace == Forward && indOnE1 == 1)
                    || (orOfE1OnFace == Reversed && indOnE1 == 0))
                {
                    Point2D tmp = startPoint;
                    startPoint = endPoint;
                    endPoint   = tmp;
                }

                LineCurve2D line = new MakeLine2d(startPoint, endPoint).Value();

                Vertex vertex     = Exploration.FirstVertex(edgeFirst);
                Vertex startVertex = vertex, endVertex = vertex;
                startVertex.Orient(Forward);
                endVertex.Orient(Reversed);

                var newEdge = new Edge();
                b.MakeEdge(ref newEdge);
                b.UpdateEdge(newEdge, line, commonFace, global::Kerf.Engine.Foundation.Precision.Confusion());
                b.Range(newEdge, 0.0, startPoint.DistanceTo(endPoint));
                b.Add(newEdge, startVertex);
                b.Add(newEdge, endVertex);
                b.Degenerated(newEdge, true);
                // The new edge runs as the first did on the face taken forward. The chain holds that edge as the shape
                // does, so on a reversed face OCCT 8.0.1's goes the other way round the wire (decision 1816).
                if (edgeFirst.Orientation != orOfE1OnFace)
                {
                    newEdge.Reverse();
                }

                outEdge = newEdge;
                return true;
            }

            c3d1 = Tool.Curve(edge1, out fp1, out lp1);
            c3d2 = Tool.Curve(edge2, out _, out _);

            var    bAcurve1 = new EdgeCurveAdaptor(edge1);
            var    bAcurve2 = new EdgeCurveAdaptor(edge2);
            Direction3D aDir1 = new(), aDir2 = new();

            if (c3d1 is null || c3d2 is null)
            {
                return false;
            }

            if (c3d1 is TrimmedCurve3D tc1)
            {
                c3d1 = tc1.BasisCurve;
            }
            if (c3d2 is TrimmedCurve3D tc2)
            {
                c3d2 = tc2.BasisCurve;
            }
            if (IsLinear(bAcurve1, ref aDir1) && IsLinear(bAcurve2, ref aDir2))
            {
                if (!aDir1.IsParallel(aDir2, _angTol))
                {
                    isUnionOfLinesPossible = false;
                }
            }
            else
            {
                isUnionOfLinesPossible = false;
            }
            if (c3d1 is CircleCurve3D c1 && c3d2 is CircleCurve3D c2)
            {
                Point3D p01 = c1.Origin;
                Point3D p02 = c2.Origin;
                if (p01.DistanceTo(p02) > global::Kerf.Engine.Foundation.Precision.Confusion())
                {
                    isUnionOfCirclesPossible = false;
                }
            }
            else
            {
                isUnionOfCirclesPossible = false;
            }
        }
        if (isUnionOfLinesPossible && isUnionOfCirclesPossible)
        {
            return false;
        }

        // union of lines is possible
        if (isUnionOfLinesPossible)
        {
            var v = new Vertex[2];
            v[0] = sae.FirstVertex(ShapeCasts.Edge(chain.First()));
            // Kerf (decision 2362): from where the chain's first edge starts to where its last one ends, as for circles below,
            // where the other edges at those vertices end there
            Point3D pv1 = EndOnItsEdge(v[0], ShapeCasts.Edge(chain.First()), chain, vFmap);
            v[1] = sae.LastVertex(ShapeCasts.Edge(chain.Last()));
            Point3D pv2 = EndOnItsEdge(v[1], ShapeCasts.Edge(chain.Last()), chain, vFmap);
            var    vec = new Vector3D(pv1, pv2);
            if (_safeInputMode)
            {
                for (int k = 0; k < 2; k++)
                {
                    if (!_context.IsRecorded(v[k]))
                    {
                        Vertex vcopy = ShapeCasts.Vertex(v[k].EmptyCopied());
                        _context.Replace(v[k], vcopy);
                        v[k] = vcopy;
                    }
                    else
                    {
                        v[k] = ShapeCasts.Vertex(_context.InternalApply(v[k]));
                    }
                }
            }
            var    l    = new LineCurve3D(new Axis3D(pv1, new Direction3D(vec)));
            double dist = pv1.DistanceTo(pv2);
            var    tc   = new TrimmedCurve3D(l, 0.0, dist);
            var    e    = new Edge();
            b.MakeEdge(ref e, tc, global::Kerf.Engine.Foundation.Precision.Confusion());
            b.Add(e, v[0]);
            b.Add(e, v[1]);
            b.UpdateVertex(v[0], 0.0, e, 0.0);
            b.UpdateVertex(v[1], dist, e, 0.0);
            UnionPCurves(chain, ref e);
            outEdge = e;
            return true;
        }

        if (isUnionOfCirclesPossible)
        {
            Edge fe  = ShapeCasts.Edge(chain.First());
            Curve3D  c3d = Tool.Curve(fe, out _, out _)!;

            if (c3d is TrimmedCurve3D tc)
            {
                c3d = tc.BasisCurve;
            }
            var cir = (CircleCurve3D)c3d;

            var v = new Vertex[2];
            v[0] = sae.FirstVertex(fe);
            v[1] = sae.LastVertex(ShapeCasts.Edge(chain.Last()));
            bool isClosed = v[0].IsSame(v[1]);
            if (!isClosed)
            {
                // additionally check the points for equality to make a final decision about closedness of the
                // result curve
                Point3D p0  = Tool.Pnt(v[0]);
                Point3D p1  = Tool.Pnt(v[1]);
                double tol = Max(Tool.Tolerance(v[0]), Tool.Tolerance(v[1]));
                if (p0.DistanceSquaredTo(p1) < tol * tol)
                {
                    isClosed = true;
                    v[1]     = v[0];
                    v[1].Reverse();
                }
            }
            var e = new Edge();
            if (isClosed)
            {
                // closed chain
                var          adef = new EdgeCurveAdaptor(fe);
                CircleCurve3D  cir1;
                double       fp, lp;
                if (fe.Orientation == Forward)
                {
                    fp = adef.FirstParameter();
                    lp = adef.LastParameter();
                }
                else
                {
                    fp = adef.LastParameter();
                    lp = adef.FirstParameter();
                }
                if (Math.Abs(fp) < global::Kerf.Engine.Foundation.Precision.PConfusion())
                {
                    b.MakeEdge(ref e, cir, global::Kerf.Engine.Foundation.Precision.Confusion());
                    b.Add(e, v[0]);
                    b.Add(e, v[1]);
                    e.Orient(fe.Orientation);
                }
                else
                {
                    var mc1 = new MakeCircle(adef.Value(fp), adef.Value((fp + lp) * 0.5), adef.Value(lp));
                    if (mc1.IsDone)
                    {
                        cir1 = mc1.Value();
                    }
                    else
                    {
                        return false;
                    }
                    b.MakeEdge(ref e, cir1, global::Kerf.Engine.Foundation.Precision.Confusion());
                    b.Add(e, v[0]);
                    b.Add(e, v[1]);
                }
            }
            else // open chain
            {
                double        paramFirst     = Tool.Parameter(v[0], fe);
                Vertex vertexLastOnFE = sae.LastVertex(fe);
                double        paramLast      = Tool.Parameter(vertexLastOnFE, fe);

                // Kerf (decision 2362): the merged circle runs from where the chain's first edge starts to where its last
                // one ends, where that is nearer than the vertices' own points to where the other edges at those vertices
                // end. A vertex wider than the default can have its edges end at another point of it, as a Boolean leaves
                // one grown over a crossing (decision 2289); OCCT's edge then ends at the vertex's point, and a face it
                // bounds, which was closed in its parameters, is open there inside the vertex
                Point3D pointFirst       = EndOnItsEdge(v[0], fe, chain, vFmap);
                Point3D pointLastInChain = EndOnItsEdge(v[1], ShapeCasts.Edge(chain.Last()), chain, vFmap);

                if (_safeInputMode)
                {
                    for (int k = 0; k < 2; k++)
                    {
                        if (!_context.IsRecorded(v[k]))
                        {
                            Vertex vcopy = ShapeCasts.Vertex(v[k].EmptyCopied());
                            _context.Replace(v[k], vcopy);
                            v[k] = vcopy;
                        }
                        else
                        {
                            v[k] = ShapeCasts.Vertex(_context.InternalApply(v[k]));
                        }
                    }
                }

                while (Math.Abs(paramLast - paramFirst) > 7 * M_PI / 8)
                {
                    // Kerf: past about 2.4e16 the halving stops moving, as the spacing of doubles there is wider than the
                    // bound (decision 1945)
                    paramLast = global::Kerf.Engine.Foundation.StepLimit.Moved(paramLast, (paramFirst + paramLast) / 2);
                }
                var    bAcurveFE        = new EdgeCurveAdaptor(fe);
                Point3D pointLast        = bAcurveFE.Value(paramLast);
                Point3D origin           = cir.Circle.Origin;
                var    dir1             = new Direction3D(new Vector3D(origin, pointFirst));
                var    dir2             = new Direction3D(new Vector3D(origin, pointLast));
                Direction3D vdir             = dir1.Cross(dir2);
                var    ax2            = new Frame3D(origin, vdir, dir1);
                var    newCircle       = new CircleCurve3D(ax2, cir.Radius);
                var    dirLastInChain   = new Direction3D(new Vector3D(origin, pointLastInChain));
                double lpar             = dir1.SignedAngleRadiansTo(dirLastInChain, vdir);
                if (lpar < 0.0)
                {
                    lpar += 2 * M_PI;
                }

                var tc1 = new TrimmedCurve3D(newCircle, 0.0, lpar);
                b.MakeEdge(ref e, tc1, global::Kerf.Engine.Foundation.Precision.Confusion());
                b.Add(e, v[0]);
                b.Add(e, v[1]);
                b.UpdateVertex(v[0], 0.0, e, 0.0);
                b.UpdateVertex(v[1], lpar, e, 0.0);
            }
            UnionPCurves(chain, ref e);
            outEdge = e;
            return true;
        }
        if (chain.Length() > 1 && _concatBSplines)
        {
            // second step: union edges with various curves
            // skl for bug 0020052 from Mantis: perform such unions
            // only if curves are bspline or bezier

            Vertex vf        = sae.FirstVertex(ShapeCasts.Edge(chain.First()));
            Vertex vl        = sae.LastVertex(ShapeCasts.Edge(chain.Last()));
            bool          needUnion = true;
            for (j = 1; j <= chain.Length(); j++)
            {
                Edge edge = ShapeCasts.Edge(chain.Value(j));
                Curve3D? c3d  = Tool.Curve(edge, out _, out fp1, out lp1);
                if (c3d is null)
                {
                    continue;
                }
                if (c3d is TrimmedCurve3D tc)
                {
                    c3d = tc.BasisCurve;
                }
                if (c3d is BSplineCurve3D || c3d is BezierCurve3D)
                {
                    continue;
                }
                needUnion = false;
                break;
            }
            if (needUnion)
            {
                // Kerf (decision 3453): the chain's end vertices' tolerances before OCCT's glue and SameParameter raise
                // them, given back if the chain is glued exactly
                double vfTolerance = Tool.Tolerance(vf), vlTolerance = Tool.Tolerance(vl);
                outEdge = GlueEdgesWith3DCurves(chain, vf, vl);
                // Kerf (decision 3364): the glued edge takes its curves on its faces from its chain's, joined as a chain of
                // lines or arcs is (UnionPCurves) and made to run with its new curve in space (SameParameter), where they come
                // within the chain's tolerance of it; else it is left to the face fix as OCCT leaves it
                outEdge = WithChainsCurvesOnFaces(chain, outEdge, vf, vl, vfTolerance, vlTolerance);
                _gluedEdges.Add(outEdge);
                return true;
            }
        }
        return false;
    }

    // Checks if merging of two edges is possible
    private static bool IsMergingPossible(in Edge                                                         edge1,
                                          in Edge                                                         edge2,
                                          double                                                                 angTol,
                                          double                                                                 linTol,
                                          HashSet<Shape>                                          avoidEdgeVrt,
                                          bool                                                                   lineDirectionOk,
                                          in Point3D                                                              firstPoint,
                                          in Vector3D                                                              directionVec,
                                          IndexedMap<Shape, NCollection_List<Shape>> vFmap)
    {
        bool isDegE1 = Tool.Degenerated(edge1);
        bool isDegE2 = Tool.Degenerated(edge2);

        if (isDegE1 && isDegE2)
        {
            // Find connstion point in 2d
            var                commonFace    = new Face();
            double             minSqDist     = 0.0;
            Orientation orOfE1OnFace  = Forward, orOfE2OnFace = Forward;
            int                indOnE1       = 0, indOnE2 = 0;
            Span<Point2D>     pointsOnEdge1 = [new Point2D(), new Point2D()];
            Span<Point2D>     pointsOnEdge2 = [new Point2D(), new Point2D()];
            if (!FindClosestPoints(edge1,
                                   edge2,
                                   vFmap,
                                   ref commonFace,
                                   ref minSqDist,
                                   ref orOfE1OnFace,
                                   ref orOfE2OnFace,
                                   ref indOnE1,
                                   ref indOnE2,
                                   pointsOnEdge1,
                                   pointsOnEdge2))
            {
                return false;
            }

            if (minSqDist <= global::Kerf.Engine.Foundation.Precision.SquareConfusion())
            {
                return true;
            }

            return false;
        }
        else if (isDegE1 || isDegE2)
        {
            return false;
        }

        Vertex cv = Exploration.LastVertex(edge1, true);
        if (cv.IsDefault || avoidEdgeVrt.Contains(cv))
        {
            return false;
        }

        var ade1 = new EdgeCurveAdaptor(edge1);
        var ade2 = new EdgeCurveAdaptor(edge2);

        CurveKind t1 = ade1.GetType();
        CurveKind t2 = ade2.GetType();

        if (t1 == Circle && t2 == Circle)
        {
            if (ade1.Circle().Origin.DistanceTo(ade2.Circle().Origin) > global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                return false;
            }
        }

        Direction3D dir1 = new(), dir2 = new();
        if (!(IsLinear(ade1, ref dir1) && IsLinear(ade2, ref dir2))
            && ((t1 != BezierCurve && t1 != BSplineCurve)
                || (t2 != BezierCurve && t2 != BSplineCurve))
            && t1 != t2)
        {
            return false;
        }

        Vector3D diff1, diff2;
        Point3D p1, p2;
        if (edge1.Orientation == Forward)
        {
            ade1.D1(ade1.LastParameter(), out p1, out diff1);
        }
        else
        {
            ade1.D1(ade1.FirstParameter(), out p1, out diff1);
            diff1 = -diff1;
        }

        if (edge2.Orientation == Forward)
        {
            ade2.D1(ade2.FirstParameter(), out p2, out diff2);
        }
        else
        {
            ade2.D1(ade2.LastParameter(), out p2, out diff2);
            diff2 = -diff2;
        }

        // Not OCCT (decision 1652): a tangent of zero length, as a B-spline's with its end poles repeated, has no angle to
        // compare. OCCT's Angle raises here and ends the whole unification; the edges are simply left as they are
        if (diff1.Magnitude <= Constants.Resolution() || diff2.Magnitude <= Constants.Resolution())
        {
            return false;
        }

        if (diff1.AngleRadiansTo(diff2) > angTol)
        {
            return false;
        }

        if ((t1 == BSplineCurve || t1 == BezierCurve) && (t2 == BSplineCurve || t2 == BezierCurve)
            && HidesCorner(ade1, edge1.Orientation == Forward, ade2, edge2.Orientation == Forward))
        {
            return false;
        }

        if (lineDirectionOk && t2 == Line)
        {
            // Check that the accumulated deflection does not exceed the linear tolerance
            double last = (edge2.Orientation == Forward) ? ade2.LastParameter() : ade2.FirstParameter();
            var    curV = new Vector3D(firstPoint, ade2.Value(last));
            double dd   = directionVec.CrossMagnitudeSquared(curV);
            if (dd > linTol * linTol)
            {
                return false;
            }

            // Check that the accumulated angle does not exceed the angular tolerance.
            // For symmetry, check the angle between vectors of:
            // - first edge and resulting curve, and
            // - the last edge and resulting curve.
            if (directionVec.AngleRadiansTo(curV) > angTol || diff2.AngleRadiansTo(curV) > angTol)
            {
                return false;
            }
        }

        return true;
    }

    // Whether two fitted curves that agree at their shared end turn sharply just behind it. A fit rounds a corner far smaller than
    // its own spans, so the tangents at the very ends can agree by chance where the curves meet at any angle: equal cylinders nearly
    // crossing turn within sqrt(2 R d), a few millionths. One spline over such a corner runs at very different speeds either side,
    // which no projection by parameter follows (decision 1922). So compare where each curve is a little way back from the end.
    private static bool HidesCorner(EdgeCurveAdaptor ade1, bool forward1, EdgeCurveAdaptor ade2, bool forward2)
    {
        const double theShareOfRange = 0.01, theSharpest = 0.1;
        double first1 = ade1.FirstParameter(), last1 = ade1.LastParameter();
        double first2 = ade2.FirstParameter(), last2 = ade2.LastParameter();
        Point3D end1 = ade1.Value(forward1 ? last1 : first1), back1 = ade1.Value(forward1 ? last1 - theShareOfRange * (last1 - first1) : first1 + theShareOfRange * (last1 - first1));
        Point3D end2 = ade2.Value(forward2 ? first2 : last2), on2 = ade2.Value(forward2 ? first2 + theShareOfRange * (last2 - first2) : last2 - theShareOfRange * (last2 - first2));
        var chord1 = new Vector3D(back1, end1);
        var chord2 = new Vector3D(end2, on2);
        return chord1.Magnitude > Constants.Resolution() && chord2.Magnitude > Constants.Resolution() && chord1.AngleRadiansTo(chord2) > theSharpest;
    }

    private static bool GetLineEdgePoints(in Edge inpEdge, ref Point3D firstPoint, ref Vector3D directionVec)
    {
        Curve3D? cur = Tool.Curve(inpEdge, out double f, out double l);
        if (cur is null)
        {
            return false;
        }

        if (cur is TrimmedCurve3D tc)
        {
            cur = tc.BasisCurve;
        }

        if (cur.GetType() != typeof(LineCurve3D))
        {
            return false;
        }

        if (inpEdge.Orientation == Reversed)
        {
            double tmp = f;
            f = l;
            l = tmp;
        }
        firstPoint = cur.Value(f);
        Point3D lp = cur.Value(l);
        directionVec = new Vector3D(lp.XYZ().Subtracted(firstPoint.XYZ()));
        directionVec = directionVec.Normalized();
        return true;
    }

    // Generates sub-sequences of edges from sequence of edges. Edges from each subsequences can be merged into the
    // one edge.
    private static void GenerateSubSeq(NCollection_Sequence<Shape>                                       anInpEdgeSeq,
                                       NCollection_Sequence<SubSequenceOfEdges>                                 seqOfSubSeqOfEdges,
                                       bool                                                                     isClosed,
                                       double                                                                   angTol,
                                       double                                                                   linTol,
                                       HashSet<Shape>                                            avoidEdgeVrt,
                                       IndexedMap<Shape, NCollection_List<Shape>> vFmap)
    {
        bool        isOk;
        Edge edge1, edge2;

        var         SubSeq  = new SubSequenceOfEdges();
        Edge refEdge = ShapeCasts.Edge(anInpEdgeSeq[1]);
        SubSeq.SeqsEdges.Append(refEdge);
        seqOfSubSeqOfEdges.Append(SubSeq);

        var  firstPoint       = new Point3D();
        var  directionVec     = new Vector3D();
        bool isLineDirectionOk = GetLineEdgePoints(refEdge, ref firstPoint, ref directionVec);

        for (int i = 1; i < anInpEdgeSeq.Length(); i++)
        {
            edge1 = ShapeCasts.Edge(anInpEdgeSeq[i]);
            edge2 = ShapeCasts.Edge(anInpEdgeSeq[i + 1]);
            isOk  = IsMergingPossible(edge1,
                                     edge2,
                                     angTol,
                                     linTol,
                                     avoidEdgeVrt,
                                     isLineDirectionOk,
                                     firstPoint,
                                     directionVec,
                                     vFmap);
            if (!isOk)
            {
                var subSeq = new SubSequenceOfEdges();
                subSeq.SeqsEdges.Append(edge2);
                seqOfSubSeqOfEdges.Append(subSeq);
                isLineDirectionOk = GetLineEdgePoints(edge2, ref firstPoint, ref directionVec);
            }
            else
            {
                seqOfSubSeqOfEdges.ChangeLast().SeqsEdges.Append(edge2);
            }
        }
        // check first and last chain segments
        if (isClosed && seqOfSubSeqOfEdges.Length() > 1)
        {
            edge1 = ShapeCasts.Edge(anInpEdgeSeq.Last());
            edge2 = ShapeCasts.Edge(anInpEdgeSeq.First());
            if (IsMergingPossible(edge1,
                                  edge2,
                                  angTol,
                                  linTol,
                                  avoidEdgeVrt,
                                  false,
                                  firstPoint,
                                  directionVec,
                                  vFmap))
            {
                seqOfSubSeqOfEdges.ChangeLast().SeqsEdges.Append(seqOfSubSeqOfEdges.ChangeFirst().SeqsEdges);
                seqOfSubSeqOfEdges.Remove(1);
            }
        }
    }

    /// <summary>Splits the sequence of edges into the sequence of chains.</summary>
    protected bool MergeEdges(NCollection_Sequence<Shape>                                       seqEdges,
                              IndexedMap<Shape, NCollection_List<Shape>> vFmap,
                              NCollection_Sequence<SubSequenceOfEdges>                                 seqOfSubSeqOfEdges,
                              HashSet<Shape>                                            nonMergVrt)
    {
        var mapVE          = new IndexedMap<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);
        int j;
        var verticesToAvoid = new HashSet<Shape>(ShapeHasher.Instance);
        int nbE            = seqEdges.Length();
        for (j = 1; j <= nbE; j++)
        {
            Edge anEdge = ShapeCasts.Edge(seqEdges[j]);
            // fill in the map V-E
            for (var it = new Iterator(anEdge.Oriented(Forward)); it.More(); it.Next())
            {
                Shape aV = it.Value();
                if (aV.Orientation == Forward || aV.Orientation == Reversed)
                {
                    if (!mapVE.ContainsKey(aV))
                    {
                        mapVE.Add(aV, new NCollection_List<Shape>());
                    }
                    mapVE.GetValue(aV).Append(anEdge);
                }
            }
        }
        NCollection_MapAlgo.Unite(verticesToAvoid, nonMergVrt);

        // do loop while there are unused edges
        var usedEdges = new HashSet<Shape>(ShapeHasher.Instance);

        for (int iE = 1; iE <= nbE; ++iE)
        {
            Edge edge = ShapeCasts.Edge(seqEdges[iE]);
            if (!usedEdges.Add(edge))
            {
                continue;
            }

            // make chain for unite
            var chain = new NCollection_Sequence<Shape>();
            chain.Append(edge);
            var v = new Vertex[2];
            Exploration.Vertices(edge, out v[0], out v[1], true);

            // connect more edges to the chain in both directions
            for (j = 0; j < 2; j++)
            {
                bool isAdded = true;
                while (isAdded)
                {
                    isAdded = false;
                    if (v[j].IsDefault)
                    {
                        break;
                    }
                    NCollection_List<Shape> le = mapVE.GetValue(v[j]);
                    for (var itL = new NCollection_List<Shape>.Iterator(le); itL.More(); itL.Next())
                    {
                        edge = ShapeCasts.Edge(itL.Value());
                        if (!usedEdges.Contains(edge))
                        {
                            var v2 = new Vertex[2];
                            Exploration.Vertices(edge, out v2[0], out v2[1], true);
                            // the neighboring edge must have V[j] reversed and located on the opposite end
                            if (v2[1 - j].IsSameAndOriented(v[j].Reversed()))
                            {
                                if (j == 0)
                                {
                                    chain.Prepend(edge);
                                }
                                else
                                {
                                    chain.Append(edge);
                                }
                                usedEdges.Add(edge);
                                v[j]    = v2[j];
                                isAdded = true;
                                break;
                            }
                        }
                    }
                }
            }

            if (chain.Length() < 2)
            {
                continue;
            }

            bool isClosed = false;
            if (v[0].IsSame(v[1]))
            {
                isClosed = true;
            }

            // split chain by vertices at which merging is not possible
            var oneSeq = new NCollection_Sequence<SubSequenceOfEdges>();
            GenerateSubSeq(chain, oneSeq, isClosed, _angTol, _linTol, verticesToAvoid, vFmap);

            // put sub-chains in the result
            seqOfSubSeqOfEdges.Append(oneSeq);
        }

        for (int i = 1; i <= seqOfSubSeqOfEdges.Length(); i++)
        {
            var ue = new Edge();
            if (seqOfSubSeqOfEdges[i].SeqsEdges.Length() < 2)
            {
                continue;
            }
            Kerf.Cancellation.ThrowIfRequested();
            if (MergeSubSeq(seqOfSubSeqOfEdges[i].SeqsEdges, vFmap, ref ue))
            {
                seqOfSubSeqOfEdges[i].UnionEdges = ue;
            }
        }
        return true;
    }

    /// <summary>Tries to unify the sequence of edges with the set of another edges which lies on the same geometry.</summary>
    protected bool MergeSeq(NCollection_Sequence<Shape>                                       seqEdges,
                            IndexedMap<Shape, NCollection_List<Shape>> vFmap,
                            HashSet<Shape>                                            nonMergVert)
    {
        var seqOfSubsSeqOfEdges = new NCollection_Sequence<SubSequenceOfEdges>();
        if (MergeEdges(seqEdges, vFmap, seqOfSubsSeqOfEdges, nonMergVert))
        {
            for (int i = 1; i <= seqOfSubsSeqOfEdges.Length(); i++)
            {
                if (seqOfSubsSeqOfEdges[i].UnionEdges.IsDefault)
                {
                    continue;
                }

                _context.Merge(seqOfSubsSeqOfEdges[i].SeqsEdges, seqOfSubsSeqOfEdges[i].UnionEdges);
            }
            return true;
        }
        return false;
    }
}
