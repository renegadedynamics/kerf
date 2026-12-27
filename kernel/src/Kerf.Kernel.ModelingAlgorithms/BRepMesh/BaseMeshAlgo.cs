// Port of: src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_BaseMeshAlgo.hxx
// Port of: src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_BaseMeshAlgo.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2016-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Model;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Meshing;

/// <summary>
/// The base of the face meshing algorithms: registers the boundary of a discrete face in a Delaunay data structure,
/// lets a subclass generate the mesh, and stores the result in the face as its triangulation.
/// </summary>
/// <remarks>
/// <para>
/// A working object (decision 21), used for one face at a time. The structure, the 3D nodes and the map of used nodes
/// live only during <see cref="Perform"/>.
/// </para>
/// <para>
/// The triangulation's triangles are in the order of the structure's <c>ElementsOfDomain()</c>, which iterates as
/// OCCT's packed map does; the triangulation is attached to the face through BRepMesh_ShapeTool's non-freezing attach
/// (decision 488). A failure (<see cref="ModelAlgo.IsCaughtFailure"/>) leaves the face without a mesh, as
/// OCCT's <c>catch (Standard_Failure)</c>.
/// </para>
/// </remarks>
internal abstract class BaseMeshAlgo : MeshAlgo
{
    private FaceModel? _dFace;
    private ToolParameters _parameters = new();
    private DataStructureOfDelaun? _structure;
    private List<Point3D>? _nodesMap;
    private Dictionary<int, int>? _usedNodes;
    // Kerf: the deflection the face's mesh is measured against once made: the one asked, not raised by the edges' tolerances
    // (decision 84401)
    private double _limit;
    // Kerf: the mesh first made of a face whose deflection its edges' tolerances raise, while it's made again to the one asked
    private Triangulation? _first;
    // Kerf: its measure, only until a point of it was found past the deflection asked: it strays by that at least
    private MeshMeasure _firstMeasure;
    // Kerf: its whole measure, where that was needed
    private MeshMeasure? _firstWhole;

    /// <summary>An algorithm.</summary>
    protected BaseMeshAlgo()
    {
    }

    /// <summary>Meshes the face.</summary>
    public override void Perform(FaceModel dFace,
                                 in ToolParameters parameters,
                                 ProgressRange range)
    {
        // Kerf: an edge found the face's surface out of all proportion to it, as a surface damaged to 1e300 is: refused at
        // once, as a face out of proportion to its mesh is, before its nodes are made (decision 2060)
        if (dFace.EdgesOffSurface)
        {
            dFace.SetStatus(StatusModel.Failure);
            parameters.Budget?.RefuseFace();
            return;
        }

        Broke = false;
        try
        {
            _dFace = dFace;
            _checker = ToAsked ? _checker : null;
            _parameters = parameters;
            _limit = Deflection.AskedLimit(dFace, parameters);
            _made = !ToAsked && dFace.RaisedDeflection > 0 ? dFace.RaisedDeflection : dFace.GetDeflection();
            _raised = _made > _limit * (1 + 1e-9);
            _structure = new DataStructureOfDelaun(storage: MeshWorkStorage.Rent()) { InProportion = true, Work = parameters.Work };
            if (parameters.Budget is { } budget)
            {
                _structure.MaxCircleEntries = budget.MaxCircleEntries;
            }

            _nodesMap = new List<Point3D>();
            _usedNodes = new Dictionary<int, int>();

            if (InitDataStructure())
            {
                if (!range.More())
                {
                    return;
                }
                GenerateMesh(range);
                CommitSurfaceTriangulation();
            }
        }
        catch (MeshFaceRefusedException)
        {
            // Kerf: the face, not the mesh, fails, and a public mesh says so (decision 1942); one being made again keeps its first
            if (!ToAsked)
            {
                dFace.SetStatus(StatusModel.Failure);
                parameters.Budget?.RefuseFace();
            }
        }
        catch (Exception exception) when (ModelAlgo.IsCaughtFailure(exception))
        {
            Broke = true;
        }
        catch (InsufficientMemoryException) when (parameters.Budget is not null)
        {
            parameters.Budget.Refuse();
        }

        if (_structure is not null)
        {
            _structure.HandOnWork();
        }

        _dFace = null; // Do not hold link to face.
        _structure?.ReleaseStorage();
        _structure = null;
        _nodesMap = null;
        _usedNodes = null;

        if (_first is { } first && !ToAsked)
        {
            MakeAgain(dFace, parameters, first);
        }
    }

    /// <summary>
    /// Kerf: whether the face is being made again to the deflection asked, its first mesh having strayed at the one its edges'
    /// tolerances raise (decision 84401): an edge's node is then taken where the surface is at its parameters by a control
    /// that measures the triangles, as no node added brings a triangle nearer than its edge.
    /// </summary>
    protected bool ToAsked { get; private set; }

    /// <summary>Kerf: whether the last meshing was broken off by a failure, which leaves the face without a mesh.</summary>
    protected bool Broke { get; private set; }

    // Kerf: whether the face's deflection is raised over the one asked
    private bool _raised;

    // Kerf: the deflection the face is being made to, as its edges' tolerances have it: not the face's deflection, in which a
    // control's last pass puts its own furthest distance, and with which a second try is made
    private double _made;

    // Kerf: makes the face's mesh again to the deflection asked, and keeps the first where that can't be made (as past the
    // budget) or is no nearer
    private void MakeAgain(FaceModel dFace, in ToolParameters parameters, Triangulation first)
    {
        MeshMeasure measure = _firstMeasure;
        double raised = _made;
        double last = dFace.GetDeflection();
        dFace.SetDeflection(measure.Limit);
        ToAsked = true;
        try
        {
            Perform(dFace, parameters, new ProgressRange());
        }
        catch (MeshTooLargeException)
        {
        }
        finally
        {
            ToAsked = false;
            _first = null;
        }

        MeshMeasure? whole = _firstWhole;
        _firstWhole = null;

        if (ReferenceEquals(dFace.MadeTriangulation, first))
        {
            dFace.SetDeflection(last);
            dFace.SetMeasured((whole ?? Whole(dFace.GetSurface(), first, measure)) with { Raised = raised });
            dFace.UnsetStatus(StatusModel.Failure);
        }
    }

    // Kerf: the whole measure of a face's first mesh, which was measured only until a point of it strayed
    private MeshMeasure Whole(FaceSurfaceAdaptor surface, Triangulation first, in MeshMeasure part) =>
        MeshDeviation.Of(surface, first, part.Limit, _checker ?? new MeshDeviation.Checker(surface), out _) with { Edges = part.Edges };

    /// <summary>The discrete face.</summary>
    protected FaceModel GetDFace() => _dFace!;

    /// <summary>The meshing parameters.</summary>
    protected ToolParameters GetParameters() => _parameters;

    /// <summary>The mesh structure.</summary>
    protected DataStructureOfDelaun GetStructure() => _structure!;

    /// <summary>The 3D nodes, indexed by the structure's nodes' <c>Location3d</c>.</summary>
    protected List<Point3D> GetNodesMap() => _nodesMap!;

    /// <summary>
    /// Registers the point in the 3D nodes and adds the 2D point to the mesh structure; returns the node's index in
    /// the structure.
    /// </summary>
    protected virtual int RegisterNode(in Point3D point,
                                       in Point2D point2d,
                                       DegreeOfFreedom movability,
                                       bool isForceAdd)
    {
        int nodeIndex =
            AddNodeToStructure(point2d, _nodesMap!.Count, movability, isForceAdd);

        if (nodeIndex > _nodesMap.Count)
        {
            _nodesMap.Add(point);
            // Pre-bind frontier and fixed nodes with identity mapping so that
            // pcurve indices (set in initDataStructure as raw structure indices)
            // remain valid as compact Poly_Triangulation indices. Free (internal)
            // nodes are NOT pre-bound: they enter myUsedNodes only via
            // collectTriangles() when actually referenced by a triangle, which
            // prevents unreferenced internal nodes from appearing as free nodes.
            if (movability != DegreeOfFreedom.Free)
            {
                _usedNodes![nodeIndex] = nodeIndex;
            }
        }

        return nodeIndex;
    }

    /// <summary>Adds the 2D point to the mesh structure; returns the node's index in the structure.</summary>
    protected virtual int AddNodeToStructure(in Point2D point,
                                             int location3d,
                                             DegreeOfFreedom movability,
                                             bool isForceAdd)
    {
        MeshVertex node = new(point.XY(), location3d, movability);
        return _structure!.AddNode(node, isForceAdd);
    }

    /// <summary>The 2D point of the vertex.</summary>
    protected virtual Point2D GetNodePoint2d(in MeshVertex vertex) => new(vertex.Coord());

    /// <summary>Initializes the data structure from the model's data: the wires' nodes and links.</summary>
    protected virtual bool InitDataStructure()
    {
        FaceModel dFace = _dFace!;
        for (int wireIt = 0; wireIt < dFace.WiresNb(); ++wireIt)
        {
            WireModel dWire = dFace.GetWire(wireIt);
            if (dWire.IsSet(StatusModel.SelfIntersectingWire))
            {
                // TODO: here we can add points of self-intersecting wire as fixed points
                // in order to keep consistency of nodes with adjacent faces.
                continue;
            }

            for (int edgeIt = 0; edgeIt < dWire.EdgesNb(); ++edgeIt)
            {
                EdgeModel dEdge = dWire.GetEdge(edgeIt);
                CurveModel curve = dEdge.GetCurve();
                // A wire defines one topological occurrence of an edge. Registering every
                // pcurve attached to its face would create duplicate constraints at a periodic seam.
                PCurveModel pCurve = dEdge.GetPCurve(dFace, dWire.GetEdgeOrientation(edgeIt));
                Orientation ori = FixSeamEdgeOrientation(dEdge, pCurve);

                int prevNodeIndex = -1;
                int lastPoint = pCurve.ParametersNb() - 1;
                for (int pointIndex = 0; pointIndex <= lastPoint; ++pointIndex)
                {
                    int nodeIndex = RegisterNode(curve.GetPoint(pointIndex),
                                                  pCurve.GetPoint(pointIndex),
                                                  DegreeOfFreedom.Frontier,
                                                  false);

                    pCurve.GetIndex(pointIndex) = nodeIndex;

                    if (prevNodeIndex != -1 && prevNodeIndex != nodeIndex)
                    {
                        int linksNb = _structure!.LinkCount;
                        int linkIndex = AddLinkToMesh(prevNodeIndex, nodeIndex, ori);
                        if (wireIt != 0 && linkIndex <= linksNb)
                        {
                            // Prevent holes around wire of zero area.
                            _structure.ChangeLink(linkIndex).SetMovability(DegreeOfFreedom.Fixed);
                        }
                    }

                    prevNodeIndex = nodeIndex;
                }

                // Every pcurve needs node indices for Poly_PolygonOnTriangulation, but only
                // the pcurve belonging to this wire occurrence defines a mesh constraint.
                NCollection_List<int> listOfPCurves = dEdge.GetPCurves(dFace);
                for (NCollection_List<int>.Iterator pCurveIt = new(listOfPCurves); pCurveIt.More(); pCurveIt.Next())
                {
                    PCurveModel otherPCurve = dEdge.GetPCurve(pCurveIt.Value());
                    if (ReferenceEquals(otherPCurve, pCurve))
                    {
                        continue;
                    }

                    int otherLastPoint = otherPCurve.ParametersNb() - 1;
                    for (int pointIndex = 0; pointIndex <= otherLastPoint; ++pointIndex)
                    {
                        int nodeIndex = RegisterNode(curve.GetPoint(pointIndex),
                                                      otherPCurve.GetPoint(pointIndex),
                                                      DegreeOfFreedom.Frontier,
                                                      false);
                        otherPCurve.GetIndex(pointIndex) = nodeIndex;
                    }
                }
            }
        }

        return true;
    }

    /// <summary>Generates the mesh of the contour stored in the data structure.</summary>
    protected abstract void GenerateMesh(ProgressRange range);

    // If the given edge has another pcurve for current face coinciding with specified one,
    // returns TopAbs_INTERNAL flag. Elsewhere returns orientation of specified pcurve.
    private Orientation FixSeamEdgeOrientation(EdgeModel dEdge, PCurveModel pCurve)
    {
        for (int pCurveIt = 0; pCurveIt < dEdge.PCurvesNb(); ++pCurveIt)
        {
            PCurveModel aPCurve = dEdge.GetPCurve(pCurveIt);
            if (ReferenceEquals(aPCurve.GetFace(), _dFace) && !ReferenceEquals(pCurve, aPCurve))
            {
                // Simple check that another pcurve of seam edge does not coincide with reference one.
                Point2D pnt1_1 = pCurve.GetPoint(0);
                Point2D pnt2_1 = pCurve.GetPoint(pCurve.ParametersNb() - 1);

                Point2D pnt1_2 = aPCurve.GetPoint(0);
                Point2D pnt2_2 = aPCurve.GetPoint(aPCurve.ParametersNb() - 1);

                double sqDist1 =
                    Min(pnt1_1.DistanceSquaredTo(pnt1_2), pnt1_1.DistanceSquaredTo(pnt2_2));
                double sqDist2 =
                    Min(pnt2_1.DistanceSquaredTo(pnt1_2), pnt2_1.DistanceSquaredTo(pnt2_2));
                if (sqDist1 < global::Kerf.Engine.Foundation.Precision.SquareConfusion() && sqDist2 < global::Kerf.Engine.Foundation.Precision.SquareConfusion())
                {
                    return Internal;
                }
            }
        }

        return pCurve.GetOrientation();
    }

    // Adds new link to the mesh data structure.
    // Movability of the link and order of nodes depend on orientation parameter.
    private int AddLinkToMesh(int firstNodeId, int lastNodeId, Orientation orientation)
    {
        int linkIndex;
        if (orientation == Reversed)
        {
            linkIndex =
                _structure!.AddLink(new MeshEdge(lastNodeId, firstNodeId, DegreeOfFreedom.Frontier));
        }
        else if (orientation == Internal)
        {
            linkIndex = _structure!.AddLink(new MeshEdge(firstNodeId, lastNodeId, DegreeOfFreedom.Fixed));
        }
        else
        {
            linkIndex =
                _structure!.AddLink(new MeshEdge(firstNodeId, lastNodeId, DegreeOfFreedom.Frontier));
        }

        return Math.Abs(linkIndex);
    }

    // Commits generated triangulation to TopoDS face.
    private void CommitSurfaceTriangulation()
    {
        Triangulation? triangulation = CollectTriangles();
        if (triangulation is null)
        {
            _dFace!.SetStatus(StatusModel.Failure);
            return;
        }

        _structure!.Count(MeshWork.Measure * (long)triangulation.TriangleCount);

        CollectNodes(triangulation);

        // Kerf: a triangulation with a hole or a fold about the face's internal edges is made again on the same nodes (decision
        // 84405); where it can't be, the face has no mesh, and is said to have none
        (HashSet<(int, int)> inside, HashSet<(int, int)> outline) = InternalLinks();
        if (inside.Count > 0)
        {
            Point2D[] at = StructureNodes(triangulation.NodeCount);
            if (!ConstrainedMesh.IsSound(triangulation, at, outline))
            {
                if ((ConstrainedMesh.Made(triangulation, at, inside, outline, _structure!.Count) ?? MadeByWires(triangulation, at)) is { } sound)
                {
                    triangulation = sound;
                }
                else if (!_dFace!.FoldedKept)
                {
                    // (if nothing else comes of the face it is meshed once more and they are kept)
                    _structure.Count(MeshWork.Measure * (long)triangulation.TriangleCount);
                    _dFace.FoldedDropped |= FaceDiscret.HasOwnArea(_dFace, triangulation);
                    Broke = true;
                    return;
                }
            }

            // (and a triangle there that is the right way round in the parameters can still face against the surface)
            triangulation = MeshRefinement.Unfolded(_dFace!.GetSurface(), Checker(), triangulation, EdgeLinks(), _made) ?? triangulation;
        }

        // Kerf: triangles of no width at a cone's tip are taken out (decision 84404)
        if (HasTip() && MeshRefinement.Widened(_dFace!.GetSurface(), Checker(), triangulation, EdgeLinks()) is { } wide)
        {
            triangulation = wide;
        }

        // Kerf: the mesh measured against the surface, every kind of it, whatever made it; a face further than its deflection
        // is warned of (this branch's decision; decision 2071's warning, which only spheres' and tori's guards gave)
        bool again = _raised && !ToAsked && _parameters.LooseToAsked;
        MeshMeasure measure = Measured(triangulation, out MeshDeviation.Findings found, untilOver: again);
        if (found.Stopped && !measure.Strays)
        {
            // The point it stopped at is nearer another part of the surface
            measure = Measured(triangulation, out found);
        }

        again &= measure.Strays;
        if (again)
        {
            // Kept to the deflection its edges' tolerances raise, it strays from the one asked: made again to that, the first
            // kept in case it can't be (decision 84401)
            (_first, _firstMeasure) = (triangulation, measure);
        }
        else if (measure.Strays && _limit > 0)
        {
            // Kerf: what the algorithm's passes couldn't bring within the deflection is split until it is (decision 84402)
            long most = Math.Min(4L * triangulation.TriangleCount + 1000, int.MaxValue);
            while (_parameters.Budget is { } budget && most > triangulation.TriangleCount && !budget.Fits(0.5 * most))
            {
                most = most * 3 / 4;
            }

            // (to the deflection it was made to, where its edges' tolerances raise that and it isn't to be made again)
            double limit = _raised ? _made : _limit;
            double furthest = Math.Max(measure.Footed, measure.Unfooted);
            if (furthest > limit
                && MeshRefinement.Refined(_dFace!.GetSurface(), Checker(), triangulation, EdgeLinks(), _raised ? found.Past : found.Suspects, limit, _parameters.MinSize, most, Nearer * furthest) is { } refined)
            {
                _structure!.Count(MeshWork.Measure * (long)refined.TriangleCount);
                // It takes the first's place only if it is nearer, with no more folds and no more triangles of no width
                MeshMeasure after = Measured(refined, out _, found);
                if ((IsNearer(after, measure) || Math.Max(after.Footed, after.Unfooted) <= limit)
                    && MeshRefinement.Thin(refined) <= MeshRefinement.Thin(triangulation)
                    && !MeshRefinement.IsMoreFolded(_dFace!.GetSurface(), triangulation, refined, EdgeLinks()))
                {
                    (triangulation, measure) = (refined, after);
                }
            }
        }

        if (ToAsked && !IsNearer(measure, _firstMeasure))
        {
            _firstWhole = Whole(_dFace!.GetSurface(), _first!, _firstMeasure);
            if (!IsNearer(measure, _firstWhole.Value))
            {
                return;
            }
        }

        _dFace!.SetMeasured(measure with { Raised = _raised ? _made : 0.0 });
        // (once a face: one made again was counted by its first mesh)
        _parameters.Budget?.Commit(triangulation.TriangleCount - (ToAsked ? _first!.TriangleCount : 0));
        ShapeTool.AddInFace(_dFace!, triangulation);
    }

    // Kerf: whether an edge of the face has no length, on a cone, whose generators are straight and meet there
    private bool HasTip()
    {
        if (_dFace!.GetSurface().GetType() != SurfaceKind.Cone)
        {
            return false;
        }

        for (int wire = 0; wire < _dFace.WiresNb(); wire++)
        {
            WireModel dWire = _dFace.GetWire(wire);
            for (int edge = 0; edge < dWire.EdgesNb(); edge++)
            {
                if (dWire.GetEdge(edge).GetDegenerated())
                {
                    return true;
                }
            }
        }

        return false;
    }

    // Kerf: whether a mesh is worth having for the one it would replace, which strays: it doesn't, or by a fifth less at least.
    // Otherwise both are held off by the same thing, as the face's edges, and the first says so with fewer triangles
    private static bool IsNearer(in MeshMeasure after, in MeshMeasure before) =>
        !after.Strays || Math.Max(after.Footed, after.Unfooted) <= Nearer * Math.Max(before.Footed, before.Unfooted);

    private const double Nearer = 0.8;

    // Kerf: what the face's meshes are measured with, its surface's bounds, made once a face
    private MeshDeviation.Checker Checker() => _checker ??= new MeshDeviation.Checker(_dFace!.GetSurface());

    private MeshDeviation.Checker? _checker;

    // Kerf: the mesh measured, with how far the nodes of the face's edges are from its surface where it's further than its
    // deflection
    private MeshMeasure Measured(Triangulation triangulation, out MeshDeviation.Findings found, MeshDeviation.Findings? before = null, bool untilOver = false)
    {
        FaceSurfaceAdaptor surface = _dFace!.GetSurface();
        MeshMeasure measure = MeshDeviation.Of(surface, triangulation, _limit, Checker(), out found, before, untilOver,
                                                _raised ? _made : 0.0);
        if (!measure.Strays)
        {
            return measure;
        }

        double furthest = 0.0;
        foreach ((int a, int b) in EdgeLinks())
        {
            foreach (int node in (ReadOnlySpan<int>)[a + 1, b + 1])
            {
                furthest = Math.Max(furthest, Checker().Distance(triangulation.Node(node), triangulation.UVNode(node)));
            }
        }

        return measure with { Edges = furthest };
    }

    // Kerf: the triangulation's nodes in the structure's parameters, the face's scaled, in which the triangulator works
    private Point2D[] StructureNodes(int count)
    {
        var at = new Point2D[count];
        foreach ((int node, int index) in _usedNodes!)
        {
            at[index - 1] = new Point2D(_structure!.GetNode(node).Coord());
        }

        return at;
    }

    // Kerf: the links of the face's internal edges, as EdgeLinks' are, and those of its outlines from node to node, the face to
    // their left in its parameters
    private (HashSet<(int, int)> Inside, HashSet<(int, int)> Outline) InternalLinks()
    {
        HashSet<(int, int)> inside = [], outline = [];
        for (int index = 1; index <= _structure!.LinkCount; index++)
        {
            MeshEdge link = _structure.GetLink(index);
            if (link.Movability() is DegreeOfFreedom.Fixed or DegreeOfFreedom.Frontier
                && _usedNodes!.TryGetValue(link.FirstNode(), out int a) && _usedNodes.TryGetValue(link.LastNode(), out int b))
            {
                _ = link.Movability() == DegreeOfFreedom.Frontier ? outline.Add((a - 1, b - 1)) : inside.Add(a < b ? (a - 1, b - 1) : (b - 1, a - 1));
            }
        }

        return (inside, outline);
    }

    // Kerf: the triangulation, or it made again, where it is sound by the outline the face's wires have; null where neither is.
    // The structure keeps a link once however many edges have it, and where one of an inner wire repeats another's it is marked as
    // an internal edge's (as OCCT marks it, against holes about a wire of no area). An outline beside whose links an internal edge
    // runs, too near for the nodes to be told apart, is then not closed as InternalLinks has it (decision 84450)
    private Triangulation? MadeByWires(Triangulation triangulation, Point2D[] at)
    {
        (HashSet<(int, int)> inside, HashSet<(int, int)> outline) = WireLinks();
        _structure!.Count(MeshWork.Link * 3L * triangulation.TriangleCount);
        return ConstrainedMesh.IsSound(triangulation, at, outline)
            ? triangulation
            : ConstrainedMesh.Made(triangulation, at, inside, outline, _structure.Count);
    }

    // Kerf: the links InternalLinks gives, as the face's wires have them: one of the outline's that an internal edge repeats is the
    // outline's, and one that two outlines have, each its own way along, bounds nothing
    private (HashSet<(int, int)> Inside, HashSet<(int, int)> Outline) WireLinks()
    {
        HashSet<(int, int)> all = [], outline = [];
        for (int wire = 0; wire < _dFace!.WiresNb(); wire++)
        {
            WireModel dWire = _dFace.GetWire(wire);
            for (int edge = 0; edge < dWire.EdgesNb() && !dWire.IsSet(StatusModel.SelfIntersectingWire); edge++)
            {
                EdgeModel dEdge = dWire.GetEdge(edge);
                PCurveModel pCurve = dEdge.GetPCurve(_dFace, dWire.GetEdgeOrientation(edge));
                Orientation orientation = FixSeamEdgeOrientation(dEdge, pCurve);
                _structure!.Count(MeshWork.Link * (long)pCurve.ParametersNb());
                for (int i = 1; i < pCurve.ParametersNb(); i++)
                {
                    if (!_usedNodes!.TryGetValue(pCurve.GetIndex(i - 1), out int a) || !_usedNodes.TryGetValue(pCurve.GetIndex(i), out int b) || a == b)
                    {
                        continue;
                    }

                    (a, b) = orientation == Reversed ? (b - 1, a - 1) : (a - 1, b - 1);
                    all.Add(a < b ? (a, b) : (b, a));
                    if (orientation != Internal && !outline.Remove((b, a)))
                    {
                        outline.Add((a, b));
                    }
                }
            }
        }

        all.RemoveWhere(link => outline.Contains(link) || outline.Contains((link.Item2, link.Item1)));
        return (all, outline);
    }

    // Kerf: the links of the face's edges, by their nodes' places in the triangulation counted from 0, the lesser first
    private HashSet<(int, int)> EdgeLinks()
    {
        var links = new HashSet<(int, int)>();
        for (int index = 1; index <= _structure!.LinkCount; index++)
        {
            MeshEdge link = _structure.GetLink(index);
            if (link.Movability() is DegreeOfFreedom.Free or DegreeOfFreedom.Deleted)
            {
                continue;
            }

            if (_usedNodes!.TryGetValue(link.FirstNode(), out int a) && _usedNodes.TryGetValue(link.LastNode(), out int b))
            {
                links.Add(a < b ? (a - 1, b - 1) : (b - 1, a - 1));
            }
        }

        return links;
    }

    // Collects triangles to output data.
    private Triangulation? CollectTriangles()
    {
        NCollection_PackedMapOfInteger triangles = _structure!.ElementsOfDomain();
        if (triangles.IsEmpty())
        {
            return null;
        }

        Triangulation res = new();
        res.ResizeTriangles(triangles.Extent(), false);
        Span<int> node = stackalloc int[3];
        NCollection_PackedMapOfInteger.Iterator triIt = new(triangles);
        for (int triangeId = 1; triIt.More(); triIt.Next(), ++triangeId)
        {
            Triangle curElem = _structure.GetElement(triIt.Key());

            _structure.ElementNodes(curElem, node);

            for (int i = 0; i < 3; ++i)
            {
                if (!_usedNodes!.ContainsKey(node[i]))
                {
                    _usedNodes[node[i]] = _usedNodes.Count + 1;
                }

                node[i] = _usedNodes.GetValue(node[i]);
            }

            res.SetTriangle(triangeId, new Triangle1(node[0], node[1], node[2]));
        }
        res.ResizeNodes(_usedNodes!.Count, false);
        res.AddUVNodes();
        return res;
    }

    // Collects nodes to output data.
    private void CollectNodes(Triangulation triangulation)
    {
        for (int i = 1; i <= _nodesMap!.Count; ++i)
        {
            if (_usedNodes!.ContainsKey(i))
            {
                MeshVertex vertex = _structure!.GetNode(i);

                int nodeIndex = _usedNodes.GetValue(i);
                triangulation.SetNode(nodeIndex, _nodesMap[vertex.Location3d()]);
                triangulation.SetUVNode(nodeIndex, GetNodePoint2d(vertex));
            }
        }
    }
}
