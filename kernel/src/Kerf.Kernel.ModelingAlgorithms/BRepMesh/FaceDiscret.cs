// Port of: src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_FaceDiscret.hxx
// Port of: src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_FaceDiscret.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2016-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Model;
using Kerf.Engine.Meshing.Tools;
using Kerf.Geometry;
using static Kerf.Engine.Meshing.Model.StatusModel;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Meshes the model's faces, each with an algorithm the factory chooses by the type of its surface; in parallel when
/// the parameters ask for it.
/// </summary>
/// <remarks>
/// <para>
/// Faces that are reused (their triangulation fits) or failed are skipped. Each loop body creates its own algorithm
/// and writes only its own discrete face (its status and deflection, the indices of its pcurves' points) and its
/// face's triangulation; it evaluates only its face's surface adaptor, and reads the edges' 3D points, which no body
/// writes. So a parallel run gives the serial run's meshes (decision 490).
/// </para>
/// <para>
/// A face whose meshing throws a failure (<see cref="ModelAlgo.IsCaughtFailure"/>) gets
/// <see cref="Failure"/>, as OCCT's <c>catch (Standard_Failure)</c>.
/// </para>
/// </remarks>
internal class FaceDiscret : ModelAlgo
{
    private readonly MeshAlgoFactory? _algoFactory;
    private ModelModel? _model;
    private ToolParameters _parameters = new();

    /// <summary>A face discretizer with the factory of meshing algorithms.</summary>
    public FaceDiscret(MeshAlgoFactory? algoFactory)
    {
        _algoFactory = algoFactory;
    }

    /// <summary>Meshes the faces of the model; false without a model or on a user break.</summary>
    protected override bool PerformInternal(ModelModel? model,
                                            in ToolParameters parameters,
                                            ProgressRange range)
    {
        _model = model;
        _parameters = parameters;
        if (_model is null)
        {
            return false;
        }

        FaceListFunctor functor = new(this, range);
        OsdParallel.For(0,
                         _model.FacesNb(),
                         functor.Process,
                         !_parameters.InParallel || _model.FacesNb() <= 1);
        functor.Close(); // the C++ functor's scope is closed by its destructor
        if (!range.More())
        {
            return false;
        }

        _model = null; // Do not hold link to model.
        return true;
    }

    /// <summary>
    /// Kerf: meshes these faces of the model alone, by their places; false on a user break. The model's own run then leaves them
    /// as they are.
    /// </summary>
    internal bool Perform(ModelModel model, in ToolParameters parameters, List<int> faces, ProgressRange range)
    {
        _model = model;
        _parameters = parameters;
        FaceListFunctor functor = new(this, range, faces);
        OsdParallel.For(0, faces.Count, functor.Process, !parameters.InParallel || faces.Count <= 1);
        functor.Close();
        _model = null;
        return range.More();
    }

    // Auxiliary functor for parallel processing of Faces.
    private sealed class FaceListFunctor
    {
        private readonly FaceDiscret _algo;
        private readonly ProgressScope _scope;
        private readonly ProgressRange[] _ranges;
        private readonly List<int>? _faces; // Kerf: those to mesh, or null for all

        public FaceListFunctor(FaceDiscret algo, ProgressRange range, List<int>? faces = null)
        {
            _faces = faces;
            int count = faces?.Count ?? algo._model!.FacesNb();
            _algo = algo;
            _scope = new ProgressScope(range, "Face Discret", count);
            _ranges = new ProgressRange[count];
            for (int faceIter = 0; faceIter < count; ++faceIter)
            {
                _ranges[faceIter] = _scope.Next();
            }
        }

        public void Process(int faceIndex)
        {
            if (!_scope.More())
            {
                return;
            }
            using ProgressScope faceScope = new(_ranges[faceIndex], null, 1);
            _algo.Process(_faces is null ? faceIndex : _faces[faceIndex], faceScope.Next());
        }

        public void Close() => _scope.Close();
    }

    // Checks existing discretization of the face and updates data model.
    private void Process(int faceIndex, ProgressRange range)
    {
        FaceModel dFace = _model!.GetFace(faceIndex);
        if (dFace.IsSet(StatusModel.Failure) || dFace.IsSet(StatusModel.Reused) || dFace.Meshed)
        {
            return;
        }

        dFace.Meshed = true;
        ToolParameters given = ParametersOf(dFace);

        try
        {
            MeshAlgo? meshingAlgo =
                _algoFactory!.GetAlgo(dFace.GetSurface().GetType(), given);

            if (meshingAlgo is null)
            {
                dFace.SetStatus(StatusModel.Failure);
                return;
            }

            if (!range.More())
            {
                dFace.SetStatus(StatusModel.UserBreak);
                return;
            }

            double deflection = dFace.GetDeflection();
            meshingAlgo.Perform(dFace, given, range);

            Retry(dFace, deflection, range);
            KeepFolded(dFace, deflection, range);
            dFace.Open = dFace.MadeTriangulation is not null && !IsWholeByNodes(dFace) && !IsWhole(dFace, strict: true);
        }
        catch (MeshAttemptOverException) when (dFace.Share is { IsOnlyShareOver: true })
        {
            // (it alone is given up, not the attempt)
            dFace.MadeTriangulation = null;
            dFace.SetStatus(StatusModel.Failure);
        }
        catch (Exception exception) when (IsCaughtFailure(exception))
        {
            dFace.SetStatus(StatusModel.Failure);
        }
    }

    // What the face is meshed with: its work counted as its own share, if it has one
    private ToolParameters ParametersOf(FaceModel dFace)
    {
        ToolParameters parameters = _parameters;
        parameters.Work = dFace.Share ?? parameters.Work;
        return parameters;
    }

    /// <summary>
    /// Kerf (decision 3734): meshes a face with internal edges again where it was left with no triangles or with a hole, the
    /// ends of those edges joined to its outline where they share a vertex with it. The first mesh stays, bit for bit, until
    /// another has proved better: closed along the face's edges, and its area no further from the face's own than the first's
    /// was, or than the deflection allows. A face left with a hole, or with an area the deflection doesn't allow, is said to be.
    /// A mesh that closes by folding over itself never gets here as whole: the algorithm makes it again or gives none (84405).
    /// </summary>
    private void Retry(FaceModel dFace, double deflection, ProgressRange range)
    {
        if (dFace.EdgesOffSurface || !range.More() || !HasInternalEdge(dFace))
        {
            return;
        }

        if (IsWhole(dFace, strict: false))
        {
            // One the healer joined was lost before, so nothing vouches for its mesh
            dFace.Holed = dFace.InternalEdgesJoined && !(OwnArea(dFace) is { } own && Math.Abs(Area(dFace) - own) <= Allowed());
            return;
        }

        var first = new Made(dFace);
        if (OwnArea(dFace) is { } area)
        {
            double off = Math.Abs(Area(dFace) - area), allowed = Allowed();
            List<(PCurveModel PCurve, int Index, Point2D Was)>? moved = ModelHealer.ConnectInternalEdges(dFace);
            // The deflection the first mesh came to mends more than the one asked, which the control replaced with it
            if ((moved is not null && (Better(first.Deflection) || (first.Deflection != deflection && Better(deflection))))
                || (Unjoined() && first.Deflection != deflection && Better(first.Deflection)))
            {
                return;
            }

            bool Unjoined()
            {
                foreach (var (pCurve, index, was) in moved ?? [])
                {
                    pCurve.GetPoint(index) = was;
                }

                return true;
            }

            bool Better(double with)
            {
                dFace.UnsetStatus(StatusModel.Failure);
                dFace.MadeTriangulation = null;
                dFace.MarkDeflectionExceeded(0.0);
                dFace.SetDeflection(with);
                // Its own count of triangles, so that one that is thrown away takes nothing from the others' and refuses nothing
                ToolParameters parameters = ParametersOf(dFace);
                parameters.Budget = _parameters.Budget?.Another();
                try
                {
                    _algoFactory!.GetAlgo(dFace.GetSurface().GetType(), parameters)!.Perform(dFace, parameters, range);
                }
                catch (MeshTooLargeException)
                {
                    return false;
                }

                if (dFace.IsSet(StatusModel.Failure) || !IsWhole(dFace, strict: true))
                {
                    return false;
                }

                double error = Math.Abs(Area(dFace) - area);
                if (!(error <= allowed || error <= off))
                {
                    return false;
                }

                // (measured by the algorithm, whatever it was made with, against the deflection asked: decision 84401)
                _parameters.Budget?.Commit(dFace.MadeTriangulation!.TriangleCount - (first.Mesh?.TriangleCount ?? 0));
                dFace.Holed = !(error <= allowed);
                return true;
            }
        }

        first.Restore(dFace);
        dFace.Holed = dFace.MadeTriangulation is not null;

        double Limit() => _parameters.Relative ? deflection : Math.Max(_parameters.Deflection, deflection);

        // What the chords of the outline may take from the area, or add to it
        double Allowed()
        {
            double length = 0.0;
            foreach ((EdgeModel dEdge, PCurveModel pCurve) in Edges(dFace))
            {
                CurveModel curve = dEdge.GetCurve();
                for (int i = 1; !pCurve.IsInternal && i < curve.ParametersNb(); ++i)
                {
                    length += curve.GetPoint(i - 1).DistanceTo(curve.GetPoint(i));
                }
            }

            return Limit() * length;
        }
    }

    // Kerf: meshes a face left with no triangles once more and keeps those that fold about its internal edges, where their area was
    // about the face's own (decision 84453). It has a mesh that covers it nearly once instead of none, and is said not to be sound
    private void KeepFolded(FaceModel dFace, double deflection, ProgressRange range)
    {
        if (!dFace.FoldedDropped || dFace.MadeTriangulation is { TriangleCount: > 0 } || dFace.EdgesOffSurface || !range.More())
        {
            return;
        }

        var first = new Made(dFace);
        dFace.UnsetStatus(StatusModel.Failure);
        dFace.SetDeflection(deflection);
        dFace.FoldedKept = true;
        ToolParameters parameters = ParametersOf(dFace);
        // (a count of triangles of its own, as in Retry: one thrown away takes nothing from the others')
        parameters.Budget = _parameters.Budget?.Another();
        _algoFactory!.GetAlgo(dFace.GetSurface().GetType(), parameters)!.Perform(dFace, parameters, range);
        long steps = MeshWork.Measure * (long)(dFace.MadeTriangulation?.TriangleCount ?? 0);
        parameters.Work?.Count(steps, 0);
        if (dFace.IsSet(StatusModel.Failure) || dFace.MadeTriangulation is not { TriangleCount: > 0 } mesh || !HasOwnArea(dFace, mesh))
        {
            first.Restore(dFace);
            dFace.FoldedKept = false;
        }
        else
        {
            _parameters.Budget?.Check((mesh.TriangleCount + 1) / 2);
            _parameters.Budget?.Commit(mesh.TriangleCount);
        }

        dFace.Holed = dFace.FoldedKept;
    }

    /// <summary>Kerf: whether the mesh's area is within 2 per cent of the face's own (decision 84453).</summary>
    internal static bool HasOwnArea(FaceModel dFace, Triangulation mesh) =>
        OwnArea(dFace) is { } own && Math.Abs(Area(mesh) - own) <= 0.02 * own;

    /// <summary>
    /// Kerf: whether a face still open, or with no sound mesh, is better for its second mesh (decision 84454): the first is missing or over 2
    /// per cent off the face's own area, and the second nearer it, by this share of the first's distance.
    /// </summary>
    internal static bool IsNearer(FaceModel first, FaceModel second, double times = 1.0) =>
        second.MadeTriangulation is { TriangleCount: > 0 } && OwnArea(second) is { } own
        && Math.Abs(Area(first) - own) is var off && off > 0.02 * own && Math.Abs(Area(second) - own) < times * off;

    /// <summary>Kerf: how far the area of the face's mesh, zero if it has none, is from the face's own; zero where that can't be had.</summary>
    internal static double OffOwnArea(FaceModel dFace) => OwnArea(dFace) is { } own ? Math.Abs(Area(dFace) - own) : 0.0;

    /// <summary>
    /// Kerf: whether the face's mesh has over twice its own area, as where a narrow ring is filled as the disc it goes round is
    /// (decision 84455).
    /// </summary>
    internal static bool IsSheet(FaceModel dFace) => OwnArea(dFace) is { } own && Area(dFace) > 2 * own;

    /// <summary>
    /// Kerf: gives a face the mesh made of the same one in another model of the shape, where neither has points the other doesn't,
    /// so that it isn't made twice; whether it did (decision 84406). Where the models differ in the face's edges it doesn't, and
    /// the face is meshed.
    /// </summary>
    internal static bool Take(FaceModel dFace, FaceModel from, MeshBudget? budget)
    {
        // (ends of internal edges may have been moved for the mesh)
        if (dFace.Meshed || !from.Meshed || from.IsSet(StatusModel.UserBreak) || HasInternalEdge(from) || !HasSameOutline(dFace, from))
        {
            return false;
        }

        new Made(from).Restore(dFace);
        (dFace.Open, dFace.Holed, dFace.FoldedKept, dFace.Meshed) = (from.Open, from.Holed, from.FoldedKept, true);
        budget?.Commit(dFace.MadeTriangulation?.TriangleCount ?? 0);
        return true;
    }

    // Whether the face has the same edges in the same places in both models, each with its pcurves there and the same points on them,
    // as many as the edge has for the face beside: only so do the nodes of a mesh of the one join the other to its neighbours
    private static bool HasSameOutline(FaceModel dFace, FaceModel from)
    {
        using IEnumerator<(EdgeModel Edge, PCurveModel PCurve)> others = Edges(from).GetEnumerator();
        foreach ((EdgeModel dEdge, _) in Edges(dFace))
        {
            if (!others.MoveNext() || !others.Current.Edge.GetEdge().IsSame(dEdge.GetEdge()))
            {
                return false;
            }

            EdgeModel other = others.Current.Edge;
            NCollection_List<int> here = dEdge.GetPCurves(dFace), there = other.GetPCurves(from);
            if (here.Size() != there.Size())
            {
                return false;
            }

            NCollection_List<int>.Iterator it = new(here), otherIt = new(there);
            for (; it.More(); it.Next(), otherIt.Next())
            {
                if (!HasSamePoints(dEdge.GetPCurve(it.Value()), other.GetPCurve(otherIt.Value()), dEdge.GetCurve().ParametersNb()))
                {
                    return false;
                }
            }
        }

        return !others.MoveNext();
    }

    private static bool HasSamePoints(PCurveModel pCurve, PCurveModel other, int count)
    {
        if (pCurve.GetOrientation() != other.GetOrientation() || pCurve.ParametersNb() != count || other.ParametersNb() != count)
        {
            return false;
        }

        for (int i = 0; i < count; ++i)
        {
            if (pCurve.GetParameter(i) != other.GetParameter(i))
            {
                return false;
            }
        }

        return true;
    }

    // What an algorithm leaves on a face it meshes
    private sealed class Made
    {
        private readonly List<int[]> _indices;
        private readonly int _status;
        private readonly double _exceeded;
        private readonly MeshMeasure _measured;

        public Made(FaceModel dFace)
        {
            Mesh = dFace.MadeTriangulation;
            Deflection = dFace.GetDeflection();
            (_status, _exceeded, _measured) = (dFace.GetStatusMask(), dFace.ExceededLimit, dFace.Measured);
            _indices = PCurves(dFace).ConvertAll(static pCurve =>
            {
                var indices = new int[pCurve.ParametersNb()];
                for (int i = 0; i < indices.Length; ++i)
                {
                    indices[i] = pCurve.GetIndex(i);
                }

                return indices;
            });
        }

        public Triangulation? Mesh { get; }

        public double Deflection { get; }

        // Onto the face it was read from, or the same one in another model: the indices go to that face's own pcurves, by which
        // its mesh is joined to its neighbours'
        public void Restore(FaceModel dFace)
        {
            dFace.MadeTriangulation = Mesh;
            dFace.SetDeflection(Deflection);
            dFace.UnsetStatus((StatusModel)~0);
            dFace.SetStatus((StatusModel)_status);
            dFace.MarkDeflectionExceeded(_exceeded);
            dFace.SetMeasured(_measured);
            List<PCurveModel> pCurves = PCurves(dFace);
            for (int c = 0; c < pCurves.Count; ++c)
            {
                for (int i = 0; i < _indices[c].Length; ++i)
                {
                    pCurves[c].GetIndex(i) = _indices[c][i];
                }
            }
        }

        // The face's pcurves, in the order of its wires' edges: the same in every model of the shape
        private static List<PCurveModel> PCurves(FaceModel dFace)
        {
            var pCurves = new List<PCurveModel>();
            foreach ((EdgeModel dEdge, _) in Edges(dFace))
            {
                for (NCollection_List<int>.Iterator it = new(dEdge.GetPCurves(dFace)); it.More(); it.Next())
                {
                    pCurves.Add(dEdge.GetPCurve(it.Value()));
                }
            }

            return pCurves;
        }
    }

    private static IEnumerable<(EdgeModel Edge, PCurveModel PCurve)> Edges(FaceModel dFace)
    {
        for (int wireIt = 0; wireIt < dFace.WiresNb(); ++wireIt)
        {
            WireModel dWire = dFace.GetWire(wireIt);
            for (int edgeIt = 0; edgeIt < dWire.EdgesNb(); ++edgeIt)
            {
                EdgeModel dEdge = dWire.GetEdge(edgeIt);
                yield return (dEdge, dEdge.GetPCurve(dFace, dWire.GetEdgeOrientation(edgeIt)));
            }
        }
    }

    // The area of the face itself, or null if it can't be had
    private static double? OwnArea(FaceModel dFace)
    {
        try
        {
            double area = Math.Abs(Engine.Measurement.MassPropertiesBuilder.SurfaceProperties(dFace.GetFace()).Mass());
            return double.IsFinite(area) ? area : null;
        }
        catch (Exception e) when (Refusal.IsFailure(e) || IsCaughtFailure(e))
        {
            return null;
        }
    }

    // The area of the face's mesh, zero if it has none
    private static double Area(FaceModel dFace) => dFace.MadeTriangulation is { } mesh ? Area(mesh) : 0.0;

    private static double Area(Triangulation mesh)
    {
        double area = 0.0;
        for (int i = 1; i <= mesh.TriangleCount; ++i)
        {
            mesh.Triangle(i).Get(out int a, out int b, out int c);
            area += 0.5 * (mesh.Node(b) - mesh.Node(a)).Cross(mesh.Node(c) - mesh.Node(a)).Magnitude;
        }

        return area;
    }

    private static bool HasInternalEdge(FaceModel dFace) => Edges(dFace).Any(e => e.PCurve.IsInternal);

    // Whether every side of the face's mesh and of its outline is there an even number of times, by its nodes: a sum that is zero
    // only so, but for one chance in 2 to the 64th. Quick, as it is asked of every face; a pole's nodes fail it on a sound one
    private static bool IsWholeByNodes(FaceModel dFace)
    {
        Triangulation mesh = dFace.MadeTriangulation!;
        ulong sum = 0;
        for (int i = 1; i <= mesh.TriangleCount; ++i)
        {
            mesh.Triangle(i).Get(out int a, out int b, out int c);
            sum ^= Mixed(a, b) ^ Mixed(b, c) ^ Mixed(c, a);
        }

        foreach ((_, PCurveModel pCurve) in Edges(dFace))
        {
            for (int i = 1; !pCurve.IsInternal && i < pCurve.ParametersNb(); ++i)
            {
                sum ^= Mixed(pCurve.GetIndex(i - 1), pCurve.GetIndex(i));
            }
        }

        return sum == 0;

        static ulong Mixed(int a, int b) => Meshing.Mixed.Of((ulong)(uint)Math.Min(a, b) << 32 | (uint)Math.Max(a, b));
    }

    // Whether the face has a mesh whose every side is another triangle's too or the outline's. By the nodes' points, as a seam
    // has two nodes at each of its points and a pole many. Strictly, every side of the outline is a triangle's too
    private static bool IsWhole(FaceModel dFace, bool strict)
    {
        if (dFace.MadeTriangulation is not { } mesh)
        {
            return false;
        }

        var odd = new HashSet<(Point3D, Point3D)>();
        Span<int> corners = stackalloc int[3];
        for (int i = 1; i <= mesh.TriangleCount; ++i)
        {
            mesh.Triangle(i).Get(out corners[0], out corners[1], out corners[2]);
            for (int c = 0; c < 3; ++c)
            {
                Side(corners[c], corners[(c + 1) % 3], toggle: true);
            }
        }

        foreach ((_, PCurveModel pCurve) in Edges(dFace))
        {
            for (int i = 1; !pCurve.IsInternal && i < pCurve.ParametersNb(); ++i)
            {
                Side(pCurve.GetIndex(i - 1), pCurve.GetIndex(i), toggle: strict);
            }
        }

        return odd.Count == 0;

        void Side(int a, int b, bool toggle)
        {
            Point3D p = mesh.Node(a), q = mesh.Node(b);
            if (p == q)
            {
                return;
            }

            var side = (p.X, p.Y, p.Z).CompareTo((q.X, q.Y, q.Z)) < 0 ? (p, q) : (q, p);
            if (!odd.Remove(side) && toggle)
            {
                odd.Add(side);
            }
        }
    }
}
