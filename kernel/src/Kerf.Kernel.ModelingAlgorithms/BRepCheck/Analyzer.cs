// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepCheck/BRepCheck_Analyzer.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepCheck/BRepCheck_Analyzer.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Topology;
using static Kerf.Engine.Healing.Checks.StatusCheck;

namespace Kerf.Engine.Healing.Checks;

/// <summary>
/// Checks a shape and all its sub-shapes: each vertex, edge, wire, face, shell and solid is checked on its own and
/// in the context of the shapes that contain it. <see cref="IsValid()"/> is true if no fault was found;
/// <see cref="Result"/> gives the statuses of each sub-shape.
/// </summary>
/// <remarks>
/// <para>
/// With <c>GeomControls</c> false only the topology is checked. The geometric controls are: for an edge,
/// InvalidCurveOnClosedSurface, InvalidCurveOnSurface and InvalidSameParameterFlag; for a face, UnorientableShape and
/// IntersectingWires; for a wire, SelfIntersectingWire.
/// </para>
/// <para>
/// The parallel mode checks the sub-shapes on several threads (in chunks of the map of sub-shapes, as OCCT does) and
/// gives the same statuses as the serial mode. The analyzer only reads the shape; the shapes it builds to classify
/// wires and shells are its own and never handed out.
/// </para>
/// <para>
/// OCCT catches <c>Standard_Failure</c> around each check, with OCC_CATCH_SIGNALS turning access violations into
/// failures, and records <see cref="CheckFail"/>. The port catches <see cref="FailureException"/> and the
/// .NET exceptions that stand for those signals (null references, invalid casts of handles, indices out of range,
/// integer division by zero).
/// </para>
/// </remarks>
internal class Analyzer
{
    private Shape _shape;

    // OCCT declares this map without a hasher: the default one compares shapes with operator== (IsEqual), so a shape
    // met with two orientations (a seam edge, a vertex shared by edges) has one result per orientation, and the face
    // check (which skips shapes already seen with IsSame) puts the context on the first one only
    private readonly IndexedMap<Shape, ResultCheck?> _map =
        new(EqualityComparer<Shape>.Default);

    private bool _isParallel;
    private bool _isExact;

    // Kerf (unit 13K): this check skips the faces ValidMemory knows, and keeps those it finds clean
    private readonly bool _isRemembering;

    /// <summary>The faces this check skipped, as a whole check had found nothing wrong under them (<see cref="ValidMemory"/>).</summary>
    internal int SkippedFaces { get; private set; }

    /// <summary>
    /// For tests only (tests/Shared/FullCheck): told of each check as it finishes, with the shape and whether geometry was
    /// checked, to compare it with the check as it was. Never set in a package.
    /// </summary>
    internal static Action<Analyzer, Shape, bool>? Finished;

    /// <summary>
    /// Checks <paramref name="s"/>; with <paramref name="geomControls"/> false only topological information is
    /// checked. <paramref name="isParallel"/> checks the sub-shapes on several threads;
    /// <paramref name="isExact"/> measures edges on faces exactly (see <see cref="SetExactMethod"/>).
    /// </summary>
    public Analyzer(in Shape s,
                              bool geomControls = true,
                              bool isParallel = false,
                              bool isExact = false)
    {
        _shape = new Shape();
        _isParallel = isParallel;
        _isExact = isExact;
        Init(s, geomControls);
    }

    /// <summary>
    /// Kerf (unit 13K): checks <paramref name="s"/> with its geometry, skipping the frozen faces <see cref="ValidMemory"/>
    /// knows, and keeping those of a check that finds nothing wrong anywhere. Read <see cref="IsClean"/>: for a check that
    /// skipped faces, that's all that stands for the whole shape, and a caller that wants statuses checks again in full.
    /// </summary>
    internal static Analyzer Remembering(in Shape s, bool isParallel) => new(s, isParallel, remembering: true);

    private Analyzer(in Shape s, bool isParallel, bool remembering)
    {
        _shape = new Shape();
        _isParallel = isParallel;
        _isRemembering = remembering;
        Init(s, true);
    }

    /// <summary>
    /// Checks <paramref name="shape"/> again, from scratch; with <paramref name="b"/> false only topological
    /// information is checked.
    /// </summary>
    public void Init(in Shape shape, bool b = true)
    {
        if (shape.IsDefault)
        {
            throw new NullObjectException("BRepCheck_Analyzer::Init() - NULL shape");
        }

        _shape = shape;
        _map.Clear();
        SkippedFaces = 0;
        bool remembering = _isRemembering && b && !_isExact;
        // About ten sub-shapes, each way round, for each face: fewer times to grow the map. A face the memory knows is one
        // entry, with nothing under it (unit 15B: most of a chain's results' faces)
        int nbFaces = 0, known = 0;
        for (var exp = new Explorer(shape, ShapeKind.Face); exp.More(); exp.Next())
        {
            ++nbFaces;
            if (remembering && ValidMemory.Knows(exp.Current()))
            {
                ++known;
            }
        }

        _map.EnsureCapacity(10 * (nbFaces - known) + known);
        Put(shape, b, remembering);
        Perform();
        _isClean = FindClean();
        if (remembering && _isClean)
        {
            Remember();
        }

        // The comparison with the check as it was reads every sub-shape's statuses, which a skipped face has none of
        if (SkippedFaces == 0)
        {
            Finished?.Invoke(this, shape, b);
        }
    }

    /// <summary>
    /// Kerf (unit 13K): true if every status of every sub-shape checked, in every context, is no fault. Stronger than
    /// <see cref="IsValid()"/>, which reads some of them. Found once, when the check is done (unit 15B).
    /// </summary>
    internal bool IsClean => _isClean;

    private bool _isClean;

    private bool FindClean()
    {
        for (int i = 0; i < _map.Count; i++)
        {
            if (_map.ValueAt(i) is { IsClean: false })
            {
                return false;
            }
        }

        return true;
    }

    // After a clean check: what's under each frozen face reads only that face's graph, placement and orientation, and none of
    // it has a fault (ValidMemory)
    private void Remember()
    {
        for (int i = 0; i < _map.Count; i++)
        {
            Shape key = _map.KeyAt(i);
            if (key.Type == ShapeKind.Face && _map.ValueAt(i) is not null)
            {
                ValidMemory.Remember(key);
            }
        }
    }

    /// <summary>
    /// Sets the method that measures the distance between an edge's curves (used by the next <see cref="Init"/>): in
    /// a finite number of points (false, the default: faster, possibly not exact) or exactly with
    /// BRepLib_CheckCurveOnSurface (true: slower; only for same-parameter edges).
    /// </summary>
    public void SetExactMethod(bool isExact) => _isExact = isExact;

    /// <summary>Whether the exact method is selected.</summary>
    public bool IsExactMethod => _isExact;

    /// <summary>Sets the parallel mode (used by the next <see cref="Init"/>).</summary>
    public void SetParallel(bool isParallel) => _isParallel = isParallel;

    /// <summary>Whether the parallel mode is set.</summary>
    public bool IsParallel => _isParallel;

    /// <summary>
    /// True if no fault was found on <paramref name="s"/>, a sub-shape of the checked shape, or on any of its
    /// sub-shapes, on its own or in its context in <paramref name="s"/>. Only the first status of each list is read,
    /// as in OCCT.
    /// </summary>
    public bool IsValid(in Shape s)
    {
        ResultCheck? own = _map.GetValue(s);
        if (own is null && SkippedFaces > 0 && s.Type == ShapeKind.Face)
        {
            // Skipped: a whole check found nothing wrong under it (ValidMemory)
            return true;
        }

        if (own is { } result)
        {
            if (result.Status().ItemAt(0) != StatusCheck.NoError)
            {
                // a voir
                return false;
            }
        }

        for (var theIterator = new Iterator(s); theIterator.More(); theIterator.Next())
        {
            if (!IsValid(theIterator.Value()))
            {
                return false;
            }
        }

        switch (s.Type)
        {
            case ShapeKind.Edge:
            {
                return ValidSub(s, ShapeKind.Vertex);
            }
            case ShapeKind.Face:
            {
                bool valid = ValidSub(s, ShapeKind.Wire);
                valid = valid && ValidSub(s, ShapeKind.Edge);
                valid = valid && ValidSub(s, ShapeKind.Vertex);
                return valid;
            }
            case ShapeKind.Shell:
                break;
            case ShapeKind.Solid:
                return ValidSub(s, ShapeKind.Shell);
            default:
                break;
        }

        return true;
    }

    /// <summary>
    /// True if no fault was found on the shape or any of its sub-shapes: the topology is correct and the edges'
    /// parameterisation is correct (see OCCT's documentation of BRepCheck_Analyzer::IsValid).
    /// </summary>
    public bool IsValid() => IsValid(_shape);

    /// <summary>
    /// The check of <paramref name="subS"/>, a sub-shape of the checked shape (null for compounds and
    /// compsolids). Throws <see cref="NoSuchObjectException"/> for a shape that isn't a sub-shape.
    /// </summary>
    public ResultCheck? Result(in Shape subS) => _map.GetValue(subS);

    /// <summary>Every checked sub-shape with its check (null for compounds and compsolids), in the order checked: the
    /// public <c>HealingOperations.Validate</c>'s report (unit 10L3).</summary>
    internal IEnumerable<(Shape Shape, ResultCheck? Check)> Results()
    {
        for (int i = 0; i < _map.Count; i++)
        {
            yield return (_map.KeyAt(i), _map.ValueAt(i));
        }
    }

    // The exceptions OCCT's catch (Standard_Failure) handles under OCC_CATCH_SIGNALS
    private static bool IsCaught(Exception exception)
        => (Refusal.IsFailure(exception) || exception is NullReferenceException
               or InvalidCastException
               or IndexOutOfRangeException
               or DivideByZeroException);

    private void Put(in Shape shape, bool b, bool remembering)
    {
        if (_map.ContainsKey(shape))
        {
            return;
        }

        if (remembering && shape.Type == ShapeKind.Face && ValidMemory.Knows(shape))
        {
            // Null, as for a compound: IsValid and Perform leave a face with no result alone, and what's under it isn't visited
            _map.Add(shape, null);
            SkippedFaces++;
            return;
        }

        ResultCheck? hr = null;
        switch (shape.Type)
        {
            case ShapeKind.Vertex:
                hr = new VertexCheck(ShapeCasts.Vertex(shape));
                break;
            case ShapeKind.Edge:
            {
                var resEdge = new EdgeCheck(ShapeCasts.Edge(shape));
                resEdge.GeometricControls(b);
                resEdge.SetExactMethod(_isExact);
                hr = resEdge;
                break;
            }
            case ShapeKind.Wire:
            {
                var resWire = new WireCheck(ShapeCasts.Wire(shape));
                resWire.GeometricControls(b);
                hr = resWire;
                break;
            }
            case ShapeKind.Face:
            {
                var resFace = new FaceCheck(ShapeCasts.Face(shape));
                resFace.GeometricControls(b);
                hr = resFace;
                break;
            }
            case ShapeKind.Shell:
                hr = new ShellCheck(ShapeCasts.Shell(shape));
                break;
            case ShapeKind.Solid:
                hr = new SolidCheck(ShapeCasts.Solid(shape));
                break;
            case ShapeKind.CompositeSolid:
            case ShapeKind.Compound:
                break;
            default:
                break;
        }

        _map.Add(shape, hr);

        for (var theIterator = new Iterator(shape); theIterator.More(); theIterator.Next())
        {
            Put(theIterator.Value(), b, remembering); // performs minimum on each shape
        }
    }

    // Sub-shapes, each counted once for each way round it's met: about 40 faces
    private const int MinParallelSize = 500;

    private void Perform()
    {
        int mapSize = _map.Count;
        // Handing a small shape to the pool costs more than it saves, and the result is the same on any number of threads (unit 11R).
        // So a small check has no locks and no copies of the adaptors either. The exact method is asked of the edges as it was: it has its own parallel loop.
        bool onPool = _isParallel && mapSize >= MinParallelSize;
        if (onPool || (_isParallel && _isExact))
        {
            for (int i = 0; i < mapSize; ++i)
            {
                _map.ValueAt(i)?.SetParallel(true);
            }
        }

        if (!onPool)
        {
            new BRepCheck_ParallelAnalyzer(_map).Perform(0, mapSize);
            return;
        }

        const int minTaskSize = 10;
        // OSD_ThreadPool::DefaultPool()->NbThreads() is the number of logical processors
        int nbThreads = OsdParallel.LogicalProcessorCount;
        int nbTasks = nbThreads * 10;
        int taskSize = (int)Math.Ceiling((double)mapSize / nbTasks);
        if (taskSize < minTaskSize)
        {
            taskSize = minTaskSize;
            nbTasks = (int)Math.Ceiling((double)mapSize / taskSize);
        }

        var arrayOfArray = new NCollection_Array1<Shape[]>(0, nbTasks - 1);
        // OCCT's arrays are default-constructed empty: chunks past the last shape stay empty
        for (int i = 0; i < nbTasks; ++i)
        {
            arrayOfArray[i] = [];
        }

        for (int i = 1; i <= mapSize; ++i)
        {
            int vectIndex = (i - 1) / taskSize;
            int shapeIndex = (i - 1) % taskSize;
            if (shapeIndex == 0)
            {
                int vectorSize = taskSize;
                int tailSize = mapSize - vectIndex * taskSize;
                if (tailSize < taskSize)
                {
                    vectorSize = tailSize;
                }

                arrayOfArray[vectIndex] = new Shape[vectorSize];
            }

            arrayOfArray[vectIndex][shapeIndex] = _map.KeyAt(i - 1);
        }

        var parallelAnalyzer = new BRepCheck_ParallelAnalyzer(_map);
        OsdParallel.For(0,
                        arrayOfArray.Length(),
                        vectorIndex => parallelAnalyzer.Perform(arrayOfArray[vectorIndex]));
    }

    private bool ValidSub(in Shape s, ShapeKind subType)
    {
        var itl = new NCollection_List<StatusCheck>.Iterator();
        var exp = new Explorer();
        for (exp.Init(s, subType); exp.More(); exp.Next())
        {
            ResultCheck rv = _map.GetValue(exp.Current())!;
            for (rv.InitContextIterator(); rv.MoreShapeInContext(); rv.NextShapeInContext())
            {
                if (rv.ContextualShape().IsSame(s))
                {
                    break;
                }
            }

            if (!rv.MoreShapeInContext())
            {
                break;
            }

            for (itl.Initialize(rv.StatusOnShape()); itl.More(); itl.Next())
            {
                if (itl.Value() != StatusCheck.NoError)
                {
                    return false;
                }
            }
        }

        return true;
    }

    /// <summary>OCCT's functor for multi-threaded execution: checks one chunk of the sub-shapes in their contexts.</summary>
    private sealed class BRepCheck_ParallelAnalyzer
    {
        private readonly IndexedMap<Shape, ResultCheck?> _map;

        public BRepCheck_ParallelAnalyzer(IndexedMap<Shape, ResultCheck?> map)
        {
            _map = map;
        }

        /// <summary>A status list of a result, read under the result's lock in parallel mode.</summary>
        private static bool HasStatusOnShape(ResultCheck result, in Shape shape,
                                             Func<StatusCheck, bool> stop)
        {
            bool locked = result.IsParallel;
            if (locked)
            {
                Monitor.Enter(result._mutex);
            }

            try
            {
                if (result.IsStatusOnShape(shape))
                {
                    var itl = new NCollection_List<StatusCheck>.Iterator(result.StatusOnShape(shape));
                    for (; itl.More(); itl.Next())
                    {
                        if (stop(itl.Value()))
                        {
                            return true;
                        }
                    }
                }

                return false;
            }
            finally
            {
                if (locked)
                {
                    Monitor.Exit(result._mutex);
                }
            }
        }

        /// <summary>The sub-shapes from <paramref name="first"/> up to <paramref name="end"/>, in the map's order, here on this thread.</summary>
        public void Perform(int first, int end)
        {
            var mapS = new IndexedSet<Shape>(ShapeHasher.Instance);
            for (int i = first; i < end; ++i)
            {
                // Kerf: a check of a large shape is seconds (decision 1855)
                if ((i & 63) == 0)
                {
                    Cancellation.ThrowIfRequested();
                }

                Perform(_map.KeyAt(i), _map.ValueAt(i), mapS);
            }
        }

        /// <summary>The given sub-shapes, here on this thread.</summary>
        public void Perform(Shape[] shapes)
        {
            var mapS = new IndexedSet<Shape>(ShapeHasher.Instance);
            for (int i = 0; i < shapes.Length; ++i)
            {
                Perform(shapes[i], _map.GetValue(shapes[i]), mapS);
            }
        }

        // mapS: scratch, kept from one sub-shape to the next
        private void Perform(in Shape shape, ResultCheck? result, IndexedSet<Shape> mapS)
        {
            var exp = new Explorer();
            ShapeKind type = shape.Type;
            {
                switch (type)
                {
                    case ShapeKind.Vertex:
                    {
                        // There is no need to check anything.
                        break;
                    }
                    case ShapeKind.Edge:
                    {
                        try
                        {
                            var resEdge = (EdgeCheck)result!;
                            StatusCheck ste = resEdge.CheckPolygonOnTriangulation(ShapeCasts.Edge(shape));
                            if (ste != StatusCheck.NoError)
                            {
                                resEdge.SetStatus(ste);
                            }
                        }
                        catch (Exception exception) when (IsCaught(exception))
                        {
                            result?.SetFailStatus(shape);
                        }

                        mapS.Clear();
                        for (exp.Init(shape, ShapeKind.Vertex); exp.More(); exp.Next())
                        {
                            Shape vertex = exp.Current();
                            ResultCheck? resOfVertex = _map.GetValue(vertex);
                            try
                            {
                                if (mapS.TryAdd(vertex))
                                {
                                    resOfVertex!.InContext(shape, isFoundThere: true);
                                }
                            }
                            catch (Exception exception) when (IsCaught(exception))
                            {
                                result?.SetFailStatus(shape);

                                if (resOfVertex is not null)
                                {
                                    resOfVertex.SetFailStatus(vertex);
                                    resOfVertex.SetFailStatus(shape);
                                }
                            }
                        }

                        break;
                    }
                    case ShapeKind.Wire:
                    {
                        break;
                    }
                    case ShapeKind.Face when result is null:
                    {
                        // Kerf (unit 13K): skipped, as a whole check found nothing wrong under it (ValidMemory)
                        break;
                    }
                    case ShapeKind.Face:
                    {
                        mapS.Clear();
                        for (exp.Init(shape, ShapeKind.Vertex); exp.More(); exp.Next())
                        {
                            ResultCheck? faceVertexRes = _map.GetValue(exp.Current());
                            try
                            {
                                if (mapS.TryAdd(exp.Current()))
                                {
                                    faceVertexRes!.InContext(shape, isFoundThere: true);
                                }
                            }
                            catch (Exception exception) when (IsCaught(exception))
                            {
                                result?.SetFailStatus(shape);

                                if (faceVertexRes is not null)
                                {
                                    faceVertexRes.SetFailStatus(exp.Current());
                                    faceVertexRes.SetFailStatus(shape);
                                }
                            }
                        }

                        bool performwire = true;
                        bool isInvalidTolerance = false;
                        mapS.Clear();
                        for (exp.Init(shape, ShapeKind.Edge); exp.More(); exp.Next())
                        {
                            ResultCheck? faceEdgeRes = _map.GetValue(exp.Current());
                            try
                            {
                                if (mapS.TryAdd(exp.Current()))
                                {
                                    faceEdgeRes!.InContext(shape, isFoundThere: true);

                                    if (performwire)
                                    {
                                        if (HasStatusOnShape(faceEdgeRes,
                                                             shape,
                                                             ste => ste == StatusCheck.NoCurveOnSurface
                                                                    || ste == StatusCheck.InvalidCurveOnSurface
                                                                    || ste == StatusCheck.InvalidRange
                                                                    || ste == StatusCheck.InvalidCurveOnClosedSurface))
                                        {
                                            performwire = false;
                                        }
                                    }
                                }
                            }
                            catch (Exception exception) when (IsCaught(exception))
                            {
                                result?.SetFailStatus(shape);

                                if (faceEdgeRes is not null)
                                {
                                    faceEdgeRes.SetFailStatus(exp.Current());
                                    faceEdgeRes.SetFailStatus(shape);
                                }
                            }
                        }

                        bool orientofwires = performwire;
                        for (exp.Init(shape, ShapeKind.Wire); exp.More(); exp.Next())
                        {
                            ResultCheck? faceWireRes = _map.GetValue(exp.Current());
                            try
                            {
                                faceWireRes!.InContext(shape, isFoundThere: true);

                                if (orientofwires)
                                {
                                    if (HasStatusOnShape(faceWireRes, shape, ste => ste != StatusCheck.NoError))
                                    {
                                        orientofwires = false;
                                    }
                                }
                            }
                            catch (Exception exception) when (IsCaught(exception))
                            {
                                result?.SetFailStatus(shape);

                                if (faceWireRes is not null)
                                {
                                    faceWireRes.SetFailStatus(exp.Current());
                                    faceWireRes.SetFailStatus(shape);
                                }
                            }
                        }

                        try
                        {
                            var faceRes = (FaceCheck)result!;
                            if (isInvalidTolerance)
                            {
                                faceRes.SetStatus(StatusCheck.InvalidToleranceValue);
                            }
                            else if (performwire)
                            {
                                if (orientofwires)
                                {
                                    faceRes.OrientationOfWires(true); // on enregistre
                                }
                                else
                                {
                                    faceRes.SetUnorientable();
                                }
                            }
                            else
                            {
                                faceRes.SetUnorientable();
                            }
                        }
                        catch (Exception exception) when (IsCaught(exception))
                        {
                            result?.SetFailStatus(shape);

                            for (exp.Init(shape, ShapeKind.Wire); exp.More(); exp.Next())
                            {
                                ResultCheck? faceCatchRes = _map.GetValue(exp.Current());
                                if (faceCatchRes is not null)
                                {
                                    faceCatchRes.SetFailStatus(exp.Current());
                                    faceCatchRes.SetFailStatus(shape);
                                    result!.SetFailStatus(exp.Current());
                                }
                            }
                        }

                        break;
                    }
                    case ShapeKind.Shell:
                    {
                        break;
                    }
                    case ShapeKind.Solid:
                    {
                        exp.Init(shape, ShapeKind.Shell);
                        for (; exp.More(); exp.Next())
                        {
                            Shape shell = exp.Current();
                            ResultCheck? solidRes = _map.GetValue(shell);
                            try
                            {
                                solidRes!.InContext(shape, isFoundThere: true);
                            }
                            catch (Exception exception) when (IsCaught(exception))
                            {
                                result?.SetFailStatus(shape);

                                if (solidRes is not null)
                                {
                                    solidRes.SetFailStatus(exp.Current());
                                    solidRes.SetFailStatus(shape);
                                }
                            }
                        }

                        break;
                    }
                    default:
                    {
                        break;
                    }
                }
            }
        }
    }
}
