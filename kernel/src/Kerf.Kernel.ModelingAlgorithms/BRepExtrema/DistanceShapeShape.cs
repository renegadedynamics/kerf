// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepExtrema/BRepExtrema_DistShapeShape.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepExtrema/BRepExtrema_DistShapeShape.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1996-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Containment;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// The minimum distance between two shapes (compound, compsolid, solid, shell, face, wire, edge or vertex): its
/// value, and the pairs of points that realise it with their supports and parameters.
/// </summary>
/// <remarks>
/// <para>
/// A working object (decision 21). It only reads the shapes. The supports it returns are sub-shapes of the inputs,
/// except for an infinite edge or face facing a finite one, whose support is a trimmed copy built and frozen by
/// <see cref="DistanceSS"/>.
/// </para>
/// <para>
/// OCCT splits the work into tasks by the number of threads of OSD_ThreadPool's default pool, in single-threaded mode
/// too, and the split decides which pairs of sub-shapes are measured and in which order the solutions come. The port
/// takes <c>OSD_Parallel.NbLogicalProcessors()</c> (<see cref="Environment.ProcessorCount"/>), as that pool does
/// (one thread per logical processor), so it splits as native OCCT does on the same machine, serial or parallel. In
/// multi-threaded mode the solid treatment's result depends on which thread finds an inner point first, as in OCCT.
/// </para>
/// </remarks>
internal sealed class DistanceShapeShape
{
    private double _distRef;
    private bool _isDone;
    private readonly NCollection_Sequence<SolutionElem> _solutionsShape1 = new();
    private readonly NCollection_Sequence<SolutionElem> _solutionsShape2 = new();
    private bool _innerSol;
    private double _unprovenBelow = double.PositiveInfinity; // Kerf: see UnprovenBelow
    private bool _insideUndecided; // Kerf: see InsideUndecided
    private double _provedFloor = double.PositiveInfinity; // Kerf: see ProvedFloor
    private double _boundaryGap; // Kerf: see BoundaryGap
    private double _onBoundary = double.PositiveInfinity; // Kerf: see OnBoundary
    private double _classifierMargin; // Kerf: see ClassifierMargin
    private readonly List<(Shape A, Shape B, double Lower)> _open = []; // Kerf: the pairs whose searches left a bound
    private readonly List<(Shape A, Shape B, bool CoversA, bool CoversB)> _measured = []; // Kerf: the pairs measured
    private readonly List<(Shape A, Shape B)> _relying = []; // Kerf: the pairs with a face proved by its edges' curves (BoundaryGap)
    private double _eps;
    private Shape _shape1;
    private Shape _shape2;
    private readonly IndexedSet<Shape> _mapV1 = new(ShapeHasher.Instance);
    private readonly IndexedSet<Shape> _mapV2 = new(ShapeHasher.Instance);
    private readonly IndexedSet<Shape> _mapE1 = new(ShapeHasher.Instance);
    private readonly IndexedSet<Shape> _mapE2 = new(ShapeHasher.Instance);
    private readonly IndexedSet<Shape> _mapF1 = new(ShapeHasher.Instance);
    private readonly IndexedSet<Shape> _mapF2 = new(ShapeHasher.Instance);
    private bool _isInitS1;
    private bool _isInitS2;
    private readonly NCollection_Array1<Box> _bv1 = new();
    private readonly NCollection_Array1<Box> _bv2 = new();
    private readonly NCollection_Array1<Box> _be1 = new();
    private readonly NCollection_Array1<Box> _be2 = new();
    private readonly NCollection_Array1<Box> _bf1 = new();
    private readonly NCollection_Array1<Box> _bf2 = new();
    private bool _isMultiThread;
    private bool _solidsWithin; // Kerf: see SetSolidsWithin
    private DistanceWork? _kept; // Kerf: see KeepS2

    /// <summary>OSD_ThreadPool::DefaultPool()->NbThreads(): one thread per logical processor.</summary>
    private static int ThreadCount => OsdParallel.LogicalProcessorCount;

    //=================================================================================================

    private static void Decomposition(in Shape s,
                                      IndexedSet<Shape> mapV,
                                      IndexedSet<Shape> mapE,
                                      IndexedSet<Shape> mapF)
    {
        mapV.Clear();
        mapE.Clear();
        mapF.Clear();
        Exploration.MapShapes(s, ShapeKind.Vertex, mapV);
        Exploration.MapShapes(s, ShapeKind.Edge, mapE);
        Exploration.MapShapes(s, ShapeKind.Face, mapF);
    }

    private static void BoxCalculation(IndexedSet<Shape> map, NCollection_Array1<Box> sBox)
    {
        for (int i = 1; i <= map.Count; i++)
        {
            var box = new Box();
            Bounds.Add(map[i - 1], ref box);
            // Kerf (decision 2949): a face's box may be made from its edges' curves, enlarged by their tolerances, but its
            // own region, bounded by its pcurves, can stand out of that by as much as an edge's gap is past its tolerance:
            // so a face's box is enlarged by Beyond more, as the edges' gaps are looked for, or a pair whose only nearer
            // points are in that margin would be set aside by its boxes, its gaps never counted
            if (!box.IsVoid && map[i - 1].Type == ShapeKind.Face)
            {
                box.Enlarge(box.GetGap() + Beyond);
            }

            sBox[i] = box;
        }
    }

    private static double DistanceInitiale(in Vertex v1, in Vertex v2)
        => Tool.Pnt(v1).DistanceTo(Tool.Pnt(v2));

    /// <summary>A pair of sub-shapes to check, with the distance between their boxes.</summary>
    private readonly record struct BRepExtrema_CheckPair(int Index1, int Index2, double Distance);

    private readonly record struct IndexBand(int First, int Last);

    private sealed class ThreadSolution
    {
        public readonly NCollection_Array1<NCollection_Sequence<SolutionElem>> Shape1;
        public readonly NCollection_Array1<NCollection_Sequence<SolutionElem>> Shape2;
        public readonly NCollection_Array1<double> Dist;
        public readonly List<(Shape A, Shape B, double Lower)>[] Open; // Kerf: each task's pairs left a bound (DistanceSS.UnprovenBelow)
        public readonly List<(Shape A, Shape B, bool CoversA, bool CoversB)>[] Measured; // Kerf: each task's pairs measured
        public readonly List<(Shape A, Shape B)>[] Relying; // Kerf: each task's pairs whose faces' boundaries were their edges' curves
        public readonly double[] ProvedFloor; // Kerf: each task's least proved floor (DistanceSS.ProvedFloor)
        public readonly double[] OnBoundary; // Kerf: each task's nearest foot on a boundary (DistanceSS.OnBoundary)

        public ThreadSolution(int taskNum)
        {
            Open = new List<(Shape, Shape, double)>[taskNum];
            Measured = new List<(Shape, Shape, bool, bool)>[taskNum];
            Relying = new List<(Shape, Shape)>[taskNum];
            ProvedFloor = new double[taskNum];
            Array.Fill(ProvedFloor, double.PositiveInfinity);
            OnBoundary = new double[taskNum];
            Array.Fill(OnBoundary, double.PositiveInfinity);
            for (int i = 0; i < taskNum; i++)
            {
                Open[i] = [];
                Measured[i] = [];
                Relying[i] = [];
            }

            Shape1 = new NCollection_Array1<NCollection_Sequence<SolutionElem>>(0, taskNum - 1);
            Shape2 = new NCollection_Array1<NCollection_Sequence<SolutionElem>>(0, taskNum - 1);
            for (int i = 0; i < taskNum; i++)
            {
                Shape1[i] = new NCollection_Sequence<SolutionElem>();
                Shape2[i] = new NCollection_Sequence<SolutionElem>();
            }
            Dist = new NCollection_Array1<double>(0, taskNum - 1);
            Dist.Init(double.MaxValue);
        }
    }

    private sealed class VertexFunctor
    {
        public readonly NCollection_Array1<IndexBand> BandArray;
        public readonly ThreadSolution Solution;
        public IndexedSet<Shape>? Map1;
        public IndexedSet<Shape>? Map2;
        public readonly ProgressScope Scope;
        public readonly NCollection_Array1<ProgressRange> Ranges;
        public double Eps;
        public double StartDist;

        public VertexFunctor(NCollection_Array1<IndexBand> bandArray, ProgressRange range)
        {
            BandArray = bandArray;
            Solution = new ThreadSolution(bandArray.Length());
            Scope = new ProgressScope(range, "Vertices distances calculating", bandArray.Length());
            Ranges = new NCollection_Array1<ProgressRange>(0, bandArray.Length() - 1);
            Eps = global::Kerf.Engine.Foundation.Precision.Confusion();
            StartDist = 0.0;
            for (int i = 0; i < bandArray.Length(); ++i)
            {
                Ranges.SetValue(i, Scope.Next());
            }
        }

        public void Invoke(int index)
        {
            int count2 = Map2!.Count;
            int first = BandArray.Value(index).First;
            int last = BandArray.Value(index).Last;
            Solution.Dist[index] = StartDist;

            using var scope = new ProgressScope(Ranges[index], null, (double)last - first);

            for (int idx1 = first; idx1 <= last; ++idx1)
            {
                if (!scope.More())
                {
                    break;
                }
                scope.Next();

                Vertex vertex1 = ShapeCasts.Vertex(Map1![idx1 - 1]);
                Point3D point1 = Tool.Pnt(vertex1);
                for (int idx2 = 1; idx2 <= count2; ++idx2)
                {
                    Vertex vertex2 = ShapeCasts.Vertex(Map2[idx2 - 1]);
                    Point3D point2 = Tool.Pnt(vertex2);
                    double dist = point1.DistanceTo(point2);
                    {
                        if (dist <= Solution.Dist[index] - Eps) // Kerf (decision 2733): OCCT's <, which with the else below lost d = ref - eps
                        {
                            var sol1 = new SolutionElem(dist, point1, SupportType.IsVertex, vertex1);
                            var sol2 = new SolutionElem(dist, point2, SupportType.IsVertex, vertex2);

                            Solution.Shape1[index].Clear();
                            Solution.Shape2[index].Clear();
                            Solution.Shape1[index].Append(sol1);
                            Solution.Shape2[index].Append(sol2);

                            Solution.Dist[index] = dist;
                        }
                        else if (Math.Abs(dist - Solution.Dist[index]) < Eps)
                        {
                            var sol1 = new SolutionElem(dist, point1, SupportType.IsVertex, vertex1);
                            var sol2 = new SolutionElem(dist, point2, SupportType.IsVertex, vertex2);
                            Solution.Shape1[index].Append(sol1);
                            Solution.Shape2[index].Append(sol2);

                            if (Solution.Dist[index] > dist)
                            {
                                Solution.Dist[index] = dist;
                            }
                        }
                    }
                }
            }
        }
    }

    //=================================================================================================

    private bool DistanceVertVert(IndexedSet<Shape> map1,
                                  IndexedSet<Shape> map2,
                                  ProgressRange range)
    {
        int count1 = map1.Count;
        int minTaskSize = count1 < 10 ? count1 : 10;
        int nbThreads = ThreadCount;
        int nbTasks = nbThreads;
        int taskSize = (int)Math.Ceiling((double)count1 / nbTasks);
        if (taskSize < minTaskSize)
        {
            taskSize = minTaskSize;
            nbTasks = (int)Math.Ceiling((double)count1 / taskSize);
        }

        int firstIndex = 1;
        var bandArray = new NCollection_Array1<IndexBand>(0, nbTasks - 1);
        using var distScope = new ProgressScope(range, null, 1);

        for (int i = 0; i < bandArray.Length(); ++i)
        {
            if (count1 < firstIndex + taskSize - 1)
            {
                taskSize = count1 - firstIndex + 1;
            }
            bandArray.SetValue(i, new IndexBand(firstIndex, firstIndex + taskSize - 1));
            firstIndex += taskSize;
        }

        var functor = new VertexFunctor(bandArray, distScope.Next());
        functor.Map1 = map1;
        functor.Map2 = map2;
        functor.StartDist = _distRef;
        functor.Eps = _eps;

        OsdParallel.For(0, nbTasks, functor.Invoke, !_isMultiThread);
        functor.Scope.Close();
        if (!distScope.More())
        {
            return false;
        }
        for (int i = 0; i < functor.Solution.Dist.Length(); ++i)
        {
            double dist = functor.Solution.Dist[i];
            if (dist <= _distRef - _eps) // Kerf (decision 2733): as above
            {
                _solutionsShape1.Clear();
                _solutionsShape2.Clear();
                _solutionsShape1.Append(functor.Solution.Shape1[i]);
                _solutionsShape2.Append(functor.Solution.Shape2[i]);
                _distRef = dist;
            }
            else if (Math.Abs(dist - _distRef) < _eps)
            {
                _solutionsShape1.Append(functor.Solution.Shape1[i]);
                _solutionsShape2.Append(functor.Solution.Shape2[i]);
                _distRef = dist;
            }
        }
        return true;
    }

    //=================================================================================================

    private sealed class DistanceFunctor
    {
        public readonly NCollection_Array1<NCollection_Array1<BRepExtrema_CheckPair>> ArrayOfArrays;
        public readonly ThreadSolution Solution;
        public IndexedSet<Shape>? Map1;
        public IndexedSet<Shape>? Map2;
        public NCollection_Array1<Box>? LBox1;
        public NCollection_Array1<Box>? LBox2;
        public readonly ProgressScope Scope;
        public readonly NCollection_Array1<ProgressRange> Ranges;
        public double Eps;
        public double StartDist;

        // Kerf (decision 3072): what this computation's pairs share, dropped with the functor unless kept (KeepS2)
        public readonly DistanceWork Work;

        // Kerf (decision 3072, review 1's F1): the face of a vertex–face pair, whose extremas the pairs share; null otherwise
        private Face? PairFace(in BRepExtrema_CheckPair pair)
        {
            Shape a = Map1![pair.Index1 - 1], b = Map2![pair.Index2 - 1];
            return a.Type == ShapeKind.Vertex && b.Type == ShapeKind.Face ? ShapeCasts.Face(b)
                : a.Type == ShapeKind.Face && b.Type == ShapeKind.Vertex ? ShapeCasts.Face(a) : null;
        }

        // Counts every vertex–face pair's face before the pairs run, so a face's shared extremas go once its last pair is done
        public void ExpectPairs()
        {
            for (int index = 0; index < ArrayOfArrays.Length(); index++)
            {
                for (int i = 0; i < ArrayOfArrays.Value(index).Length(); i++)
                {
                    if (PairFace(ArrayOfArrays.Value(index).Value(i)) is { } face)
                    {
                        Work.Expect(face);
                    }
                }
            }
        }

        // The pairs from i on in this band that won't run: done for the faces' counts
        private void Skip(int index, int i)
        {
            for (; i < ArrayOfArrays.Value(index).Length(); i++)
            {
                if (PairFace(ArrayOfArrays.Value(index).Value(i)) is { } face)
                {
                    Work.Done(face);
                }
            }
        }

        public DistanceFunctor(NCollection_Array1<NCollection_Array1<BRepExtrema_CheckPair>> arrayOfArrays,
                               DistanceWork? kept, ProgressRange range)
        {
            Work = kept ?? new DistanceWork();
            ArrayOfArrays = arrayOfArrays;
            Solution = new ThreadSolution(ArrayOfArrays.Length());
            Scope = new ProgressScope(range, "Shapes distances calculating", arrayOfArrays.Length());
            Ranges = new NCollection_Array1<ProgressRange>(0, arrayOfArrays.Length() - 1);
            Eps = global::Kerf.Engine.Foundation.Precision.Confusion();
            StartDist = 0.0;
            for (int i = 0; i < arrayOfArrays.Length(); ++i)
            {
                Ranges.SetValue(i, Scope.Next());
            }
        }

        public void Invoke(int index)
        {
            using var scope = new ProgressScope(Ranges[index], null, ArrayOfArrays.Value(index).Length());
            Solution.Dist[index] = StartDist;
            for (int i = 0; i < ArrayOfArrays.Value(index).Length(); i++)
            {
                if (!scope.More())
                {
                    Skip(index, i);
                    return;
                }
                scope.Next();
                BRepExtrema_CheckPair pair = ArrayOfArrays.Value(index).Value(i);
                if (pair.Distance > Solution.Dist[index] + Eps)
                {
                    Skip(index, i);
                    break; // early search termination
                }
                Box box1 = LBox1!.Value(pair.Index1);
                Box box2 = LBox2!.Value(pair.Index2);
                Shape shape1 = Map1![pair.Index1 - 1];
                Shape shape2 = Map2![pair.Index2 - 1];
                var distTool = new DistanceSS(shape1, shape2, box1, box2, Solution.Dist[index], Eps, work: Work);
                if (PairFace(pair) is { } pairFace)
                {
                    Work.Done(pairFace);
                }
                if (distTool.UnprovenBelow < double.PositiveInfinity)
                {
                    Solution.Open[index].Add((shape1, shape2, distTool.UnprovenBelow));
                }

                Solution.Measured[index].Add((shape1, shape2, distTool.CoversFirst, distTool.CoversSecond));
                if (!distTool.Whole && (shape1.Type == ShapeKind.Face || shape2.Type == ShapeKind.Face))
                {
                    Solution.Relying[index].Add((shape1, shape2));
                }

                Solution.ProvedFloor[index] = Math.Min(Solution.ProvedFloor[index], distTool.ProvedFloor);
                Solution.OnBoundary[index] = Math.Min(Solution.OnBoundary[index], distTool.OnBoundary);

                double dist = distTool.DistValue();
                if (distTool.IsDone)
                {
                    if (dist <= Solution.Dist[index] - Eps) // Kerf (decision 2733): OCCT's <, which with the else below lost d = ref - eps
                    {
                        Solution.Shape1[index].Clear();
                        Solution.Shape2[index].Clear();

                        var seq1 = new NCollection_Sequence<SolutionElem>(distTool.InternalSeq1Value());
                        var seq2 = new NCollection_Sequence<SolutionElem>(distTool.InternalSeq2Value());

                        Solution.Shape1[index].Append(seq1);
                        Solution.Shape2[index].Append(seq2);

                        Solution.Dist[index] = distTool.DistValue();
                    }
                    else if (Math.Abs(dist - Solution.Dist[index]) < Eps)
                    {
                        var seq1 = new NCollection_Sequence<SolutionElem>(distTool.InternalSeq1Value());
                        var seq2 = new NCollection_Sequence<SolutionElem>(distTool.InternalSeq2Value());

                        Solution.Shape1[index].Append(seq1);
                        Solution.Shape2[index].Append(seq2);
                        if (Solution.Dist[index] > dist)
                        {
                            Solution.Dist[index] = dist;
                        }
                    }
                }
            }
        }
    }

    //=================================================================================================

    private sealed class DistancePairFunctor
    {
        public readonly NCollection_Array1<IndexBand> BandArray;
        public readonly NCollection_Array1<List<BRepExtrema_CheckPair>> PairList;
        public NCollection_Array1<Box>? LBox1;
        public NCollection_Array1<Box>? LBox2;
        public readonly ProgressScope Scope;
        public readonly NCollection_Array1<ProgressRange> Ranges;
        public double DistRef;
        public double Eps;

        public DistancePairFunctor(NCollection_Array1<IndexBand> bandArray, ProgressRange range)
        {
            BandArray = bandArray;
            PairList = new NCollection_Array1<List<BRepExtrema_CheckPair>>(0, bandArray.Length() - 1);
            for (int i = 0; i < bandArray.Length(); ++i)
            {
                PairList[i] = new List<BRepExtrema_CheckPair>();
            }
            Scope = new ProgressScope(range, "Boxes distances calculating", bandArray.Length());
            Ranges = new NCollection_Array1<ProgressRange>(0, bandArray.Length() - 1);
            DistRef = 0;
            Eps = global::Kerf.Engine.Foundation.Precision.Confusion();
            for (int i = 0; i < bandArray.Length(); ++i)
            {
                Ranges.SetValue(i, Scope.Next());
            }
        }

        public void Invoke(int index)
        {
            int first = BandArray.Value(index).First;
            int last = BandArray.Value(index).Last;

            using var scope = new ProgressScope(Ranges[index], null, (double)last - first);

            for (int idx1 = first; idx1 <= last; ++idx1)
            {
                if (!scope.More())
                {
                    break;
                }
                scope.Next();

                for (int idx2 = 1; idx2 <= LBox2!.Length(); ++idx2)
                {
                    Box box1 = LBox1!.Value(idx1);
                    Box box2 = LBox2.Value(idx2);
                    if (box1.IsVoid || box2.IsVoid)
                    {
                        continue;
                    }

                    double dist = box1.Distance(box2);
                    if (dist - DistRef < Eps)
                    {
                        PairList[index].Add(new BRepExtrema_CheckPair(idx1, idx2, dist));
                    }
                }
            }
        }

        public int ListSize()
        {
            int size = 0;
            for (int i = PairList.Lower(); i <= PairList.Upper(); ++i)
            {
                size += PairList[i].Count;
            }
            return size;
        }
    }

    //=================================================================================================

    private bool DistanceMapMap(IndexedSet<Shape> map1,
                                IndexedSet<Shape> map2,
                                NCollection_Array1<Box> lBox1,
                                NCollection_Array1<Box> lBox2,
                                ProgressRange range)
    {
        int count1 = map1.Count;
        int count2 = map2.Count;

        if (count1 == 0 || count2 == 0)
        {
            return true;
        }

        using var twinScope = new ProgressScope(range, null, 1.0);

        int nbThreads = ThreadCount;
        int minPairTaskSize = count1 < 10 ? count1 : 10;
        int nbPairTasks = nbThreads;
        int pairTaskSize = (int)Math.Ceiling((double)count1 / nbPairTasks);
        if (pairTaskSize < minPairTaskSize)
        {
            pairTaskSize = minPairTaskSize;
            nbPairTasks = (int)Math.Ceiling((double)count1 / pairTaskSize);
        }

        int firstIndex = 1;
        var bandArray = new NCollection_Array1<IndexBand>(0, nbPairTasks - 1);

        for (int i = 0; i < bandArray.Length(); ++i)
        {
            if (count1 < firstIndex + pairTaskSize - 1)
            {
                pairTaskSize = count1 - firstIndex + 1;
            }
            bandArray.SetValue(i, new IndexBand(firstIndex, firstIndex + pairTaskSize - 1));
            firstIndex += pairTaskSize;
        }

        twinScope.Next(0.15);
        var pairFunctor = new DistancePairFunctor(bandArray, twinScope.Next(0.15));
        pairFunctor.LBox1 = lBox1;
        pairFunctor.LBox2 = lBox2;
        pairFunctor.DistRef = _distRef;
        pairFunctor.Eps = _eps;

        OsdParallel.For(0, nbPairTasks, pairFunctor.Invoke, !_isMultiThread);
        pairFunctor.Scope.Close();
        if (!twinScope.More())
        {
            return false;
        }
        int listSize = pairFunctor.ListSize();
        if (listSize == 0)
        {
            return true;
        }
        var pairList = new BRepExtrema_CheckPair[listSize];
        int listIndex = 0;
        for (int i = 0; i < pairFunctor.PairList.Length(); ++i)
        {
            for (int j = 0; j < pairFunctor.PairList[i].Count; ++j)
            {
                pairList[listIndex] = pairFunctor.PairList[i][j];
                ++listIndex;
            }
        }

        // std::stable_sort by the distance (LINQ's OrderBy is a stable sort)
        pairList = [.. pairList.OrderBy(static pair => pair.Distance)];

        int mapSize = pairList.Length;
        int nbTasks = mapSize < nbThreads ? mapSize : nbThreads;
        int taskSize = (int)Math.Ceiling((double)mapSize / nbTasks);

        var arrayOfArray = new NCollection_Array1<NCollection_Array1<BRepExtrema_CheckPair>>(0, nbTasks - 1);
        for (int i = 0; i < nbTasks; ++i)
        {
            arrayOfArray[i] = new NCollection_Array1<BRepExtrema_CheckPair>();
        }
        // Since aPairList is sorted in ascending order of distances between Bnd_Boxes,
        // BRepExtrema_CheckPair are distributed to tasks one by one from smallest to largest,
        // and not ranges, as for DistancePairFunctor.
        // Since aMapSize may not be divisible entirely by the number of tasks,
        // some tasks should receive one BRepExtrema_CheckPair less than the rest.
        // aLastRowLimit defines the task number from which to start tasks containing
        // fewer BRepExtrema_CheckPair
        int lastRowLimit = ((mapSize % nbTasks) == 0) ? nbTasks : (mapSize % nbTasks);
        for (int i = 0; i < taskSize; ++i)
        {
            for (int j = 0; j < nbTasks; ++j)
            {
                if (i == 0)
                {
                    int vectorSize = taskSize;
                    if (j >= lastRowLimit)
                    {
                        vectorSize--;
                    }
                    arrayOfArray[j].Resize(0, vectorSize - 1, false);
                }
                if (i < arrayOfArray[j].Length())
                {
                    arrayOfArray[j][i] = pairList[i * nbTasks + j];
                }
                else
                {
                    break;
                }
            }
        }
        var functor = new DistanceFunctor(arrayOfArray, _kept, twinScope.Next(0.85));
        functor.Map1 = map1;
        functor.Map2 = map2;
        functor.LBox1 = lBox1;
        functor.LBox2 = lBox2;
        functor.Eps = _eps;
        functor.StartDist = _distRef;
        functor.ExpectPairs();

        OsdParallel.For(0, nbTasks, functor.Invoke, !_isMultiThread);
        functor.Scope.Close();
        if (!twinScope.More())
        {
            return false;
        }

        for (int i = 0; i < functor.Solution.Dist.Length(); ++i)
        {
            _open.AddRange(functor.Solution.Open[i]);
            _provedFloor = Math.Min(_provedFloor, functor.Solution.ProvedFloor[i]);
            _onBoundary = Math.Min(_onBoundary, functor.Solution.OnBoundary[i]);
            _measured.AddRange(functor.Solution.Measured[i]);
            _relying.AddRange(functor.Solution.Relying[i]);
            double dist = functor.Solution.Dist[i];
            if (dist <= _distRef - _eps) // Kerf (decision 2733): as above
            {
                _solutionsShape1.Clear();
                _solutionsShape2.Clear();
                _solutionsShape1.Append(functor.Solution.Shape1[i]);
                _solutionsShape2.Append(functor.Solution.Shape2[i]);
                _distRef = dist;
            }
            else if (Math.Abs(dist - _distRef) < _eps)
            {
                _solutionsShape1.Append(functor.Solution.Shape1[i]);
                _solutionsShape2.Append(functor.Solution.Shape2[i]);
                if (_distRef > dist)
                {
                    _distRef = dist;
                }
            }
        }
        return true;
    }

    /// <summary>
    /// Kerf (decision 2735): a bound below the distance to the parts of the faces whose search for a nearer point than
    /// the one found didn't settle (or whose surface couldn't be searched), or infinity where there are none. Where it is
    /// below <see cref="Value"/>, the value isn't proved the least.
    /// </summary>
    public double UnprovenBelow => _unprovenBelow;

    /// <summary>
    /// Kerf (decision 2792): a vertex of one shape within 0.001 of a solid's boundary couldn't be classified in that
    /// solid at the model's tolerance, or one in the box of a solid held couldn't be at all (decision 3471), so it may be
    /// inside and the distance 0. Read only where <see cref="InnerSolution"/> is false: an inner point found elsewhere decides it.
    /// </summary>
    public bool InsideUndecided => _insideUndecided;

    /// <summary>
    /// Kerf (decision 2795): the least distance the pairs' proven searches rule out no nearer than, infinity where none was
    /// searched: the value is proved the least to within itself less this (and less <see cref="UnprovenBelow"/>).
    /// </summary>
    public double ProvedFloor => _provedFloor;

    /// <summary>
    /// Kerf (decision 3473): the nearest foot put on a face's boundary (<see cref="DistanceSS.OnBoundary"/>), or infinity. The
    /// classifier tells no closer than 1e-9 of a face's parameters, so such a foot may be inside, and the distance its own.
    /// </summary>
    public double OnBoundary => _onBoundary;

    /// <summary>
    /// Kerf (decision 2949): how much nearer than <see cref="Value"/> the shapes' faces may be at their boundaries, which
    /// are their pcurves' points on their surfaces while their edges' curves are measured in their place: each shape's
    /// largest gap between the two (<see cref="EdgeGaps.Band"/>) over the edges of its faces, in the pairs whose proof read
    /// those boundaries as the edges' curves, whose boxes are within the value of the pair's other shape's, the two added;
    /// 0 where there are none, or a point was found inside a solid.
    /// </summary>
    public double BoundaryGap => _boundaryGap;

    /// <summary>
    /// Kerf (decision 2949, amending 2751): the largest tolerance of a solid's edges and vertices within which a vertex of
    /// the other shape was classified as on it, where that could put the distance where 0 is right: those whose boxes
    /// (each enlarged by its tolerance) hold a vertex of the other shape, and whose tolerance is at least half the value.
    /// 0 where there is none, or neither shape is a solid.
    /// </summary>
    public double ClassifierMargin => _classifierMargin;

    /// <summary>
    /// Kerf (decision 3471): whether vertices were looked for in a solid: a shape's own, or with <see cref="SetSolidsWithin"/>
    /// one it holds.
    /// </summary>
    public bool HasSolid { get; private set; }

    /// <summary>
    /// Kerf (decision 3471): whether a vertex inside any solid a compound or a composite solid holds, at any depth, is inside
    /// the shape, as one inside a bare solid is: any that bounds a finite region, not one inside out or open. Off, the default,
    /// is OCCT's rule, which the engine's callers keep: only a shape that is itself a solid (or a composite solid, classified
    /// as a whole) has an inside.
    /// </summary>
    public void SetSolidsWithin(bool solidsWithin) => _solidsWithin = solidsWithin;

    //=================================================================================================

    /// <summary>An empty tool.</summary>
    public DistanceShapeShape()
    {
        _distRef = 0.0;
        _isDone = false;
        _innerSol = false;
        _eps = global::Kerf.Engine.Foundation.Precision.Confusion();
        _isInitS1 = false;
        _isInitS2 = false;
        _isMultiThread = false;
    }

    /// <summary>
    /// Computes the minimum distance between the shapes (value and pairs of points) with the default deflection
    /// (Precision::Confusion()) in single-threaded mode.
    /// </summary>
    public DistanceShapeShape(in Shape shape1,
                                      in Shape shape2,
                                      ProgressRange range = default)
    {
        _distRef = 0.0;
        _isDone = false;
        _innerSol = false;
        _eps = global::Kerf.Engine.Foundation.Precision.Confusion();
        _isInitS1 = false;
        _isInitS2 = false;
        _isMultiThread = false;
        LoadS1(shape1);
        LoadS2(shape2);
        Perform(range);
    }

    /// <summary>
    /// Computes the minimum distance between the shapes in single-threaded mode; solutions within
    /// <paramref name="deflection"/> of the minimum are kept.
    /// </summary>
    public DistanceShapeShape(in Shape shape1,
                                      in Shape shape2,
                                      double deflection,
                                      ProgressRange range = default)
    {
        _distRef = 0.0;
        _isDone = false;
        _innerSol = false;
        _eps = deflection;
        _isInitS1 = false;
        _isInitS2 = false;
        _isMultiThread = false;
        LoadS1(shape1);
        LoadS2(shape2);
        Perform(range);
    }

    /// <summary>Sets the deflection: the largest deviation of the kept solutions from the minimum distance.</summary>
    public void SetDeflection(double deflection) => _eps = deflection;

    /// <summary>Loads the first shape.</summary>
    public void LoadS1(in Shape shape1)
    {
        _shape1 = shape1;
        _isInitS1 = false;
        Decomposition(shape1, _mapV1, _mapE1, _mapF1);
    }

    /// <summary>Loads the second shape.</summary>
    public void LoadS2(in Shape shape2)
    {
        _shape2 = shape2;
        _isInitS2 = false;
        _kept = null;
        Decomposition(shape2, _mapV2, _mapE2, _mapF2);
    }

    /// <summary>
    /// Kerf (decision 95903): keeps what a computation works out of the second shape's faces alone (<see cref="DistanceWork"/>), until another is loaded, for one
    /// asked from many first shapes in turn. The answers are the same.
    /// </summary>
    public void KeepS2()
    {
        _kept = new DistanceWork();
        for (int i = 0; i < _mapF2.Count; i++)
        {
            _kept.Expect(ShapeCasts.Face(_mapF2[i])); // one more than will come, so that none is the last
        }
    }

    //=================================================================================================

    private sealed class TreatmentFunctor
    {
        public readonly NCollection_Array1<NCollection_Array1<Shape>> ArrayOfArrays;
        public NCollection_Sequence<SolutionElem>? SolutionsShape1;
        public NCollection_Sequence<SolutionElem>? SolutionsShape2;
        public Shape Shape;
        public readonly ProgressScope Scope;
        public readonly NCollection_Array1<ProgressRange> Ranges;
        public double DistRef;
        public volatile bool InnerSol;
        public volatile bool IsDone;
        public volatile bool Undecided; // Kerf (decision 2792): a vertex near the boundary couldn't be classified
        public object? Mutex;
        public bool Kept; // Kerf (decision 3471): classified by the solid's kept classifiers, for a solid held

        public TreatmentFunctor(NCollection_Array1<NCollection_Array1<Shape>> arrayOfArrays,
                                ProgressRange range)
        {
            ArrayOfArrays = arrayOfArrays;
            Scope = new ProgressScope(range, "Search for the inner solid", arrayOfArrays.Length());
            Ranges = new NCollection_Array1<ProgressRange>(0, arrayOfArrays.Length() - 1);
            for (int i = 0; i < arrayOfArrays.Length(); ++i)
            {
                Ranges.SetValue(i, Scope.Next());
            }
        }

        private void Record(in Point3D aPnt, in Vertex aVertex)
        {
            InnerSol = true;
            DistRef = 0.0;
            IsDone = true;
            var solElem = new SolutionElem(0, aPnt, SupportType.IsVertex, aVertex);
            SolutionsShape1!.Append(solElem);
            SolutionsShape2!.Append(solElem);
        }

        public void Invoke(int index)
        {
            const double tolerance = 0.001;
            using var scope = new ProgressScope(Ranges[index], null, ArrayOfArrays.Value(index).Length());
            SolidClassifier? classifier = Kept ? null : new SolidClassifier(Shape);

            for (int i = 0; i < ArrayOfArrays.Value(index).Length(); i++)
            {
                if (!scope.More())
                {
                    break;
                }
                scope.Next();
                if (IsDone)
                {
                    break;
                }

                Vertex vertex = ShapeCasts.Vertex(ArrayOfArrays.Value(index).Value(i));
                Point3D pnt = Tool.Pnt(vertex);
                Containment state;
                if (classifier is null)
                {
                    // One solid of many that can't be classified mustn't fail the whole: it says it isn't proved
                    state = KeptClassifiers.State(Shape, pnt, tolerance);
                    if (state == Unknown)
                    {
                        Undecided = true;
                        continue;
                    }
                }
                else
                {
                    classifier.Perform(pnt, tolerance);
                    state = classifier.State();
                }

                if (state == On)
                {
                    // Kerf (decision 2792): at OCCT's tolerance a vertex up to 0.001 inside is on the boundary, and the
                    // distance went on to the boundary, up to 0.001 where 0 is right. Such a vertex is classified again
                    // at the model's tolerance: inside by more is inside. One the classifier can't decide there may be
                    // inside, so the distance isn't proved, and it says so rather than failing a distance it once gave
                    double confusion = global::Kerf.Engine.Foundation.Precision.Confusion();
                    if (classifier is null)
                    {
                        state = KeptClassifiers.State(Shape, pnt, confusion);
                    }
                    else
                    {
                        classifier.Perform(pnt, confusion);
                        state = classifier.StateOrUnknown();
                    }

                    if (state == Unknown)
                    {
                        Undecided = true;
                        continue;
                    }
                }

                if (state == In)
                {
                    if (Mutex is not null)
                    {
                        lock (Mutex)
                        {
                            Record(pnt, vertex);
                        }
                    }
                    else
                    {
                        Record(pnt, vertex);
                    }
                    break;
                }
            }
        }
    }

    //=================================================================================================

    private bool SolidTreatment(in Shape shape,
                                IndexedSet<Shape> vertexMap,
                                ProgressRange range,
                                bool kept = false)
    {
        int mapSize = vertexMap.Count;
        const int minTaskSize = 3;
        int nbThreads = ThreadCount;
        int nbTasks = nbThreads * 10;
        int taskSize = (int)Math.Ceiling((double)mapSize / nbTasks);
        if (taskSize < minTaskSize)
        {
            taskSize = minTaskSize;
            nbTasks = (int)Math.Ceiling((double)mapSize / taskSize);
        }

        var arrayOfArray = new NCollection_Array1<NCollection_Array1<Shape>>(0, nbTasks - 1);
        for (int i = 0; i < nbTasks; ++i)
        {
            arrayOfArray[i] = new NCollection_Array1<Shape>();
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
                arrayOfArray[vectIndex].Resize(0, vectorSize - 1, false);
            }
            arrayOfArray[vectIndex][shapeIndex] = vertexMap[i - 1];
        }

        // Local variables for thread-safe communication during the parallel section (OCCT's atomics)
        using var scope = new ProgressScope(range, "Solid treatment", nbTasks);
        var functor = new TreatmentFunctor(arrayOfArray, scope.Next());
        functor.SolutionsShape1 = _solutionsShape1;
        functor.SolutionsShape2 = _solutionsShape2;
        functor.Shape = shape;
        functor.Kept = kept;
        functor.DistRef = _distRef;
        functor.InnerSol = _innerSol;
        functor.IsDone = _isDone;
        if (_isMultiThread && functor.Mutex is null)
        {
            functor.Mutex = new object();
        }

        OsdParallel.For(0, nbTasks, functor.Invoke, !_isMultiThread);
        functor.Scope.Close();

        // Copy the results back to the class members after the parallel section completes
        _distRef = functor.DistRef;
        _innerSol = functor.InnerSol;
        _isDone = functor.IsDone;
        _insideUndecided |= functor.Undecided;

        return scope.More();
    }

    //=================================================================================================

    /// <summary>
    /// Computes the minimum distance (value and pairs of points); solutions within the deflection of the minimum are
    /// kept. Returns <see cref="IsDone"/>.
    /// </summary>
    public bool Perform(ProgressRange range = default)
    {
        _isDone = false;
        _innerSol = false;
        _insideUndecided = false;
        _provedFloor = double.PositiveInfinity;
        _onBoundary = double.PositiveInfinity;
        _unprovenBelow = double.PositiveInfinity;
        _boundaryGap = 0;
        _classifierMargin = 0;
        _open.Clear();
        _measured.Clear();
        _relying.Clear();
        _solutionsShape1.Clear();
        _solutionsShape2.Clear();

        if (_shape1.IsDefault || _shape2.IsDefault)
        {
            return false;
        }

        // Treatment of solids. Kerf (decision 3471): with SetSolidsWithin, of those a compound holds too, each by itself
        List<(Shape Solid, HeldSolid Held)>? within1 = SolidsWithin(_shape1), within2 = SolidsWithin(_shape2);
        bool isSolid1 = within1 is { Count: > 0 } || (_shape1.Type == ShapeKind.Solid) || (_shape1.Type == ShapeKind.CompositeSolid);
        bool isSolid2 = within2 is { Count: > 0 } || (_shape2.Type == ShapeKind.Solid) || (_shape2.Type == ShapeKind.CompositeSolid);
        HasSolid = isSolid1 || isSolid2;
        int rootStepsNum = 9; // By num of DistanceMapMap calls
        rootStepsNum = isSolid1 ? rootStepsNum + 1 : rootStepsNum;
        rootStepsNum = isSolid2 ? rootStepsNum + 1 : rootStepsNum;
        using var rootScope = new ProgressScope(range, "calculating distance", rootStepsNum);

        if (isSolid1)
        {
            if (!(within1 is null ? SolidTreatment(_shape1, _mapV2, rootScope.Next())
                                  : TreatSolidsWithin(within1, first: true, rootScope.Next())))
            {
                return false;
            }
        }

        if (isSolid2 && (!_innerSol))
        {
            if (!(within2 is null ? SolidTreatment(_shape2, _mapV1, rootScope.Next())
                                  : TreatSolidsWithin(within2, first: false, rootScope.Next())))
            {
                return false;
            }
        }

        if (!_innerSol)
        {
            EnsureBoxes();

            if (_mapV1.Count != 0 && _mapV2.Count != 0)
            {
                Vertex v1 = ShapeCasts.Vertex(_mapV1[0]);
                Vertex v2 = ShapeCasts.Vertex(_mapV2[0]);
                _distRef = DistanceInitiale(v1, v2);
            }
            else
            {
                _distRef = 1.0e30; // szv:!!!
            }

            if (!DistanceVertVert(_mapV1, _mapV2, rootScope.Next()))
            {
                return false;
            }
            if (!DistanceMapMap(_mapV1, _mapE2, _bv1, _be2, rootScope.Next()))
            {
                return false;
            }
            if (!DistanceMapMap(_mapE1, _mapV2, _be1, _bv2, rootScope.Next()))
            {
                return false;
            }
            if (!DistanceMapMap(_mapV1, _mapF2, _bv1, _bf2, rootScope.Next()))
            {
                return false;
            }
            if (!DistanceMapMap(_mapF1, _mapV2, _bf1, _bv2, rootScope.Next()))
            {
                return false;
            }
            if (!DistanceMapMap(_mapE1, _mapE2, _be1, _be2, rootScope.Next()))
            {
                return false;
            }
            if (!DistanceMapMap(_mapE1, _mapF2, _be1, _bf2, rootScope.Next()))
            {
                return false;
            }
            if (!DistanceMapMap(_mapF1, _mapE2, _bf1, _be2, rootScope.Next()))
            {
                return false;
            }

            if (Math.Abs(_distRef) > _eps)
            {
                if (!DistanceMapMap(_mapF1, _mapF2, _bf1, _bf2, rootScope.Next()))
                {
                    return false;
                }
            }

            if (Math.Abs(_distRef) > _eps)
            {
                FindFacesCrossing();
            }

            _unprovenBelow = Unsettled();
            _boundaryGap = BoundaryGapOf(first: true) + BoundaryGapOf(first: false);
            _classifierMargin = Math.Max(isSolid1 ? ClassifierMarginOf(_mapV1, _bv1, _mapE1, _be1, _bv2, _mapV2.Count) : 0,
                                         isSolid2 ? ClassifierMarginOf(_mapV2, _bv2, _mapE2, _be2, _bv1, _mapV1.Count) : 0);

            //  Modified by Sergey KHROMOV - Tue Mar  6 11:55:03 2001 Begin
            // OCCT: the index isn't stepped back after a removal, so the solution after a removed one is not checked
            // (occt-issues.md).
            int i = 1;
            for (; i <= _solutionsShape1.Length(); i++)
            {
                if (_solutionsShape1.Value(i).Dist() > _distRef + _eps)
                {
                    _solutionsShape1.Remove(i);
                    _solutionsShape2.Remove(i);
                }
            }
            //  Modified by Sergey KHROMOV - Tue Mar  6 11:55:04 2001 End
            _isDone = (_solutionsShape1.Length() > 0);
        }

        return _isDone;
    }

    // The boxes of both shapes' vertices, edges and faces, made when first wanted after a shape is loaded
    private void EnsureBoxes()
    {
        if (!_isInitS1) // rebuild cached data for 1st shape
        {
            if (_mapV1.Count != 0)
            {
                _bv1.Resize(1, _mapV1.Count, false);
            }
            if (_mapE1.Count != 0)
            {
                _be1.Resize(1, _mapE1.Count, false);
            }
            if (_mapF1.Count != 0)
            {
                _bf1.Resize(1, _mapF1.Count, false);
            }

            BoxCalculation(_mapV1, _bv1);
            BoxCalculation(_mapE1, _be1);
            BoxCalculation(_mapF1, _bf1);

            _isInitS1 = true;
        }

        if (!_isInitS2) // rebuild cached data for 2nd shape
        {
            if (_mapV2.Count != 0)
            {
                _bv2.Resize(1, _mapV2.Count, false);
            }
            if (_mapE2.Count != 0)
            {
                _be2.Resize(1, _mapE2.Count, false);
            }
            if (_mapF2.Count != 0)
            {
                _bf2.Resize(1, _mapF2.Count, false);
            }

            BoxCalculation(_mapV2, _bv2);
            BoxCalculation(_mapE2, _be2);
            BoxCalculation(_mapF2, _bf2);

            _isInitS2 = true;
        }
    }

    // Kerf (decision 3471): the solids a compound or composite solid holds that have an inside, as placed and oriented in it:
    // those that bound a finite region, or for which that couldn't be told. One inside out or open would have what is outside it
    // inside, for a fault of the solid no one asked about, so it is only its faces. Null for any other shape, and where only
    // OCCT's rule is asked for
    private List<(Shape Solid, HeldSolid Held)>? SolidsWithin(in Shape shape)
    {
        if (!_solidsWithin || shape.Type is not (ShapeKind.Compound or ShapeKind.CompositeSolid))
        {
            return null;
        }

        var solids = new List<(Shape, HeldSolid)>();
        for (var explorer = new Explorer(shape, ShapeKind.Solid); explorer.More(); explorer.Next())
        {
            Cancellation.ThrowIfRequested();
            HeldSolid held = KeptClassifiers.HeldAs(explorer.Current());
            if (held.BoundsFiniteRegion(explorer.Current().Orientation) != false)
            {
                solids.Add((explorer.Current(), held));
            }
        }

        return solids;
    }

    // Kerf (decision 3471): SolidTreatment of each solid held, of the other shape's vertices in its box: so shapes apart
    // classify nothing
    private bool TreatSolidsWithin(List<(Shape Solid, HeldSolid Held)> solids, bool first, ProgressRange range)
    {
        EnsureBoxes();
        IndexedSet<Shape> vertices = first ? _mapV2 : _mapV1;
        Box all = Union(first ? _bv2 : _bv1, vertices.Count);
        using var scope = new ProgressScope(range, "Solids within", solids.Count);
        foreach ((Shape solid, HeldSolid held) in solids)
        {
            if (!scope.More())
            {
                return false;
            }

            ProgressRange step = scope.Next();
            IndexedSet<Shape> near = vertices;
            if (!held.Box.IsVoid && !held.Box.IsOpen)
            {
                Transform3D placed = solid.Placement.Transform;
                if (held.Box.Transformed(placed).Distance(all) > 0)
                {
                    continue;
                }

                // Each vertex taken to the solid's own frame, where its box is tightest
                Transform3D home = placed.Inverted();
                near = new IndexedSet<Shape>(ShapeHasher.Instance);
                for (int i = 0; i < vertices.Count; i++)
                {
                    if (held.Box.Contains(home * Tool.Pnt(ShapeCasts.Vertex(vertices[i]))))
                    {
                        near.Add(vertices[i]);
                    }
                }
            }

            if (near.Count == 0)
            {
                continue;
            }

            if (held.BoundsFiniteRegion(solid.Orientation) is null)
            {
                _insideUndecided = true;
                continue;
            }

            if (!SolidTreatment(solid, near, step, kept: true))
            {
                return false;
            }

            if (_innerSol)
            {
                break;
            }
        }

        return true;
    }

    // Kerf (decision 2949): a face is the part of its surface its pcurves bound, but its boundary is measured as its edges'
    // curves, and every search over a face but the screw's sets aside what is nearest on that boundary as measured there.
    // Where an edge's curve and its pcurve's points are apart (by its proved gap, or its tolerance where that can't be
    // proved), the face's own boundary may be nearer the other shape than the edge by as much, and a pair of such
    // boundaries by both. So for each pair measured whose proof read a face's boundary as its edges' curves (not Whole),
    // the face's edges near the pair's other shape count: those whose box (enlarged by the edge's tolerance, holding the
    // face's boundary along it where its gap is within its tolerance) is within the value of the other's box. The screw's
    // pairs hold over the faces' own regions and add nothing
    private double BoundaryGapOf(bool first)
    {
        double reach = _distRef + _eps, most = 0;
        var near = new Dictionary<(Shape, Shape), (Edge Edge, Face Face, double Apart)>(PairHasher.Instance);
        foreach (var (s1, s2) in _relying)
        {
            Shape side = first ? s1 : s2, other = first ? s2 : s1;
            if (side.Type != ShapeKind.Face || BoxOf(other, !first) is not { } otherBox || otherBox.IsVoid)
            {
                continue;
            }

            Face face = ShapeCasts.Face(side);
            IndexedSet<Shape> edges = first ? _mapE1 : _mapE2;
            NCollection_Array1<Box> edgeBoxes = first ? _be1 : _be2;
            for (var ex = new Explorer(face, ShapeKind.Edge); ex.More(); ex.Next())
            {
                Edge edge = ShapeCasts.Edge(ex.Current());
                int index = edges.IndexOf(edge);
                if (index < 0 || Tool.Degenerated(edge) || edgeBoxes[index + 1].IsVoid)
                {
                    continue;
                }

                // The box is enlarged by the edge's tolerance; where its gap, proved, is more (a Boolean's section edge can
                // be further off than its tolerance says), the face's boundary may be out of it by the difference: so edges
                // a little further are looked at too, and kept below where their gap reaches
                double apart = edgeBoxes[index + 1].Distance(otherBox);
                if (apart > reach + Beyond)
                {
                    continue;
                }

                var key = (edge.Oriented(Orientation.Forward), side);
                near[key] = near.TryGetValue(key, out var known) ? known with { Apart = Math.Min(known.Apart, apart) } : (edge, face, apart);
            }
        }

        // Their gaps proved in parallel where the distance is (each proof is the edge's own, kept in EdgeGaps' thread-safe
        // cache, and reads the shapes only)
        var candidates = near.Values.ToList();
        var bands = new double[candidates.Count];
        OsdParallel.For(0, candidates.Count, i => bands[i] = EdgeGaps.Band(candidates[i].Edge, candidates[i].Face), !_isMultiThread);
        for (int i = 0; i < candidates.Count; i++)
        {
            if (bands[i] > most && candidates[i].Apart <= reach + Math.Max(0, bands[i] - Tool.Tolerance(candidates[i].Edge)))
            {
                most = bands[i];
            }
        }

        return most;
    }

    // A sub-shape's box, from the first shape's maps or the second's
    private Box? BoxOf(in Shape s, bool first)
    {
        (IndexedSet<Shape> map, NCollection_Array1<Box> boxes) = s.Type switch
        {
            ShapeKind.Vertex => first ? (_mapV1, _bv1) : (_mapV2, _bv2),
            ShapeKind.Edge => first ? (_mapE1, _be1) : (_mapE2, _be2),
            _ => first ? (_mapF1, _bf1) : (_mapF2, _bf2),
        };
        int index = map.IndexOf(s);
        return index < 0 ? null : boxes[index + 1];
    }

    // How much further than its tolerance an edge's gap is looked for: Helicoids.MostApart, the most a section edge's has been
    // found to be (4.6e-6 measured); an edge further off than its tolerance by more than this is taken at its box
    private const double Beyond = Helicoids.MostApart;

    // Kerf (decisions 2751, 2949): a vertex of the other shape is on a solid's boundary where it is within an edge's or a
    // vertex's tolerance of it, so one inside by less reads as its distance to the boundary, no more than that tolerance,
    // where 0 is right. Only an edge or vertex whose box holds such a vertex (its box, enlarged by its tolerance, meets the
    // vertex's) and whose tolerance is at least half the value can have done it (decision 2751's twice)
    private double ClassifierMarginOf(IndexedSet<Shape> vertices, NCollection_Array1<Box> vertexBoxes, IndexedSet<Shape> edges,
                                      NCollection_Array1<Box> edgeBoxes, NCollection_Array1<Box> others, int count)
    {
        double most = 0, confusion = global::Kerf.Engine.Foundation.Precision.Confusion();
        Box all = Union(others, count);
        if (all.IsVoid)
        {
            return 0;
        }

        for (int i = 0; i < vertices.Count; i++)
        {
            double tolerance = Tool.Tolerance(ShapeCasts.Vertex(vertices[i]));
            if (tolerance > Math.Max(most, confusion) && 2 * tolerance >= _distRef && !(vertexBoxes[i + 1].Distance(all) > confusion) && Within(vertexBoxes[i + 1], confusion, others, count))
            {
                most = tolerance;
            }
        }

        for (int i = 0; i < edges.Count; i++)
        {
            double tolerance = Tool.Tolerance(ShapeCasts.Edge(edges[i]));
            if (tolerance > Math.Max(most, confusion) && 2 * tolerance >= _distRef && !(edgeBoxes[i + 1].Distance(all) > confusion) && Within(edgeBoxes[i + 1], confusion, others, count))
            {
                most = tolerance;
            }
        }

        return most;
    }

    // The boxes together, to set aside at once what is far from all of them
    private static Box Union(NCollection_Array1<Box> boxes, int count)
    {
        var all = new Box();
        for (int i = 1; i <= count; i++)
        {
            all.Add(boxes[i]);
        }

        return all;
    }

    // Whether the box is within the distance of one of the boxes
    private static bool Within(in Box box, double distance, NCollection_Array1<Box> boxes, int count)
    {
        if (box.IsVoid)
        {
            return false;
        }

        for (int i = 1; i <= count; i++)
        {
            Box other = boxes[i];
            if (!other.IsVoid && box.Distance(other) <= distance)
            {
                return true;
            }
        }

        return false;
    }

    // Kerf (decision 2729): the least bound left by a pair's search, of the pairs it can't be discharged from. A pair inside
    // another of the shapes' pairs (an edge of a face, a vertex of an edge or a face) is no nearer than that pair, but a
    // pair's proof mostly covers only the points inside its shapes, their boundaries' pairs (the very pairs inside it)
    // being measured apart: so it discharges a pair inside it only on a side its proof covers wholly. That is a side of a
    // pair set aside, or never measured, as further than the distance its task had found (its boxes' distance bounds
    // every point), or a whole sphere's, whose closed form holds for every point r from its centre, seam and poles too.
    // The race's ball above its groove: the sphere's seam against the groove is discharged by the sphere's face, settled
    // in closed form. Vertices don't discharge: their distances to edges aren't searched
    private double Unsettled()
    {
        double least = double.PositiveInfinity;
        if (_open.Count == 0)
        {
            return least;
        }

        var open = new HashSet<(Shape, Shape)>(PairHasher.Instance);
        foreach (var (a, b, _) in _open)
        {
            open.Add((a, b));
        }

        var measured = new Dictionary<(Shape, Shape), (bool A, bool B)>(PairHasher.Instance);
        foreach (var (a, b, ca, cb) in _measured)
        {
            measured[(a, b)] = (ca, cb);
        }

        var up1 = Ancestors(_shape1);
        var up2 = Ancestors(_shape2);
        foreach (var (a, b, lower) in _open)
        {
            if (lower >= least || Discharged(a, b))
            {
                continue;
            }

            least = lower;
        }

        return least;

        bool Discharged(Shape a, Shape b)
        {
            foreach (Shape c1 in Containing(a, up1))
            {
                foreach (Shape c2 in Containing(b, up2))
                {
                    bool sameA = ShapeHasher.Instance.Equals(c1, a), sameB = ShapeHasher.Instance.Equals(c2, b);
                    if (sameA && sameB || c1.Type == ShapeKind.Vertex || c2.Type == ShapeKind.Vertex || open.Contains((c1, c2)))
                    {
                        continue;
                    }

                    // Not measured: set aside by its boxes, every point covered
                    var (coversA, coversB) = measured.TryGetValue((c1, c2), out var covers) ? covers : (true, true);
                    if ((sameA || coversA) && (sameB || coversB))
                    {
                        return true;
                    }
                }
            }

            return false;
        }
    }

    // The shape and every edge and face of its shape that holds it
    private static IEnumerable<Shape> Containing(Shape s, (IndexedMap<Shape, NCollection_List<Shape>> Edges, IndexedMap<Shape, NCollection_List<Shape>> Faces, IndexedMap<Shape, NCollection_List<Shape>> EdgeFaces) up)
    {
        yield return s;
        if (s.Type == ShapeKind.Vertex)
        {
            foreach (var list in new[] { Lookup(up.Edges, s), Lookup(up.Faces, s) })
            {
                foreach (Shape c in list)
                {
                    yield return c;
                }
            }
        }
        else if (s.Type == ShapeKind.Edge)
        {
            foreach (Shape c in Lookup(up.EdgeFaces, s))
            {
                yield return c;
            }
        }

        static IEnumerable<Shape> Lookup(IndexedMap<Shape, NCollection_List<Shape>> map, Shape key) =>
            map.IndexOf(key) is var i and >= 0 ? map.ValueAt(i) : [];
    }

    private static (IndexedMap<Shape, NCollection_List<Shape>> Edges, IndexedMap<Shape, NCollection_List<Shape>> Faces, IndexedMap<Shape, NCollection_List<Shape>> EdgeFaces) Ancestors(in Shape shape)
    {
        var edges = new IndexedMap<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);
        var faces = new IndexedMap<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);
        var edgeFaces = new IndexedMap<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);
        Exploration.MapShapesAndAncestors(shape, ShapeKind.Vertex, ShapeKind.Edge, edges);
        Exploration.MapShapesAndAncestors(shape, ShapeKind.Vertex, ShapeKind.Face, faces);
        Exploration.MapShapesAndAncestors(shape, ShapeKind.Edge, ShapeKind.Face, edgeFaces);
        return (edges, faces, edgeFaces);
    }

    private sealed class PairHasher : IEqualityComparer<(Shape, Shape)>
    {
        public static PairHasher Instance { get; } = new();

        public bool Equals((Shape, Shape) x, (Shape, Shape) y) =>
            ShapeHasher.Instance.Equals(x.Item1, y.Item1) && ShapeHasher.Instance.Equals(x.Item2, y.Item2);

        public int GetHashCode((Shape, Shape) p) => HashCode.Combine(ShapeHasher.Instance.GetHashCode(p.Item1), ShapeHasher.Instance.GetHashCode(p.Item2));
    }

    /// <summary>
    /// Faces whose boxes overlap, looked at for a section. The extrema above look for points where the distance is
    /// stationary, from a grid, so faces that cross along a closed curve inside both of them, with no edge or vertex
    /// involved, can be missed altogether: OCCT #1123 reports 0.083 between parts that intersect. Not OCCT's (decision 1926).
    /// </summary>
    private void FindFacesCrossing()
    {
        IntersectionContext? context = null;
        for (int i = 1; i <= _mapF1.Count; i++)
        {
            Box box1 = _bf1.Value(i);
            if (box1.IsVoid || box1.IsOpen)
            {
                continue;
            }

            for (int j = 1; j <= _mapF2.Count; j++)
            {
                Box box2 = _bf2.Value(j);
                if (box2.IsVoid || box2.IsOpen || box1.Distance(box2) > 0)
                {
                    continue;
                }

                context ??= new IntersectionContext();
                Face face1 = ShapeCasts.Face(_mapF1[i - 1]);
                Face face2 = ShapeCasts.Face(_mapF2[j - 1]);
                if (Tool.Surface(face1) is null || Tool.Surface(face2) is null)
                {
                    continue;
                }

                if (FacesCross(face1, face2, context, out Point3D point))
                {
                    context.ProjPS(face1).Perform(point);
                    context.ProjPS(face1).LowerDistanceParameters(out double u1, out double v1);
                    context.ProjPS(face2).Perform(point);
                    context.ProjPS(face2).LowerDistanceParameters(out double u2, out double v2);
                    _solutionsShape1.Clear();
                    _solutionsShape2.Clear();
                    _solutionsShape1.Append(new SolutionElem(0, point, SupportType.IsInFace, face1, u1, v1));
                    _solutionsShape2.Append(new SolutionElem(0, point, SupportType.IsInFace, face2, u2, v2));
                    _distRef = 0;
                    return;
                }
            }
        }
    }

    /// <summary>Whether a section curve of the two faces has a point in both, nearer to both than the distance so far.</summary>
    private bool FacesCross(in Face face1, in Face face2, IntersectionContext context, out Point3D point)
    {
        const int samples = 16;
        point = default;
        var intersection = new FaceFace();
        intersection.SetContext(context);
        try
        {
            intersection.Perform(face1, face2);
            if (!intersection.IsDone)
            {
                return false;
            }

            NCollection_Sequence<IntersectionCurve> lines = intersection.InternalLines();
            for (int c = 1; c <= lines.Length(); c++)
            {
                IntersectionCurve line = lines.Value(c);
                double first = 0, last = 0;
                Point3D firstPoint = default, lastPoint = default;
                double tolerance = Math.Max(line.Tolerance(), global::Kerf.Engine.Foundation.Precision.Confusion());
                if (tolerance >= _distRef || !line.HasBounds() || !line.Bounds(ref first, ref last, ref firstPoint, ref lastPoint))
                {
                    continue;
                }

                for (int k = 0; k <= samples; k++)
                {
                    Point3D candidate = default;
                    if (line.D0(first + (last - first) * k / samples, ref candidate)
                        && context.IsValidPointForFaces(candidate, face1, face2, tolerance))
                    {
                        point = candidate;
                        return true;
                    }
                }
            }
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            // The intersection couldn't be worked out, which says nothing about the distance found
        }

        return false;
    }

    /// <summary>True if the minimum distance is found.</summary>
    public bool IsDone => _isDone;

    /// <summary>The number of solutions satisfying the minimum distance.</summary>
    public int SolutionCount => _solutionsShape1.Length();

    /// <summary>The minimum distance; throws StdFail_NotDone if there is no solution.</summary>
    public double Value()
    {
        if (!_isDone)
        {
            throw new NotDoneException("BRepExtrema_DistShapeShape::Value: There's no solution ");
        }

        return _distRef;
    }

    /// <summary>True if one of the shapes is a solid and the other is completely or partially inside it.</summary>
    public bool InnerSolution() => _innerSol;

    /// <summary>The point of the <paramref name="n"/>th solution on the first shape.</summary>
    public Point3D PointOnShape1(int n) => _solutionsShape1.Value(n).Point();

    /// <summary>The point of the <paramref name="n"/>th solution on the second shape.</summary>
    public Point3D PointOnShape2(int n) => _solutionsShape2.Value(n).Point();

    /// <summary>The kind of support of the <paramref name="n"/>th solution on the first shape.</summary>
    public SupportType SupportTypeShape1(int n) => _solutionsShape1.Value(n).SupportKind();

    /// <summary>The kind of support of the <paramref name="n"/>th solution on the second shape.</summary>
    public SupportType SupportTypeShape2(int n) => _solutionsShape2.Value(n).SupportKind();

    /// <summary>The support (a vertex, an edge or a face) of the <paramref name="n"/>th solution on the first shape.</summary>
    public Shape SupportOnShape1(int n)
    {
        if (!_isDone)
        {
            throw new NotDoneException("BRepExtrema_DistShapeShape::SupportOnShape1: There's no solution ");
        }

        SolutionElem sol = _solutionsShape1.Value(n);
        switch (sol.SupportKind())
        {
            case SupportType.IsVertex:
                return sol.Vertex();
            case SupportType.IsOnEdge:
                return sol.Edge();
            case SupportType.IsInFace:
                return sol.Face();
        }
        return new Shape();
    }

    /// <summary>The support (a vertex, an edge or a face) of the <paramref name="n"/>th solution on the second shape.</summary>
    public Shape SupportOnShape2(int n)
    {
        if (!_isDone)
        {
            throw new NotDoneException("BRepExtrema_DistShapeShape::SupportOnShape2: There's no solution ");
        }

        SolutionElem sol = _solutionsShape2.Value(n);
        switch (sol.SupportKind())
        {
            case SupportType.IsVertex:
                return sol.Vertex();
            case SupportType.IsOnEdge:
                return sol.Edge();
            case SupportType.IsInFace:
                return sol.Face();
        }
        return new Shape();
    }

    /// <summary>The parameter of the <paramref name="n"/>th solution on an edge of the first shape.</summary>
    public void ParOnEdgeS1(int n, out double t)
    {
        if (!_isDone)
        {
            throw new NotDoneException("BRepExtrema_DistShapeShape::ParOnEdgeS1: There's no solution");
        }

        SolutionElem sol = _solutionsShape1.Value(n);
        if (sol.SupportKind() != SupportType.IsOnEdge)
        {
            throw new IncompatibleShapeException(
                "BRepExtrema_DistShapeShape::ParOnEdgeS1: ParOnEdgeS1 is impossible without EDGE");
        }

        sol.EdgeParameter(out t);
    }

    /// <summary>The parameter of the <paramref name="n"/>th solution on an edge of the second shape.</summary>
    public void ParOnEdgeS2(int n, out double t)
    {
        if (!_isDone)
        {
            throw new NotDoneException("BRepExtrema_DistShapeShape::ParOnEdgeS2: There's no solution");
        }

        SolutionElem sol = _solutionsShape2.Value(n);
        if (sol.SupportKind() != SupportType.IsOnEdge)
        {
            throw new IncompatibleShapeException(
                "BRepExtrema_DistShapeShape::ParOnEdgeS2: ParOnEdgeS2 is impossible without EDGE");
        }

        sol.EdgeParameter(out t);
    }

    /// <summary>The parameters of the <paramref name="n"/>th solution in a face of the first shape.</summary>
    public void ParOnFaceS1(int n, out double u, out double v)
    {
        if (!_isDone)
        {
            throw new NotDoneException("BRepExtrema_DistShapeShape::ParOnFaceS1: There's no solution");
        }

        SolutionElem sol = _solutionsShape1.Value(n);
        if (sol.SupportKind() != SupportType.IsInFace)
        {
            throw new IncompatibleShapeException(
                "BRepExtrema_DistShapeShape::ParOnFaceS1: ParOnFaceS1 is impossible without FACE");
        }

        sol.FaceParameter(out u, out v);
    }

    /// <summary>The parameters of the <paramref name="n"/>th solution in a face of the second shape.</summary>
    public void ParOnFaceS2(int n, out double u, out double v)
    {
        if (!_isDone)
        {
            throw new NotDoneException("BRepExtrema_DistShapeShape::ParOnFaceS2: There's no solution");
        }

        SolutionElem sol = _solutionsShape2.Value(n);
        if (sol.SupportKind() != SupportType.IsInFace)
        {
            throw new IncompatibleShapeException(
                "BRepExtrema_DistShapeShape::ParOnFaceS2:ParOnFaceS2 is impossible without FACE ");
        }

        sol.FaceParameter(out u, out v);
    }

    /// <summary>Writes the state of the object (OCCT's Dump; reals at the stream's default precision, 6 digits).</summary>
    public void Dump(TextWriter o)
    {
        int i;
        double r1, r2;

        o.Write("the distance  value is :  " + F(Value()) + '\n');
        o.Write("the number of solutions is :" + SolutionCount + '\n');
        o.Write('\n');
        for (i = 1; i <= SolutionCount; i++)
        {
            o.Write("solution number " + i + ": " + '\n');
            o.Write("the type of the solution on the first shape is " + (int)SupportTypeShape1(i) + '\n');
            o.Write("the type of the solution on the second shape is " + (int)SupportTypeShape2(i) + '\n');
            o.Write("the coordinates of  the point on the first shape are: " + '\n');
            o.Write("X=" + F(PointOnShape1(i).X) + " Y=" + F(PointOnShape1(i).Y) + " Z=" + F(PointOnShape1(i).Z) + '\n');
            o.Write("the coordinates of  the point on the second shape are: " + '\n');
            o.Write("X=" + F(PointOnShape2(i).X) + " Y=" + F(PointOnShape2(i).Y) + " Z=" + F(PointOnShape2(i).Z) + '\n');

            switch (SupportTypeShape1(i))
            {
                case SupportType.IsVertex:
                    break;
                case SupportType.IsOnEdge:
                    ParOnEdgeS1(i, out r1);
                    o.Write("parameter on the first edge :  t= " + F(r1) + '\n');
                    break;
                case SupportType.IsInFace:
                    ParOnFaceS1(i, out r1, out r2);
                    o.Write("parameters on the first face :  u= " + F(r1) + " v=" + F(r2) + '\n');
                    break;
            }
            switch (SupportTypeShape2(i))
            {
                case SupportType.IsVertex:
                    break;
                case SupportType.IsOnEdge:
                    ParOnEdgeS2(i, out r1);
                    o.Write("parameter on the second edge : t=" + F(r1) + '\n');
                    break;
                case SupportType.IsInFace:
                    ParOnFaceS2(i, out r1, out r2);
                    o.Write("parameters on the second face : u= " + F(r1) + " v=" + F(r2) + '\n');
                    break;
            }
            o.Write('\n');
        }

        static string F(double value) => StreamUtilities.FormatReal(value, 6);
    }

    /// <summary>Computes in parallel when true (the default is false).</summary>
    public void SetMultiThread(bool isMultiThread) => _isMultiThread = isMultiThread;

    /// <summary>True if the computation is performed in parallel.</summary>
    public bool IsMultiThread => _isMultiThread;
}
