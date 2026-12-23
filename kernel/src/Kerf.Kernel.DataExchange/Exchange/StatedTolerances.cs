// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Healing.Analysis;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Topology;

namespace Kerf.Exchange;

/// <summary>
/// Kerf (decision 98102): the tolerances a file states for its edges, checked after the read and its healing. Each edge
/// flagged SameParameter (each once, however often the model places it) is measured: the distance between its 3D curve
/// and each of its curves on a face at the same parameter, on every knot span of both curves and at the surface's knot
/// lines, every local peak refined (<see cref="EdgeAnalysis.MeasuredSameParameterDeviation(in Edge, in Face)"/>). An edge
/// the measure finds
/// further off than its tolerance states has its tolerance raised to 5% over the measure, and its vertices' to at
/// least that, where that stays within the read's largest tolerance; past it (or where the measure fails) it is left as
/// it is and counted as understated. The reads warn of both. The edges are measured side by side on several threads
/// and taken in their order, so the result is the same on any number of threads. Kerf (review of SFX): the edges of a
/// face left not SameParameter (curves on faces not held to the 3D curve, whose tolerance is then no figure for them:
/// a read with Heal off, or the healing's stray bound, decision 98101) are measured too and listed, and the edges with no
/// curve on a face they bound that isn't a plane, for the reads to warn of them.
/// </summary>
internal sealed class StatedTolerances
{
    // Each edge measured, by its TShape: the measure, the tolerance it stated, and whether it is SameParameter (NaN where
    // it wasn't measured: degenerated, no 3D curve, or not SameParameter on no face)
    private readonly Dictionary<TShape, (double Measured, double Stated, bool IsSameParameter, bool PastBound)> _edges = new(ReferenceEqualityComparer.Instance);
    // The shapes already done, by their TShape (each placed again from its bare form)
    private readonly Dictionary<TShape, Shape> _done = new(ReferenceEqualityComparer.Instance);
    // The edges already listed in Raised or Understated (an edge shared by two parts is listed once)
    private readonly HashSet<TShape> _listed = new(ReferenceEqualityComparer.Instance);
    // The edges already listed in OffEdge and CurveMissing, and the faces they bound
    private readonly HashSet<TShape> _listedOff = new(ReferenceEqualityComparer.Instance);
    private readonly HashSet<TShape> _listedMissing = new(ReferenceEqualityComparer.Instance);
    private readonly HashSet<TShape> _offFaces = new(ReferenceEqualityComparer.Instance);
    private readonly HashSet<TShape> _missingFaces = new(ReferenceEqualityComparer.Instance);
    private readonly double _limit;

    private static readonly AsyncLocal<bool> Unchecked = new();

    /// <summary>Whether a scope of <see cref="Off"/> is open on this flow: the reads don't check their tolerances.</summary>
    internal static bool IsOff => Unchecked.Value;

    /// <summary>
    /// For tests and measurements: a scope in which the reads leave their tolerances as the file and the healing state
    /// them (as before decision 98102), to compare against; dispose it to restore the previous setting.
    /// </summary>
    internal static IDisposable Off()
    {
        bool previous = Unchecked.Value;
        Unchecked.Value = true;
        return new OffScope(previous);
    }

    private sealed class OffScope(bool previous) : IDisposable
    {
        private bool _isDisposed;

        public void Dispose()
        {
            if (!_isDisposed)
            {
                Unchecked.Value = previous;
                _isDisposed = true;
            }
        }
    }

    /// <param name="limit">The largest tolerance an edge is raised to: the read's own largest.</param>
    public StatedTolerances(double limit) => _limit = limit;

    /// <summary>The edges measured.</summary>
    public int Measured { get; private set; }

    /// <summary>The edges whose tolerance was raised to their measure.</summary>
    public List<Raise> Raised { get; } = [];

    /// <summary>The edges found further off than their tolerance and not raised: past the limit, or not measured.</summary>
    public List<Raise> Understated { get; } = [];

    /// <summary>
    /// The edges bounding a face left not SameParameter, with their measure at the same parameter (+∞ where it couldn't
    /// be made) and the tolerance they state (<see cref="Raise.Now"/> the same: nothing is raised).
    /// </summary>
    public List<Raise> OffEdge { get; } = [];

    /// <summary>The faces bounded by the edges of <see cref="OffEdge"/>.</summary>
    public int OffEdgeFaces => _offFaces.Count;

    /// <summary>The edges with no curve on a face they bound that isn't a plane (their figures NaN).</summary>
    public List<Raise> CurveMissing { get; } = [];

    /// <summary>The faces, not planes, lacking a curve of one of their edges.</summary>
    public int CurveMissingFaces => _missingFaces.Count;

    /// <summary>One edge found further off than it states: where (the part, the edge's index in it from 1), what it
    /// stated, what was measured (+∞ where it couldn't be) and the tolerance it has now.</summary>
    public readonly record struct Raise(string Part, int Index, double Stated, double Measured, double Now)
    {
        /// <summary>How many times its stated tolerance the measure is.</summary>
        public double Ratio => Measured / Stated;

        /// <summary>Where it couldn't be measured, whether because a curve of it on a face crosses more knot lines of
        /// the surface than are measured (decision 99801), rather than a point that couldn't be evaluated.</summary>
        public bool PastBound { get; init; }
    }

    /// <summary>
    /// The shape with the tolerances of its understated edges raised (frozen; the shape itself where none is raised),
    /// placed and oriented as it is. <paramref name="part"/> names the part in the warnings.
    /// </summary>
    public Shape Checked(in Shape shape, string part)
    {
        if (shape.IsDefault || shape.TShape() is not { } tShape)
        {
            return shape;
        }
        if (_done.TryGetValue(tShape, out Shape doneBare))
        {
            return Placed(doneBare, shape);
        }
        Shape bare = shape.Located(new Placement()).Oriented(Orientation.Forward);
        // The edges with the faces they bound (an edge of no face, a wire's, listed too)
        var faces = new IndexedMap<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);
        Exploration.MapShapesAndAncestors(bare, ShapeKind.Edge, ShapeKind.Face, faces);
        var edges = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(bare, ShapeKind.Edge, edges, true);
        // The edges not measured before, each once, measured side by side: each measure reads its edge and faces alone and
        // goes into its own slot, so the figures are the same on any number of threads and are taken in the edges' order
        var fresh = new List<int>();
        var seen = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        for (int i = 0; i < edges.Count; i++)
        {
            TShape tEdge = edges[i].TShape()!;
            if (!_edges.ContainsKey(tEdge) && seen.Add(tEdge))
            {
                fresh.Add(i);
            }
        }
        var measures = new (double Measured, double Stated, bool IsSameParameter, bool PastBound)[fresh.Count];
        OsdParallel.For(0, fresh.Count, k =>
        {
            Cancellation.ThrowIfRequested();
            Edge edge = ShapeCasts.Edge(edges[fresh[k]]);
            int at = faces.IndexOf(edge);
            measures[k] = Measure(edge, at >= 0 ? faces.ValueAt(at) : null);
        }, fresh.Count < MeasuresInParallel);
        for (int k = 0; k < fresh.Count; k++)
        {
            _edges[edges[fresh[k]].TShape()!] = measures[k];
            if (!double.IsNaN(measures[k].Measured))
            {
                Measured++;
            }
        }
        var raise = new List<(int Index, double To)>();
        for (int i = 0; i < edges.Count; i++)
        {
            Edge edge = ShapeCasts.Edge(edges[i]);
            TShape tEdge = edge.TShape()!;
            var known = _edges[tEdge];
            if ((i & 63) == 0)
            {
                Cancellation.ThrowIfRequested();
            }
            int at = faces.IndexOf(edge);
            NCollection_List<Shape>? bounded = at >= 0 ? faces.ValueAt(at) : null;
            if (bounded is not null)
            {
                for (var it = new NCollection_List<Shape>.Iterator(bounded); it.More(); it.Next())
                {
                    if (!HasCurveOn(edge, ShapeCasts.Face(it.Value())))
                    {
                        _missingFaces.Add(it.Value().TShape()!);
                        if (_listedMissing.Add(tEdge))
                        {
                            CurveMissing.Add(new Raise(part, i + 1, known.Stated, double.NaN, known.Stated));
                        }
                    }
                }
            }
            if (!known.IsSameParameter)
            {
                if (!double.IsNaN(known.Measured) && bounded is not null)
                {
                    for (var it = new NCollection_List<Shape>.Iterator(bounded); it.More(); it.Next())
                    {
                        _offFaces.Add(it.Value().TShape()!);
                    }
                    if (_listedOff.Add(tEdge))
                    {
                        OffEdge.Add(new Raise(part, i + 1, known.Stated, known.Measured, known.Stated) { PastBound = known.PastBound });
                    }
                }
                continue;
            }
            if (double.IsNaN(known.Measured) || known.Measured <= known.Stated)
            {
                continue;
            }
            double to = 1.05 * known.Measured;
            if (to <= _limit)
            {
                raise.Add((i, to));
                if (_listed.Add(tEdge))
                {
                    Raised.Add(new Raise(part, i + 1, known.Stated, known.Measured, to));
                }
            }
            else if (_listed.Add(tEdge))
            {
                Understated.Add(new Raise(part, i + 1, known.Stated, known.Measured, known.Stated) { PastBound = known.PastBound });
            }
        }
        Shape result = bare;
        if (raise.Count > 0)
        {
            using WorkingOverlay overlay = WorkingOverlay.Begin(bare);
            var builder = new BrepBuilder();
            foreach ((int index, double to) in raise)
            {
                Edge edge = ShapeCasts.Edge(edges[index]);
                builder.UpdateEdge(edge, to);
                for (var it = new Iterator(edge, false, false); it.More(); it.Next())
                {
                    if (it.Value().Type == ShapeKind.Vertex && Tool.Tolerance(ShapeCasts.Vertex(it.Value())) < to)
                    {
                        builder.UpdateVertex(ShapeCasts.Vertex(it.Value()), to);
                    }
                }
            }
            result = overlay.Finish(bare);
            result.TShape()!.FreezeGraph();
        }
        _done[tShape] = result;
        return Placed(result, shape);
    }

    // The fewest edges measured side by side: below this the threads cost more than they save
    private const int MeasuresInParallel = 32;

    private static Shape Placed(in Shape bare, in Shape like)
    {
        return bare.LocatedAsPlacement(like.Placement).Oriented(like.Orientation);
    }

    // Whether the edge has a curve on the face: stored, or the projection on a plane (which needs none stored)
    private static bool HasCurveOn(in Edge edge, in Face face)
    {
        Kerf.Geometry.Surface? surface = Tool.Surface(face, out Placement location);
        if (surface is null || surface is Kerf.Geometry.PlaneSurface || (surface is Kerf.Geometry.TrimmedSurface trimmed && trimmed.BasisSurface is Kerf.Geometry.PlaneSurface))
        {
            return true;
        }
        return Tool.CurveOnSurface(edge, surface, location, out _, out _) is not null;
    }

    // The edge's measure against its tolerance: its curves on surfaces, and its projections on the planes among its faces
    // that hold no curve of it, at the same parameter whatever its flag; NaN where there is nothing to measure
    // (degenerated, no 3D curve) or it is neither SameParameter nor on a face
    private static (double Measured, double Stated, bool IsSameParameter, bool PastBound) Measure(in Edge edge, NCollection_List<Shape>? faces)
    {
        double stated = Tool.Tolerance(edge);
        bool isSameParameter = Tool.SameParameter(edge);
        if (Tool.Degenerated(edge) || Tool.Curve(edge, out _, out _) is null || (!isSameParameter && (faces is null || faces.Extent() == 0)))
        {
            return (double.NaN, stated, true, false);
        }
        double measured = EdgeAnalysis.MeasuredSameParameterDeviation(edge, new Face(), out bool pastBound);
        if (faces is not null)
        {
            for (var it = new NCollection_List<Shape>.Iterator(faces); it.More() && measured < Precision.Infinite(); it.Next())
            {
                Face face = ShapeCasts.Face(it.Value());
                if (Tool.Surface(face, out Placement _) is Kerf.Geometry.PlaneSurface && (Tool.CurveOnSurface(edge, face, out _, out _, out bool isStored) is null || !isStored))
                {
                    measured = Math.Max(measured, EdgeAnalysis.MeasuredSameParameterDeviation(edge, face, out pastBound));
                }
            }
        }
        bool isMeasured = measured < Precision.Infinite();
        return (isMeasured ? measured : double.PositiveInfinity, stated, isSameParameter, !isMeasured && pastBound);
    }
}
