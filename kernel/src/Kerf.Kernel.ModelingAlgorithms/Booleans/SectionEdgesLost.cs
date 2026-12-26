// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine;
using Kerf.Engine.Booleans.Api;
using Kerf.Engine.Booleans.Data;
using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Classification;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// Whether a common, cut or fuse of solids, or a split or partition of them (decision 84802), kept every edge where an object's
/// face and a tool's face cross (decision 3342). Where the boundaries of two closed solids cross transversally, inside a face of each, all four of in both,
/// in the first only, in the second only and in neither meet along the crossing, so the result of each of the three, whatever
/// it keeps, has its boundary there, and the section is one of its edges. Two ways it isn't prove a piece of the result
/// missing: a piece of the section made an edge the result doesn't have, or a stretch of the section has no piece at all
/// and no edge of the result lies on it. A thin shell's rim met by a box's top tilted 0.001 degree, which crosses it a hair
/// from the rim's seam, lost the rim's sliver both ways, as OCCT took the wall's section for the rim's edge, whose vertex the
/// crossing had grown (BOOLFLOOR review, S1).
/// </summary>
internal static class SectionEdgesLost
{

    // The least sine of the angle between the faces' normals for a crossing: past it, they are no longer near tangent
    internal const double LeastSine = 1e-2;

    // How many of their own tolerances from the faces' edges and vertices a crossing, and how many of the section's a piece's
    // length, must be for the four parts to be there to see: a tolerance is where a shape is, not how far it can be trusted,
    // and ten keeps a crease, or a face bending away near its edge, out of reach. The fuzzy value is a distance the filler
    // merges across outright, so it is added once, not multiplied
    internal const double Tolerances = 10;

    // How many of a tolerance the filler grew, or a vertex has, a piece must be longer than: its two ends' tolerance spheres
    // cover a piece no longer than both together, and the filler drops such a piece itself (FindValidRange); one longer has
    // a part outside them, which is where it is, so two is enough
    internal const double Grown = 2;

    // How much of the smaller face a piece may be that grown tolerances excuse: past it they are no longer where a shape is.
    // A seam's edge that dips into the other ring 4.4e-4 long grew the vertices of a section 3.2 long to 5.7, and the two rings
    // came back whole, passing through each other
    internal const double LargestShare = 1e-2;

    // How many of the section's tolerance from an edge of each face a crossing is taken as running along them: the section is
    // within its tolerance of the true crossing, so two of it (with the edges' own tolerances) is where a section along both
    // faces' edges is found, and no wider band, which would hide a section a hair inside a face
    internal const double AlongTolerances = 2;

    /// <summary>The error if a section edge of <paramref name="operation"/>, done, is missing from <paramref name="made"/>, its
    /// result as made, before any simplification; a warning if one may be, and nothing shows whether it is; otherwise null.</summary>
    internal static Diagnostic? Find(BuilderAlgo operation, Shape made, double fuzzyValue, out bool suspect)
    {
        suspect = false;
        if (operation.DSFiller() is not { } filler || filler.PDS() is not { } ds || filler.Context() is not { } context)
        {
            return null;
        }
        var look = new Look(operation, ds, context, made, fuzzyValue);
        List<InterfFF> faceFaces = ds.InterfFF();
        int lost = 0;
        bool weighed = false;
        (int Face1, int Face2, Point3D Where)? first = null, open = null;
        // An edge the result hasn't at all is missing, by the crossing alone (decision 3342). Of one that is there and divides
        // nothing, or that only a grown tolerance would excuse, the points about the crossing say (decision 84802)
        void Weigh(int nF1, int nF2, double section, ReadOnlySpan<Point3D> at, bool missing)
        {
            weighed = true;
            switch (missing ? Proof.Lost : look.Proved(nF1, nF2, section, at))
            {
                case Proof.Lost:
                    lost++;
                    first ??= (nF1, nF2, at[0]);
                    break;
                case Proof.Open:
                    open ??= (nF1, nF2, at[0]);
                    break;
            }
        }
        foreach (InterfFF ff in faceFaces)
        {
            Cancellation.ThrowIfRequested();
            ff.Indices(out int nF1, out int nF2);
            if (!look.Crossable(nF1, nF2))
            {
                continue;
            }
            foreach (Kerf.Engine.Booleans.Data.SectionCurve curve in ff.Curves())
            {
                for (NCollection_List<PaveBlock>.Iterator it = new(curve.PaveBlocks()); it.More(); it.Next())
                {
                    PaveBlock block = it.Value();
                    if (look.Lost(nF1, nF2, ff, curve, block) is { } where)
                    {
                        Weigh(nF1, nF2, curve.Tolerance(), where, look.Missing(() => look.Lost(nF1, nF2, ff, curve, block) is not null));
                    }
                }
                if (look.Uncovered(nF1, nF2, curve) is { } bare)
                {
                    Weigh(nF1, nF2, curve.Tolerance(), [bare], look.Missing(() => look.Uncovered(nF1, nF2, curve) is not null));
                }
            }
        }
        suspect = weighed && first is null;
        return first is { } one ? look.Said(one.Face1, one.Face2, one.Where, lost)
            : open is { } unsure ? look.SaidOpen(unsure.Face1, unsure.Face2, unsure.Where) : null;
    }

    // What the points about a crossing show: that the result isn't divided there, that it is, or nothing
    private enum Proof
    {
        Lost,
        Kept,
        Open,
    }

    /// <summary>The error if a curve of the section <paramref name="made"/> by <paramref name="operation"/> of closed solids stops
    /// where it can't (decision 84802): at an end no other edge has or comes near, where the two faces cross at an angle, inside
    /// both or on a seam of theirs; otherwise null. There each face goes on past the end, and so does the curve they cross in.</summary>
    internal static Diagnostic? FindInSection(BooleanOperation operation, Shape made, double fuzzyValue)
    {
        if (operation.DSFiller() is not { } filler || filler.PDS() is not { } ds || filler.Context() is not { } context)
        {
            return null;
        }
        // The vertices of the section's edges, by how many ends of them each is
        var ends = new Dictionary<Shape, int>(ShapeHasher.Instance);
        var edges = new HashSet<Shape>(ShapeHasher.Instance);
        for (var each = new Explorer(made, ShapeKind.Edge); each.More(); each.Next())
        {
            if (edges.Add(each.Current()))
            {
                for (var vertex = new Explorer(each.Current(), ShapeKind.Vertex); vertex.More(); vertex.Next())
                {
                    ends[vertex.Current()] = ends.GetValueOrDefault(vertex.Current()) + 1;
                }
            }
        }
        if (!ends.ContainsValue(1))
        {
            return null;
        }
        var look = new Look(operation, ds, context, made, fuzzyValue);
        foreach (InterfFF ff in ds.InterfFF())
        {
            Cancellation.ThrowIfRequested();
            ff.Indices(out int nF1, out int nF2);
            if (!look.Crossable(nF1, nF2))
            {
                continue;
            }
            foreach (Kerf.Engine.Booleans.Data.SectionCurve curve in ff.Curves())
            {
                for (NCollection_List<PaveBlock>.Iterator it = new(curve.PaveBlocks()); it.More(); it.Next())
                {
                    if (!it.Value().HasEdge(out int nE) || !edges.Contains(ds.Shape(nE)))
                    {
                        continue;
                    }
                    for (var vertex = new Explorer(ds.Shape(nE), ShapeKind.Vertex); vertex.More(); vertex.Next())
                    {
                        if (ends.GetValueOrDefault(vertex.Current()) == 1 && look.Stops(nF1, nF2, ShapeCasts.Vertex(vertex.Current()), ends.Keys, curve.Tolerance()))
                        {
                            return look.SaidOfSection(nF1, nF2, Tool.Pnt(ShapeCasts.Vertex(vertex.Current())));
                        }
                    }
                }
            }
        }
        return null;
    }

    // What the check looks at, worked out once and only when asked for
    private sealed class Look(BuilderAlgo operation, DS ds, IntersectionContext context, Shape made, double fuzzyValue)
    {
        private readonly int _objects = operation.Arguments().Extent();
        // The tools; none for a partition, whose shapes all are arguments, each a side of its own
        private readonly NCollection_List<Shape> _tools = operation switch
        {
            BooleanOperation boolean => boolean.Tools(),
            SplitterOperation splitter => splitter.Tools(),
            _ => new NCollection_List<Shape>(),
        };
        private Dictionary<Shape, Held>? _resultEdges;
        // Every edge of the result, whatever has it; whether a crossing is asked of by it alone, as before decision 84802
        private HashSet<Shape>? _anyEdges;
        private bool _byEdgeAlone;
        private List<(Shape Solid, Box Box, SolidClassifier? Classifier)>? _pieces;
        private Boxed? _resultEdgeBoxes;
        private Boxed? _vertices;
        private readonly Dictionary<Shape, (Boxed Edges, double Widest, HashSet<Shape> TwoSided)> _faceEdges = new(ShapeHasher.Instance);
        private readonly Dictionary<Shape, (Point3D Origin, Vector3D Natural)?> _planes = new(ShapeHasher.Instance);
        private Dictionary<Shape, Shape?>? _solidOfFace;
        private readonly Dictionary<Shape, bool> _closed = new(ShapeHasher.Instance);
        private List<Shape>? _solids;
        private readonly Dictionary<Shape, SolidClassifier> _classifiers = new(ShapeHasher.Instance);
        private readonly Dictionary<Shape, SolidClassifier> _cutBack = new(ShapeHasher.Instance);
        private readonly Dictionary<Shape, Boxed> _solidFaces = new(ShapeHasher.Instance);
        private ProjectPointOnCurve? _projector;
        private Boxed? _solidBoxes;
        private List<Shape>? _openSolids;
        private List<Shape>? _unboxed;
        private List<(double Extent, Shape Solid)>? _thinness;

        // An object's face and a tool's, or faces of any two shapes of a partition or a fuse, each of one closed solid, neither
        // internal: a union's tools cross each other too, and a ball touching a plate, fused with it and a rod through the ball at
        // once, was lost whole where only the plate's crossings were asked about (decision 87406)
        internal bool Crossable(int nF1, int nF2)
        {
            int r1 = ds.Rank(nF1), r2 = ds.Rank(nF2);
            if (r1 < 0 || r2 < 0 || (_tools.IsEmpty() || operation is Engine.Booleans.Api.Fuse ? r1 == r2 : (r1 < _objects) == (r2 < _objects)))
            {
                return false;
            }
            Shape f1 = ds.Shape(nF1), f2 = ds.Shape(nF2);
            return f1.Orientation != Orientation.Internal && f2.Orientation != Orientation.Internal
                && SolidOf(f1) is { } s1 && SolidOf(f2) is { } s2 && Closed(s1) && Closed(s2);
        }

        // Whether a crossing is lost by the edge alone: the result has none there, and no tolerance, however it grew, excuses it.
        // Asked of a common, a cut and a fuse; a split's and a partition's are always judged by the points
        internal bool Missing(Func<bool> lost)
        {
            if (operation is not BooleanOperation)
            {
                return false;
            }
            _byEdgeAlone = true;
            try
            {
                return lost();
            }
            finally
            {
                _byEdgeAlone = false;
            }
        }

        // Whether the result is divided at a crossing, by four points about it, one in each of the four parts the two solids make
        // there: a fuse has the three in either in one piece; a common, or a cut, its one; a split the object's two in two; and a
        // partition its three in three. A result with a piece kept whole, or not divided, has one where it shouldn't be, or two
        // in one piece. The points are tried from three of the section's and faces' tolerances off the faces, four times farther
        // each time, and count where the inputs themselves have one in each part: nearer than a curve strays from the crossing
        // they may say wrong of a right result, so the result is divided if any distance shows it is, and isn't if some show it
        // isn't and none that it is. A common of a cylinder and a ball half inside it, kept whole, had volume 18.736 for 18.47;
        // a line drawn twice, or found along a chord, leaves a right result right
        internal Proof Proved(int nF1, int nF2, double section, ReadOnlySpan<Point3D> crossing)
        {
            Face f1 = ShapeCasts.Face(ds.Shape(nF1)), f2 = ShapeCasts.Face(ds.Shape(nF2));
            if (SolidOf(f1) is not { } s1 || SolidOf(f2) is not { } s2)
            {
                return Proof.Open;
            }
            double least = 3 * (Trusted(nF1, nF2, Math.Max(section, Math.Max(Tool.Tolerance(f1), Tool.Tolerance(f2)))) + fuzzyValue)
                           + 10 * Kerf.Geometry.Tolerances.Linear;
            double most = 0.05 * Math.Min(Extent(nF1), Extent(nF2));
            bool firstIsObject = ds.Rank(nF1) < _objects, kept = false;
            Span<bool> in1 = stackalloc bool[4], in2 = stackalloc bool[4];
            Span<int> piece = stackalloc int[4];
            foreach (Point3D p in crossing)
            {
                if (Normal(f1, p) is not { } n1 || Normal(f2, p) is not { } n2 || n1.Cross(n2).Magnitude < LeastSine)
                {
                    continue;
                }
                // Between the faces' normals and across them, each as far as puts it the same distance off both faces
                Vector3D sum = n1 + n2, difference = n1 - n2;
                Vector3D along = sum * (2 / sum.Dot(sum)), across = difference * (2 / difference.Dot(difference));
                bool divided = false, not = false;
                for (double off = least; off <= most && !divided; off *= 4)
                {
                    Cancellation.ThrowIfRequested();
                    ReadOnlySpan<Point3D> about = [p + along * off, p - along * off, p + across * off, p - across * off];
                    int parts = 0;
                    bool known = true;
                    for (int i = 0; i < 4 && known; i++)
                    {
                        known = Within(s1, about[i], out in1[i]) && Within(s2, about[i], out in2[i])
                                && ClearOfOthers(f1, f2, about[i], Kerf.Geometry.Tolerances.Linear) && PieceAt(about[i], out piece[i]);
                        parts |= 1 << ((in1[i] ? 1 : 0) + (in2[i] ? 2 : 0));
                    }
                    if (!known || parts != 15)
                    {
                        continue;
                    }
                    if (Right(firstIsObject ? in1 : in2, firstIsObject ? in2 : in1, piece))
                    {
                        divided = true;
                    }
                    else
                    {
                        not = true;
                    }
                }
                if (not && !divided)
                {
                    return Proof.Lost;
                }
                kept |= divided;
            }
            return kept ? Proof.Kept : Proof.Open;
        }

        // Whether the points, by which of them the object's solid and the tool's hold, are in the pieces of the result they
        // should be, each of which is numbered, 0 for none and -1 for more than one
        private bool Right(ReadOnlySpan<bool> inObject, ReadOnlySpan<bool> inTool, ReadOnlySpan<int> piece)
        {
            int both = 0, first = 0, second = 0, neither = 0;
            for (int i = 0; i < 4; i++)
            {
                if (inObject[i])
                {
                    (inTool[i] ? ref both : ref first) = piece[i];
                }
                else
                {
                    (inTool[i] ? ref second : ref neither) = piece[i];
                }
            }
            return neither == 0 && operation switch
            {
                Engine.Booleans.Api.Common => both > 0 && first == 0 && second == 0,
                Engine.Booleans.Api.Cut => both == 0 && first > 0 && second == 0,
                BooleanOperation => both > 0 && first == both && second == both,
                SplitterOperation => both > 0 && first > 0 && second == 0 && both != first,
                _ => both > 0 && first > 0 && second > 0 && both != first && both != second && first != second,
            };
        }

        // Whether the solid holds p, if that is known: on its boundary, or undecided, it isn't
        private bool Within(Shape solid, in Point3D p, out bool inside)
        {
            if (!_classifiers.TryGetValue(solid, out SolidClassifier? classifier))
            {
                classifier = new SolidClassifier(solid);
                _classifiers[solid] = classifier;
            }
            classifier.Perform(p, Kerf.Geometry.Tolerances.Linear);
            Containment state = classifier.StateOrUnknown();
            if (state == Containment.On)
            {
                state = PastGrown(solid, p);
            }
            inside = state == Containment.In;
            return state is Containment.In or Containment.Out;
        }

        // Where p is by the solid's faces alone, its edges' and vertices' tolerances cut back to the linear one: a vertex the
        // filler grew to 2.12 had every point about a crossing on the boundary, and a union of a ring and a ball 0.62 of it
        // inside, both kept whole, couldn't be told from a right one. Asked only of a point on the boundary: one is undecided for
        // a loose edge or vertex its lines pass (decision 78003), and with those cut back one line would guess
        private Containment PastGrown(Shape solid, in Point3D p)
        {
            if (!_cutBack.TryGetValue(solid, out SolidClassifier? classifier))
            {
                classifier = new SolidClassifier(new Kerf.Engine.Healing.Fixes.ShapeToleranceFixer()
                    .ToleranceLimited(solid, Kerf.Geometry.Tolerances.Linear, out _, Kerf.Geometry.Tolerances.Linear));
                _cutBack[solid] = classifier;
            }
            classifier.Perform(p, Kerf.Geometry.Tolerances.Linear);
            return classifier.StateOrUnknown();
        }

        // The number of the result's one solid that holds p, 0 where none does and -1 where more than one does, if that is known
        private bool PieceAt(in Point3D p, out int piece)
        {
            if (_pieces is null)
            {
                _pieces = [];
                var seen = new HashSet<Shape>(ShapeHasher.Instance);
                for (var each = new Explorer(made, ShapeKind.Solid); each.More(); each.Next())
                {
                    if (seen.Add(each.Current()))
                    {
                        var box = new Box();
                        Bounds.Add(each.Current(), ref box);
                        _pieces.Add((each.Current(), box, null));
                    }
                }
            }
            piece = 0;
            for (int i = 0; i < _pieces.Count; i++)
            {
                var (solid, box, classifier) = _pieces[i];
                if (box.IsVoid || box.IsOut(p))
                {
                    continue;
                }
                if (classifier is null)
                {
                    classifier = new SolidClassifier(solid);
                    _pieces[i] = (solid, box, classifier);
                }
                classifier.Perform(p, Kerf.Geometry.Tolerances.Linear);
                Containment state = classifier.StateOrUnknown();
                switch (state == Containment.On ? PastGrown(solid, p) : state)
                {
                    case Containment.Out:
                        break;
                    case Containment.In:
                        piece = piece == 0 ? i + 1 : -1;
                        break;
                    default:
                        return false;
                }
            }
            return true;
        }

        // Where the section's piece crosses, at its middle and quarters, if it should be an edge of the result and isn't
        internal Point3D[]? Lost(int nF1, int nF2, InterfFF ff, Kerf.Engine.Booleans.Data.SectionCurve curve, PaveBlock block)
        {
            if (!block.HasEdge(out int nE))
            {
                return null;
            }
            Edge edge = ShapeCasts.Edge(ds.Shape(nE));
            // Kept, as nearly every piece is, faces of both inputs meeting there: nothing to look at. In the result but inside a
            // face, or with one face's halves on its two sides, it bounds nothing: the loop it is part of was left open, and the
            // faces weren't divided where they cross (decision 84802)
            _resultEdges ??= Edges(made);
            if (_byEdgeAlone && AnyEdge(edge))
            {
                return null;
            }
            if (BoundsFaces(edge) || (operation.Builder()?.ShapesSD() is { } sd && sd.TryGetValue(edge, out Shape same) && BoundsFaces(same)))
            {
                return null;
            }
            IntersectionCurve crossing = curve.Curve();
            if (crossing.Curve() is null)
            {
                return null;
            }
            // The piece where it lies: on this section, or, one the filler shares with another section or an edge it isn't
            // placed on this one by, on its own edge (decision 3424)
            Point3D p1 = new(), q1 = new(), pm = new(), q2 = new(), p2 = new();
            if (Placed(curve, block) is { } range)
            {
                crossing.D0(range.T1, ref p1);
                crossing.D0(range.T1 + 0.25 * (range.T2 - range.T1), ref q1);
                crossing.D0(0.5 * (range.T1 + range.T2), ref pm);
                crossing.D0(range.T1 + 0.75 * (range.T2 - range.T1), ref q2);
                crossing.D0(range.T2, ref p2);
            }
            else if (Tool.Curve(edge, out double e1, out double e2) is { } own)
            {
                p1 = own.Value(e1);
                q1 = own.Value(e1 + 0.25 * (e2 - e1));
                pm = own.Value(0.5 * (e1 + e2));
                q2 = own.Value(e1 + 0.75 * (e2 - e1));
                p2 = own.Value(e2);
            }
            else
            {
                return null;
            }
            // Too short to tell from its ends: ten of the section's tolerance, or two of what the edge and its vertices grew to
            double grown = Math.Max(Tool.Tolerance(edge), VertexTolerance(edge));
            if (p1.DistanceTo(pm) + pm.DistanceTo(p2) <= Excused(nF1, nF2, Math.Max(Tolerances * curve.Tolerance(), Grown * grown)) + fuzzyValue)
            {
                return null;
            }

            Face f1 = ShapeCasts.Face(ds.Shape(nF1)), f2 = ShapeCasts.Face(ds.Shape(nF2));
            double tolerance = Trusted(nF1, nF2, Math.Max(Tool.Tolerance(edge), curve.Tolerance())) + fuzzyValue;
            if (!Inside(f1, pm) || !Inside(f2, pm) || Along(f1, f2, pm, Trusted(nF1, nF2, curve.Tolerance()))
                || Normal(f1, pm) is not { } n1 || Normal(f2, pm) is not { } n2 || n1.Cross(n2).Magnitude < LeastSine
                || !MayBeClear(f1, f2, pm, tolerance) || Crowded(f1, pm, tolerance) || Crowded(f2, pm, tolerance))
            {
                return null;
            }
            // A stray, found over again beside the crossing's other pieces: the faces do meet along an edge there, another's. A
            // point within t of both surfaces is within t / sin(half their angle) of where they cross, so within 2 t / its sine
            double near = Trusted(nF1, nF2, 2 * (curve.Tolerance() + Kerf.Geometry.Tolerances.Linear) / n1.Cross(n2).Magnitude);
            return Divided(ff, block, pm, near) && Divided(ff, block, q1, near) && Divided(ff, block, q2, near) ? null : [pm, q1, q2];
        }

        // Whether the result has the edge, or the one it was made the same as, wherever it is
        private bool AnyEdge(Shape edge)
        {
            if (_anyEdges is null)
            {
                _anyEdges = new HashSet<Shape>(ShapeHasher.Instance);
                for (var each = new Explorer(made, ShapeKind.Edge); each.More(); each.Next())
                {
                    _anyEdges.Add(each.Current());
                }
            }
            return _anyEdges.Contains(edge) || (operation.Builder()?.ShapesSD() is { } sd && sd.TryGetValue(edge, out Shape same) && _anyEdges.Contains(same));
        }

        // Whether p lies on an edge the result's faces meet along, of another piece of the same two faces' section
        private bool Divided(InterfFF ff, PaveBlock but, in Point3D p, double near)
        {
            foreach (Kerf.Engine.Booleans.Data.SectionCurve curve in ff.Curves())
            {
                for (NCollection_List<PaveBlock>.Iterator it = new(curve.PaveBlocks()); it.More(); it.Next())
                {
                    if (ReferenceEquals(it.Value(), but) || !it.Value().HasEdge(out int nE))
                    {
                        continue;
                    }
                    Edge edge = ShapeCasts.Edge(ds.Shape(nE));
                    double t = 0, distance = double.MaxValue;
                    if (BoundsFaces(edge) && context.ComputePE(p, near, edge, ref t, ref distance) == 0 && distance <= near)
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        // Where the section crosses, outside all its pieces, if it should be an edge of the result there and the result has
        // none: a piece the filler dropped, as one it took for an edge or vertex near it (the rim's), or as one it judged
        // outside a face (OCCT #1643's lofts' first attempt, far from every edge). A curve its pieces cover, the usual one, has
        // nothing to look at
        internal Point3D? Uncovered(int nF1, int nF2, Kerf.Engine.Booleans.Data.SectionCurve curve)
        {
            IntersectionCurve crossing = curve.Curve();
            if (crossing.Curve() is not { } line)
            {
                return null;
            }
            double first = line.FirstParameter, last = line.LastParameter;
            if (double.IsInfinity(first) || double.IsInfinity(last) || last <= first)
            {
                return null;
            }
            var pieces = new List<(double From, double To)>();
            for (NCollection_List<PaveBlock>.Iterator it = new(curve.PaveBlocks()); it.More(); it.Next())
            {
                // A piece not placed on this section covers none of it: its stretch is looked at as bare, where an edge of the
                // result on it, the piece's own if kept, still covers it (decision 3424)
                if (Placed(curve, it.Value()) is { } range)
                {
                    pieces.Add((Math.Min(range.T1, range.T2), Math.Max(range.T1, range.T2)));
                }
            }
            pieces.Sort();
            double from = first;
            foreach (var (start, end) in pieces.Append((last, last)))
            {
                if (start > from && Stretch(nF1, nF2, crossing, line, from, Math.Min(start, last), curve.Tolerance()) is { } p)
                {
                    return p;
                }
                from = Math.Max(from, end);
                if (from >= last)
                {
                    break;
                }
            }
            return null;
        }

        // Whether a section's end, which no other of its edges has, is where the two faces cross at an angle and both go on:
        // inside each, or on its seam; and no other end is within ten tolerances, which would be the curve going on
        internal bool Stops(int nF1, int nF2, Vertex end, IEnumerable<Shape> others, double section)
        {
            Face f1 = ShapeCasts.Face(ds.Shape(nF1)), f2 = ShapeCasts.Face(ds.Shape(nF2));
            Point3D p = Tool.Pnt(end);
            if (!GoesOn(f1, p) || !GoesOn(f2, p) || Normal(f1, p) is not { } n1 || Normal(f2, p) is not { } n2
                || n1.Cross(n2).Magnitude < LeastSine || !ClearOfOthers(f1, f2, p, Math.Max(section, Tool.Tolerance(end)) + fuzzyValue))
            {
                return false;
            }
            foreach (Shape other in others)
            {
                Vertex v = ShapeCasts.Vertex(other);
                if (!v.IsSame(end) && Tool.Pnt(v).DistanceTo(p) <= Tolerances * Math.Max(section, Kerf.Geometry.Tolerances.Linear) + Tool.Tolerance(v) + Tool.Tolerance(end) + fuzzyValue)
                {
                    return false;
                }
            }
            return true;
        }

        // Whether the face goes on all round p: no edge of it but a seam, which has the face on both sides, is within reach
        private bool GoesOn(Face face, in Point3D p)
        {
            var (edges, widest, twoSided) = EdgesOf(face);
            foreach (int i in edges.Around(p, widest))
            {
                Edge e = ShapeCasts.Edge(edges.Shape(i));
                if (twoSided.Contains(e))
                {
                    continue;
                }
                double t = 0, distance = double.MaxValue, reach = Reach(e);
                if (Tool.Degenerated(e) || (context.ComputePE(p, reach, e, ref t, ref distance) == 0 && distance <= reach))
                {
                    return false;
                }
                for (var vertices = new Explorer(e, ShapeKind.Vertex); vertices.More(); vertices.Next())
                {
                    if (Tool.Pnt(ShapeCasts.Vertex(vertices.Current())).DistanceTo(p) <= reach)
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        internal Diagnostic SaidOfSection(int nF1, int nF2, Point3D where)
        {
            string message = string.Create(CultureInfo.InvariantCulture,
                $"The section stops where the faces go on crossing: {Named(nF1)} and {Named(nF2)} cross at ({where.X:G6}, {where.Y:G6}, {where.Z:G6}), at an angle, inside both or on a seam, so a piece of the curve past it is missing.");
            return Diagnostic.Error(BooleanDiagnostics.SectionEdgeLost, message).WithShapes(ds.Shape(nF1), ds.Shape(nF2)).WithValue("edges", 1);
        }

        // The length a piece is excused for, being too short to tell from its ends, by tolerances that may have grown: never more
        // than a hundredth of the smaller face (decision 84802)
        private double Excused(int nF1, int nF2, double length) => _byEdgeAlone ? length :
            Math.Min(length, Math.Max(LargestShare * Math.Min(Extent(nF1), Extent(nF2)), Tolerances * 10 * Kerf.Geometry.Tolerances.Linear));

        // A tolerance that may have grown, as a distance within which other things excuse a crossing: a tenth of that length at most,
        // as ten tolerances are asked of each
        private double Trusted(int nF1, int nF2, double tolerance) => Excused(nF1, nF2, Tolerances * tolerance) / Tolerances;

        // How large a face is: its box's diagonal, or without end where it has none
        private double Extent(int nF)
        {
            Box box = ds.ShapeInfo(nF).Box();
            return box.IsVoid ? double.PositiveInfinity : Math.Sqrt(box.SquareExtent());
        }

        // The piece's range on this section. A piece of the section's own has it as its range, its vertices at its ends there.
        // One the filler shares between sections that coincide (a common block, made once for the sections of two tools'
        // touching faces with the object's), or takes from an edge the section runs along, keeps the range of the curve it was
        // made on, which means nothing on this one: it is placed by its vertices, each found on this section within its
        // tolerance, and its middle on its edge's, and null where it isn't so placed. Two tools touching along y = 10 had the
        // piece of their common faces, by the object's top, read at the middle of the wide tool's own piece, which the result
        // has (decision 3424)
        private (double T1, double T2)? Placed(Kerf.Engine.Booleans.Data.SectionCurve curve, PaveBlock block)
        {
            IntersectionCurve crossing = curve.Curve();
            block.Range(out double t1, out double t2);
            Vertex v1 = ShapeCasts.Vertex(ds.Shape(block.Pave1().Index())), v2 = ShapeCasts.Vertex(ds.Shape(block.Pave2().Index()));
            double reach = Reach(curve.Tolerance());
            Point3D a = new(), b = new();
            crossing.D0(t1, ref a);
            crossing.D0(t2, ref b);
            Point3D at1 = Tool.Pnt(v1), at2 = Tool.Pnt(v2);
            double within1 = Tool.Tolerance(v1) + reach, within2 = Tool.Tolerance(v2) + reach;
            if (a.DistanceTo(at1) <= within1 && b.DistanceTo(at2) <= within2)
            {
                return (t1, t2);
            }
            // Shared: its ends found on this section, and its middle there on its edge
            if (crossing.Curve() is not { } line || !block.HasEdge(out int nE)
                || Tool.Curve(ShapeCasts.Edge(ds.Shape(nE)), out double e1, out double e2) is not { } own
                || On(line, at1, within1) is not { } u1 || On(line, at2, within2) is not { } u2 || u1 == u2)
            {
                return null;
            }
            Point3D middle = new();
            crossing.D0(0.5 * (u1 + u2), ref middle);
            Edge edge = ShapeCasts.Edge(ds.Shape(nE));
            return middle.DistanceTo(own.Value(0.5 * (e1 + e2))) <= Math.Max(Tool.Tolerance(edge), curve.Tolerance()) + reach ? (u1, u2) : null;
        }

        // The parameter of the point of the curve, within its bounds, nearest p, if within the distance given
        private double? On(Curve3D line, in Point3D p, double within)
        {
            double first = line.FirstParameter, last = line.LastParameter;
            if (double.IsInfinity(first) || double.IsInfinity(last))
            {
                return null;
            }
            _projector ??= new ProjectPointOnCurve();
            _projector.Init(p, line, first, last);
            return _projector.NbPoints() > 0 && _projector.LowerDistance() <= within ? _projector.LowerDistanceParameter() : null;
        }

        // A point of the stretch of the crossing between t1 and t2 that should be on an edge of the result and isn't. The
        // stretch is split where a vertex lies on it, as the filler split the section there into pieces it then kept or
        // dropped one by one, and each piece is looked at on its own
        private Point3D? Stretch(int nF1, int nF2, IntersectionCurve crossing, Curve3D line, double t1, double t2, double section)
        {
            if (Length(crossing, t1, t2) <= Excused(nF1, nF2, Tolerances * section) + fuzzyValue)
            {
                return null;
            }
            var cuts = new List<double> { t1, t2 };
            cuts.AddRange(Paves(line, t1, t2, section));
            cuts.Sort();
            for (int i = 0; i + 1 < cuts.Count; i++)
            {
                if (cuts[i + 1] > cuts[i] && Bare(nF1, nF2, crossing, cuts[i], cuts[i + 1], section) is { } p)
                {
                    return p;
                }
            }
            return null;
        }

        // The parameters, strictly between t1 and t2, where a vertex of the filler's lies on the curve within its tolerance
        private List<double> Paves(Curve3D line, double t1, double t2, double section)
        {
            var found = new List<double>();
            _vertices ??= Vertices();
            if (_vertices.Count == 0)
            {
                return found;
            }
            // The stretch's box, through its ends and seven points between, widened by twice the most the curve strays from its
            // chords between them (none for a line), the reach and the widest vertex tolerance
            double reach = Reach(section);
            Point3D first = line.Value(t1), last = line.Value(t2), previous = first;
            var box = new Box();
            box.Add(first);
            box.Add(last);
            double strays = 0;
            if (line is not LineCurve3D)
            {
                for (int k = 1; k <= 8; k++)
                {
                    double ta = t1 + (t2 - t1) * (k - 1) / 8, tb = t1 + (t2 - t1) * k / 8;
                    Point3D next = line.Value(tb), middle = line.Value(0.5 * (ta + tb));
                    box.Add(next);
                    strays = Math.Max(strays, middle.DistanceTo(previous + (next - previous) * 0.5));
                    previous = next;
                }
            }
            box.Enlarge(2 * strays + reach + _vertices.Widest);
            ProjectPointOnCurve? projector = null;
            foreach (int i in _vertices.Within(box))
            {
                Vertex v = ShapeCasts.Vertex(_vertices.Shape(i));
                Point3D at = Tool.Pnt(v);
                // The stretch's own ends, or a vertex at one, split nothing
                double within = Tool.Tolerance(v) + reach;
                if (at.DistanceTo(first) <= within || at.DistanceTo(last) <= within)
                {
                    continue;
                }
                projector ??= new ProjectPointOnCurve();
                projector.Init(at, line, t1, t2);
                if (projector.NbPoints() > 0 && projector.LowerDistance() <= within)
                {
                    double t = projector.LowerDistanceParameter();
                    if (t > t1 && t < t2)
                    {
                        found.Add(t);
                    }
                }
            }
            return found;
        }

        // A point of the piece of the crossing between t1 and t2 that should be on an edge of the result and isn't: its middle,
        // then its quarters. A piece whose middle is outside a face the filler dropped as outside, as it judges its pieces by
        // their middles, and the piece runs between vertices on the curve, so it crosses no boundary of either face
        private Point3D? Bare(int nF1, int nF2, IntersectionCurve crossing, double t1, double t2, double section)
        {
            double length = Length(crossing, t1, t2);
            if (length <= Excused(nF1, nF2, Tolerances * section) + fuzzyValue)
            {
                return null;
            }
            // No longer than what the vertices at its two ends grew to, together: the filler drops such a piece itself, its
            // ends' tolerance spheres covering it (FindValidRange), as it does a piece with an edge (OCCT #344's fuse had a
            // piece by a vertex grown to 0.052 by near coincident faces, a hundredth from the crossing). The sum, not twice the
            // larger, as a longer piece has a part outside both spheres (review 3, N1)
            Point3D start = new(), end = new();
            crossing.D0(t1, ref start);
            crossing.D0(t2, ref end);
            if (length <= Excused(nF1, nF2, GrownAt(start, section) + GrownAt(end, section)) + fuzzyValue)
            {
                return null;
            }
            section = Trusted(nF1, nF2, section);
            double tolerance = section + fuzzyValue;
            Face f1 = ShapeCasts.Face(ds.Shape(nF1)), f2 = ShapeCasts.Face(ds.Shape(nF2));
            foreach (int k in (ReadOnlySpan<int>)[2, 1, 3])
            {
                Point3D p = new();
                crossing.D0(t1 + (t2 - t1) * k / 4, ref p);
                // The cheap tests first: most pieces are dropped as outside a face
                if (OutOfBox(nF1, p, tolerance) || OutOfBox(nF2, p, tolerance))
                {
                    if (k == 2)
                    {
                        return null;
                    }
                    continue;
                }
                if (!Inside(f1, p) || !Inside(f2, p) || Along(f1, f2, p, section)
                    || Normal(f1, p) is not { } n1 || Normal(f2, p) is not { } n2 || n1.Cross(n2).Magnitude < LeastSine)
                {
                    continue;
                }
                if (!OnFace(f1, p, tolerance) || !OnFace(f2, p, tolerance))
                {
                    if (k == 2)
                    {
                        return null;
                    }
                    continue;
                }
                if (!MayBeClear(f1, f2, p, tolerance) || OnResultEdge(p, tolerance) || Crowded(f1, p, tolerance) || Crowded(f2, p, tolerance))
                {
                    continue;
                }
                return p;
            }
            return null;
        }

        // The largest tolerance of the filler's vertices that hold p, within the reach of a vertex put on the section
        private double GrownAt(in Point3D p, double section)
        {
            _vertices ??= Vertices();
            double reach = Reach(section), grown = 0;
            foreach (int i in _vertices.Around(p, _vertices.Widest + reach))
            {
                Vertex v = ShapeCasts.Vertex(_vertices.Shape(i));
                double tolerance = Tool.Tolerance(v);
                if (tolerance > grown && Tool.Pnt(v).DistanceTo(p) <= tolerance + reach)
                {
                    grown = tolerance;
                }
            }
            return grown;
        }

        // The length of the crossing between t1 and t2, by the chords to its middle
        private static double Length(IntersectionCurve crossing, double t1, double t2)
        {
            Point3D a = new(), m = new(), b = new();
            crossing.D0(t1, ref a);
            crossing.D0(0.5 * (t1 + t2), ref m);
            crossing.D0(t2, ref b);
            return a.DistanceTo(m) + m.DistanceTo(b);
        }

        // How far from the section, past its own tolerance, a vertex the filler put on it may lie: the section's tolerance
        // twice (the filler adds it to the vertex's, and once more as it puts the vertex on the section) and the fuzzy value
        private double Reach(double section) => 2 * section + fuzzyValue + Kerf.Geometry.Tolerances.Linear;

        // The filler's vertices, inputs' and new, each with its box, which holds it with its tolerance as it is now
        private Boxed Vertices()
        {
            var vertices = new Boxed();
            for (int i = 0; i < ds.ShapeCount; i++)
            {
                if (ds.ShapeInfo(i).ShapeType() == ShapeKind.Vertex)
                {
                    Vertex v = ShapeCasts.Vertex(ds.Shape(i));
                    var box = new Box();
                    box.Add(Tool.Pnt(v));
                    box.Enlarge(Tool.Tolerance(v));
                    vertices.Add(v, box, Tool.Tolerance(v));
                }
            }
            return vertices;
        }

        // Whether p, within the tolerance of the face's surface, lies in the face or on its boundary. On a plane, by the side
        // of the boundary edge nearest it, found in the box tree of the face's edges: the segment from p to that edge's
        // nearest point crosses no boundary, so p lies on the side the face lies there, and a face with hundreds of holes
        // costs what one with four edges does; where the nearest point is a vertex, by the corner there. Where p lies on the
        // edge, the corner isn't one edge in and one out, and on other surfaces, the filler's classifier decides
        private bool OnFace(Face face, in Point3D p, double tolerance)
        {
            if (PlaneOf(face) is not { } plane)
            {
                return context.IsValidPointForFace(p, face, tolerance);
            }
            Vector3D natural = plane.Natural;
            Vector3D normal = face.Orientation == Orientation.Reversed ? -natural : natural;
            double height = (p - plane.Origin).Dot(natural);
            if (Math.Abs(height) > tolerance)
            {
                return false;
            }
            Point3D at = p - natural * height;
            var (edges, _, twoSided) = EdgesOf(face);
            Edge? nearest = null;
            Vertex? nearestCorner = null;
            double best = double.MaxValue, parameter = 0;
            bool atVertex = false;
            // From a thousandth of the face's size, four times wider each time, until the nearest found is within reach
            Box size = ds.Index(face) is var index && index >= 0 ? ds.ShapeInfo(index).Box() : new Box();
            double diagonal = size.IsVoid ? 0 : Math.Sqrt(size.SquareExtent());
            // Two edges as near as each other to within this are a tie, which rounding can turn either way: ten tolerances, or a
            // billionth of how far the point and the face reach from the origin, as a distance there is that much less sure (a
            // hole tangent to a side at 1e6 had its points in the hole by the touch taken nearer the side, review 2, M2)
            double margin = Math.Max(Tolerances * tolerance, 1e-9 * (1 + Math.Abs(at.X) + Math.Abs(at.Y) + Math.Abs(at.Z) + diagonal));
            var distances = new List<(Edge Edge, double Distance)>();
            // (the nearest within the radius searched is the nearest of all, and so is every edge within the margin of it: any
            // nearer edge's box meets that radius)
            for (double r = Math.Max(1e-3 * diagonal, Math.Max(Tolerances * tolerance, Kerf.Geometry.Tolerances.Linear)); ; r *= 4)
            {
                if (r > 1e12)
                {
                    return context.IsValidPointForFace(p, face, tolerance);
                }
                nearest = null;
                nearestCorner = null;
                best = double.MaxValue;
                atVertex = false;
                distances.Clear();
                foreach (int i in edges.Around(at, r))
                {
                    Edge e = ShapeCasts.Edge(edges.Shape(i));
                    if (Tool.Degenerated(e) || e.Orientation is Orientation.Internal or Orientation.External)
                    {
                        continue;
                    }
                    double own = double.MaxValue;
                    ProjectPointOnCurve projector = context.ProjPC(e);
                    projector.Perform(at);
                    if (projector.NbPoints() > 0)
                    {
                        own = projector.LowerDistance();
                        if (own < best)
                        {
                            best = own;
                            parameter = projector.LowerDistanceParameter();
                            nearest = e;
                            atVertex = false;
                        }
                    }
                    for (var each = new Explorer(e, ShapeKind.Vertex); each.More(); each.Next())
                    {
                        Vertex corner = ShapeCasts.Vertex(each.Current());
                        double distance = Tool.Pnt(corner).DistanceTo(at);
                        own = Math.Min(own, distance);
                        // Nearest at a vertex, or so near one that the nearest point may be it, the side is not the edge's
                        if (distance <= best + Tool.Tolerance(corner))
                        {
                            best = distance;
                            nearest = e;
                            nearestCorner = corner;
                            atVertex = true;
                        }
                    }
                    distances.Add((e, own));
                }
                if (nearest is not null && best + margin <= r)
                {
                    break;
                }
            }
            if (nearest is not { } edge || twoSided.Contains(edge) || Tied(distances, edge, atVertex ? nearestCorner : null, best + margin))
            {
                return context.IsValidPointForFace(p, face, tolerance);
            }
            if (atVertex && nearestCorner is { } nearestVertex && best > tolerance + Tool.Tolerance(nearestVertex)
                && Cornered(edges, twoSided, nearestVertex, at, normal) is { } inCorner)
            {
                return inCorner;
            }
            if (atVertex || best <= tolerance + Tool.Tolerance(edge))
            {
                return context.IsValidPointForFace(p, face, tolerance);
            }
            new EdgeCurveAdaptor(edge).D1(parameter, out Point3D on, out Vector3D tangent);
            if (edge.Orientation == Orientation.Reversed)
            {
                tangent = -tangent;
            }
            // The face lies to the left of its boundary, looking along its normal
            Vector3D inward = normal.Cross(tangent);
            double side = (at - on).Dot(inward), length = inward.Magnitude * best;
            if (!(length > 0) || Math.Abs(side) < 1e-6 * length)
            {
                return context.IsValidPointForFace(p, face, tolerance);
            }
            return side > 0;
        }

        // Whether p lies outside the face's box, which holds it with its tolerances, by more than the section's tolerance
        private bool OutOfBox(int nF, in Point3D p, double tolerance)
        {
            var box = ds.ShapeInfo(nF).Box();
            if (box.IsVoid)
            {
                return false;
            }
            box.Enlarge(tolerance);
            return box.IsOut(p);
        }

        // Whether another face or edge of the face's solid lies within ten tolerances of p, and the fuzzy value: there the
        // solid's boundary near p isn't that one face, so the four parts needn't meet at the crossing. A hole tangent to a box's
        // side leaves a sliver y^2/6 thick between them, far below a tolerance a hair off the touch, and a plane across it
        // crossed the side with the hole's wall under it and no material between (review 2, M3). Asked only of a crossing about
        // to be called lost, so it costs nothing on the rest
        private bool Crowded(Face face, in Point3D p, double tolerance)
        {
            if (SolidOf(face) is not { } solid)
            {
                return true;
            }
            if (!_solidFaces.TryGetValue(solid, out Boxed? faces))
            {
                faces = new Boxed();
                var seen = new HashSet<Shape>(ShapeHasher.Instance);
                for (var each = new Explorer(solid, ShapeKind.Face); each.More(); each.Next())
                {
                    Shape f = each.Current();
                    if (!seen.Add(f))
                    {
                        continue;
                    }
                    int index = ds.Index(f);
                    Box box = index >= 0 ? ds.ShapeInfo(index).Box() : new Box();
                    if (box.IsVoid)
                    {
                        Bounds.Add(f, ref box);
                    }
                    box.Enlarge(Tool.Tolerance(ShapeCasts.Face(f)));
                    faces.Add(f, box, 0);
                }
                _solidFaces[solid] = faces;
            }
            double reach = (Tolerances * Math.Max(tolerance - fuzzyValue, Kerf.Geometry.Tolerances.Linear)) + fuzzyValue;
            HashSet<Shape>? ownEdges = null;
            foreach (int i in faces.Around(p, reach))
            {
                Face other = ShapeCasts.Face(faces.Shape(i));
                if (other.IsSame(face))
                {
                    continue;
                }
                var projector = context.ProjPS(other);
                projector.Perform(p);
                if (projector.IsDone && projector.NbPoints() > 0 && projector.LowerDistance() <= reach)
                {
                    projector.LowerDistanceParameters(out double u, out double v);
                    Point3D foot = new FaceSurfaceAdaptor(other, false).EvalD0(u, v);
                    if (context.IsValidPointForFace(foot, other, Math.Max(tolerance, Tool.Tolerance(other))))
                    {
                        return true;
                    }
                }
                if (ownEdges is null)
                {
                    ownEdges = new HashSet<Shape>(ShapeHasher.Instance);
                    for (var each = new Explorer(face, ShapeKind.Edge); each.More(); each.Next())
                    {
                        ownEdges.Add(each.Current());
                    }
                }
                for (var each = new Explorer(other, ShapeKind.Edge); each.More(); each.Next())
                {
                    Edge e = ShapeCasts.Edge(each.Current());
                    if (ownEdges.Contains(e) || Tool.Degenerated(e))
                    {
                        continue;
                    }
                    double t = 0, distance = double.MaxValue;
                    if (context.ComputePE(p, reach, e, ref t, ref distance) == 0 && distance <= reach)
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        // Whether an edge of the result passes within the section's tolerance of p: one it was taken for, which lies on it. A
        // tolerance the result's edge grew to doesn't count, as that growth is how a section is lost
        private bool OnResultEdge(in Point3D p, double tolerance)
        {
            _resultEdgeBoxes ??= EdgeBoxes(made);
            double reach = tolerance + Kerf.Geometry.Tolerances.Linear;
            foreach (int i in _resultEdgeBoxes.Around(p, 0))
            {
                Edge e = ShapeCasts.Edge(_resultEdgeBoxes.Shape(i));
                double t = 0, distance = double.MaxValue;
                if (context.ComputePE(p, reach, e, ref t, ref distance) == 0 && distance <= reach)
                {
                    return true;
                }
                for (var vertices = new Explorer(e, ShapeKind.Vertex); vertices.More(); vertices.Next())
                {
                    if (Tool.Pnt(ShapeCasts.Vertex(vertices.Current())).DistanceTo(p) <= reach)
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        // The result's edges but degenerate ones, each with its box, which holds it with its tolerance
        private static Boxed EdgeBoxes(Shape shape)
        {
            var boxes = new Boxed();
            var seen = new HashSet<Shape>(ShapeHasher.Instance);
            for (var each = new Explorer(shape, ShapeKind.Edge); each.More(); each.Next())
            {
                Edge e = ShapeCasts.Edge(each.Current());
                if (Tool.Degenerated(e) || !seen.Add(e))
                {
                    continue;
                }
                var box = new Box();
                Bounds.Add(e, ref box);
                boxes.Add(e, box, Tool.Tolerance(e));
            }
            return boxes;
        }

        // The face's unit normal at the point nearest p, or null where it has none
        private Vector3D? Normal(Face face, in Point3D p)
        {
            var projector = context.ProjPS(face);
            projector.Perform(p);
            if (!projector.IsDone || projector.NbPoints() == 0)
            {
                return null;
            }
            projector.LowerDistanceParameters(out double u, out double v);
            new FaceSurfaceAdaptor(face, false).D1(u, v, out _, out Vector3D du, out Vector3D dv);
            Vector3D n = du.Cross(dv);
            double length = n.Magnitude;
            return length > 1e-12 ? n / length : null;
        }

        // Whether p is clear of the face's edges and vertices by ten of their tolerances and the fuzzy value, or, given a
        // section's tolerance, by two of that and their tolerances: clear the first way, there the face is the solid's whole
        // boundary, smooth, and not one side of a crease
        private bool Inside(Face face, in Point3D p, double section = -1)
        {
            var (edges, widest, _) = EdgesOf(face);
            double query = section >= 0 ? AlongTolerances * section + fuzzyValue + edges.Widest : widest;
            foreach (int i in edges.Around(p, query))
            {
                Edge e = ShapeCasts.Edge(edges.Shape(i));
                double reach = section >= 0 ? AlongTolerances * section + fuzzyValue + Math.Max(Tool.Tolerance(e), VertexTolerance(e)) : Reach(e);
                if (Tool.Degenerated(e))
                {
                    for (var vertices = new Explorer(e, ShapeKind.Vertex); vertices.More(); vertices.Next())
                    {
                        if (Tool.Pnt(ShapeCasts.Vertex(vertices.Current())).DistanceTo(p) <= reach)
                        {
                            return false;
                        }
                    }
                    continue;
                }
                double t = 0, distance = double.MaxValue;
                if (context.ComputePE(p, reach, e, ref t, ref distance) == 0 && distance <= reach)
                {
                    return false;
                }
                for (var vertices = new Explorer(e, ShapeKind.Vertex); vertices.More(); vertices.Next())
                {
                    if (Tool.Pnt(ShapeCasts.Vertex(vertices.Current())).DistanceTo(p) <= reach)
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        // Whether an edge other than the nearest lies within reach of the point, but one that meets the nearest at the vertex the
        // point is nearest to, which the corner settles: the two are a tie, and whichever is taken, its side may not be the face's
        private static bool Tied(List<(Edge Edge, double Distance)> distances, Edge nearest, Vertex? corner, double reach)
        {
            foreach ((Edge e, double distance) in distances)
            {
                if (distance > reach || e.IsSame(nearest))
                {
                    continue;
                }
                if (corner is { } vertex)
                {
                    Exploration.Vertices(e, out Vertex first, out Vertex last);
                    if (first.IsSame(vertex) || last.IsSame(vertex))
                    {
                        continue;
                    }
                }
                return true;
            }
            return false;
        }

        // Whether a point whose nearest boundary point is the face's vertex lies in the face, by the corner there: the face lies
        // to the left of the edge coming in and of the one going out, both where the boundary turns left (a convex corner), and
        // either where it turns right; null where the corner isn't one edge in and one out, one of them has the face on both
        // sides, or the point lies along an edge
        private static bool? Cornered(Boxed edges, HashSet<Shape> twoSided, Vertex corner, in Point3D at, in Vector3D normal)
        {
            Point3D apex = Tool.Pnt(corner);
            Vector3D? incoming = null, outgoing = null;
            foreach (int i in edges.Around(apex, Tool.Tolerance(corner) + Kerf.Geometry.Tolerances.Linear))
            {
                Edge e = ShapeCasts.Edge(edges.Shape(i));
                if (Tool.Degenerated(e) || e.Orientation is Orientation.Internal or Orientation.External)
                {
                    continue;
                }
                if (twoSided.Contains(e))
                {
                    return null;
                }
                Exploration.Vertices(e, out Vertex first, out Vertex last, cumOri: true);
                bool starts = first.IsSame(corner), ends = last.IsSame(corner);
                if (starts == ends)
                {
                    if (starts)
                    {
                        return null;
                    }
                    continue;
                }
                new EdgeCurveAdaptor(e).D1(Tool.Parameter(corner, e), out _, out Vector3D tangent);
                if (e.Orientation == Orientation.Reversed)
                {
                    tangent = -tangent;
                }
                if (tangent.Magnitude < 1e-12 || (ends ? incoming : outgoing) is not null)
                {
                    return null;
                }
                if (ends)
                {
                    incoming = tangent / tangent.Magnitude;
                }
                else
                {
                    outgoing = tangent / tangent.Magnitude;
                }
            }
            if (incoming is not { } inward || outgoing is not { } onward)
            {
                return null;
            }
            Vector3D d = at - apex;
            double length = d.Magnitude;
            double leftOfIn = normal.Cross(inward).Dot(d), leftOfOut = normal.Cross(onward).Dot(d), turn = inward.Cross(onward).Dot(normal);
            if (!(length > 0) || Math.Abs(leftOfIn) < 1e-9 * length || Math.Abs(leftOfOut) < 1e-9 * length)
            {
                return null;
            }
            if (turn > 1e-9)
            {
                return leftOfIn > 0 && leftOfOut > 0;
            }
            if (turn < -1e-9)
            {
                return leftOfIn > 0 || leftOfOut > 0;
            }
            return (leftOfIn > 0) == (leftOfOut > 0) ? leftOfIn > 0 : null;
        }

        // A plane face's point and unit normal as its surface is parametrised (the derivatives' cross product), or null for
        // any other surface
        private (Point3D Origin, Vector3D Natural)? PlaneOf(Face face)
        {
            if (_planes.TryGetValue(face, out var known))
            {
                return known;
            }
            var surface = new FaceSurfaceAdaptor(face, false);
            (Point3D, Vector3D)? plane = null;
            if (surface.GetType() == SurfaceKind.Plane)
            {
                surface.D1(0, 0, out Point3D origin, out Vector3D du, out Vector3D dv);
                Vector3D n = du.Cross(dv);
                if (n.Magnitude > 1e-12)
                {
                    plane = (origin, n / n.Magnitude);
                }
            }
            _planes[face] = plane;
            return plane;
        }

        // The face's edges, each with its box, once each; the widest reach among them; and those the face uses twice, which have
        // the face on both sides (a slit, a seam), so the side of either use isn't the face's side there
        private (Boxed Edges, double Widest, HashSet<Shape> TwoSided) EdgesOf(Face face)
        {
            if (_faceEdges.TryGetValue(face, out var known))
            {
                return known;
            }
            var edges = new Boxed();
            var seen = new HashSet<Shape>(ShapeHasher.Instance);
            var twoSided = new HashSet<Shape>(ShapeHasher.Instance);
            double widest = 0;
            for (var each = new Explorer(face, ShapeKind.Edge); each.More(); each.Next())
            {
                Edge e = ShapeCasts.Edge(each.Current());
                if (!seen.Add(e))
                {
                    twoSided.Add(e);
                    continue;
                }
                double tolerance = Math.Max(Tool.Tolerance(e), VertexTolerance(e));
                var box = new Box();
                if (Tool.Degenerated(e))
                {
                    for (var vertices = new Explorer(e, ShapeKind.Vertex); vertices.More(); vertices.Next())
                    {
                        box.Add(Tool.Pnt(ShapeCasts.Vertex(vertices.Current())));
                    }
                }
                else
                {
                    int index = ds.Index(e);
                    if (index >= 0)
                    {
                        box = ds.ShapeInfo(index).Box();
                    }
                    if (box.IsVoid)
                    {
                        Bounds.Add(e, ref box);
                    }
                }
                box.Enlarge(tolerance);
                edges.Add(e, box, tolerance);
                widest = Math.Max(widest, Reach(e));
            }
            known = (edges, widest, twoSided);
            _faceEdges[face] = known;
            return known;
        }

        // Whether p lies within two of the section curve's tolerance of an edge of each face: the faces meet at their
        // boundaries there, as solids that touch along an edge, and the section, approximated within that tolerance, is those
        // edges (OCCT #1643's lofts, which share their first section, cross along it). Not the section edge's tolerance, which
        // grows as a lost section is taken for an edge near it, nor near one face's edge alone, as a thin rim's wall crossed a
        // hair below the rim is just that
        private bool Along(Face f1, Face f2, in Point3D p, double section) => !Inside(f1, p, section) && !Inside(f2, p, section);

        // Ten of the larger of the edge's and its vertices' tolerances, and the fuzzy value
        private double Reach(Edge e) => Tolerances * Math.Max(Tool.Tolerance(e), VertexTolerance(e)) + fuzzyValue;

        // The largest tolerance of the edge's vertices
        private static double VertexTolerance(Edge e)
        {
            double tolerance = 0;
            for (var vertices = new Explorer(e, ShapeKind.Vertex); vertices.More(); vertices.Next())
            {
                tolerance = Math.Max(tolerance, Tool.Tolerance(ShapeCasts.Vertex(vertices.Current())));
            }
            return tolerance;
        }

        // Whether p lies outside every other solid of the inputs, which could hold the crossing inside it: where one is open,
        // or p is in it, on it or undecided, it isn't known to. A solid the classifier would call out of p by its
        // box alone isn't classified: one that bounds a finite region (not reversed, its shells closed, unscaled, its point at
        // infinity out), whose box isn't flat at the tolerance, and is farther from p than it (SolidExplorer's
        // IsOutsideFiniteBounds, whose parts decide here). Those are held in a box tree, so a point asks only those near it; a
        // slab cut by 400 boxes touching in a grid classified each piece their touching faces share against half of them, and
        // the check took longer than the Boolean. Every other solid, a half-space, one inside out or without faces, is
        // classified as before (decision 3425)
        private bool ClearOfOthers(Face f1, Face f2, in Point3D p, double tolerance) => Clear(f1, f2, p, tolerance, orUndecided: false);

        // Whether a crossing at p is to be looked at: by the edge alone, which proves a result wrong, only where p is known to be
        // clear of the others; else where it may be, as the points about it then judge it, and where they can't, that is said
        private bool MayBeClear(Face f1, Face f2, in Point3D p, double tolerance) => Clear(f1, f2, p, tolerance, orUndecided: !_byEdgeAlone);

        private bool Clear(Face f1, Face f2, in Point3D p, double tolerance, bool orUndecided)
        {
            _solids ??= Solids();
            if (_solids.Count <= 2)
            {
                return true;
            }
            Shape? s1 = SolidOf(f1), s2 = SolidOf(f2);
            double within = Math.Max(tolerance, Kerf.Geometry.Tolerances.Linear);
            if (_solidBoxes is null)
            {
                _solidBoxes = new Boxed();
                _openSolids = [];
                _unboxed = [];
                _thinness = [];
                foreach (Shape solid in _solids)
                {
                    if (!Closed(solid))
                    {
                        _openSolids.Add(solid);
                    }
                    // The first point's tolerance is the one the classifier's own explorer would ask the point at infinity with
                    var explorer = new SolidExplorer(solid, fillTree: false);
                    Box box = explorer.FiniteBounds();
                    if (box.IsVoid || !explorer.BoundsFiniteRegion(within))
                    {
                        _unboxed.Add(solid);
                        continue;
                    }
                    box.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
                    _thinness.Add((Math.Min(xmax - xmin, Math.Min(ymax - ymin, zmax - zmin)), solid));
                    _solidBoxes.Add(solid, box, 0);
                }
                _thinness.Sort((a, b) => a.Extent.CompareTo(b.Extent));
            }
            foreach (Shape open in _openSolids!)
            {
                if (!open.IsSame(s1!.Value) && !open.IsSame(s2!.Value))
                {
                    return false;
                }
            }
            // Those whose boxes p is in, widened by the tolerance; those whose boxes are flat at it; and all the others
            var asked = new List<Shape>();
            foreach (int i in _solidBoxes.Around(p, within))
            {
                asked.Add(_solidBoxes.Shape(i));
            }
            double flat = SolidExplorer.FlatBelow(within);
            for (int i = 0; i < _thinness!.Count && _thinness[i].Extent <= flat; i++)
            {
                asked.Add(_thinness[i].Solid);
            }
            asked.AddRange(_unboxed!);
            foreach (Shape solid in asked)
            {
                if (solid.IsSame(s1!.Value) || solid.IsSame(s2!.Value))
                {
                    continue;
                }
                if (!_classifiers.TryGetValue(solid, out SolidClassifier? classifier))
                {
                    classifier = new SolidClassifier(solid);
                    _classifiers[solid] = classifier;
                }
                classifier.Perform(p, within);
                Containment state = classifier.StateOrUnknown();
                if (state != Containment.Out && !(orUndecided && state == Containment.Unknown))
                {
                    return false;
                }
            }
            return true;
        }

        // The one solid of the inputs that has the face, or null where none has it or more than one does
        private Shape? SolidOf(Shape face)
        {
            if (_solidOfFace is null)
            {
                _solidOfFace = new Dictionary<Shape, Shape?>(ShapeHasher.Instance);
                foreach (Shape solid in _solids ??= Solids())
                {
                    for (var faces = new Explorer(solid, ShapeKind.Face); faces.More(); faces.Next())
                    {
                        Shape f = faces.Current();
                        _solidOfFace[f] = _solidOfFace.TryGetValue(f, out Shape? other) && other is { } o && !o.IsSame(solid) ? null : solid;
                    }
                }
            }
            return _solidOfFace.TryGetValue(face, out Shape? found) ? found : null;
        }

        // The inputs' solids, objects then tools
        private List<Shape> Solids()
        {
            var solids = new List<Shape>();
            foreach (NCollection_List<Shape> side in new[] { operation.Arguments(), _tools })
            {
                for (NCollection_List<Shape>.Iterator it = new(side); it.More(); it.Next())
                {
                    for (var each = new Explorer(it.Value(), ShapeKind.Solid); each.More(); each.Next())
                    {
                        solids.Add(each.Current());
                    }
                }
            }
            return solids;
        }

        // Whether each edge of the solid's faces, but its internal ones, has a face on each side: two faces, or one it is a seam of
        private bool Closed(Shape solid)
        {
            if (_closed.TryGetValue(solid, out bool known))
            {
                return known;
            }
            var edgeFaces = new Engine.Collections.IndexedMap<Shape, NCollection_List<Shape>>(ShapeHasher.Instance);
            for (var faces = new Explorer(solid, ShapeKind.Face); faces.More(); faces.Next())
            {
                if (faces.Current().Orientation != Orientation.Internal)
                {
                    Exploration.MapShapesAndAncestors(faces.Current(), ShapeKind.Edge, ShapeKind.Face, edgeFaces);
                }
            }
            bool closed = true;
            for (int i = 0; i < edgeFaces.Count && closed; i++)
            {
                Edge e = ShapeCasts.Edge(edgeFaces.KeyAt(i));
                closed = Tool.Degenerated(e) || e.Orientation == Orientation.Internal || edgeFaces.ValueAt(i).Extent() > 1
                         || Tool.IsClosed(e, ShapeCasts.Face(edgeFaces.ValueAt(i).First()));
            }
            _closed[solid] = closed;
            return closed;
        }

        // How the result has an edge: the last of its solids seen with it (by number), a surface with a face of that solid it
        // bounds, whether it bounds another surface's face there too, how many times that solid's faces use it, whether the
        // solids before had it as they should, and how many solids have it. A face that has it inside, not on its boundary,
        // isn't one it bounds
        private readonly record struct Held(int Solid, Surface? Surface, Placement Where, bool Two, int Uses, bool Before, int Solids)
        {
            internal bool Bounds => Before && Two && Uses == 2;
        }

        // Of the four parts that meet where two solids' boundaries cross, a common, a cut and a fuse of them have one or join
        // three; a split has two apart, the pieces of the object; and a partition three, all but the outside
        private readonly int _solidsThere = operation is BooleanOperation ? 1 : operation is SplitterOperation ? 2 : 3;

        // Whether as many solids of the result have the edge as there are parts there, each with two faces of two surfaces
        // meeting along it (decision 84802). One surface alone is a face not divided from its other side; both sides of both,
        // the two solids whole, passing through each other; and a solid too many, a piece kept that shouldn't be
        private bool BoundsFaces(Shape edge) => _resultEdges!.TryGetValue(edge, out Held held) && held.Bounds && held.Solids == _solidsThere;

        private static Dictionary<Shape, Held> Edges(Shape shape)
        {
            var edges = new Dictionary<Shape, Held>(ShapeHasher.Instance);
            int solid = 0;
            // Each solid once, though the result has it in more than one place: a partition keeps its arguments' compounds, and a
            // piece two of them share is in both
            var seen = new HashSet<Shape>(ShapeHasher.Instance);
            for (var solids = new Explorer(shape, ShapeKind.Solid); solids.More(); solids.Next())
            {
                if (!seen.Add(solids.Current()))
                {
                    continue;
                }
                solid++;
                for (var faces = new Explorer(solids.Current(), ShapeKind.Face); faces.More(); faces.Next())
                {
                    Surface? surface = Tool.Surface(ShapeCasts.Face(faces.Current()), out Placement where);
                    for (var each = new Explorer(faces.Current(), ShapeKind.Edge); each.More(); each.Next())
                    {
                        Shape edge = each.Current();
                        if (edge.Orientation == Orientation.Internal)
                        {
                            continue;
                        }
                        bool known = edges.TryGetValue(edge, out Held held);
                        edges[edge] = known && held.Solid == solid
                            ? held with { Two = held.Two || !ReferenceEquals(held.Surface, surface) || held.Where != where, Uses = held.Uses + 1 }
                            : new Held(solid, surface, where, false, 1, !known || held.Bounds, held.Solids + 1);
                    }
                }
            }
            return edges;
        }

        // The error: the faces by their inputs and places in them, and where the first edge lost lies
        internal Diagnostic Said(int nF1, int nF2, Point3D where, int lost)
        {
            Shape f1 = ds.Shape(nF1), f2 = ds.Shape(nF2);
            string message = string.Create(CultureInfo.InvariantCulture,
                $"The result lost {(lost == 1 ? "an edge" : $"{lost} edges")} where the faces of its inputs cross: {Named(nF1)} and {Named(nF2)} cross at ({where.X:G6}, {where.Y:G6}, {where.Z:G6}), at an angle, inside both, and the result's faces don't meet along an edge there, so it isn't divided where they cross. Faces that are near coincident or almost tangent near the crossing, or a crossing a hair from a vertex, are the usual cause.");
            return Diagnostic.Error(BooleanDiagnostics.SectionEdgeLost, message).WithShapes(f1, f2).WithValue("edges", lost);
        }

        // The warning: nothing shows whether the result is divided where the faces cross
        internal Diagnostic SaidOpen(int nF1, int nF2, Point3D where)
        {
            string message = string.Create(CultureInfo.InvariantCulture,
                $"{Named(nF1)} and {Named(nF2)} cross at ({where.X:G6}, {where.Y:G6}, {where.Z:G6}), and the result has no edge there that divides it, but no point near shows it to be wrong: what is missing, if anything is, is too thin to tell. Compare the result's volume with what you expect.");
            return Diagnostic.Warning(BooleanDiagnostics.SectionEdgeUndecided, char.ToUpperInvariant(message[0]) + message[1..]).WithShapes(ds.Shape(nF1), ds.Shape(nF2));
        }

        // "face 3 (a plane) of the object", "face 1 (a cylinder) of tool 2"
        private string Named(int nF)
        {
            int rank = ds.Rank(nF);
            Shape face = ds.Shape(nF);
            bool isObject = rank < _objects;
            int input = isObject ? rank : rank - _objects;
            NCollection_List<Shape> side = isObject ? operation.Arguments() : _tools;
            int place = 0, i = 0;
            foreach (Shape shape in side)
            {
                if (i++ != input)
                {
                    continue;
                }
                int k = 0;
                for (var each = new Explorer(shape, ShapeKind.Face); each.More(); each.Next())
                {
                    k++;
                    if (each.Current().IsSame(face))
                    {
                        place = k;
                        break;
                    }
                }
            }
            string kind = new FaceSurfaceAdaptor(ShapeCasts.Face(face), false).GetType() switch
            {
                SurfaceKind.Plane => "a plane",
                SurfaceKind.Cylinder => "a cylinder",
                SurfaceKind.Cone => "a cone",
                SurfaceKind.Sphere => "a sphere",
                SurfaceKind.Torus => "a torus",
                SurfaceKind.BezierSurface => "a Bezier surface",
                SurfaceKind.BSplineSurface => "a B-spline surface",
                SurfaceKind.SurfaceOfRevolution => "a surface of revolution",
                SurfaceKind.SurfaceOfExtrusion => "a surface of extrusion",
                SurfaceKind.OffsetSurface => "an offset surface",
                _ => "a surface",
            };
            string which = isObject ? (_objects == 1 ? "the object" : $"object {input + 1}") : (side.Extent() == 1 ? "the tool" : $"tool {input + 1}");
            return string.Create(CultureInfo.InvariantCulture, $"face {place} ({kind}) of {which}");
        }
    }

    // Shapes with their boxes in a box tree, for those whose boxes meet a point's or a box
    private sealed class Boxed
    {
        private readonly List<Shape> _shapes = [];
        private readonly BoxTree _tree = new();
        private readonly BoxTreeSelector _selector = new();

        // How many shapes there are
        internal int Count => _shapes.Count;

        // The largest tolerance among them
        internal double Widest { get; private set; }

        internal Shape Shape(int index) => _shapes[index];

        internal void Add(Shape shape, Box box, double tolerance)
        {
            if (box.IsVoid)
            {
                return;
            }
            _tree.Add(_shapes.Count, global::Kerf.Engine.Geometry.Bounds.Tools.Bnd2BVH(box));
            _shapes.Add(shape);
            Widest = Math.Max(Widest, tolerance);
        }

        // Those whose boxes meet p widened by reach
        internal List<int> Around(in Point3D p, double reach)
        {
            var box = new Box();
            box.Add(p);
            box.Enlarge(reach);
            return Within(box);
        }

        // Those whose boxes meet the box
        internal List<int> Within(Box box)
        {
            var found = new List<int>();
            if (_shapes.Count == 0 || box.IsVoid)
            {
                return found;
            }
            _selector.Clear();
            _selector.SetBox(global::Kerf.Engine.Geometry.Bounds.Tools.Bnd2BVH(box));
            _selector.SetBVHSet(_tree);
            _selector.Select();
            foreach (int i in _selector.Indices())
            {
                found.Add(i);
            }
            return found;
        }
    }
}
