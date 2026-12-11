// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine;
using Kerf.Engine.Booleans.Api;
using Kerf.Engine.Booleans.Data;
using Kerf.Engine.Classification;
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
/// Whether a common, cut or fuse of solids kept every edge where an object's face and a tool's face cross (decision 89101,
/// placeholder). Where the boundaries of two closed solids cross transversally, inside a face of each, all four of in both,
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

    // How many of its tolerances long an edge, and how many of their tolerances from the faces' edges and vertices its middle,
    // must be for the four parts to be there to see
    internal const double Tolerances = 10;

    /// <summary>The error if a section edge of <paramref name="operation"/>, done, is missing from <paramref name="made"/>, its
    /// result as made, before any simplification; otherwise null.</summary>
    internal static Diagnostic? Find(BooleanOperation operation, Shape made, double fuzzyValue)
    {
        if (operation.DSFiller() is not { } filler || filler.PDS() is not { } ds || filler.Context() is not { } context)
        {
            return null;
        }
        var look = new Look(operation, ds, context, made, fuzzyValue);
        List<InterfFF> faceFaces = ds.InterfFF();
        int lost = 0;
        (int Face1, int Face2, Point3D Where)? first = null;
        foreach (InterfFF ff in faceFaces)
        {
            Cancellation.Current.ThrowIfCancellationRequested();
            ff.Indices(out int nF1, out int nF2);
            if (!look.Crossable(nF1, nF2))
            {
                continue;
            }
            foreach (SectionCurve curve in ff.Curves())
            {
                for (NCollection_List<PaveBlock>.Iterator it = new(curve.PaveBlocks()); it.More(); it.Next())
                {
                    PaveBlock block = it.Value();
                    if (look.Lost(nF1, nF2, curve, block) is { } where)
                    {
                        lost++;
                        first ??= (nF1, nF2, where);
                    }
                }
                if (look.Uncovered(nF1, nF2, curve) is { } bare)
                {
                    lost++;
                    first ??= (nF1, nF2, bare);
                }
            }
        }
        return first is { } one ? look.Said(one.Face1, one.Face2, one.Where, lost) : null;
    }

    // What the check looks at, worked out once and only when asked for
    private sealed class Look(BooleanOperation operation, DS ds, IntersectionContext context, Shape made, double fuzzyValue)
    {
        private readonly int _objects = operation.Arguments().Extent();
        private HashSet<Shape>? _resultEdges;
        private List<(Edge Edge, Box Box)>? _resultEdgeBoxes;
        private Dictionary<Shape, Shape?>? _solidOfFace;
        private readonly Dictionary<Shape, bool> _closed = new(ShapeHasher.Instance);
        private List<Shape>? _solids;
        private readonly Dictionary<Shape, SolidClassifier> _classifiers = new(ShapeHasher.Instance);

        // An object's face and a tool's, each of one closed solid, neither internal
        internal bool Crossable(int nF1, int nF2)
        {
            int r1 = ds.Rank(nF1), r2 = ds.Rank(nF2);
            if (r1 < 0 || r2 < 0 || (r1 < _objects) == (r2 < _objects))
            {
                return false;
            }
            Shape f1 = ds.Shape(nF1), f2 = ds.Shape(nF2);
            return f1.Orientation != Orientation.Internal && f2.Orientation != Orientation.Internal
                && SolidOf(f1) is { } s1 && SolidOf(f2) is { } s2 && Closed(s1) && Closed(s2);
        }

        // Where the section's piece crosses, if it should be an edge of the result and isn't
        internal Point3D? Lost(int nF1, int nF2, SectionCurve curve, PaveBlock block)
        {
            if (!block.HasEdge(out int nE))
            {
                return null;
            }
            Edge edge = ShapeCasts.Edge(ds.Shape(nE));
            // Kept, as nearly every piece is: nothing to look at
            _resultEdges ??= Edges(made);
            if (_resultEdges.Contains(edge)
                || (operation.Builder()?.ShapesSD() is { } sd && sd.TryGetValue(edge, out Shape same) && _resultEdges.Contains(same)))
            {
                return null;
            }
            IntersectionCurve crossing = curve.Curve();
            if (crossing.Curve() is null)
            {
                return null;
            }
            block.Range(out double t1, out double t2);
            Point3D p1 = new(), pm = new(), p2 = new();
            crossing.D0(t1, ref p1);
            crossing.D0(0.5 * (t1 + t2), ref pm);
            crossing.D0(t2, ref p2);
            double tolerance = Math.Max(Tool.Tolerance(edge), curve.Tolerance()) + fuzzyValue;
            if (p1.DistanceTo(pm) + pm.DistanceTo(p2) <= Tolerances * tolerance)
            {
                return null;
            }

            Face f1 = ShapeCasts.Face(ds.Shape(nF1)), f2 = ShapeCasts.Face(ds.Shape(nF2));
            if (!Inside(f1, pm) || !Inside(f2, pm) || Along(f1, f2, pm, curve.Tolerance() + fuzzyValue)
                || Normal(f1, pm) is not { } n1 || Normal(f2, pm) is not { } n2 || n1.Cross(n2).Magnitude < LeastSine
                || !ClearOfOthers(f1, f2, pm, tolerance))
            {
                return null;
            }
            return pm;
        }

        // Where the section crosses, outside all its pieces, if it should be an edge of the result there and the result has
        // none: a piece the filler dropped, taking the section for an edge it lies within the grown tolerance of
        internal Point3D? Uncovered(int nF1, int nF2, SectionCurve curve)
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
                it.Value().Range(out double t1, out double t2);
                pieces.Add((Math.Min(t1, t2), Math.Max(t1, t2)));
            }
            pieces.Sort();
            double tolerance = curve.Tolerance() + fuzzyValue;
            double from = first;
            foreach (var (start, end) in pieces.Append((last, last)))
            {
                if (start > from && Bare(nF1, nF2, crossing, from, Math.Min(start, last), tolerance) is { } p)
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

        // A point of the stretch of the crossing between t1 and t2 that should be on an edge of the result and isn't
        private Point3D? Bare(int nF1, int nF2, IntersectionCurve crossing, double t1, double t2, double tolerance)
        {
            Point3D a = new(), b = new();
            crossing.D0(t1, ref a);
            crossing.D0(t2, ref b);
            Face f1 = ShapeCasts.Face(ds.Shape(nF1)), f2 = ShapeCasts.Face(ds.Shape(nF2));
            for (int k = 1; k < 4; k++)
            {
                Point3D p = new();
                crossing.D0(t1 + (t2 - t1) * k / 4, ref p);
                if (a.DistanceTo(p) + p.DistanceTo(b) <= Tolerances * tolerance)
                {
                    return null;
                }
                // The cheap tests first: most stretches lie along an edge of a face, or outside one
                if (OutOfBox(nF1, p, tolerance) || OutOfBox(nF2, p, tolerance) || !Inside(f1, p) || !Inside(f2, p) || Along(f1, f2, p, tolerance)
                    || Normal(f1, p) is not { } n1 || Normal(f2, p) is not { } n2 || n1.Cross(n2).Magnitude < LeastSine
                    || !context.IsValidPointForFace(p, f1, tolerance) || !context.IsValidPointForFace(p, f2, tolerance)
                    || !ClearOfOthers(f1, f2, p, tolerance) || OnResultEdge(p, tolerance))
                {
                    continue;
                }
                return p;
            }
            return null;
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

        // Whether an edge of the result passes within the section's tolerance of p: one it was taken for, which lies on it. A
        // tolerance the result's edge grew to doesn't count, as that growth is how a section is lost
        private bool OnResultEdge(in Point3D p, double tolerance)
        {
            _resultEdgeBoxes ??= EdgeBoxes(made);
            double reach = tolerance + Kerf.Geometry.Tolerances.Linear;
            foreach (var (e, box) in _resultEdgeBoxes)
            {
                if (box.IsOut(p))
                {
                    continue;
                }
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
        private static List<(Edge Edge, Box Box)> EdgeBoxes(Shape shape)
        {
            var boxes = new List<(Edge, Box)>();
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
                boxes.Add((e, box));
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

        // Whether p is clear of the face's edges and vertices by ten of their tolerances (with the fuzzy value), or, given a
        // section's tolerance, by ten of that: clear the first way, there the face is the solid's whole boundary, smooth, and not
        // one side of a crease
        private bool Inside(Face face, in Point3D p, double section = -1)
        {
            for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
            {
                Edge e = ShapeCasts.Edge(edges.Current());
                double reach = section >= 0 ? Tolerances * section : Reach(e);
                int index = ds.Index(e);
                if (index >= 0 && ds.ShapeInfo(index).Box() is var box && !box.IsVoid && box.IsOut(p))
                {
                    // The box holds the edge with its tolerance; the reach may be wider
                    var wide = box;
                    wide.Enlarge(reach);
                    if (wide.IsOut(p))
                    {
                        continue;
                    }
                }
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

        // Whether p lies within ten of the section curve's tolerance of an edge of each face: the faces meet at their boundaries
        // there, as solids that touch along an edge, and the section, approximated within that tolerance, is those edges (OCCT
        // #1643's lofts, which share their first section, cross along it). Not the section edge's tolerance, which grows as a
        // lost section is taken for an edge near it, nor near one face's edge alone, as a thin rim's wall crossed a hair below
        // the rim is just that
        private bool Along(Face f1, Face f2, in Point3D p, double section) => !Inside(f1, p, section) && !Inside(f2, p, section);

        // Ten of the larger of the edge's and its vertices' tolerances, with the fuzzy value
        private double Reach(Edge e)
        {
            double tolerance = Tool.Tolerance(e);
            for (var vertices = new Explorer(e, ShapeKind.Vertex); vertices.More(); vertices.Next())
            {
                tolerance = Math.Max(tolerance, Tool.Tolerance(ShapeCasts.Vertex(vertices.Current())));
            }
            return Tolerances * (tolerance + fuzzyValue);
        }

        // Whether p lies outside every other solid of the inputs, which could hold the crossing inside it: where one is open,
        // or p is in it, on it or undecided, the crossing isn't looked at
        private bool ClearOfOthers(Face f1, Face f2, in Point3D p, double tolerance)
        {
            _solids ??= Solids();
            if (_solids.Count <= 2)
            {
                return true;
            }
            Shape? s1 = SolidOf(f1), s2 = SolidOf(f2);
            foreach (Shape solid in _solids)
            {
                if (solid.IsSame(s1!.Value) || solid.IsSame(s2!.Value))
                {
                    continue;
                }
                if (!Closed(solid))
                {
                    return false;
                }
                if (!_classifiers.TryGetValue(solid, out SolidClassifier? classifier))
                {
                    classifier = new SolidClassifier(solid);
                    _classifiers[solid] = classifier;
                }
                classifier.Perform(p, Math.Max(tolerance, Kerf.Geometry.Tolerances.Linear));
                if (classifier.StateOrUnknown() != Containment.Out)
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
            foreach (NCollection_List<Shape> side in new[] { operation.Arguments(), operation.Tools() })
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

        private static HashSet<Shape> Edges(Shape shape)
        {
            var edges = new HashSet<Shape>(ShapeHasher.Instance);
            for (var each = new Explorer(shape, ShapeKind.Edge); each.More(); each.Next())
            {
                edges.Add(each.Current());
            }
            return edges;
        }

        // The error: the faces by their inputs and places in them, and where the first edge lost lies
        internal Diagnostic Said(int nF1, int nF2, Point3D where, int lost)
        {
            Shape f1 = ds.Shape(nF1), f2 = ds.Shape(nF2);
            string message = string.Create(CultureInfo.InvariantCulture,
                $"The result lost {(lost == 1 ? "an edge" : $"{lost} edges")} where the faces of its inputs cross: {Named(nF1)} and {Named(nF2)} cross at ({where.X:G6}, {where.Y:G6}, {where.Z:G6}), at an angle, inside both, and the result has no edge there, so a piece of it is missing. A crossing a hair from a vertex of a face crossed almost tangentially is the usual cause.");
            return Diagnostic.Error(BooleanDiagnostics.SectionEdgeLost, message).WithShapes(f1, f2).WithValue("edges", lost);
        }

        // "face 3 (a plane) of the object", "face 1 (a cylinder) of tool 2"
        private string Named(int nF)
        {
            int rank = ds.Rank(nF);
            Shape face = ds.Shape(nF);
            bool isObject = rank < _objects;
            int input = isObject ? rank : rank - _objects;
            NCollection_List<Shape> side = isObject ? operation.Arguments() : operation.Tools();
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
}
