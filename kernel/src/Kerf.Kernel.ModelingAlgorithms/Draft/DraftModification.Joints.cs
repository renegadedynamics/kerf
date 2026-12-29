// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Intersection.Surfaces;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Features.Draft;

// Kerf (decision 86407): sides in bands, one above the other, drafted as one. Where the two faces of an edge are one surface (a joint
// between bands) the new surfaces don't say where the edge goes. OCCT turns it with its face, so its height changes; the joint of the
// side round the corner turns with its own face or not at all, and the two no longer meet (a circular one isn't made at all). A joint's
// edges round a solid lie in one plane, a section of it: here they stay in it.
internal sealed partial class DraftModification
{
    private Dictionary<Shape, Plane3D>? _joints;

    /// <summary>Whether joints keep to their planes; set before <see cref="Add"/>.</summary>
    internal bool KeepsJoints { get; set; }

    /// <summary>
    /// Kerf: every face that will be added, where the caller says so before adding any. A face on the same surface as one added, joined to it by an
    /// edge marked smooth and not itself among them, is then left as it is: it is another piece of one face (a side split at mid height, the edge
    /// marked smooth by a STEP reader), and drafting it with the piece asked for leant a face nobody picked, with nothing said. A neighbour that
    /// is tangent on another surface still goes with the face, as in OCCT.
    /// </summary>
    internal IReadOnlyList<Face>? Asked { get; set; }

    private bool LeftAlone(Face added, Face other)
    {
        if (Asked is null)
        {
            return false;
        }
        foreach (Face asked in Asked)
        {
            if (asked.IsSame(other))
            {
                return false;
            }
        }
        return Kerf.Offsets.MovedThrough.OneSurface(added, other);
    }

    /// <summary>Whether the shape has joints to keep.</summary>
    internal bool HasJoints => Joints().Count > 0;

    // A joint's new curve: its plane's with the face's new surface
    private Curve3D? KeptJointCurve(Edge edge, Curve3D old, Surface? drafted)
    {
        if (!KeepsJoints || drafted is null || !Joints().TryGetValue(edge, out Plane3D plane))
        {
            return null;
        }
        while (drafted is TrimmedSurface trimmed)
        {
            drafted = trimmed.BasisSurface;
        }
        IntSS cut = new();
        cut.Perform(drafted, new PlaneSurface(plane), Precision.Confusion(), true, false, false);
        if (!cut.IsDone || cut.LineCount != 1)
        {
            return null;
        }
        Curve3D made = cut.Line(1);
        while (made is TrimmedCurve3D part)
        {
            made = part.BasisCurve;
        }
        if (made is CircleCurve3D circle && old is CircleCurve3D before)
        {
            // Its parameters start where the old one's do
            Frame3D frame = before.Circle.Frame;
            made = new CircleCurve3D(new Circle3D(new Frame3D(circle.Circle.Origin, frame.ZDirection, frame.XDirection), circle.Circle.Radius));
        }
        else if (made is LineCurve3D line && old is LineCurve3D was)
        {
            made = line.Line.Direction.Dot(was.Line.Direction) < 0 ? new LineCurve3D(line.Line.Reversed()) : line;
        }
        else if (made is not EllipseCurve3D)
        {
            return null;
        }
        return made;
    }

    // At a vertex of a kept joint: the joint's plane, and an edge there that crosses it
    private bool ChooseJoint(VertexInfo vertex, CurveAdaptor curve, SurfaceAdaptor surface)
    {
        if (!KeepsJoints)
        {
            return false;
        }
        Plane3D? plane = null;
        for (vertex.InitEdgeIterator(); vertex.MoreEdge(); vertex.NextEdge())
        {
            if (Joints().TryGetValue(vertex.Edge(), out Plane3D of))
            {
                plane = of;
            }
        }
        if (plane is not { } joint)
        {
            return false;
        }
        for (vertex.InitEdgeIterator(); vertex.MoreEdge(); vertex.NextEdge())
        {
            Edge edge = vertex.Edge();
            if (Joints().ContainsKey(edge) || CurveOf(edge) is not { } old || _eMap.GetValue(edge).Geometry() is not { } made)
            {
                continue;
            }
            Vector3D along = old.DN(vertex.Parameter(edge), 1);
            if (Math.Abs(along.Dot(new Vector3D(joint.Axis.Direction))) > 1e-6 * along.Magnitude)
            {
                curve.Load(made);
                surface.Load(new PlaneSurface(joint));
                return true;
            }
        }
        return false;
    }

    // The planes of the shape's joints. A circle's or an ellipse's is its own. A line's is that of a joint it meets, not in line with it,
    // on the side round the corner; and a joint that carries on from another in that one's plane has the same
    private Dictionary<Shape, Plane3D> Joints()
    {
        if (_joints is not null)
        {
            return _joints;
        }
        _joints = new Dictionary<Shape, Plane3D>(ShapeHasher.Instance);
        var lines = new List<(Edge Edge, Line3D Line, Plane3D Side)>();
        var at = new Dictionary<Shape, List<int>>(ShapeHasher.Instance);
        var conics = new List<(Edge Edge, Plane3D Plane)>();
        for (int i = 0; i < _efMap.Count; i++)
        {
            Edge edge = ShapeCasts.Edge(_efMap.KeyAt(i));
            NCollection_List<Shape> faces = _efMap.ValueAt(i);
            if (faces.Extent() != 2 || CurveOf(edge) is not { } curve)
            {
                continue;
            }
            Surface? one = SurfaceOf(ShapeCasts.Face(faces.First())), other = SurfaceOf(ShapeCasts.Face(faces.Last()));
            if (one is PlaneSurface p1 && other is PlaneSurface p2)
            {
                if (curve is LineCurve3D line && p1.Plane.Axis.Direction.IsParallel(p2.Plane.Axis.Direction, 1e-9)
                    && p1.Plane.DistanceTo(p2.Plane.Origin) <= Precision.Confusion())
                {
                    foreach (Vertex vertex in edge.AllVertices())
                    {
                        if (!at.TryGetValue(vertex, out List<int>? here))
                        {
                            at.Add(vertex, here = []);
                        }
                        here.Add(lines.Count);
                    }
                    lines.Add((edge, line.Line, p1.Plane));
                }
            }
            else if (one is CylindricalSurface or ConicalSurface && other is CylindricalSurface or ConicalSurface && curve is ConicCurve3D and (CircleCurve3D or EllipseCurve3D))
            {
                Frame3D frame = ((ConicCurve3D)curve).Frame;
                var plane = new Plane3D(frame.Origin, frame.ZDirection);
                _joints[edge] = plane;
                conics.Add((edge, plane));
            }
        }
        var found = new Queue<(Edge Edge, Plane3D Plane)>(conics);
        for (int i = 0; i < lines.Count; i++)
        {
            foreach (Vertex vertex in lines[i].Edge.AllVertices())
            {
                foreach (int j in at[vertex])
                {
                    // Round the corner, not across it: two sides, each with its own joint in it
                    if (!lines[i].Side.Axis.Direction.IsParallel(lines[j].Side.Axis.Direction, 1e-6) && !_joints.ContainsKey(lines[i].Edge)
                        && !lines[i].Line.Direction.IsParallel(lines[j].Line.Direction, 1e-6))
                    {
                        var plane = new Plane3D(Tool.Pnt(vertex), lines[i].Line.Direction.Cross(lines[j].Line.Direction));
                        _joints[lines[i].Edge] = plane;
                        found.Enqueue((lines[i].Edge, plane));
                    }
                }
            }
        }
        while (found.TryDequeue(out (Edge Edge, Plane3D Plane) next))
        {
            foreach (Vertex vertex in next.Edge.AllVertices())
            {
                foreach (int j in at.TryGetValue(vertex, out List<int>? here) ? here : [])
                {
                    if (!_joints.ContainsKey(lines[j].Edge) && next.Plane.Contains(lines[j].Line, Precision.Confusion(), Angle.FromRadians(1e-6))
                        && !next.Plane.Axis.Direction.IsParallel(lines[j].Side.Axis.Direction, 1e-6))
                    {
                        _joints[lines[j].Edge] = next.Plane;
                        found.Enqueue((lines[j].Edge, next.Plane));
                    }
                }
            }
        }
        return _joints;
    }

    private static Curve3D? CurveOf(Edge edge)
    {
        if (Tool.Curve(edge, out Placement location, out _, out _) is not { } curve)
        {
            return null;
        }
        curve = (Curve3D)curve.Transformed(location.Transform);
        while (curve is TrimmedCurve3D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        return curve;
    }

    private static Surface? SurfaceOf(Face face)
    {
        if (Tool.Surface(face, out Placement location) is not { } surface)
        {
            return null;
        }
        surface = (Surface)surface.Transformed(location.Transform);
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }
        return surface;
    }
}
