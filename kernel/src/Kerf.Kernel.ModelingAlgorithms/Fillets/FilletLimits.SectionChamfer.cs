// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;

namespace Kerf.Fillets;

/// <summary>
/// A chamfer on a straight edge between a plane and a cylinder along it, or two such cylinders, where ChFi3d fails (lane SC2, decision
/// 90702, placeholder). The case: the knife edge where a round wall runs out tangent into a flat face, whose faces' normals are
/// opposite, which ChFi3d can't start on at any length. Every section square to the edge is the same, so the chamfer is a prism: the
/// material between the edge, the two contacts and the chord between them, cut away along the edge. Each contact is where OCCT puts
/// it: on a plane at the distance from the edge, on a cylinder at that chord's length from the edge (BlendFunc_Corde). The answer is
/// held, as decision 1847's cut is, to the volume and area the section gives in closed form, and to validity; otherwise the failure
/// stands.
/// </summary>
internal static partial class FilletLimits
{
    /// <summary>A face beside the edge as its section square to the edge: a line from the edge, or an arc of a circle through it.</summary>
    private readonly record struct SectionSide(Face Face, bool IsArc, Vector3D Inward, double Radius, Vector3D Radial, Vector3D Turn)
    {
        /// <summary>The point of the section at <paramref name="chord"/> from <paramref name="at"/>, the edge's point, into the face.</summary>
        public Point3D At(in Point3D at, double chord)
        {
            if (!IsArc)
            {
                return at.Translated(Inward * chord);
            }
            return ArcAt(at, 2 * Math.Asin(chord / (2 * Radius)));
        }

        /// <summary>From the circle's centre in the section to the point at <paramref name="angle"/> from the edge.</summary>
        private Vector3D OnArc(double angle) => (Radial * Math.Cos(angle) + Turn * Math.Sin(angle)) * Radius;

        /// <summary>The section's centre where the edge's point is <paramref name="at"/>.</summary>
        public Point3D CentreAt(in Point3D at) => at.Translated(Radial * -Radius);

        /// <summary>The point at <paramref name="angle"/> round the arc from the edge, the edge's point <paramref name="at"/>.</summary>
        public Point3D ArcAt(in Point3D at, double angle) => CentreAt(at).Translated(OnArc(angle));

        /// <summary>The direction into the face from the edge, along its section.</summary>
        public Vector3D InwardAtEdge => IsArc ? Turn : Inward;

        /// <summary>The section's direction at the contact at <paramref name="chord"/>, away from the edge.</summary>
        public Vector3D TangentAt(double chord)
        {
            if (!IsArc)
            {
                return Inward;
            }
            double angle = 2 * Math.Asin(chord / (2 * Radius));
            return Radial * -Math.Sin(angle) + Turn * Math.Cos(angle);
        }

        /// <summary>The length of the face's section between the edge and the contact at <paramref name="chord"/>.</summary>
        public double Run(double chord) => IsArc ? 2 * Radius * Math.Asin(chord / (2 * Radius)) : chord;
    }

    /// <summary>
    /// The chamfer by distances on one straight edge between a plane and a hollow cylinder along it, or two cylinders, its ends square, cut as
    /// its section's prism; null where the edge isn't that, or the cut doesn't check out. Only asked once ChFi3d has failed.
    /// </summary>
    public static EngineOutcome? SectionChamfer(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options)
    {
        if (specs.Length != 1 || options.Mode != ChamferMode.ByDistances || specs[0].Angle?.Radians is not null
            || shape.AllSolids().Length != 1 || shape.Type is not (ShapeKind.Solid or ShapeKind.Compound))
        {
            return null;
        }
        return Safely(() => BuildSectionChamfer(shape, specs[0], referenceFaces[0]));
    }

    private static EngineOutcome? BuildSectionChamfer(Shape shape, EdgeChamfer spec, Face reference)
    {
        Edge edge = spec.Edge;
        if (Tool.Degenerated(edge))
        {
            return null;
        }
        var curve = new EdgeCurveAdaptor(edge);
        if (curve.GetType() != CurveKind.Line)
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        IReadOnlyList<Face> faces = neighbours.Faces(edge);
        if (faces.Count != 2 || faces[0].IsSame(faces[1]) || edge.AllVertices().Length != 2)
        {
            return null;
        }
        Point3D start = curve.Value(curve.FirstParameter()), end = curve.Value(curve.LastParameter());
        double length = start.DistanceTo(end);
        if (length <= Tolerance)
        {
            return null;
        }
        Vector3D along = new Vector3D(start, end) * (1 / length);

        // The distances: the first on the reference face, the second on the other
        bool firstIsReference = faces[0].IsSame(reference);
        double d1 = firstIsReference ? spec.Distance : spec.SecondDistance ?? spec.Distance;
        double d2 = firstIsReference ? spec.SecondDistance ?? spec.Distance : spec.Distance;
        Point3D middle = start.Translated(along * (length / 2));
        if (ReadSection(neighbours, faces[0], along, middle, d1) is not { } one || ReadSection(neighbours, faces[1], along, middle, d2) is not { } two
            || (!one.IsArc && !two.IsArc) || !SquareEnds(neighbours, edge, faces, along))
        {
            return null;
        }

        // Each contact line on its face, at nine points along the edge, and the face's section between the edge and it
        foreach ((SectionSide side, double d) in new[] { (one, d1), (two, d2) })
        {
            for (int i = 1; i <= 9; i++)
            {
                Point3D at = start.Translated(along * (length * i / 10));
                if (!OnFace(side.Face, side.At(at, d)) || !OnFace(side.Face, Halfway(side, at, d)))
                {
                    return null;
                }
            }
        }

        // The section at the start, in its plane: the region between the edge, the two contacts and the chord, its area by Green's
        // theorem round its boundary (exact for the lines and arcs it's made of)
        Point3D c1 = one.At(start, d1), c2 = two.At(start, d2);
        double chord = c1.DistanceTo(c2);
        if (chord <= Tolerance)
        {
            return null;
        }
        Vector3D u = new Vector3D(start, c1) * (1 / start.DistanceTo(c1));
        Vector3D v = along.Cross(u);
        (double X, double Y) Flat(Point3D p)
        {
            Vector3D w = new(start, p);
            return (w.Dot(u), w.Dot(v));
        }
        double area = Math.Abs(Twice(one, start, d1, Flat, forward: true) + Cross(Flat(c1), Flat(c2)) + Twice(two, start, d2, Flat, forward: false)) / 2;
        if (area <= Tolerance * chord)
        {
            return null;
        }

        // The tool: the chord, then out from each contact square to its face, away from the material, and out past the edge the way
        // the faces leave it; a margin each way, so that it shares no face with the shape, and past the edge's ends. The margins are the
        // chamfer's own size, not the edge's length, so the tool reaches nothing much further from the edge than the chamfer does
        // (review 1, S4: a 500 mm edge's tool stood 1000 mm out, where any other feature would have been cut and the chamfer refused)
        double margin = 2 * (d1 + d2), past = d1 + d2;
        Vector3D o1 = Away(one, start, d1, new Vector3D(c1, c2)), o2 = Away(two, start, d2, new Vector3D(c2, c1));
        Vector3D leaving = (one.InwardAtEdge + two.InwardAtEdge) * -1;
        if (leaving.Magnitude < 1e-9)
        {
            return null;
        }
        leaving *= 1 / leaving.Magnitude;
        Point3D[] polygon = [c1, c2, c2.Translated(o2 * margin), start.Translated(leaving * margin), c1.Translated(o1 * margin)];
        Vector3D back = along * -past;
        var wire = new MakeWire();
        for (int i = 0; i < polygon.Length; i++)
        {
            wire.Add(new MakeEdge(polygon[i].Translated(back), polygon[(i + 1) % polygon.Length].Translated(back)).Edge());
        }
        if (!wire.IsDone)
        {
            return null;
        }
        Face section = new MakeFace(new Plane3D(start.Translated(back), new Direction3D(along)), wire.Wire()).Face();
        Shape tool = new ApiMakePrism(section, along * (length + 2 * past)).Shape();

        Shape? result = Boolean(new EngineCut(), shape, [tool], out History? made);
        if (result is null || result.Value.AllSolids().Length != 1)
        {
            return null;
        }

        // Held to the section: the prism of its area taken away; the faces lose their strips and the ends the section, the chord's
        // strip is added
        double areaChange = length * (chord - one.Run(d1) - two.Run(d2)) - 2 * area;
        Point3D e1 = one.At(end, d1);
        bool IsNew(Face face)
        {
            var surface = new FaceSurfaceAdaptor(face);
            if (surface.GetType() != SurfaceKind.Plane)
            {
                return false;
            }
            Plane3D plane = surface.Plane();
            return plane.DistanceTo(c1) <= Tolerance && plane.DistanceTo(c2) <= Tolerance && plane.DistanceTo(e1) <= Tolerance;
        }
        return Checked(shape, result.Value.AllSolids()[0], made ?? new History(), -length * area, areaChange, [((Shape)edge, IsNew)], ownSize: true);
    }

    // The face as its section square to the edge, with the side of the edge it lies on; null for a face that's neither a plane nor
    // a cylinder along the edge, or whose side isn't found
    private static SectionSide? ReadSection(Neighbours neighbours, Face face, Vector3D along, in Point3D middle, double distance)
    {
        var surface = new FaceSurfaceAdaptor(face);
        SectionSide side;
        if (surface.GetType() == SurfaceKind.Plane)
        {
            Plane3D plane = surface.Plane();
            Vector3D normal = new(plane.Axis.Direction);
            if (Math.Abs(normal.Dot(along)) > 1e-9)
            {
                return null;
            }
            Vector3D inward = along.Cross(normal);
            side = new SectionSide(face, false, inward * (1 / inward.Magnitude), 0, default, default);
        }
        else if (surface.GetType() == SurfaceKind.Cylinder)
        {
            Cylinder3D cylinder = surface.Cylinder();
            Vector3D axis = new(cylinder.Axis.Direction);
            double r = cylinder.Radius;
            if (Math.Abs(Math.Abs(axis.Dot(along)) - 1) > 1e-9 || distance >= 2 * r)
            {
                return null;
            }
            Vector3D offAxis = new(cylinder.Axis.Origin, middle);
            offAxis -= axis * offAxis.Dot(axis);
            if (Math.Abs(offAxis.Magnitude - r) > Tolerance)
            {
                return null;
            }
            Vector3D radial = offAxis * (1 / offAxis.Magnitude);
            side = new SectionSide(face, true, default, r, radial, along.Cross(radial));
        }
        else
        {
            return null;
        }

        // Which way into the face: the contact at the edge's middle, one way or the other
        foreach (double sign in new[] { 1.0, -1.0 })
        {
            SectionSide turned = side.IsArc ? side with { Turn = side.Turn * sign } : side with { Inward = side.Inward * sign };
            if (OnFace(face, turned.At(middle, distance)) && OnFace(face, Halfway(turned, middle, distance)))
            {
                return turned;
            }
        }
        return null;
    }

    // Square to the face's section at its contact, on the side away from the material, which is the side towards the other contact
    private static Vector3D Away(in SectionSide side, in Point3D at, double chord, Vector3D towardsOther)
    {
        Vector3D tangent = side.TangentAt(chord);
        Vector3D square = towardsOther - tangent * towardsOther.Dot(tangent);
        return square * (-1 / square.Magnitude);
    }

    // Halfway along the face's section from the edge to the contact
    private static Point3D Halfway(in SectionSide side, in Point3D at, double chord) =>
        side.IsArc ? side.ArcAt(at, Math.Asin(chord / (2 * side.Radius))) : side.At(at, chord / 2);

    private static bool OnFace(Face face, in Point3D point) =>
        new FaceClassifier(face, point, Math.Max(Tolerance, Tool.Tolerance(face))).State() is Containment.In or Containment.On;

    // Each end of the edge is a corner of three faces, the third a plane square to the edge, as decision 1847's
    private static bool SquareEnds(Neighbours neighbours, Edge edge, IReadOnlyList<Face> faces, Vector3D along)
    {
        foreach (Vertex end in edge.AllVertices())
        {
            Face[] third = [.. neighbours.Faces(end).Where(f => !f.IsSame(faces[0]) && !f.IsSame(faces[1]))];
            if (neighbours.Edges(end).Count(e => !e.IsSame(edge)) != 2 || third.Length != 1
                || neighbours.Normal(third[0]) is not { } normal || Math.Abs(Math.Abs(new Vector3D(normal).Dot(along)) - 1) > 1e-9)
            {
                return false;
            }
        }
        return true;
    }

    // Twice the signed area a side's piece adds round the region's boundary: from the edge to the contact going forward, back from it
    // otherwise. A line's x dy - y dx; an arc's R² Δθ + O × (Q - P), O its centre and P to Q its ends
    private static double Twice(in SectionSide side, in Point3D at, double chord, Func<Point3D, (double X, double Y)> flat, bool forward)
    {
        Point3D contact = side.At(at, chord);
        (double X, double Y) p = flat(forward ? at : contact), q = flat(forward ? contact : at);
        if (!side.IsArc)
        {
            return Cross(p, q);
        }
        (double X, double Y) o = flat(side.CentreAt(at));

        // The angle turned from the edge to the contact, signed by the section's own orientation
        (double X, double Y) a = (flat(at).X - o.X, flat(at).Y - o.Y), b = (flat(contact).X - o.X, flat(contact).Y - o.Y);
        double turned = Math.Atan2(a.X * b.Y - a.Y * b.X, a.X * b.X + a.Y * b.Y);
        if (!forward)
        {
            turned = -turned;
        }
        return side.Radius * side.Radius * turned + Cross(o, (q.X - p.X, q.Y - p.Y));
    }

    private static double Cross((double X, double Y) p, (double X, double Y) q) => p.X * q.Y - q.X * p.Y;
}
