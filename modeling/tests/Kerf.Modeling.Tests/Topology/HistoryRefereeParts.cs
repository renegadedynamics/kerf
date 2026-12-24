// The random parts and operations the referee of HistoryReferee.cs judges
using Kerf.Geometry;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

internal static class HistoryRefereeParts
{
    /// <summary>Two or three boxes, cylinders, cones and spheres on a 1.25 mm grid, so that faces are often coplanar or
    /// tangent, joined or cut, and sometimes turned.</summary>
    public static Part Make(Random r)
    {
        Part part = Primitive(r, r.Next(3) > 0);
        foreach (int choices in (int[])[2, 2])
        {
            var other = Primitive(r, false);
            var made = r.Next(choices) == 0 ? part.Add(other) : part.Subtract(other);
            if (made.TryGetValue(out var whole) && !whole.IsEmpty)
                part = whole;
        }
        return r.Next(3) == 0 ? Placement.Rotation(z: Angle.FromDegrees(17), x: Angle.FromDegrees(5)) * part : part;
    }

    private static Part Primitive(Random r, bool box)
    {
        double Grid(int low, int high) => 2.5 * r.Next(low, high);
        Part part = (box ? 0 : r.Next(7)) switch
        {
            0 or 1 or 2 => new Box(Grid(3, 8), Grid(3, 8), Grid(2, 6)),
            3 or 4 => new Cylinder(Grid(1, 4), Grid(2, 7)),
            5 => new Cone(Grid(2, 4), Grid(0, 2), Grid(2, 6)),
            _ => new Sphere(Grid(1, 4)),
        };
        if (!box && r.Next(4) == 0)
            part = Placement.Rotation(x: Angle.FromDegrees(90 * r.Next(4)), y: Angle.FromDegrees(r.Next(3) == 0 ? 30 : 90)) * part;
        return Placement.Translation(Grid(-2, 3), Grid(-2, 3), Grid(-2, 3)) * part;
    }

    /// <summary>Each operation on the part, by name, that could be made, with how it moves the part's faces.</summary>
    public static IEnumerable<(string Name, ModelShape Made, FaceMoves Moves)> Operate(Part part, Random r)
    {
        var edges = part.Edges();
        var some = Enumerable.Range(0, 1 + r.Next(3)).Select(_ => edges[r.Next(edges.Count)]).Distinct().ToList();
        double size = r.Next(2) == 0 ? 0.5 : 1;
        if (Ops.Fillet(part, some, size).TryGetValue(out var filleted))
            yield return ("fillet", filleted, FaceMoves.None);
        if (Ops.Chamfer(part, some, size).TryGetValue(out var chamfered))
            yield return ("chamfer", chamfered, FaceMoves.None);
        // A part that touches itself along an edge has no one offset there
        if (TouchesItself(part))
            yield break;
        if (Ops.Offset(part, 0.4, new ModelOffsetOptions { Join = JoinKind.Arc }).TryGetValue(out var rounded))
            yield return ("offset, round", rounded, new FaceMoves(_ => 0.4, Rounded: true));
        if (Ops.Offset(part, 0.4, new ModelOffsetOptions { Join = JoinKind.Intersection }).TryGetValue(out var mitred))
            yield return ("offset, mitred", mitred, new FaceMoves(_ => 0.4));
        if (Ops.Offset(part, -0.4, new ModelOffsetOptions { Join = JoinKind.Arc }).TryGetValue(out var inside))
            yield return ("offset inwards, round", inside, new FaceMoves(_ => -0.4, Rounded: true));
        if (Ops.Offset(part, -0.4, new ModelOffsetOptions { Join = JoinKind.Intersection }).TryGetValue(out var within))
            yield return ("offset inwards, mitred", within, new FaceMoves(_ => -0.4));
        var planes = part.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).ToList();
        if (planes.Count == 0)
            yield break;
        var one = planes[r.Next(planes.Count)];
        foreach (double wall in (double[])[-0.4, 0.4])
            if (Ops.Offset(part, wall, new ModelOffsetOptions { Join = JoinKind.Intersection, Openings = [one] }).TryGetValue(out var shell))
                yield return ($"shell {wall}", shell, new FaceMoves(f => f.IsSame(one) ? 0 : wall, Keeps: true));
        if (Ops.OffsetFaces(part, [one], 0.5).TryGetValue(out var moved))
            yield return ("offset faces", moved, new FaceMoves(f => f.IsSame(one) ? 0.5 : 0));
        var pull = one.NormalAt();
        var sides = planes.Where(f => Math.Abs(f.NormalAt().Dot(pull)) < 1e-9).ToList();
        if (sides.Count == 0 || part.Solids().Count != 1)
            yield break;
        var side = sides[0];
        if (Ops.Draft(part, side, Frame3D.At(one.Center(), zDirection: pull), Angle.FromDegrees(3)).TryGetValue(out var drafted))
        {
            var tilt = Drafted(side, one.Center(), pull, Angle.FromDegrees(3));
            yield return ("draft", drafted, tilt);
            // Two records chained: the draft's, then its mitred offset's, held against the part itself
            if (Ops.Offset(drafted, 0.4, new ModelOffsetOptions { Join = JoinKind.Intersection }).TryGetValue(out var grown))
                yield return ("draft then offset", grown.WithRecord(drafted.History!.Merge(grown.History)), tilt with { Offsets = _ => 0.4 });
        }
    }

    // A seam is met twice in its own face
    private static bool TouchesItself(Part part)
    {
        var uses = new Dictionary<Shape, int>(ShapeComparer.Same);
        foreach (var face in part.Faces())
            for (var edges = new global::Kerf.Engine.Topology.Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
                uses[edges.Current()] = uses.GetValueOrDefault(edges.Current()) + 1;
        return uses.Any(u => u.Value > 2 && !((Edge)u.Key).IsDegenerate);
    }

    /// <summary>One face drafted about a plane: it turns about the line where it meets that plane, leaning towards the pull.</summary>
    public static FaceMoves Drafted(Face side, Point3D neutral, Vector3D pull, Angle angle)
    {
        var normal = side.NormalAt();
        var on = side.Center();
        var line = on - pull * (on - neutral).Dot(pull);
        var tilted = normal * Math.Cos(angle.Radians) + pull * Math.Sin(angle.Radians);
        return new FaceMoves(_ => 0, f => f.IsSame(side) ? (tilted, line) : null);
    }
}
