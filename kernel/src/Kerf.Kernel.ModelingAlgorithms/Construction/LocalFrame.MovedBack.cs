// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;
using Kerf.Engine;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

public sealed partial class LocalFrame
{
    // What each sub-shape's data became outside, by how many times the frame's placement was over it: one table for all that
    // leaves the frame, so that a result, its history and its warnings hold the same sub-shapes
    private readonly Dictionary<(TShape Data, int Moves), TShape> _outside = new(DataComparer.Instance);
    private readonly Dictionary<Triangulation, Triangulation> _meshes = new(ReferenceEqualityComparer.Instance);
    private readonly object _leaving = new();

    /// <summary>
    /// <paramref name="shape"/>, given to the operation or made by it, where it is outside the frame, with the placement it would
    /// have had if the operation had run there. What was moved in is the same shape again, placed as it was. In what the operation
    /// made, the frame's shift goes to the curves, surfaces and points, which keep the coordinates they were made with and are
    /// placed within the shape, so that no placement a caller reads or sets holds it.
    /// </summary>
    public Shape MovedBack(Shape shape)
    {
        if (shape.TShape() is not { } data)
        {
            return shape;
        }
        lock (_leaving)
        {
            int moves = Moves(shape.Placement);
            TShape outside = Outside(data, moves);
            outside.FreezeGraph();
            Shape made = shape;
            made.TShape(outside);
            return made.LocatedAsPlacement(PlacedOutside(shape.Placement, 0, moves));
        }
    }

    /// <summary>
    /// <paramref name="at"/>, a place met by the work running, as the placement of a shape drawn elsewhere and put there: the same
    /// place, and outside the frame it is the shape's placement, as it would be if the work had been done there. Without this what
    /// is put at a plane is taken for made where it is, and its placement for a turn about the frame's origin.
    /// </summary>
    public static Placement PlacedAt(Placement at) =>
        AmbientScope<LocalFrame>.Live(Innermost.Value) is { } scope ? scope.Value.Into * (new Placement(scope.Value.Back.Transform) * at) : at;

    // How many times the frame's own placement is in one, less its inverse: 1 for what was moved in, 0 for what was made in the
    // frame, which is told from a placement given with a shape by the datum, never by the numbers
    private int Moves(Placement placement) => Moves(placement, Into.FirstDatum());

    private static int Moves(Placement placement, Datum3D datum)
    {
        int moves = 0;
        for (; !placement.IsIdentity; placement = placement.NextLocation())
        {
            if (ReferenceEquals(placement.FirstDatum(), datum))
            {
                moves += placement.FirstPower();
            }
        }
        return moves;
    }

    // A placement within a parent (0 moves for the frame itself), outside. The data of what was moved in is in its own
    // coordinates and stays so; that of what was made in the frame is in the frame's, and outside in the world's
    private Placement PlacedOutside(in Placement at, int parent, int moves)
    {
        if (parent <= 0 && moves <= 0 && at.IsIdentity)
        {
            return at;
        }
        Placement outside = parent > 0 ? at : Back * at;
        return moves > 0 ? outside : outside * Into;
    }

    private TShape Outside(TShape data, int moves)
    {
        if (_outside.TryGetValue((data, moves), out TShape? known))
        {
            return known;
        }
        Cancellation.ThrowIfRequested();
        RuntimeHelpers.EnsureSufficientExecutionStack();
        bool changed = moves <= 0;
        var parts = new List<Shape>();
        foreach (Shape part in data._shapes)
        {
            int within = moves + Moves(part.Placement);
            Shape made = part;
            made.TShape(Outside(part.TShape()!, within));
            made = made.LocatedAsPlacement(PlacedOutside(part.Placement, moves, within));
            changed |= !made.IsSame(part);
            parts.Add(made);
        }
        if (!changed)
        {
            return _outside[(data, moves)] = data;
        }

        TShape copy = BrepTools.CopyData(data);
        foreach (Shape part in parts)
        {
            copy._shapes.Append(part);
        }
        if (copy is BrepTEdge edge)
        {
            Place(edge.ChangeCurves(), moves);
        }
        if (moves <= 0)
        {
            if (copy is not BrepTEdge)
            {
                Place(copy, Back);
            }
            PlaceMeshes(copy);
        }
        BrepTools.CopyFlags(data, copy);
        return _outside[(data, moves)] = copy;
    }

    private void PlaceMeshes(TShape copy)
    {
        if (copy is BrepTFace { TriangulationCount: > 0 } face)
        {
            var meshes = new NCollection_List<Triangulation>();
            foreach (Triangulation mesh in face.Triangulations())
            {
                meshes.Append(Outside(mesh)!);
            }
            face.Triangulations(meshes, Outside(face.ActiveTriangulation()));
        }
    }

    // The curves of an edge that was made in the frame, and the meshes of one that wasn't too, as those of its faces may be
    private void Place(NCollection_List<CurveRepresentation> curves, int moves)
    {
        CurveRepresentation[] all = [.. curves];
        curves.Clear();
        foreach (CurveRepresentation r in all)
        {
            CurveRepresentation placed = r;
            if (r is PolygonOnTriangulationRepresentation p)
            {
                // Placed as the face that has the mesh is, not as a surface
                int face = moves + Moves(r.Location());
                Triangulation? mesh = face > 0 ? p.Triangulation() : Outside(p.Triangulation());
                Placement at = PlacedOutside(r.Location(), moves, face);
                placed = p is PolygonOnClosedTriangulation c
                    ? new PolygonOnClosedTriangulation(c.PolygonOnTriangulation(), c.PolygonOnTriangulation2(), mesh, at)
                    : new PolygonOnTriangulationRepresentation(p.PolygonOnTriangulation(), mesh, at);
            }
            else if (moves <= 0)
            {
                placed = Placed(r, Back);
            }
            curves.Append(placed);
        }
    }

    private Triangulation? Outside(Triangulation? mesh)
    {
        if (mesh is null)
        {
            return null;
        }
        if (!_meshes.TryGetValue(mesh, out Triangulation? made))
        {
            _meshes[mesh] = made = TrsfModification.Transformed(mesh, Back.Transform, false);
        }
        return made;
    }

    // The datum of a frame's shift, told from those a caller places shapes by
    private sealed class ShiftDatum(in Transform3D shift) : Datum3D(shift);

    /// <summary>
    /// <paramref name="shape"/>, made just now from a surface or curve and put where <see cref="Tool"/> said it was, with any
    /// earlier frame's shift taken out of its placement and into its data again. An algorithm that takes the whole of that place
    /// for its shape's would show the shift to a caller. Any other shape is given back as it is. It has no meshes yet.
    /// </summary>
    internal static Shape Settled(Shape shape) => Settled(shape, shape.Placement, []);

    private static Shape Settled(Shape shape, Placement at, Dictionary<(TShape Data, Placement Within), TShape> known)
    {
        Placement within = TakeShifts(ref at);
        Shape made = shape;
        if (!within.IsIdentity)
        {
            TShape data = shape.TShape()!;
            if (!known.TryGetValue((data, within), out TShape? copy))
            {
                copy = BrepTools.CopyData(data);
                foreach (Shape part in data._shapes)
                {
                    copy._shapes.Append(Settled(part, within * part.Placement, known));
                }
                Place(copy, within);
                BrepTools.CopyFlags(data, copy);
                known[(data, within)] = copy;
            }
            made.TShape(copy);
        }
        return made.LocatedAsPlacement(at);
    }

    // Takes the way back out of frames off the end of a placement, and gives it
    private static Placement TakeShifts(ref Placement at)
    {
        var within = new Placement();
        while (LastShift(at) is { } datum)
        {
            var into = new Placement(datum);
            at *= into;
            within = into.Inverted() * within;
        }
        return within;
    }

    private static ShiftDatum? LastShift(Placement at)
    {
        ShiftDatum? last = null;
        for (Placement rest = at; !rest.IsIdentity; rest = rest.NextLocation())
        {
            if (rest.FirstDatum() is ShiftDatum datum && Moves(at, datum) < 0)
            {
                last = datum;
            }
        }
        return last;
    }

    private static void Place(TShape copy, in Placement within)
    {
        switch (copy)
        {
            case BrepTFace face:
                face.Location(within * face.Location());
                break;
            case BrepTEdge edge:
                CurveRepresentation[] all = [.. edge.ChangeCurves()];
                edge.ChangeCurves().Clear();
                foreach (CurveRepresentation r in all)
                {
                    edge.ChangeCurves().Append(Placed(r, within));
                }
                break;
            case BrepTVertex vertex:
                vertex.Place(vertex.Drawn(), within * vertex.Location());
                foreach (PointRepresentation r in vertex.ChangePoints())
                {
                    r.Location(within * r.Location());
                }
                break;
        }
    }

    private static CurveRepresentation Placed(CurveRepresentation r, in Placement within)
    {
        if (r is CurveOn2Surfaces two)
        {
            return new CurveOn2Surfaces(two.Surface(), two.Surface2(), within * two.Location(), within * two.Location2(), two.Continuity());
        }
        r.Location(within * r.Location());
        return r;
    }

    private sealed class DataComparer : IEqualityComparer<(TShape Data, int Moves)>
    {
        internal static readonly DataComparer Instance = new();

        public bool Equals((TShape Data, int Moves) x, (TShape Data, int Moves) y) => ReferenceEquals(x.Data, y.Data) && x.Moves == y.Moves;

        public int GetHashCode((TShape Data, int Moves) key) => HashCode.Combine(RuntimeHelpers.GetHashCode(key.Data), key.Moves);
    }
}
