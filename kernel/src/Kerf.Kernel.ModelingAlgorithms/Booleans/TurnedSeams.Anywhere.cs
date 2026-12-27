// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Booleans;

// The seams moved for a Boolean that no way of making again got right (decision 87401). Two curved faces' section that passes
// near a seam, crosses it at a small angle or ends on it is cut there into pieces that the pave filler can lose or join to the
// wrong ones; the same two solids with their seams elsewhere cross in one plain curve. Unlike the turning before an operation
// (decision 3351), which only moves a seam that runs along a plane, this moves every seam of a face near the other side.
internal static partial class TurnedSeams
{
    // Remade's way for the turning before an operation: a seam kept clear of the faces it doesn't cross
    private const int AwayFromFaces = -1;

    /// <summary>
    /// The ways the seams are moved, tried in turn: the place of each seam (<see cref="Farthest"/>), the sides whose seams move,
    /// and whether those along v do as those along u. No one of them suits every crossing: of the pairs measured each made right
    /// from a half to two thirds. Those along v are last: a ring's v starts at its outer equator whatever its frame, so moving that
    /// makes it a surface of revolution, whose crossings are found less well.
    /// </summary>
    internal static readonly (int Place, bool Arguments, bool Tools, bool InV)[] Ways =
        [(0, true, true, false), (1, true, true, false), (2, true, true, false), (0, true, false, false), (0, false, true, false),
         (1, false, true, false), (0, true, true, true), (1, true, true, true), (2, true, true, true)];

    /// <summary>
    /// How many of the ways are tried where a cone's tip lies on the other side (<see cref="TipOnOther"/>). The crossing runs
    /// through the tip, which stays where it is; of 13 such Booleans that a way makes right 12 are at the first and one at the
    /// fifth, and the sixth took most of the time of issue 233, which none does (decision 87407).
    /// </summary>
    internal const int WaysAtATip = 5;

    // Where between the lines of the grid the places tried are: never half round from the old seam, nor any other even part of
    // the turn from it. A part is usually placed evenly about its seams, so half round puts a contact on the middle of the
    // surface's range, where the intersections' own samples lie: a cone's tip on a ring's side was lost there as at the seam
    private const double Uneven = 1 / Math.PI;

    // How far apart, of the period, the places tried for one seam are
    private const double BetweenWays = 1.0 / 6;

    // The most faces moved in one operation: each is checked by itself, on the whole of its shape
    private const int MostFaces = 24;

    /// <summary>
    /// The arguments and tools with the seams of their periodic faces that come near the other side moved as far from its
    /// boundary as they go, one of <see cref="Ways"/>, and the history of that; null where no seam was moved. Spheres have their
    /// poles moved with their seams, wherever those were.
    /// Each face is remade by itself and kept only if its shape is still valid with the same volume, so one that can't be
    /// remade leaves the others. A bug in the port met on the way is said in <paramref name="fault"/>.
    /// </summary>
    internal static (Shape[] Arguments, Shape[] Tools, ShapeHistory History)? TurnAnywhere(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, double fuzzyValue,
                                                                                        (int Place, bool Arguments, bool Tools, bool InV) way, out Diagnostic? fault)
    {
        var poles = TurnedSpheres.Turn(arguments, tools, fuzzyValue, out fault, TurnedSpheres.Anywhere);
        if (fault is not null)
        {
            return null;
        }
        Shape[] a = poles?.Arguments ?? [.. arguments], t = poles?.Tools ?? [.. tools];
        ShapeHistory? history = poles?.History;
        try
        {
            int moved = 0;
            foreach ((Shape[] side, Shape[] other, bool move) in new[] { (a, t, way.Arguments), (t, a, way.Tools) })
            {
                if (!move)
                {
                    continue;
                }
                for (int i = 0; i < side.Length; i++)
                {
                    if (!HasPeriodicFace(side[i]))
                    {
                        continue;
                    }
                    var others = new Others(other, fuzzyValue);
                    foreach (bool inU in way.InV ? (ReadOnlySpan<bool>)[true, false] : [true])
                    {
                        // By their places in the shape, as each face remade changes those that share its edges
                        int count = PeriodicFaces(side[i], inU).Count();
                        for (int k = 0; k < count && moved < MostFaces; k++)
                        {
                            Cancellation.ThrowIfRequested();
                            if (PeriodicFaces(side[i], inU).ElementAtOrDefault(k) is { IsDefault: false } face && others.Reach(face)
                                && !TurnedSpheres.IsTurned(Tool.Surface(face, out _)) && Moved(side[i], face, inU, others, way.Place) is var (shape, made))
                            {
                                side[i] = shape;
                                history = history is null ? made : history.Then(made);
                                moved++;
                            }
                        }
                    }
                }
            }
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            return null;
        }
        catch (Exception e) when (FailureDiagnostics.IsBug(e))
        {
            fault = Fault("moving the seams of its inputs", e);
            return null;
        }
        return history is null ? null : (a, t, history);
    }

    /// <summary>
    /// Whether the tip of a cone of either side lies on a curved face of the other, within ten times their tolerances. The
    /// crossing then runs through the tip, a point of the solid that no seam's place moves.
    /// </summary>
    internal static bool TipOnOther(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, double fuzzyValue)
    {
        foreach ((IReadOnlyList<Shape> side, IReadOnlyList<Shape> other) in new[] { (arguments, tools), (tools, arguments) })
        {
            List<(Point3D Point, double Tolerance)> tips = [.. side.SelectMany(Tips)];
            if (tips.Count > 0)
            {
                var others = new Others(other, fuzzyValue);
                if (tips.Any(tip => others.CurvedDistance(tip.Point) <= others.BandOf(tip.Tolerance)))
                {
                    return true;
                }
            }
        }
        return false;

        static IEnumerable<(Point3D, double)> Tips(Shape shape)
        {
            foreach (Face face in shape.SubShapes<Face>())
            {
                if (new Kerf.Engine.Topology.Adaptors.FaceSurfaceAdaptor(face, false).GetType() != SurfaceKind.Cone)
                {
                    continue;
                }
                foreach (Edge edge in face.SubShapes<Edge>())
                {
                    if (Tool.Degenerated(edge) && edge.SubShapes<Vertex>().FirstOrDefault() is { IsDefault: false } tip)
                    {
                        yield return (Tool.Pnt(tip), Tool.Tolerance(tip));
                    }
                }
            }
        }
    }

    // The shape with one face's seam moved, or null where it can't be
    private static (Shape Shape, ShapeHistory History)? Moved(Shape shape, Face face, bool inU, Others others, int way)
    {
        try
        {
            s_looking?.Invoke(face);
            if (Seams(face, inU, out double period) is not { Count: > 0 } seams)
            {
                return null;
            }
            var reshape = new ReShape();
            var images = new List<(Shape Old, Shape New)>();
            if (!Remade(shape, face, inU, period, seams, others, reshape, images, way) || Applied([shape], reshape) is not [var after] || after.IsSame(shape))
            {
                return null;
            }
            var moved = new History(reshape.History());
            foreach ((Shape old, Shape image) in images)
            {
                moved.AddModified(old, image);
            }
            return (after, ShapeHistory.FromEngine(moved));
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            // A face the engine can't remake is left as it is
            return null;
        }
    }

    // The way-th best of the places: the one furthest from the other side, then the furthest of those a sixth of a period or
    // more from it. Equals go to the first, the middle of the widest run between the face's vertices
    private static double Farthest(IEnumerable<double> places, double period, int way, Func<double, double> distance)
    {
        var scored = places.Select(w => (Place: w, Score: distance(w))).ToList();
        for (int k = 0; scored.Count > 0; k++)
        {
            double best = scored.Max(static p => p.Score);
            double place = scored.First(p => p.Score >= best).Place;
            if (k == way)
            {
                return place;
            }
            scored.RemoveAll(p => Math.Min(Math.Abs(p.Place - place), period - Math.Abs(p.Place - place)) < BetweenWays * period);
        }
        return double.NaN;
    }

    // Whether an edge of the input other than the seams given and this one ends at the vertex
    private static bool UsedElsewhere(Shape input, Vertex vertex, Edge edge, List<Edge> seams)
    {
        for (var edges = new Explorer(input, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Shape other = edges.Current();
            if (other.IsSame(edge) || seams.Any(s => s.IsSame(other)))
            {
                continue;
            }
            for (var ends = new Explorer(other, ShapeKind.Vertex); ends.More(); ends.Next())
            {
                if (ends.Current().IsSame(vertex))
                {
                    return true;
                }
            }
        }
        return false;
    }

    private sealed partial class Others
    {
        /// <summary>How near a point comes to those of these faces that aren't plane; infinity where there are none.</summary>
        public double CurvedDistance(in Point3D point)
        {
            double nearest = double.PositiveInfinity;
            for (int i = 0; i < _faces.Count; i++)
            {
                if (!_faces[i].IsPlane && Outside(_faces[i].Box, point) < nearest)
                {
                    nearest = Math.Min(nearest, Distance(i, point, Vector3D.Zero, out _));
                }
            }
            return nearest;
        }

        /// <summary>Whether a face's box meets one of these faces'.</summary>
        public bool Reach(Face face)
        {
            BoundingBox box = face.BoundsOrThrow(optimal: false);
            return _faces.Any(f => f.Box.Intersects(box));
        }

        /// <summary>How near a curve, by its samples, comes to these faces, crossing them or not; infinity where there are none.</summary>
        public double Distance(List<(Point3D Point, Vector3D Tangent)> samples)
        {
            double nearest = double.PositiveInfinity;
            foreach ((Point3D point, Vector3D tangent) in samples)
            {
                for (int i = 0; i < _faces.Count; i++)
                {
                    double outside = Outside(_faces[i].Box, point);
                    if (outside < nearest)
                    {
                        nearest = Math.Min(nearest, Math.Max(outside, Distance(i, point, tangent, out _)));
                    }
                }
            }
            return nearest;
        }
    }
}
