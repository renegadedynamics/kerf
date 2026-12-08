// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Meshing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Meshing;

/// <summary>
/// Triangles on points, as a mesh file holds them: each point's x, y and z in double precision, and three point indices
/// a triangle, from 0, wound counter-clockwise seen from outside (decision 2812). What <c>Stl.Read</c> gives, what a
/// <c>ModelNode</c>'s mesh part holds, and what every mesh writer writes as it is; <see cref="ShapeMesh.ToTriangleMesh"/>
/// gives a shape's mesh as one, and <see cref="ToFace"/> makes a face holding the triangles, for modelling with them.
/// </summary>
/// <remarks>
/// <para>
/// The points and triangles are kept as given, in the order given: points aren't merged, moved or rounded, and a point no
/// triangle uses is kept. Every triangle has three different corners (a triangle with two corners at one point has no
/// area, and no file format can hold it: 3MF forbids it); three corners in a line are kept, as the mesh is closed through
/// them. The mesh never changes, so it may be shared between threads; it is compared by reference.
/// </para>
/// </remarks>
public sealed partial class TriangleMesh
{
    private readonly double[] _positions;
    private readonly int[] _corners;

    /// <summary>
    /// A mesh of the points <paramref name="pointPositions"/> (x, y, z each) and the triangles <paramref name="triangles"/>
    /// (three point indices each, from 0), copied as given.
    /// </summary>
    /// <exception cref="ArgumentException">There is no triangle; a buffer's length isn't a multiple of three; a coordinate
    /// isn't a finite number; a corner isn't the index of a point; or a triangle has two corners at one index. The message
    /// names the first such number or triangle (from 0).</exception>
    public TriangleMesh(ReadOnlySpan<double> pointPositions, ReadOnlySpan<int> triangles)
        : this(pointPositions.ToArray(), triangles.ToArray(), check: true)
    {
    }

    // The buffers taken, not copied: for a reader or a mesh that made them and keeps no other reference to them
    private TriangleMesh(double[] pointPositions, int[] triangles, bool check)
    {
        if (check)
        {
            Check(pointPositions, triangles);
        }

        _positions = pointPositions;
        _corners = triangles;
    }

    // The largest coordinate a mesh file holds and Kerf's readers take: Stl.MaxCoordinate's 1e9 (decision 2708), which
    // DataExchange holds; a test keeps the two the same
    internal const double MaxCoordinate = 1e9;

    /// <summary>
    /// A mesh of data that may not be sound, a file's (decision 2816): as the constructor, but what a file can hold
    /// wrongly is a failed or warned <see cref="Result{T}"/>, never an exception, with the codes Kerf's readers give. A
    /// triangle with a repeated index, or two corners of equal numbers (<c>-0</c> and <c>0</c> alike), has no area and is
    /// left out, said with <c>exchange.triangles-dropped</c> (its first <c>triangle</c>, from 1, and the <c>count</c>);
    /// the points are kept as given, none merged.
    /// </summary>
    /// <returns>The mesh, perhaps with that warning; or a failure: <c>exchange.malformed</c> for a buffer whose length
    /// isn't a multiple of three, a corner that isn't a point's index (its <c>triangle</c>, from 1) or no triangle left;
    /// <c>exchange.not-finite</c> for a coordinate that isn't a finite number and <c>exchange.out-of-range</c> for one
    /// further than 1e9 from the origin (<c>Stl.MaxCoordinate</c>), each with its <c>point</c>, from 0.</returns>
    public static Result<TriangleMesh> Make(ReadOnlySpan<double> pointPositions, ReadOnlySpan<int> triangles)
    {
        if (pointPositions.Length % 3 != 0 || triangles.Length % 3 != 0)
        {
            return Result<TriangleMesh>.Failure(Diagnostic.Error(Malformed, FormattableString.Invariant(
                $"The {(pointPositions.Length % 3 != 0 ? $"positions ({pointPositions.Length})" : $"corners ({triangles.Length})")} aren't a multiple of three: x, y and z a point, three corners a triangle.")));
        }

        for (int i = 0; i < pointPositions.Length; i++)
        {
            if (!double.IsFinite(pointPositions[i]))
            {
                return Result<TriangleMesh>.Failure(Diagnostic.Error(NotFinite, FormattableString.Invariant(
                    $"Point {i / 3} has a coordinate that isn't a finite number, so the mesh can't be made.")).WithValue("point", i / 3));
            }

            if (Math.Abs(pointPositions[i]) > MaxCoordinate)
            {
                return Result<TriangleMesh>.Failure(Diagnostic.Error(OutOfRange, FormattableString.Invariant(
                        $"Point {i / 3} is further than {MaxCoordinate:G} from the origin, which no model is: the data is damaged.")).WithValue("point", i / 3).WithValue(DiagnosticValue.Limit, MaxCoordinate));
            }
        }

        int points = pointPositions.Length / 3;
        var kept = new List<int>(triangles.Length);
        var dropped = new List<long>();
        long droppedCount = 0;
        for (int t = 0; t < triangles.Length; t += 3)
        {
            int a = triangles[t], b = triangles[t + 1], c = triangles[t + 2];
            if ((uint)a >= (uint)points || (uint)b >= (uint)points || (uint)c >= (uint)points)
            {
                return Result<TriangleMesh>.Failure(Diagnostic.Error(Malformed, FormattableString.Invariant(
                    $"Triangle {t / 3 + 1} has a corner ({a}, {b}, {c}) that isn't the index of one of the {points} points.")).WithValue("triangle", t / 3 + 1));
            }

            if (a == b || b == c || a == c || Same(pointPositions, a, b) || Same(pointPositions, b, c) || Same(pointPositions, a, c))
            {
                droppedCount++;
                if (dropped.Count < 10)
                {
                    dropped.Add(t / 3 + 1);
                }

                continue;
            }

            kept.Add(a);
            kept.Add(b);
            kept.Add(c);
        }

        if (kept.Count == 0)
        {
            return Result<TriangleMesh>.Failure(droppedCount > 0
                ? Diagnostic.Error(Malformed, FormattableString.Invariant(
                    $"Every one of the {droppedCount} triangles has two corners at one point, so none has an area and there is no triangle to make a mesh of.")).WithValue("count", droppedCount)
                : Diagnostic.Error(Malformed, "There is no triangle to make a mesh of."));
        }

        var mesh = new TriangleMesh(pointPositions.ToArray(), [.. kept], check: false);
        return droppedCount == 0 ? mesh : Result<TriangleMesh>.Success(mesh, [DroppedWarning("", dropped, droppedCount)]);

        static bool Same(ReadOnlySpan<double> p, int i, int j) => p[3 * i] == p[3 * j] && p[3 * i + 1] == p[3 * j + 1] && p[3 * i + 2] == p[3 * j + 2];
    }

    private static readonly DiagnosticCode Malformed = new("exchange.malformed");
    private static readonly DiagnosticCode NotFinite = new("exchange.not-finite");
    private static readonly DiagnosticCode OutOfRange = new("exchange.out-of-range");
    private static readonly DiagnosticCode TrianglesDropped = new("exchange.triangles-dropped");

    /// <summary>
    /// The warning <c>exchange.triangles-dropped</c> for triangles with two corners at one point, left out: the first ten
    /// (from 1) named, the first as <c>triangle</c> and how many as <c>count</c>. <paramref name="whose"/> says whose
    /// triangles ("the STL data's "), or nothing.
    /// </summary>
    internal static Diagnostic DroppedWarning(string whose, IReadOnlyList<long> first, long count)
    {
        string named = string.Join(", ", first.Select(t => t.ToString(System.Globalization.CultureInfo.InvariantCulture))) + (count > first.Count ? ", …" : "");
        string text = count == 1
            ? $"{(whose.Length == 0 ? "Triangle" : $"{char.ToUpperInvariant(whose[0])}{whose[1..]}triangle")} {named} has two corners at one point, so it has no area, and it is left out."
            : FormattableString.Invariant($"{count} of {(whose.Length == 0 ? "the " : whose)}triangles ({named}) have two corners at one point, so they have no area, and they are left out.");
        return Diagnostic.Warning(TrianglesDropped, text).WithValue("triangle", first[0]).WithValue("count", count);
    }

    /// <summary>A mesh of buffers made for it and held nowhere else, checked as the public constructor checks them.</summary>
    internal static TriangleMesh Taking(double[] positions, int[] corners, bool singlePrecision = false)
    {
        // A file in single precision rounds each corner by up to a unit at its own coordinate: its floor is fixed here,
        // from the file's numbers, before anything places the mesh elsewhere
        double largest = 0;
        if (singlePrecision)
        {
            foreach (double x in positions)
            {
                largest = Math.Max(largest, Math.Abs(x));
            }
        }

        return new(positions, corners, check: true) { PrecisionFloor = singlePrecision ? Math.ScaleB(largest, -22) : 0 };
    }

    private static void Check(double[] positions, int[] corners)
    {
        if (positions.Length % 3 != 0)
        {
            throw new KernelArgumentException($"The positions are x, y and z for each point, so their number must be a multiple of three, not {positions.Length}.", nameof(positions));
        }

        if (corners.Length % 3 != 0 || corners.Length == 0)
        {
            throw new KernelArgumentException(corners.Length == 0
                ? "A mesh has at least one triangle."
                : $"The corners are three for each triangle, so their number must be a multiple of three, not {corners.Length}.", nameof(corners));
        }

        for (int i = 0; i < positions.Length; i++)
        {
            if (!double.IsFinite(positions[i]))
            {
                throw new KernelArgumentException($"Coordinate {i} (point {i / 3}) isn't a finite number.", nameof(positions));
            }
        }

        int points = positions.Length / 3;
        for (int t = 0; t < corners.Length; t += 3)
        {
            int a = corners[t], b = corners[t + 1], c = corners[t + 2];
            if ((uint)a >= (uint)points || (uint)b >= (uint)points || (uint)c >= (uint)points)
            {
                throw new KernelArgumentException($"Triangle {t / 3} has a corner ({a}, {b}, {c}) that isn't the index of one of the {points} points.", nameof(corners));
            }

            if (a == b || b == c || a == c)
            {
                throw new KernelArgumentException($"Triangle {t / 3} has two corners at point {(a == b || a == c ? a : b)}: it has no area, and no mesh file can hold it.", nameof(corners));
            }
        }
    }

    /// <summary>Each point's x, y and z, in double precision.</summary>
    public ReadOnlyMemory<double> PointPositions => _positions;

    /// <summary>Three point indices a triangle, from 0, counter-clockwise seen from outside.</summary>
    public ReadOnlyMemory<int> Triangles => _corners;

    /// <summary>The number of points.</summary>
    public int PointCount => _positions.Length / 3;

    /// <summary>The number of triangles.</summary>
    public int TriangleCount => _corners.Length / 3;

    /// <summary>Point <paramref name="index"/>, from 0.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="index"/> isn't the index of a point.</exception>
    public Point3D PointAt(int index)
    {
        if ((uint)index >= (uint)PointCount)
        {
            throw new KernelArgumentOutOfRangeException(nameof(index), $"There are {PointCount} points, from 0.");
        }

        return new Point3D(_positions[3 * index], _positions[3 * index + 1], _positions[3 * index + 2]);
    }

    /// <summary>
    /// A face holding these triangles and no surface (OCCT's mesh-only face, as build123d's <c>import_stl</c> gives one):
    /// for modelling with a mesh (placing it, putting it in a compound, writing it), not for the operations that need a
    /// surface. Meshing the face gives these triangles on these points, in this order (Swarf's request 48). A new face
    /// each call.
    /// </summary>
    public Face ToFace()
    {
        var face = MeshOnlyFace();
        face.TShape()!.FreezeGraph();
        // The face's mesh is this one, its checks and its precision with it
        Remember(face);
        return face;
    }

    /// <summary>The face of <see cref="ToFace"/>, not yet frozen, for a writer's tree to place.</summary>
    internal Face MeshOnlyFace()
    {
        int points = PointCount, triangles = TriangleCount;
        var triangulation = new Triangulation(points, triangles, false);
        for (int i = 0; i < points; i++)
        {
            triangulation.SetNode(i + 1, new Point3D(_positions[3 * i], _positions[3 * i + 1], _positions[3 * i + 2]));
        }

        for (int t = 0; t < triangles; t++)
        {
            triangulation.SetTriangle(t + 1, new Triangle1(_corners[3 * t] + 1, _corners[3 * t + 1] + 1, _corners[3 * t + 2] + 1));
        }

        var face = new Face();
        new BrepBuilder().MakeFace(ref face, triangulation);
        return face;
    }

    /// <summary>
    /// The points placed by <paramref name="placement"/>, in double precision, and the triangles wound the other way
    /// where it mirrors, so they still face out; this mesh if it is the identity.
    /// </summary>
    internal TriangleMesh Placed(Transform3D placement)
    {
        if (placement.Form == TransformForm.Identity)
        {
            return this;
        }

        var positions = new double[_positions.Length];
        for (int i = 0; i < positions.Length; i += 3)
        {
            Point3D p = new Point3D(_positions[i], _positions[i + 1], _positions[i + 2]).Transformed(placement);
            (positions[i], positions[i + 1], positions[i + 2]) = (p.X, p.Y, p.Z);
        }

        int[] corners = _corners;
        if (placement.IsNegative)
        {
            corners = new int[_corners.Length];
            for (int t = 0; t < corners.Length; t += 3)
            {
                (corners[t], corners[t + 1], corners[t + 2]) = (_corners[t], _corners[t + 2], _corners[t + 1]);
            }
        }

        return new TriangleMesh(positions, corners, check: false);
    }

    /// <summary>
    /// The triangles of an engine shape whose faces hold only triangulations (as the glTF reader makes it), each face's
    /// nodes placed by its location and its triangles wound to face out (a reversed face's, or a mirrored one's, swapped),
    /// the faces' nodes one after another, in the order of exploration. A triangle with two corners at one node can't be
    /// held, and is left out: <paramref name="dropped"/> counts them, and <paramref name="firstDropped"/> is the first,
    /// from 1 over all the faces' triangles (-1 for none). Null for a shape with no triangle.
    /// </summary>
    internal static TriangleMesh? FromMeshOnlyShape(in Shape meshOnly, out int dropped, out long firstDropped)
    {
        var positions = new List<double>();
        var corners = new List<int>();
        dropped = 0;
        firstDropped = -1;
        long triangleNumber = 0;
        for (var exp = new Explorer(meshOnly, ShapeKind.Face); exp.More(); exp.Next())
        {
            Face face = ShapeCasts.Face(exp.Current());
            if (Tool.Triangulation(face, out Placement location) is not { NodeCount: > 0, TriangleCount: > 0 } triangulation)
            {
                continue;
            }

            Transform3D transform = location.Transform;
            bool swap = (face.Orientation == Orientation.Reversed) ^ (transform.LinearPart.Determinant < 0.0);
            int first = positions.Count / 3, nodes = triangulation.NodeCount;
            for (int i = 1; i <= nodes; i++)
            {
                Point3D p = location.IsIdentity ? triangulation.Node(i) : triangulation.Node(i).Transformed(transform);
                positions.Add(p.X);
                positions.Add(p.Y);
                positions.Add(p.Z);
            }

            for (int i = 1; i <= triangulation.TriangleCount; i++)
            {
                triangleNumber++;
                triangulation.Triangle(i).Get(out int a, out int b, out int c);
                if (a == b || b == c || a == c || a < 1 || b < 1 || c < 1 || a > nodes || b > nodes || c > nodes)
                {
                    dropped++;
                    if (firstDropped < 0)
                    {
                        firstDropped = triangleNumber;
                    }

                    continue;
                }

                if (swap)
                {
                    (b, c) = (c, b);
                }

                corners.Add(first + a - 1);
                corners.Add(first + b - 1);
                corners.Add(first + c - 1);
            }
        }

        return corners.Count == 0 ? null : new TriangleMesh([.. positions], [.. corners], check: false);
    }
}
