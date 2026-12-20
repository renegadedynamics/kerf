// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Measurement;
using Kerf.Engine.Numerics;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// A face cut into pieces, each with points whose convex hull holds it and a cone that holds its normals' directions, for
/// <see cref="SectionContacts"/> to prove that two faces can't touch tangentially anywhere, or where they can't (decision
/// 3359; review 1, cut 2, the owner's "cut it now"). Every bound is a proof:
/// <list type="bullet">
/// <item>A B-spline or Bezier face is cut into its Bezier patches (<see cref="SplinePatches"/>), and a patch that may touch a
/// piece of the other face is split in half while its cone is wide. A patch's points lie in the hull of its poles (positive
/// weights). Its derivative along u is a positive combination of a set of vectors: non-rational, its poles' differences
/// along u, P[i+1, j] - P[i, j] (the hodograph); rational, the Bernstein coefficients of W dPw - dW Pw, which has the
/// derivative's direction (<see cref="Derivative"/>). The same along v. Where those vectors lie in cones (axes a, b;
/// half-angles α, β below 90°) the unit derivatives u, v are within 2 sin(α / 2) and 2 sin(β / 2) of a and b, so u × v is
/// within r = 2 sin(α / 2) + 2 sin(β / 2) of a × b, and where r is less than |a × b| the normal's direction is within
/// asin(r / |a × b|) of a × b's.</item>
/// <item>A plane's normal is its axis; a cylinder's or cone's turns about its axis with u, by at most half a piece's range
/// of u from its middle's; a sphere's or torus's moves by at most half the u range along a parallel and half the v range
/// along a meridian.</item>
/// <item>Any other face is one piece, its box's corners its points, with no cone.</item>
/// </list>
/// </summary>
internal sealed class SectionPieces
{
    // The widest a piece's cone is left before it is split where it may touch the other face, the most pieces a face is
    // cut into, and the most pairs of pieces looked at for a pair of faces: past either, what is left may touch
    internal const double WidestCone = 0.15;
    internal const int MostPieces = 256;
    internal const int MostVisits = 1024;

    // The highest degree of a rational patch that is split: each half's cone costs O(p^2 q^2) products (review 3, B2:
    // degree 25, split to 256 pieces, took 21 s). Above it the patch keeps its own cone, or none, and may touch as it is
    internal const int MostRationalDegree = 12;

    // Elementary faces are cut into pieces of at most this angle (a quarter turn's half), each way that turns
    private const double MostTurn = Math.PI / 4;

    // Kerf (decision 97701): Error bounds every coordinate of Points' distance from the exact hull's points (a patch's poles'
    // rounding, ProofRounding), 0 for a box's corners
    // √3, rounded up
    private const double Root3 = 1.7320508075688774;

    internal readonly record struct Piece(double U0, double U1, double V0, double V1, Point3D[] Points, Box Box, Vector3D Axis, double Angle,
                                          double Error = 0)
    {
        internal bool HasCone => Angle < Math.PI / 2;
    }

    // A piece, with the patch it was made from (for a spline face) and its halves once split
    private sealed class Node(Piece piece, SplinePatches.Patch? patch, bool splitAlongU)
    {
        internal Piece Piece { get; } = piece;
        internal SplinePatches.Patch? Patch { get; } = patch;
        internal bool SplitAlongU { get; } = splitAlongU;
        internal Node[]? Halves { get; set; }
    }

    private readonly Node[] _roots;
    private int _count;

    // The pieces the face was first cut into
    internal Piece[] Pieces { get; }

    // The narrowest a piece is split to, each way: a sixty-fourth of the face's range, finer than its grid of starts (a
    // start beside a live piece is let in anyway), so a line along which the surface's normal is undefined (a pole, a
    // collapsed row) isn't chased down without end
    private readonly double _leastU, _leastV;

    private SectionPieces(Node[] roots)
    {
        _roots = roots;
        _count = roots.Length;
        Pieces = [.. roots.Select(r => r.Piece)];
        if (Pieces.Length > 0)
        {
            _leastU = (Pieces.Max(p => p.U1) - Pieces.Min(p => p.U0)) / 64;
            _leastV = (Pieces.Max(p => p.V1) - Pieces.Min(p => p.V0)) / 64;
        }
    }

    private SectionPieces(Piece[] pieces) : this([.. pieces.Select(p => new Node(p, null, true))])
    {
    }

    // The node's halves, split once and kept; null where it can't be split, or the face has its most pieces
    private Node[]? HalvesOf(Node node)
    {
        if (node.Halves is { } halves)
        {
            return halves;
        }
        if (node.Patch is not { } patch || _count + 2 > MostPieces || Math.Max(patch.UDegree, patch.VDegree) > 25
            || (Math.Max(patch.UDegree, patch.VDegree) > MostRationalDegree && IsRational(patch))
            || (node.SplitAlongU ? patch.U1 - patch.U0 : patch.V1 - patch.V0) < 2 * (node.SplitAlongU ? _leastU : _leastV))
        {
            return null;
        }
        var (low, high) = RayProof.Split(patch, node.SplitAlongU, 0.5);
        Piece a = Cone(low, out bool ua), b = Cone(high, out bool ub);
        node.Halves = [new Node(a, low, ua), new Node(b, high, ub)];
        _count += 2;
        return node.Halves;
    }

    internal static SectionPieces Of(Face face, IntersectionContext context)
    {
        SplinePatches? spline;
        try
        {
            spline = SplinePatches.Of(face);
        }
        catch (Exception e) when (ExpectedFailures.Is(e))
        {
            // The face's patches can't be had (the reach of its parameters needs a fit kept past its tolerance where
            // nothing watches, as on a face with an edge it can't read: full run of trial cf633a14a). It is then one piece
            // over every parameter, with no points and no cone: it may touch anything, and every start on it is let in, as
            // before the cones. Only which starts run depends on this, never a refusal
            return new SectionPieces([new Piece(double.NegativeInfinity, double.PositiveInfinity, double.NegativeInfinity,
                                                double.PositiveInfinity, [], new Box(), default, Math.PI)]);
        }
        if (spline is not null)
        {
            var roots = new Node[spline.Patches.Length];
            for (int k = 0; k < roots.Length; k++)
            {
                if ((k & 255) == 255)
                {
                    Cancellation.Current.ThrowIfCancellationRequested();
                }
                SplinePatches.Patch patch = spline.Patches[k];
                roots[k] = new Node(Cone(patch, out bool alongU), patch, alongU);
            }
            return new SectionPieces(roots);
        }
        var surface = new FaceSurfaceAdaptor(face, false);
        context.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        var box = new Box();
        Bounds.Add(face, ref box, false);
        bool finite = double.IsFinite(u0) && double.IsFinite(u1) && double.IsFinite(v0) && double.IsFinite(v1) && u1 > u0 && v1 > v0 && !box.IsVoid;
        if (!finite)
        {
            return new SectionPieces([new Piece(u0, u1, v0, v1, Corners(box), box, default, Math.PI)]);
        }
        switch (surface.GetType())
        {
            case SurfaceKind.Plane:
            {
                // Its rectangle of parameters is in the plane, and holds the face
                double eu = 1e-9 * (Math.Abs(u0) + Math.Abs(u1) + 1), ev = 1e-9 * (Math.Abs(v0) + Math.Abs(v1) + 1);
                var corners = new Point3D[4];
                int k = 0;
                foreach (double u in new[] { u0 - eu, u1 + eu })
                {
                    foreach (double v in new[] { v0 - ev, v1 + ev })
                    {
                        surface.D0(u, v, out corners[k++]);
                    }
                }
                Plane3D plane = surface.Plane();
                Direction3D n = plane.Axis.Direction;
                return new SectionPieces([new Piece(u0, u1, v0, v1, corners, BoxOf(corners), new Vector3D(n.X, n.Y, n.Z), 0)]);
            }
            case SurfaceKind.Cylinder:
            case SurfaceKind.Cone:
                return new SectionPieces(Turned(surface, box, u0, u1, v0, v1, false));
            case SurfaceKind.Sphere:
            case SurfaceKind.Torus:
                return new SectionPieces(Turned(surface, box, u0, u1, v0, v1, true));
            default:
                return new SectionPieces([new Piece(u0, u1, v0, v1, Corners(box), box, default, Math.PI)]);
        }
    }

    // An elementary surface of revolution cut along u (and v, for a sphere or torus) into turns of at most MostTurn, each
    // with its middle's normal and a half-angle of half its turns; their points the face's box's corners
    private static Piece[] Turned(FaceSurfaceAdaptor surface, Box box, double u0, double u1, double v0, double v1, bool alongV)
    {
        int nu = Math.Clamp((int)Math.Ceiling((u1 - u0) / MostTurn), 1, 16);
        int nv = alongV ? Math.Clamp((int)Math.Ceiling((v1 - v0) / MostTurn), 1, 16) : 1;
        Point3D[] corners = Corners(box);
        var pieces = new List<Piece>(nu * nv);
        for (int a = 0; a < nu; a++)
        {
            for (int b = 0; b < nv; b++)
            {
                double pu0 = u0 + ((u1 - u0) * a / nu), pu1 = u0 + ((u1 - u0) * (a + 1) / nu);
                double pv0 = v0 + ((v1 - v0) * b / nv), pv1 = v0 + ((v1 - v0) * (b + 1) / nv);
                surface.D1(0.5 * (pu0 + pu1), 0.5 * (pv0 + pv1), out _, out Vector3D du, out Vector3D dv);
                Vector3D n = du.Cross(dv);
                double length = n.Magnitude;
                double angle = 0.5 * (pu1 - pu0) + (alongV ? 0.5 * (pv1 - pv0) : 0);
                pieces.Add(length > 1e-300 && double.IsFinite(length)
                    ? new Piece(pu0, pu1, pv0, pv1, corners, box, n / length, angle)
                    : new Piece(pu0, pu1, pv0, pv1, corners, box, default, Math.PI));
            }
        }
        return [.. pieces];
    }

    // The piece of a patch: its poles, their box, and the cone of its normals, with the way to split it that narrows the
    // wider of its derivatives' cones
    private static Piece Cone(in SplinePatches.Patch patch, out bool splitAlongU)
    {
        int nu = patch.UDegree + 1, nv = patch.VDegree + 1;
        double[] h = patch.Poles;
        var points = new Point3D[nu * nv];
        bool rational = false, positive = true;
        double w0 = h[3], pointError = 0, pointSize = 0;
        for (int k = 0; k < nu * nv; k++)
        {
            double w = h[(4 * k) + 3];
            positive &= w > 0 && double.IsFinite(w);
            rational |= w != w0;
            points[k] = new Point3D(h[4 * k] / w, h[(4 * k) + 1] / w, h[(4 * k) + 2] / w);
            double at = Math.Max(Math.Abs(points[k].X), Math.Max(Math.Abs(points[k].Y), Math.Abs(points[k].Z)));
            pointSize = Math.Max(pointSize, at);
            pointError = Math.Max(pointError, ProofRounding.PointError(patch.Error, patch.Scale, at));
        }
        splitAlongU = nu >= nv;
        Box box = BoxOf(points);
        // Kerf (decision 97701): a patch whose weights aren't known positive past their rounding bounds nothing
        if (!double.IsFinite(pointError))
        {
            return new Piece(patch.U0, patch.U1, patch.V0, patch.V1, [], new Box(), default, Math.PI);
        }
        // Kerf (decision 96302): a carried-on patch's poles are good to the guard's 1e-12 of their size times their growth;
        // Kerf (decision 97701): and the box holds the exact poles, widened by their rigorous bound
        // (review 2: the box's own enlarging rounds to nearest, so by a few ulps of its size more, outward)
        double widen = Math.Max(patch.Growth > 1 ? 1e-12 * (1 + pointSize) * patch.Growth : 0, pointError);
        box.Enlarge(ProofRounding.AddUp(widen, ProofRounding.MulUp(8 * ProofRounding.U, pointSize)));
        if (!positive)
        {
            return new Piece(patch.U0, patch.U1, patch.V0, patch.V1, points, box, default, Math.PI, pointError);
        }
        // The rounding of the control vectors, absolute: a difference of coordinates; or, rational, sums of products of a
        // weight and a homogeneous coordinate whose binomial factors sum to 1 (review 3, N1: at 1e6, a patch of 1e-3 has
        // coefficients that cancel to 1e-3 of their terms, so its directions are good only to about 1e-7)
        double largest = 0, heaviest = 0;
        for (int k = 0; k < nu * nv; k++)
        {
            largest = Math.Max(largest, Math.Max(Math.Abs(h[4 * k]), Math.Max(Math.Abs(h[(4 * k) + 1]), Math.Abs(h[(4 * k) + 2]))));
            heaviest = Math.Max(heaviest, h[(4 * k) + 3]);
        }
        // Kerf (decision 96302): times how much a carried-on patch's poles' rounding may have grown. Kerf (decision 97701):
        // at least the rigorous bound (ControlError)
        double rounding = Math.Max((rational ? 1e-14 * heaviest * largest : 1e-15 * largest / heaviest) * patch.Growth,
                                   ControlError(rational, patch, largest, heaviest, pointError, pointSize));
        List<Vector3D> alongU = rational ? Derivative(h, nu, nv, true) : Differences(points, nu, nv, true);
        List<Vector3D> alongV = rational ? Derivative(h, nu, nv, false) : Differences(points, nu, nv, false);
        bool hasU = ConeOf(alongU, rounding, out Vector3D a, out double alpha);
        bool hasV = ConeOf(alongV, rounding, out Vector3D b, out double beta);
        splitAlongU = !hasU || (hasV && alpha >= beta);
        if (!hasU || !hasV)
        {
            return new Piece(patch.U0, patch.U1, patch.V0, patch.V1, points, box, default, Math.PI, pointError);
        }
        Vector3D axb = a.Cross(b);
        // Kerf (decision 97701): a and b are unit to rounding, and a × b's length and direction are computed: r and s are
        // bounded outward (the sines' rounding, a few ulps of 2; |a × b| less its rounding), and the axis's direction, the
        // computed a × b / s, is within the turn of a × b's rounding of the exact a × b's, which is added to the angle
        double s = axb.Magnitude, r = (2 * Math.Sin(0.5 * alpha)) + (2 * Math.Sin(0.5 * beta));
        double productError = ProofRounding.ProductError(1 + (4 * ProofRounding.U), 1 + (4 * ProofRounding.U));
        double sLow = ProofRounding.Down(s - productError - (4 * ProofRounding.U * s)), rHigh = ProofRounding.AddUp(r, 16 * ProofRounding.U);
        if (!(rHigh < sLow))
        {
            return new Piece(patch.U0, patch.U1, patch.V0, patch.V1, points, box, default, Math.PI, pointError);
        }
        // (review 2) asin at an argument rounded upward, its own result widened by 8 ulps (the platform's asin is taken
        // within that; measured within 1.3 on Windows' runtime), below 1 only
        double ratio = ProofRounding.DivUp(rHigh, sLow);
        if (!(ratio < 1))
        {
            return new Piece(patch.U0, patch.U1, patch.V0, patch.V1, points, box, default, Math.PI, pointError);
        }
        double angle = ProofRounding.AddUp(ProofRounding.Up(Math.Asin(ratio) * (1 + (8 * ProofRounding.U))), ProofRounding.TurnBound(productError, s));
        return new Piece(patch.U0, patch.U1, patch.V0, patch.V1, points, box, axb / s, angle, pointError);
    }

    // Kerf (decision 97701): the bound on a control vector's distance from the exact patch's, each coordinate. Not rational,
    // the poles' differences: twice the points' bound and the difference's rounding. Rational, a coefficient of
    // W dPw − dW Pw (Derivative): the sum of c·(w_k·dx − dw·x_k) over the terms with one result, whose binomial factors c
    // sum to 1 (to γ_5, their own rounding): each term's inputs within the homogeneous poles' bound E of the exact
    // (differences within 2E and their rounding), so each term within 4E(W + H) + 4uWH + 4E² of the exact, H the largest
    // homogeneous coordinate and W weight, its own rounding γ_9 of 4WH, and the sum's γ_n of 4WH, n the terms summed
    private static double ControlError(bool rational, in SplinePatches.Patch patch, double largest, double heaviest, double pointError, double pointSize)
    {
        if (!rational)
        {
            return ProofRounding.AddUp(ProofRounding.MulUp(2, pointError), ProofRounding.MulUp(2 * ProofRounding.U, ProofRounding.MulUp(2, pointSize)));
        }
        // E: the homogeneous poles' absolute bound, coordinates and weights alike (ProofRounding.AbsoluteError)
        double e = ProofRounding.AbsoluteError(patch.Error, patch.Scale, heaviest), size = ProofRounding.MulUp(4, ProofRounding.MulUp(heaviest, largest));
        double term = ProofRounding.AddUp(ProofRounding.AddUp(ProofRounding.MulUp(4 * e, ProofRounding.AddUp(heaviest, largest)),
            ProofRounding.MulUp(4 * ProofRounding.U, ProofRounding.MulUp(heaviest, largest))), ProofRounding.MulUp(4 * e, e));
        int terms = (patch.UDegree + 1) * (patch.VDegree + 1);
        double sum = ProofRounding.AddUp(ProofRounding.AddUp(term, ProofRounding.MulUp(ProofRounding.Gamma(9), size)),
            ProofRounding.MulUp(ProofRounding.Gamma(terms + 2), size));
        return ProofRounding.MulUp(sum, 1 + ProofRounding.Gamma(5));
    }

    // A non-rational patch's derivative's control vectors along u (or v): its poles' differences that way
    private static List<Vector3D> Differences(Point3D[] points, int nu, int nv, bool alongU)
    {
        var d = new List<Vector3D>();
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                if (alongU && i + 1 < nu)
                {
                    d.Add(points[((i + 1) * nv) + j] - points[(i * nv) + j]);
                }
                else if (!alongU && j + 1 < nv)
                {
                    d.Add(points[(i * nv) + j + 1] - points[(i * nv) + j]);
                }
            }
        }
        return d;
    }

    // A rational patch's derivative along u (or v) has the direction of D = W dPw - dW Pw (Pw the weighted poles' patch,
    // W the weights'), divided by W squared. D is a polynomial patch of degree 2p - 1 that way and 2q the other, whose
    // Bernstein coefficients are sums of (w[k, l] dh[i, j] - dw[i, j] h[k, l]) times products of binomials, all positive
    // (a product of two Bernstein polynomials is a Bernstein polynomial of the summed degree). So D, and the derivative's
    // direction, lie in the cone of those coefficients. They are returned up to a positive factor each
    private static List<Vector3D> Derivative(double[] h, int nu, int nv, bool alongU)
    {
        // Along v, the same with the patch's roles swapped
        int p = (alongU ? nu : nv) - 1, q = (alongU ? nv : nu) - 1;
        var d = new List<Vector3D>();
        if (p < 1)
        {
            return d;
        }
        (double X, double Y, double Z, double W) H(int i, int j)
        {
            int k = alongU ? (i * nv) + j : (j * nv) + i;
            return (h[4 * k], h[(4 * k) + 1], h[(4 * k) + 2], h[(4 * k) + 3]);
        }
        var sums = new Vector3D[2 * p, (2 * q) + 1];
        // Binomials once a call, from Pascal's triangle (review 3, B2: computed in the innermost loop, each in O(n), a cone
        // of degree 25 took 1e7 operations)
        double[,] binomial = Binomials(2 * Math.Max(p, q));
        for (int i = 0; i < p; i++)
        {
            for (int k = 0; k <= p; k++)
            {
                double cu = binomial[p - 1, i] * binomial[p, k] / binomial[(2 * p) - 1, i + k];
                for (int j = 0; j <= q; j++)
                {
                    var (x1, y1, z1, w1) = H(i + 1, j);
                    var (x0, y0, z0, w0) = H(i, j);
                    double dx = x1 - x0, dy = y1 - y0, dz = z1 - z0, dw = w1 - w0;
                    for (int l = 0; l <= q; l++)
                    {
                        double c = cu * binomial[q, j] * binomial[q, l] / binomial[2 * q, j + l];
                        var (xk, yk, zk, wk) = H(k, l);
                        sums[i + k, j + l] += new Vector3D(c * ((wk * dx) - (dw * xk)), c * ((wk * dy) - (dw * yk)), c * ((wk * dz) - (dw * zk)));
                    }
                }
            }
        }
        foreach (Vector3D v in sums)
        {
            d.Add(v);
        }
        return d;
    }

    private static double[,] Binomials(int n)
    {
        var b = new double[n + 1, n + 1];
        for (int m = 0; m <= n; m++)
        {
            b[m, 0] = 1;
            for (int k = 1; k <= m; k++)
            {
                b[m, k] = b[m - 1, k - 1] + (k < m ? b[m - 1, k] : 0);
            }
        }
        return b;
    }

    // The cone of a set of vectors (its zero vectors aside, which add nothing to a positive combination's direction): its
    // axis the sum of their directions, its half-angle the widest from it; false where there are none or it is 90° or more
    private static bool ConeOf(List<Vector3D> vectors, double rounding, out Vector3D axis, out double angle)
    {
        axis = default;
        angle = Math.PI;
        var sum = new Vector3D(0, 0, 0);
        int count = 0;
        double largest = 0;
        foreach (Vector3D v in vectors)
        {
            largest = Math.Max(largest, v.Magnitude);
        }
        if (!(largest > 0) || !double.IsFinite(largest))
        {
            return false;
        }
        foreach (Vector3D v in vectors)
        {
            double m = v.Magnitude;
            // Below rounding of the poles' differences: no direction can be read from it, so it can't be set aside. Kerf
            // (decision 97701, review 2): rounding bounds each coordinate, so the vector moves by √3 times it
            if (m <= 1e-14 * largest || m <= 2 * Root3 * rounding)
            {
                if (m > 0)
                {
                    return false;
                }
                continue;
            }
            sum += v / m;
            count++;
        }
        double length = sum.Magnitude;
        if (count == 0 || !(length > 1e-12 * count))
        {
            return false;
        }
        axis = sum / length;
        // Kerf (decision 97701): the angle from the axis bounded above rigorously, by atan2 of the cross product's length and
        // the dot product, with their rounding (acos of the cosine lost up to 3e-8 of a radian near 0), one atan for all
        double off = 0, axisLength = axis.Magnitude, steepest = -1;
        foreach (Vector3D v in vectors)
        {
            double m = v.Magnitude;
            if (m > 0)
            {
                double error = ProofRounding.ProductError(axisLength, m), cross = axis.Cross(v).Magnitude, dot = axis.Dot(v);
                double steep = dot - error > 0 ? (cross + error) / (dot - error) : double.PositiveInfinity;
                steepest = Math.Max(steepest, steep);
                off = Math.Max(off, Root3 * rounding / m);
            }
        }
        if (!(steepest < double.PositiveInfinity))
        {
            return false;
        }
        // The exact angle of each is at most atan((cross + error) / (dot − error)), the exact cross at most and dot at least
        // those; the largest, its quotient's and atan's rounding added
        double widest = ProofRounding.Up(Math.Atan(steepest * (1 + (4 * ProofRounding.U))) * (1 + (8 * ProofRounding.U)));
        // Widened a little, so that the cone holds every difference as computed, and by the most a vector's direction can
        // be off by its rounding (at most 1/2 of its length: asin(x) < 2x there), so that it holds the true ones too (the
        // ratio's own rounding, a few ulps, inside the 1e-12)
        angle = widest + 1e-12 + (2 * off);
        return angle < Math.PI / 2 - 1e-6;
    }

    /// <summary>
    /// Whether pieces p and q can hold a tangential contact: not where their boxes are farther apart than the touching
    /// distance; nor where their hulls' extents along either one's cone's axis are; nor where their cones are farther
    /// apart, either way round, than their half-angles and the proof's own angle (asin of <see cref="SectionContacts.LeastSine"/>)
    /// together, as a contact needs the normals' directions within that angle of parallel or antiparallel.
    /// </summary>
    internal static bool MayTouch(in Piece p, in Piece q, double touching)
    {
        // A piece with nothing to bound it bounds nothing
        if (p.Box.IsVoid || q.Box.IsVoid || p.Points.Length == 0 || q.Points.Length == 0)
        {
            return true;
        }
        // (review 2) the enlarging rounds to nearest: a few ulps of the boxes' size more, outward
        if (p.Box.IsOut(q.Box.Enlarged(touching + (8 * ProofRounding.U * (Size(p.Box) + Size(q.Box))))))
        {
            return false;
        }
        if (p.HasCone && q.HasCone)
        {
            // Kerf (decision 97701): the angle between the axes (or one and the other's opposite) bounded below rigorously;
            // acos of the cosine is within 3e-8 of it, so where that is short of the threshold by more, so is the bound
            double threshold = p.Angle + q.Angle + Math.Asin(SectionContacts.LeastSine) + 1e-9;
            double cosine = Math.Clamp(Math.Abs(p.Axis.Dot(q.Axis)), 0, 1);
            if (Math.Acos(cosine) > threshold - 1e-7 && ProofRounding.AngleBelow(p.Axis.Cross(q.Axis).Magnitude, cosine,
                    ProofRounding.ProductError(p.Axis.Magnitude, q.Axis.Magnitude)) > threshold)
            {
                return false;
            }
        }
        if (p.HasCone && Apart(p.Points, q.Points, p.Axis, touching, p.Error + q.Error))
        {
            return false;
        }
        if (q.HasCone && Apart(p.Points, q.Points, q.Axis, touching, p.Error + q.Error))
        {
            return false;
        }
        return true;
    }

    private static double Size(Box box)
    {
        box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        return Math.Max(Math.Max(Math.Max(Math.Abs(x0), Math.Abs(x1)), Math.Max(Math.Abs(y0), Math.Abs(y1))), Math.Max(Math.Abs(z0), Math.Abs(z1)));
    }

    // Whether the points' extents along a direction are more than the touching distance apart (rounding of the extents
    // allowed for). Kerf (decision 97701): at least rigorously, the points' own bound (pointError, both pieces') along the
    // direction, the dot products' rounding (γ_3 of the 1-norm sizes), and the direction's length off 1 against touching
    private static bool Apart(Point3D[] a, Point3D[] b, Vector3D along, double touching, double pointError)
    {
        (double lowA, double highA, double sizeA) = Extent(a, along);
        (double lowB, double highB, double sizeB) = Extent(b, along);
        double norm = Math.Abs(along.X) + Math.Abs(along.Y) + Math.Abs(along.Z);
        double rigorous = ProofRounding.AddUp(ProofRounding.AddUp(ProofRounding.MulUp(ProofRounding.MulUp(pointError, norm), 1 + (4 * ProofRounding.U)),
            ProofRounding.MulUp(ProofRounding.Gamma(4), ProofRounding.MulUp(sizeA + sizeB, Math.Max(1, norm)))), ProofRounding.MulUp(8 * ProofRounding.U, touching));
        double rounding = Math.Max(1e-12 * Math.Max(sizeA, sizeB), rigorous);
        return lowB - highA > touching + rounding || lowA - highB > touching + rounding;
    }

    private static (double Low, double High, double Size) Extent(Point3D[] points, Vector3D along)
    {
        double low = double.PositiveInfinity, high = double.NegativeInfinity, size = 0;
        foreach (Point3D p in points)
        {
            double h = (p.X * along.X) + (p.Y * along.Y) + (p.Z * along.Z);
            low = Math.Min(low, h);
            high = Math.Max(high, h);
            size = Math.Max(size, Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z));
        }
        return (low, high, size);
    }

    /// <summary>
    /// The pieces of each face that may hold a tangential contact with some piece of the other, found by splitting, where a
    /// pair may touch, the piece of the two with the wider cone while it is wider than <see cref="WidestCone"/>; null where
    /// no pair may (the faces can't touch tangentially anywhere).
    /// </summary>
    internal static (List<Piece> First, List<Piece> Second)? Live(SectionPieces first, SectionPieces second, double touching)
    {
        var a = new HashSet<Node>();
        var b = new HashSet<Node>();
        int visits = 0;
        var pending = new Stack<(Node P, Node Q)>();
        // Root pair by root pair, each split depth first, every pair looked at counted, roots and halves alike (review 3,
        // B1: all N1 x N2 root pairs were formed before the count began, and those past it each added, so a face of
        // 150 x 150 patches against itself took 34 s and 17 GB). Past MostVisits, every root of the first face from the
        // current one on, and of the second, may touch: O(N1 + N2) more, with no pairs formed
        for (int i = 0; i < first._roots.Length; i++)
        {
            for (int j = 0; j < second._roots.Length; j++)
            {
                pending.Push((first._roots[i], second._roots[j]));
                while (pending.Count > 0)
                {
                    var (p, q) = pending.Pop();
                    if (++visits > MostVisits)
                    {
                        foreach (var (rest, _) in pending)
                        {
                            a.Add(rest);
                        }
                        a.Add(p);
                        for (int k = i; k < first._roots.Length; k++)
                        {
                            a.Add(first._roots[k]);
                        }
                        foreach (Node root in second._roots)
                        {
                            b.Add(root);
                        }
                        return ([.. a.Select(n => n.Piece)], [.. b.Select(n => n.Piece)]);
                    }
                    if ((visits & 255) == 0)
                    {
                        Cancellation.Current.ThrowIfCancellationRequested();
                    }
                    if (!MayTouch(p.Piece, q.Piece, touching))
                    {
                        continue;
                    }
                    bool splitP = p.Piece.Angle > WidestCone && (q.Piece.Angle <= p.Piece.Angle || q.Patch is null);
                    Node[]? halves = splitP ? first.HalvesOf(p) : q.Piece.Angle > WidestCone ? second.HalvesOf(q) : null;
                    if (halves is null && splitP && q.Piece.Angle > WidestCone)
                    {
                        splitP = false;
                        halves = second.HalvesOf(q);
                    }
                    if (halves is null)
                    {
                        a.Add(p);
                        b.Add(q);
                        continue;
                    }
                    foreach (Node half in halves)
                    {
                        pending.Push(splitP ? (half, q) : (p, half));
                    }
                }
            }
        }
        return a.Count == 0 ? null : ([.. a.Select(n => n.Piece)], [.. b.Select(n => n.Piece)]);
    }

    /// <summary>
    /// Whether a start at (u, v) may lead to a contact: it is within margin of a live piece's parameters, or in no piece at
    /// all (a start only seeds the search, so the margin lets it in from beside a live piece).
    /// </summary>
    internal bool Allows(List<Piece> live, double u, double v, double marginU, double marginV)
    {
        foreach (Piece p in live)
        {
            if (u >= p.U0 - marginU && u <= p.U1 + marginU && v >= p.V0 - marginV && v <= p.V1 + marginV)
            {
                return true;
            }
        }
        foreach (Piece p in Pieces)
        {
            if (u >= p.U0 && u <= p.U1 && v >= p.V0 && v <= p.V1)
            {
                return false;
            }
        }
        return true;
    }

    private static bool IsRational(in SplinePatches.Patch patch)
    {
        double[] h = patch.Poles;
        for (int k = 7; k < h.Length; k += 4)
        {
            if (h[k] != h[3])
            {
                return true;
            }
        }
        return false;
    }

    private static Point3D[] Corners(Box box)
    {
        if (box.IsVoid)
        {
            return [];
        }
        box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        return [new(x0, y0, z0), new(x1, y0, z0), new(x0, y1, z0), new(x1, y1, z0), new(x0, y0, z1), new(x1, y0, z1), new(x0, y1, z1), new(x1, y1, z1)];
    }

    private static Box BoxOf(Point3D[] points)
    {
        var box = new Box();
        foreach (Point3D p in points)
        {
            box.Add(p);
        }
        return box;
    }
}
