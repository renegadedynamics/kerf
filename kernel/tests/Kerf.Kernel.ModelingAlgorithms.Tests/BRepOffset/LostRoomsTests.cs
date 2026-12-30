// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Offsets and hollows with a room filled in (decision 89303): the result is right, refused, or says it couldn't be checked; never wrong with nothing
/// said. The volumes are sums over sections, worked out here from the sizes and not measured from Kerf.
/// </summary>
public class LostRoomsTests
{
    private static OffsetOptions With(JoinKind join) => new() { Tolerance = 3e-6, IntersectAllFaces = true, RemoveInternalEdges = true, Join = join };

    private static Solid One(Shape shape) => shape.AllSolids().Single();

    /// <summary>A disc of radius Big between two stubs, with a hole across the disc's middle, along x.</summary>
    private readonly record struct Shaft(double Low, double Big, double Top, double Z1, double Z2, double Z3, double Hole)
    {
        private double At => (Z1 + Z2) / 2;

        public Solid Make(double by = 1)
        {
            Shape Turned(double r, double z0, double z1) => Solid.Cylinder(r * by, (z1 - z0) * by, new Frame3D(new Point3D(0, 0, z0 * by), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
            Shape body = Turned(Low, 0, Z1 + 0.5).Fuse(Turned(Big, Z1, Z2)).Value.Shape.Fuse(Turned(Top, Z2 - 0.5, Z3)).Value.Shape;
            double reach = 2 * Big + 10;
            Shape hole = Solid.Cylinder(Hole * by, 2 * reach * by, new Frame3D(new Point3D(-reach * by, 0, At * by), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape;
            return One(body.Cut(hole).Value.Shape);
        }

        /// <summary>The volume of the rooms a mitred wall leaves, or with no wall of the part itself.</summary>
        public double Rooms(double t, bool open = false)
        {
            Shaft s = this;
            double lining = Hole + t;
            double Section(double z)
            {
                double r = t == 0 ? z < s.Z1 ? s.Low : z < s.Z2 ? s.Big : s.Top
                    : z <= t && !open || z >= s.Z3 - t ? 0 : Math.Min(s.Big - t, Math.Min(z <= s.Z1 + t ? s.Low - t : double.MaxValue, z >= s.Z2 - t ? s.Top - t : double.MaxValue));
                double off = z - s.At, y = Math.Abs(off) < lining ? Math.Sqrt(lining * lining - off * off) : 0;
                return r <= y ? 0 : y == 0 ? Math.PI * r * r : 2 * (r * r * Math.Acos(y / r) - y * Math.Sqrt(r * r - y * y));
            }
            var parts = new List<double> { 0, t, Z1 - t, Z1, Z1 + t, Z2 - t, Z2, Z2 + t, Z3 - t, Z3, At - lining, At + lining };
            foreach (double r in new[] { Low - t, Big - t, Top - t })
            {
                if (r > 0 && r < lining)
                {
                    parts.AddRange([At - Math.Sqrt(lining * lining - r * r), At + Math.Sqrt(lining * lining - r * r)]);
                }
            }
            double end = Z3, sum = 0;
            double[] at = [.. parts.Where(z => z >= 0 && z <= end).Distinct().Order()];
            const int n = 4000;
            for (int k = 0; k + 1 < at.Length; k++)
            {
                double mid = (at[k] + at[k + 1]) / 2, half = (at[k + 1] - at[k]) / 2;
                for (int i = 0; i < n; i++)
                {
                    double turn = Math.PI * (i + 0.5) / n;
                    sum += Section(mid - half * Math.Cos(turn)) * half * Math.Sin(turn) * Math.PI / n;
                }
            }
            return sum;
        }
    }

    private static readonly Shaft Named = new(5, 9.5, 3.5, 14, 22, 34, 2);

    // Right or refused: wrong with a warning won't do for rooms this large
    private static void RightOrRefused(Result<ShapeWithHistory<Shape>> made, double right, string of, string? other = null)
    {
        if (made.IsSuccess)
        {
            Assert.True(Math.Abs(made.Value.Shape.IntegrateVolumeOrThrow() - right) <= 1e-5 * right, $"{of}: made {made.Value.Shape.IntegrateVolumeOrThrow()}, right {right}");
            return;
        }
        Assert.True(made.Diagnostics.Any(d => d.Code == OffsetDiagnostics.FaceLeftOut || d.Code.ToString() == other), $"{of}: {string.Join("; ", made.Diagnostics)}");
    }

    // Right, refused, or said not to be checked. The room is lost, so never made without a word
    private static void RightOrSaid(Result<ShapeWithHistory<Shape>> made, double right, string of)
    {
        if (made.IsSuccess && !made.Diagnostics.Any(static d => d.Code == OffsetDiagnostics.Unverified))
        {
            Assert.True(Math.Abs(made.Value.Shape.IntegrateVolumeOrThrow() - right) <= 1e-5 * right, $"{of}: made {made.Value.Shape.IntegrateVolumeOrThrow()}, right {right}");
        }
    }

    private static Face Bottom(Solid part) => part.AsShape().AllFaces().Single(f => f.BoundsOrThrow(optimal: true) is var b && Math.Abs(b.Maximum.Z) < 1e-6);

    // The faults this was made for. The engine loses the room about the disc: 86.90 made of 98.16, valid and with nothing said. Refused now
    [Fact]
    public void The_shaft_that_lost_the_room_in_its_disc_is_right_or_refused()
    {
        Solid part = Named.Make();
        double solid = Named.Rooms(0);
        Assert.Equal(98.158856, Named.Rooms(3.3), 1e-5);
        Assert.Equal(solid, part.AsShape().IntegrateVolumeOrThrow(), 1e-3);
        foreach ((Result<ShapeWithHistory<Shape>> made, double right) in new[]
        {
            (part.AsShape().Offset(-3.3, With(JoinKind.Intersection)), Named.Rooms(3.3)),
            (part.AsShape().ThickSolid([Bottom(part)], -3.3, With(JoinKind.Intersection)), solid - Named.Rooms(3.3, open: true)),
        })
        {
            if (made.IsSuccess)
            {
                Assert.Equal(right, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
                continue;
            }
            Assert.Contains(made.Diagnostics, static d => d.Code == OffsetDiagnostics.FaceLeftOut && d.Message.Contains("further than", StringComparison.Ordinal));
        }
    }

    // A flat bar with a hole across it: a room 0.06 deep at each end, of which one was lost. With nothing open a thick solid is the room too.
    // Made right now, by round joins, as no edge of it is hollow
    [Fact]
    public void A_flat_bar_keeps_both_its_shallow_rooms()
    {
        Shape bar = Solid.Box(new Point3D(-10, -30, 0), new Point3D(10, 30, 6.06)).Value.Shape;
        Shape hole = Solid.Cylinder(1.8, 80, new Frame3D(new Point3D(-40, 0, 3.03), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape;
        Shape part = One(bar.Cut(hole).Value.Shape).AsShape();
        // Each 14 wide, from the end's wall at 27 to the hole's lining, of radius 4.8
        double lining = 0.03 * Math.Sqrt(4.8 * 4.8 - 0.03 * 0.03) + 4.8 * 4.8 * Math.Asin(0.03 / 4.8);
        double rooms = 2 * 14 * (27 * 0.06 - lining);
        Assert.Equal(37.29605, rooms, 1e-4);
        foreach (Result<ShapeWithHistory<Shape>> made in new[] { part.Offset(-3, With(JoinKind.Intersection)), part.ThickSolid([], -3, With(JoinKind.Intersection)) })
        {
            RightOrRefused(made, rooms, "flat bar");
        }
    }

    // The same with other walls, holes and steps: the engine lost the room in most. Some are right, the others refused now.
    // A wall of 3.8 is more than the end's radius of 3.5: there the engine fails before it makes anything
    [Fact]
    public void The_shafts_like_it_are_right_or_refused()
    {
        foreach (double t in new[] { 1.5, 2.6, 2.9, 3.1, 3.5, 3.8 })
        {
            RightOrRefused(Named.Make().AsShape().Offset(-t, With(JoinKind.Intersection)), Named.Rooms(t), $"t {t}", t > Named.Top ? "engine.no-such-object" : null);
        }
        foreach (double hole in new[] { 1, 1.7, 2.3, 2.8, 2.9 })
        {
            Shaft of = Named with { Hole = hole };
            RightOrRefused(of.Make().AsShape().Offset(-3.3, With(JoinKind.Intersection)), of.Rooms(3.3), $"hole {hole}");
        }
        foreach (double step in new[] { 7.5, 9, 16 })
        {
            Shaft of = Named with { Z2 = 14 + step, Z3 = 26 + step };
            RightOrRefused(of.Make().AsShape().Offset(-3.3, With(JoinKind.Intersection)), of.Rooms(3.3), $"step {step}");
        }
    }

    // Rooms a hundredth and a fiftieth of the wall deep in a wide disc, at three sizes of part: up to 0.9% of the hollow, and most of the offset
    [Theory]
    [InlineData(1)]
    [InlineData(0.01)]
    [InlineData(100)]
    public void A_shallow_room_in_a_wide_disc_is_there_or_something_is_said(double by)
    {
        foreach (double big in new[] { 9.5, 40 })
        {
            foreach (double deep in new[] { 0.01, 0.022 })
            {
                double z2 = 14 + (2 + deep) * 3.3;
                var of = new Shaft(5, big, 3.5, 14, z2, z2 + 12, 2);
                RightOrSaid(of.Make(by).AsShape().Offset(-3.3 * by, With(JoinKind.Intersection)), of.Rooms(3.3) * by * by * by, $"disc {big}, {deep} deep, by {by}");
            }
        }
    }

    // How loosely a part's faces, edges and corners are recorded to meet is no measure of where they are
    [Theory]
    [InlineData(0.001)]
    [InlineData(0.01)]
    [InlineData(0.05)]
    public void A_loose_recorded_tolerance_hides_no_lost_room(double loose)
    {
        foreach (Shaft of in new[] { Named, new Shaft(5, 20, 3.5, 14, 20.6726, 32.6726, 2) })
        {
            Shape part = new Copy(of.Make().AsShape()).InternalShape();
            new Kerf.Engine.Healing.Fixes.ShapeToleranceFixer().SetTolerance(part, loose);
            RightOrSaid(One(part).AsShape().Offset(-3.3, With(JoinKind.Intersection)), of.Rooms(3.3), $"disc {of.Big}, recorded {loose}");
        }
    }

    // Where the work runs out the result is given as it was, with a warning that says so
    [Fact]
    public void A_check_that_runs_out_of_work_warns()
    {
        Shape part = One(Solid.Box(new Point3D(0, 0, 0), new Point3D(40, 30, 24)).Value.Shape.Cut(Solid.Box(new Point3D(15, 10, -1), new Point3D(25, 20, 25)).Value.Shape).Value.Shape).AsShape();
        Result<ShapeWithHistory<Shape>> plain = part.Offset(-4.6, With(JoinKind.Intersection));
        Assert.DoesNotContain(plain.Diagnostics, static d => d.Code == OffsetDiagnostics.Unverified);
        OffsetRooms.Allowed.Value = 1;
        try
        {
            Result<ShapeWithHistory<Shape>> made = part.Offset(-4.6, With(JoinKind.Intersection));
            Assert.True(made.IsSuccess);
            Diagnostic said = Assert.Single(made.Diagnostics, static d => d.Code == OffsetDiagnostics.Unverified);
            Assert.Equal(Severity.Warning, said.Severity);
            Assert.Contains("ran out of the work", said.Message, StringComparison.Ordinal);
            Assert.Equal(plain.Value.Shape.IntegrateVolumeOrThrow(), made.Value.Shape.IntegrateVolumeOrThrow());
        }
        finally
        {
            OffsetRooms.Allowed.Value = null;
        }
    }

    // Right hollows of parts with near walls, which the check is asked about, stay as they are
    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void A_right_offset_of_a_frame_is_let_through(JoinKind join)
    {
        Shape part = One(Solid.Box(new Point3D(0, 0, 0), new Point3D(40, 30, 24)).Value.Shape.Cut(Solid.Box(new Point3D(15, 10, -1), new Point3D(25, 20, 25)).Value.Shape).Value.Shape).AsShape();
        foreach (double t in new[] { 1, 2.5, 4.6 })
        {
            Result<ShapeWithHistory<Shape>> made = part.Offset(-t, With(join));
            double corners = join == JoinKind.Arc ? (4 - Math.PI) * t * t : 0;
            Assert.Equal((24 - 2 * t) * ((40 - 2 * t) * (30 - 2 * t) - (10 + 2 * t) * (10 + 2 * t) + corners), made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
            Assert.DoesNotContain(made.Diagnostics, static d => d.Code == OffsetDiagnostics.Unverified);
        }
    }

    // A thick solid with no openings is the offset, turned inside out when outwards: asked the right way out, it is no lost room
    [Fact]
    public void A_thick_solid_with_no_openings_is_let_through()
    {
        Solid part = One(Solid.Box(new Point3D(0, 0, 0), new Point3D(40, 30, 24)).Value.Shape.Cut(Solid.Box(new Point3D(15, 10, -1), new Point3D(25, 20, 25)).Value.Shape).Value.Shape);
        foreach (double t in new[] { -4.6, -2.5, 1 })
        {
            double moved = (24 + 2 * t) * ((40 + 2 * t) * (30 + 2 * t) - (10 - 2 * t) * (10 - 2 * t));
            foreach (Result<ShapeWithHistory<Shape>> made in new[] { part.AsShape().Offset(t, With(JoinKind.Intersection)), part.AsShape().ThickSolid([], t, With(JoinKind.Intersection)) })
            {
                Assert.Equal(moved, Math.Abs(made.Value.Shape.IntegrateVolumeOrThrow()), 1e-3);
            }
        }
    }

    // A pocket whose sides meet at 17 degrees, on a floor 8 up, the block open beneath: the mitre runs 20 past that corner, also behind either side
    // run on. The right volume is by polygons moved and cut
    [Fact]
    public void The_mitre_of_a_pockets_sharp_corner_is_no_lost_room()
    {
        Shape block = Solid.Box(new Point3D(0, 0, 0), new Point3D(60, 48, 13)).Value.Shape;
        Shape wedge = new MakeFace(new MakePolygon(new Point3D(29.11241, 9.85192, 8), new Point3D(33.61546, 30.87506, 8), new Point3D(27.27213, 31.27302, 8), true).Wire(), true).Face()
            .Extrude(new Vector3D(0, 0, 6)).Value.Shape;
        Solid part = One(block.Cut(wedge).Value.Shape);
        Result<ShapeWithHistory<Shape>> made = part.AsShape().ThickSolid([Bottom(part)], -3, With(JoinKind.Intersection));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(15771.0784, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-2);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == OffsetDiagnostics.Unverified);
    }
}
