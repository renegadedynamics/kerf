// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Filling;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Measurement;
using Kerf.Engine.Offsets.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Unit tests of BRepFill_OffsetWire and BRepOffsetAPI_MakeOffset (unit 5O2): exact lengths of parallels of squares,
/// holed faces, circles and open wires with both join types; what is published is frozen and what isn't stays
/// unfrozen; the caller's frozen face and wires are never written; repeated and reused runs give the same results.
/// OCCT V8_0_1 has no GTests for these classes; BRepOffsetAPIMakeOffsetOracleTests compares MakeOffset with native.
/// </summary>
public class BRepFill_OffsetWireTests
{
    private static Wire Polygon(bool theClosed, params double[] theXY)
    {
        MakePolygon aMP = new();
        for (int i = 0; i < theXY.Length; i += 2)
        {
            aMP.Add(new Point3D(theXY[i], theXY[i + 1], 0));
        }
        if (theClosed)
        {
            aMP.Close();
        }
        return aMP.Wire();
    }

    private static Wire Square(double theSize = 10) => Polygon(true, 0, 0, theSize, 0, theSize, theSize, 0, theSize);

    private static Face Frozen(in Face theFace)
    {
        theFace.TShape()!.FreezeGraph();
        return theFace;
    }

    private static string Text(in Shape theShape)
    {
        using StringWriter aWriter = new();
        BrepTools.Write(theShape, aWriter);
        return aWriter.ToString();
    }

    private static double Length(in Shape theShape)
    {
        Properties aProps = new();
        MassPropertiesBuilder.LinearProperties(theShape, aProps);
        return aProps.Mass();
    }

    private static int Count(in Shape theShape, ShapeKind theType)
    {
        IndexedSet<Shape> aMap = new(ShapeHasher.Instance);
        Exploration.MapShapes(theShape, theType, aMap);
        return aMap.Count;
    }

    // BRepFill_OffsetWire offsets to the left of the face's wires: inside (MakeOffset reverses them for outside)
    [Theory]
    [InlineData(global::Kerf.Geometry.JoinKind.Arc, 1.0, 32.0)]
    [InlineData(global::Kerf.Geometry.JoinKind.Intersection, 1.0, 32.0)]
    [InlineData(global::Kerf.Geometry.JoinKind.Arc, 2.5, 20.0)]
    public void Parallel_inside_a_square(global::Kerf.Geometry.JoinKind theJoin, double theOffset, double theLength)
    {
        Face aFace = Frozen(new MakeFace(Square(), true).Face());
        string aText = Text(aFace);

        OffsetWire anOW = new(aFace, theJoin);
        anOW.Perform(theOffset);
        Assert.True(anOW.IsDone);
        Assert.Equal(theJoin, anOW.JoinType());
        Assert.False(anOW.InternalShape().TShape()!.IsFrozen);
        Shape aResult = anOW.Shape();
        Assert.True(aResult.TShape()!.IsFrozen);
        Assert.Equal(ShapeKind.Wire, aResult.Type);
        Assert.True(aResult.ClosedFlag);
        Assert.Equal(theLength, Length(aResult), 1.0e-9);
        Assert.True(anOW.Spine().TShape()!.IsFrozen);

        // every edge of the square generates one parallel edge of the result
        for (Explorer anExp = new(aFace, ShapeKind.Edge); anExp.More(); anExp.Next())
        {
            IReadOnlyList<Shape> aGenerated = anOW.GeneratedShapes(anExp.Current());
            Assert.Single(aGenerated);
            Assert.Equal(ShapeKind.Edge, aGenerated[0].Type);
            Assert.True(aGenerated[0].TShape()!.IsFrozen);
        }
        Assert.Equal(aText, Text(aFace));
    }

    [Fact]
    public void Parallel_inside_a_holed_face_and_too_far_inside()
    {
        MakeFace aMaker = new(Square(20), true);
        aMaker.Add(ShapeCasts.Wire(Polygon(true, 8, 8, 12, 8, 12, 12, 8, 12).Reversed()));
        Face aFace = Frozen(aMaker.Face());
        string aText = Text(aFace);

        // inward from both wires: a square 16 wide and one around the hole, rounded
        MakeWireOffset anOffset = new(aFace);
        anOffset.Perform(-2.0);
        Assert.True(anOffset.IsDone);
        Shape aResult = anOffset.Shape();
        Assert.True(aResult.TShape()!.IsFrozen);
        Assert.Equal(2, Count(aResult, ShapeKind.Wire));
        Assert.Equal(64 + 16 + 4 * Math.PI, Length(aResult), 1.0e-9);

        // too far: the parallels vanish, an empty result that is done (as natively)
        anOffset.Perform(-5.0);
        Assert.True(anOffset.IsDone);
        Assert.Equal(0, Count(anOffset.Shape(), ShapeKind.Edge));
        Assert.Equal(aText, Text(aFace));
    }

    [Fact]
    public void Circle_is_offset_directly()
    {
        Edge aCircle = new MakeEdge(new Circle3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 5)).Edge();
        Face aFace = Frozen(new MakeFace(new MakeWire(aCircle).Wire(), true).Face());
        OffsetWire anOW = new(aFace);
        anOW.Perform(2.0);
        Assert.True(anOW.IsDone);
        Assert.Equal(2 * Math.PI * 3, Length(anOW.Shape()), 1.0e-9);
        anOW.Perform(-2.0);
        Assert.Equal(2 * Math.PI * 7, Length(anOW.Shape()), 1.0e-9);
    }

    [Fact]
    public void Zero_offset_gives_the_spine_at_the_altitude()
    {
        Face aFace = Frozen(new MakeFace(Square(), true).Face());
        OffsetWire anOW = new(aFace);
        anOW.Perform(0.0, 3.0);
        Assert.True(anOW.IsDone);
        Assert.Equal(40.0, Length(anOW.Shape()), 1.0e-9);
        Box aBox = new();
        Bounds.Add(anOW.Shape(), ref aBox);
        aBox.Get(out _, out _, out double aZMin, out _, out _, out double aZMax);
        Assert.Equal(3.0, aZMin, 1.0e-6);
        Assert.Equal(3.0, aZMax, 1.0e-6);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Open_wire_closed_around_or_open(bool theIsOpenResult)
    {
        Wire aWire = Polygon(false, 0, 0, 10, 0, 10, 10);
        aWire.TShape()!.FreezeGraph();
        string aText = Text(aWire);
        MakeWireOffset anOffset = new(aWire, global::Kerf.Geometry.JoinKind.Arc, theIsOpenResult);
        anOffset.Perform(1.0);
        Assert.True(anOffset.IsDone);
        Shape aResult = anOffset.Shape();
        Assert.Equal(1, Count(aResult, ShapeKind.Wire));
        if (theIsOpenResult)
        {
            // one open parallel, on the side of the positive offset: 10 + 10 and a quarter circle (as natively)
            Assert.False(aResult.ClosedFlag);
            Assert.Equal(20 + Math.PI / 2, Length(aResult), 1.0e-9);
        }
        else
        {
            // one closed wire around it: 10 + 10 and a quarter circle outside, 9 + 9 inside, half circles at the ends
            Assert.Equal(38 + Math.PI / 2 + 2 * Math.PI, Length(aResult), 1.0e-9);
        }
        Assert.Equal(aText, Text(aWire));
    }

    [Fact]
    public void Reused_maker_equals_fresh_makers_on_both_sides()
    {
        Wire aWire = Polygon(true, 0, 0, 10, 0, 10, 4, 4, 4, 4, 10, 0, 10);
        aWire.TShape()!.FreezeGraph();
        MakeWireOffset aReused = new(aWire, global::Kerf.Geometry.JoinKind.Intersection);
        foreach (double anOffset in new[] { 1.0, -1.0, 2.0, -0.5 })
        {
            aReused.Perform(anOffset);
            MakeWireOffset aFresh = new(aWire, global::Kerf.Geometry.JoinKind.Intersection);
            aFresh.Perform(anOffset);
            Assert.Equal(Length(aFresh.Shape()), Length(aReused.Shape()), 1.0e-12);
        }

        // repeated runs write the same text
        MakeWireOffset aFirst = new(aWire);
        aFirst.Perform(1.5);
        MakeWireOffset aSecond = new(aWire);
        aSecond.Perform(1.5);
        Assert.Equal(Text(aFirst.Shape()), Text(aSecond.Shape()));
    }

    [Fact]
    public void Generated_lists_the_parallels_of_the_spine_edges()
    {
        Face aFace = Frozen(new MakeFace(Square(), true).Face());
        MakeWireOffset anOffset = new(aFace);
        anOffset.Perform(1.0);
        Shape aResult = anOffset.Shape();
        IndexedSet<Shape> aResultEdges = new(ShapeHasher.Instance);
        Exploration.MapShapes(aResult, ShapeKind.Edge, aResultEdges);
        for (Explorer anExp = new(aFace, ShapeKind.Edge); anExp.More(); anExp.Next())
        {
            IReadOnlyList<Shape> aGenerated = anOffset.Generated(anExp.Current());
            Assert.Single(aGenerated);
            Assert.True(aResultEdges.Contains(aGenerated[0]));
        }
        // the arcs come from the vertices
        for (Explorer anExp = new(aFace, ShapeKind.Vertex); anExp.More(); anExp.Next())
        {
            Assert.NotEmpty(anOffset.Generated(anExp.Current()));
        }
    }

    [Fact]
    public void Approximation_and_ConvertFace()
    {
        Edge anEllipse = new MakeEdge(new Ellipse3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 10, 5)).Edge();
        Face aFace = Frozen(new MakeFace(new MakeWire(anEllipse).Wire(), true).Face());
        string aText = Text(aFace);

        Face aConverted = MakeWireOffset.ConvertFace(aFace, 0.1);
        Assert.True(aConverted.TShape()!.IsFrozen);
        for (Explorer anExp = new(aConverted, ShapeKind.Edge); anExp.More(); anExp.Next())
        {
            CurveKind aType = new EdgeCurveAdaptor(ShapeCasts.Edge(anExp.Current())).GetType();
            Assert.True(aType is CurveKind.Line or CurveKind.Circle, $"{aType}");
        }

        MakeWireOffset anOffset = new(aFace);
        anOffset.SetApprox(true);
        anOffset.Perform(1.0);
        Assert.True(anOffset.IsDone);
        Assert.True(Length(anOffset.Shape()) > Length(aFace));
        Assert.Equal(aText, Text(aFace));
    }

    [Fact]
    public void Perform_without_a_spine_throws()
    {
        EngineAssert.Throws<NotDoneException>(() => new MakeWireOffset().Perform(1.0));
        // a non-planar wire: not done
        MakePolygon aMP = new(new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 1), new Point3D(0, 1, 0), true);
        MakeWireOffset anOffset = new(aMP.Wire());
        anOffset.Perform(0.1);
        Assert.False(anOffset.IsDone);
    }

    [Fact]
    public void A_finer_polyline_whose_offset_has_an_edge_the_wrong_way_round_falls_back_to_OCCTs()
    {
        // tests/offset/wire_closed_inside_0_075/D4: at the distance where it closes up, the polyline at 0.001 of the distance
        // gave a closed loop of three edges, one the wrong way round (a face on it not closed and unorientable), as a
        // success; OCCT's polyline closes up, as natively (decisions 1980 and 1984)
        string aPath = Path.Combine(typeof(BRepFill_OffsetWireTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                        .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", "offset_wire_044.brep");
        if (!File.Exists(aPath) || !BrepTools.Read(out Shape aShape, aPath))
        {
            return;
        }
        MakeWireOffset anOffset = new(ShapeCasts.Wire(aShape));
        anOffset.Perform(-0.075 * 32.074);
        Assert.True(anOffset.IsDone);
        Assert.Equal(0, Count(anOffset.Shape(), ShapeKind.Edge));
    }

    [Fact]
    public void An_arc_the_medial_axis_turns_into_a_B_spline_is_offset_on_the_finer_polyline()
    {
        // tests/offset/wire_unclosed_outside_0_075/A1, OCCT's known failure (TODO OCC23748): an open wire of lines and arcs,
        // offset round both sides by 0.075 of its length. The medial axis's explorer turns two pieces of the arc of radius
        // 0.133, whose end misses its neighbour's, into B-splines with the end pole moved, so the offset is past their
        // sharpest bend and each is stood in for by a polyline. At OCCT's 0.01 of the distance the medial axis of that
        // polyline fails, "Offset is not done"; at 0.001 (decision 1980) it's built: one closed wire, a valid face on it,
        // 10.6026 long. Why it changed at 12T (decision 2058)
        string aPath = Path.Combine(typeof(BRepFill_OffsetWireTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                        .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", "offset_wire_001.brep");
        if (!File.Exists(aPath) || !BrepTools.Read(out Shape aShape, aPath))
        {
            return;
        }
        MakeWireOffset anOffset = new();
        anOffset.Init(global::Kerf.Geometry.JoinKind.Arc);
        anOffset.AddWire(ShapeCasts.Wire(aShape));
        anOffset.Perform(-0.075 * Length(aShape));
        Assert.True(anOffset.IsDone);
        Shape aResult = anOffset.Shape();
        Assert.Equal(1, Count(aResult, ShapeKind.Wire));
        Wire aWire = ShapeCasts.Wire(new Explorer(aResult, ShapeKind.Wire).Current());
        Assert.True(global::Kerf.Engine.Topology.Brep.Tool.IsClosed(aWire));
        Assert.Equal(10.6026, Length(aResult), 1.0e-4);
        Assert.True(new global::Kerf.Engine.Healing.Checks.Analyzer(new MakeFace(aWire, true).Face()).IsValid());
    }

    [Fact]
    public void A_medial_axis_that_goes_round_in_circles_takes_the_nodes_it_circles_as_one()
    {
        // tests/offset/wire_closed_inside_0_025/G4: 36 B-splines offset inwards past their bends. The medial axis of the
        // polyline at 0.001 of the distance (216 edges, decision 1980) removes and puts back the same six pieces of the
        // contour on every pass from the 18th: each is a fan of chords round an arc of radius 5, whose bisectors meet
        // within 3e-7 of one point, too far apart for the map to take them as one node and too near for it to tell
        // them apart. OCCT's loop stops only after 47,524 passes (the square of the 218 elements), 9 s and 22.4 GB.
        // MatCycle sees the state come back, and from then on the map takes such nodes as one (decision 2265): it
        // ends, and the offset is right, 9.728275 from the wire all along, where OCCT's own (291.991, 20 edges, from
        // its coarser polyline, whose map its patch against loops breaks off) comes within 5.96 of it and crosses
        // itself (OCC24255)
        string aPath = Path.Combine(typeof(BRepFill_OffsetWireTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                        .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", "offset_wire_081.brep");
        if (!File.Exists(aPath) || !BrepTools.Read(out Shape aShape, aPath))
        {
            return;
        }
        MakeWireOffset anOffset = new();
        anOffset.Init(global::Kerf.Geometry.JoinKind.Arc);
        anOffset.AddWire(ShapeCasts.Wire(aShape));
        long aBefore = GC.GetAllocatedBytesForCurrentThread();
        anOffset.Perform(-0.025 * Length(aShape));
        Assert.InRange(GC.GetAllocatedBytesForCurrentThread() - aBefore, 0, 1_000_000_000);
        Assert.True(anOffset.IsDone);
        Shape aResult = anOffset.Shape();
        Assert.Equal(1, Count(aResult, ShapeKind.Wire));
        Assert.Equal(18, Count(aResult, ShapeKind.Edge));
        Assert.Equal(18, Count(aResult, ShapeKind.Vertex));
        Assert.Equal(281.771, Length(aResult), 1.0e-3);
        Explorer aWires = new(aResult, ShapeKind.Wire);
        Assert.True(new global::Kerf.Engine.Healing.Checks.Analyzer(new MakeFace(ShapeCasts.Wire(aWires.Current()), true).Face()).IsValid());
    }

    [Fact]
    public void A_medial_axis_that_OCCT_breaks_off_in_a_loop_is_finished_and_its_offset_built()
    {
        // tests/offset/wire_closed_inside_0_075/G4, OCCT's known failure (TODO OCC23748, "Offset is not done"): the same
        // wire offset inwards by 29.18. Its medial axes go round the same fans, and OCCT's patch against loops (the same
        // number of edges ten inner passes apart) stops their cancelling and leaves them unfinished. The nodes are taken as
        // one before the patch acts (decision 2265), the maps end, and the offset is one valid wire, 29.184825 from the
        // wire all along (and all of it: a grid of points in the wire's plane has none deeper that is outside it)
        string aPath = Path.Combine(typeof(BRepFill_OffsetWireTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                        .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", "offset_wire_081.brep");
        if (!File.Exists(aPath) || !BrepTools.Read(out Shape aShape, aPath))
        {
            return;
        }
        MakeWireOffset anOffset = new();
        anOffset.Init(global::Kerf.Geometry.JoinKind.Arc);
        anOffset.AddWire(ShapeCasts.Wire(aShape));
        anOffset.Perform(-0.075 * Length(aShape));
        Assert.True(anOffset.IsDone);
        Shape aResult = anOffset.Shape();
        Assert.Equal(1, Count(aResult, ShapeKind.Wire));
        Assert.Equal(15, Count(aResult, ShapeKind.Edge));
        Assert.Equal(125.03, Length(aResult), 1.0e-2);
        Explorer aWires = new(aResult, ShapeKind.Wire);
        Assert.True(new global::Kerf.Engine.Healing.Checks.Analyzer(new MakeFace(ShapeCasts.Wire(aWires.Current()), true).Face()).IsValid());
    }

    [Fact]
    public void Corners_a_millionth_off_round_offset_past_their_radius_give_the_rectangle()
    {
        // A rectangle 100 by 60 whose corners are quarter ellipses of semi-axes 5.000001 and 5, offset inwards by 7: each
        // corner is a fan of chords whose bisectors meet within a millionth of one point. OCCT's patch broke the loop that
        // makes off and the offset came out as a success, 285.629 long in 28 edges, crossing itself and as near as 5.34
        // to the wire. With the nodes taken as one (decision 2265) it is the rectangle 86 by 46
        const double anA = 5.000001, aB = 5.0, aCx = 50 - anA, aCy = 30 - aB;
        MakeWire aMW = new();
        void Corner(double theX, double theY, double theFrom)
        {
            Ellipse3D anEllipse = new(new Frame3D(new Point3D(theX, theY, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), anA, aB);
            aMW.Add(new MakeEdge(anEllipse, theFrom, theFrom + Math.PI / 2).Edge());
        }
        void Side(double theX1, double theY1, double theX2, double theY2) =>
            aMW.Add(new MakeEdge(new Point3D(theX1, theY1, 0), new Point3D(theX2, theY2, 0)).Edge());
        Corner(aCx, aCy, 0);
        Side(aCx, 30, -aCx, 30);
        Corner(-aCx, aCy, Math.PI / 2);
        Side(-50, aCy, -50, -aCy);
        Corner(-aCx, -aCy, Math.PI);
        Side(-aCx, -30, aCx, -30);
        Corner(aCx, -aCy, 3 * Math.PI / 2);
        Side(50, -aCy, 50, aCy);
        Assert.True(aMW.IsDone);

        MakeWireOffset anOffset = new();
        anOffset.Init(global::Kerf.Geometry.JoinKind.Arc);
        anOffset.AddWire(aMW.Wire());
        anOffset.Perform(-7);
        Assert.True(anOffset.IsDone);
        Shape aResult = anOffset.Shape();
        Assert.Equal(1, Count(aResult, ShapeKind.Wire));
        Assert.Equal(4, Count(aResult, ShapeKind.Edge));
        Assert.Equal(264, Length(aResult), 1.0e-5);
        Explorer aWires = new(aResult, ShapeKind.Wire);
        Assert.True(new global::Kerf.Engine.Healing.Checks.Analyzer(new MakeFace(ShapeCasts.Wire(aWires.Current()), true).Face()).IsValid());
    }

    [Theory]
    [InlineData("case_3_wire2.brep", 0.025)]
    [InlineData("offset_wire_021.brep", -0.005)]
    [InlineData("offset_wire_027.brep", 0.075)]
    public void An_offset_that_comes_nearer_the_wire_than_its_distance_is_refused(string theFile, double thePart)
    {
        // tests/offset/wire_unclosed_outside_0_025/B4, wire_closed_inside_0_005/B7 and wire_unclosed_outside_0_075/A9:
        // each offset was a success with edges inside the wire's own offset, as near as 2.35 to the wire for 11.24, 0.02
        // for 0.93, and 2,299 for 2,357 (OCCT's known problems, a face on the result faulty). A parallel with a point more
        // than 2% nearer the spine than the offset, or further with round corners, is no success, whatever went wrong in
        // making it (decisions 1742, 2279, 2281). wire_unclosed_outside_0_025/B3, which was another, is below
        string aPath = Path.Combine(typeof(BRepFill_OffsetWireTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                        .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", theFile);
        if (!File.Exists(aPath) || !BrepTools.Read(out Shape aShape, aPath))
        {
            return;
        }
        MakeWireOffset anOffset = new();
        anOffset.Init(global::Kerf.Geometry.JoinKind.Arc);
        anOffset.AddWire(ShapeCasts.Wire(aShape));
        anOffset.Perform(thePart * Length(aShape));
        Assert.False(anOffset.IsDone);
    }

    [Fact]
    public void An_offset_cut_at_the_inflections_it_now_has_crossing_itself_is_refused_saying_where()
    {
        // tests/offset/wire_unclosed_outside_0_025/B3: decision 2279's check refused this offset, which came within 10.08
        // of the wire for 11.24. Cut at the inflections of decision 2423 its parallel is at its distance, 770.057 long
        // for OCCT's 738.873, but crosses itself, and was returned, valid by BRepCheck, a success (decision 2406). The
        // check of decision 2422 refuses it, and the public offset fails, saying where
        string aPath = Path.Combine(typeof(BRepFill_OffsetWireTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                        .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", "offset_wire_034.brep");
        if (!File.Exists(aPath) || !BrepTools.Read(out Shape aShape, aPath))
        {
            return;
        }
        double aDistance = 0.025 * Length(aShape);
        MakeWireOffset anOffset = new();
        anOffset.Init(global::Kerf.Geometry.JoinKind.Arc);
        anOffset.AddWire(ShapeCasts.Wire(aShape));
        anOffset.Perform(aDistance);
        Assert.False(anOffset.IsDone);
        Assert.Equal(OffsetWire.CrossesItselfCode, anOffset.RefusedBecause?.Code);
        var aPublic = global::Kerf.Offsets.OffsetOperations.Offset2D(aShape, aDistance);
        Assert.False(aPublic.IsSuccess);
        Assert.Equal(OffsetWire.CrossesItselfCode, aPublic.Error!.Code.Value);
        Assert.Contains("crosses itself, at (", aPublic.Error!.Message, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData(global::Kerf.Geometry.JoinKind.Arc, -2.0, 0.0, 24.0)]
    [InlineData(global::Kerf.Geometry.JoinKind.Arc, -2.0, 7.0, 24.0)]
    [InlineData(global::Kerf.Geometry.JoinKind.Arc, 2.0, 7.0, 40.0 + 4.0 * Math.PI)]
    [InlineData(global::Kerf.Geometry.JoinKind.Intersection, 2.0, 0.0, 56.0)]
    [InlineData(global::Kerf.Geometry.JoinKind.Intersection, 2.0, -3.0, 56.0)]
    public void An_offset_at_its_distance_is_not_refused_at_an_altitude_or_with_sharp_corners(global::Kerf.Geometry.JoinKind theJoin, double theOffset,
        double theAltitude, double theLength)
    {
        // The check of decisions 2279 and 2281 measures in the spine's plane, whatever the parallel's altitude, and a
        // sharp corner is further than the offset, and right
        MakeWireOffset anOffset = new(Square(), theJoin);
        anOffset.Perform(theOffset, theAltitude);
        Assert.True(anOffset.IsDone);
        Assert.Equal(theLength, Length(anOffset.Shape()), 1.0e-9);
    }

    [Fact]
    public void A_parallel_that_crosses_itself_is_found_where_it_crosses()
    {
        // Decision 2422's check: a figure of eight (its first and third edges crossing at (5, 5)), two loops crossing
        // each other, and an open wire crossing itself, each in the plane of a square; a square, an open L, and two
        // loops apart don't cross
        Face aPlane = new MakeFace(Square(), true).Face();
        Point3D? aFigure = OffsetWire.Crossing(aPlane, Polygon(true, 0, 0, 10, 10, 10, 0, 0, 10));
        Assert.NotNull(aFigure);
        Assert.True(aFigure.Value.IsEqual(new Point3D(5, 5, 0), 1.0e-9), aFigure.ToString());
        Point3D? aLoops = OffsetWire.Crossing(aPlane, Compound(Square(), Polygon(true, 5, 5, 15, 5, 15, 15, 5, 15)));
        Assert.NotNull(aLoops);
        Assert.True(aLoops.Value.IsEqual(new Point3D(10, 5, 0), 1.0e-9) || aLoops.Value.IsEqual(new Point3D(5, 10, 0), 1.0e-9),
                    aLoops.ToString());
        Point3D? anOpen = OffsetWire.Crossing(aPlane, Polygon(false, 0, 0, 10, 0, 10, 10, 5, -5));
        Assert.NotNull(anOpen);
        Assert.True(anOpen.Value.IsEqual(new Point3D(20.0 / 3.0, 0, 0), 1.0e-9), anOpen.ToString());
        Assert.Null(OffsetWire.Crossing(aPlane, Square()));
        Assert.Null(OffsetWire.Crossing(aPlane, Polygon(false, 0, 0, 10, 0, 10, 10)));
        Assert.Null(OffsetWire.Crossing(aPlane, Compound(Square(), Polygon(true, 20, 20, 30, 20, 30, 30, 20, 30))));
    }

    [Fact]
    public void Edges_proved_apart_are_spared_and_those_that_cant_be_go_to_the_exact_crossing()
    {
        // Decision 2428: a line and then a curve that runs on one way with it (a Bezier whose poles' differences lie in
        // a half-plane) are proved to meet only at their common end; a curve that turns back and crosses the line
        // (its poles' differences span more than half a turn) isn't, and its crossing is found exactly
        Face aPlane = new MakeFace(Square(), true).Face();
        Assert.Null(OffsetWire.Crossing(aPlane, LineThenBezier(new Point3D(13, 2, 0), new Point3D(16, 3, 0), new Point3D(20, 8, 0))));
        Point3D? aBack = OffsetWire.Crossing(aPlane, LineThenBezier(new Point3D(12, 5, 0), new Point3D(5, 5, 0), new Point3D(5, -5, 0)));
        Assert.NotNull(aBack);
        Assert.True(Math.Abs(aBack.Value.Y) < 1.0e-7 && aBack.Value.X > 5.0 && aBack.Value.X < 10.0, aBack.ToString());
    }

    // A line from (0, 0) to (10, 0), then a cubic Bezier from (10, 0) through the poles given
    private static Wire LineThenBezier(Point3D theP1, Point3D theP2, Point3D theP3)
    {
        NCollection_Array1<Point3D> aPoles = new(1, 4);
        aPoles[1] = new Point3D(10, 0, 0);
        aPoles[2] = theP1;
        aPoles[3] = theP2;
        aPoles[4] = theP3;
        Edge aLine = new MakeEdge(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Edge();
        Edge aCurve = new MakeEdge(new BezierCurve3D(aPoles)).Edge();
        return new MakeWire(aLine, aCurve).Wire();
    }

    [Fact]
    public void A_refused_offset_says_why_at_the_public_layer()
    {
        // The maker's reason reaches the public layer's diagnostic: a parallel refused for its distance says so
        // (decisions 2279, 2422), and a good one has no reason
        MakeWireOffset aGood = new(Square(), global::Kerf.Geometry.JoinKind.Arc);
        aGood.Perform(2.0);
        Assert.True(aGood.IsDone);
        Assert.Null(aGood.RefusedBecause);
        string aPath = Path.Combine(typeof(BRepFill_OffsetWireTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                        .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", "case_3_wire2.brep");
        if (!File.Exists(aPath) || !BrepTools.Read(out Shape aShape, aPath))
        {
            return;
        }
        MakeWireOffset aNear = new();
        aNear.Init(global::Kerf.Geometry.JoinKind.Arc);
        aNear.AddWire(ShapeCasts.Wire(aShape));
        aNear.Perform(0.025 * Length(aShape));
        Assert.False(aNear.IsDone);
        Assert.Equal(OffsetWire.NotAtDistanceCode, aNear.RefusedBecause?.Code);
        var aPublic = global::Kerf.Offsets.OffsetOperations.Offset2D(aShape, 0.025 * Length(aShape));
        Assert.False(aPublic.IsSuccess);
        Assert.Equal(OffsetWire.NotAtDistanceCode, aPublic.Error!.Code.Value);
    }

    private static Compound Compound(params Shape[] theShapes)
    {
        global::Kerf.Engine.Topology.Brep.BrepBuilder aBuilder = new();
        Compound aCompound = new();
        aBuilder.MakeCompound(ref aCompound);
        foreach (Shape aShape in theShapes)
        {
            aBuilder.Add(aCompound, aShape);
        }
        return aCompound;
    }

    [Theory]
    [InlineData(1, 1)]
    [InlineData(3, 9)]
    [InlineData(5, 25)]
    [InlineData(6, 28)]
    [InlineData(218, 452)]
    [InlineData(2_000_000_000, 4_000_000_016L)]
    public void A_medial_axis_fails_after_twice_its_elements_and_16_passes(int theElements, long theLimit)
    {
        // decision 2266: OCCT's square of the elements where that is fewer; never more than an int holds
        Assert.Equal((int)Math.Min(theLimit, int.MaxValue), global::Kerf.Engine.Offsets.MedialAxis.Mat2d.PassLimit(theElements));
    }

    // Upstream 8f817f5da5's CollapsedOffsetReportsFailure, ported: a thin triangle (its vertices' tolerances 1e-4 and
    // 1e-3) offset inwards past its width. Its third edge runs against the wire's order, and the parallel was the one
    // outwards, a loop 8.37 long round a triangle 0.14 round, done, and a success through the public offset; it is refused
    // now, being on the wrong side (decision 2443). The same triangle with its edges in order has no parallel inwards, as
    // before
    [Fact]
    public void A_collapsed_offset_reports_failure()
    {
        Point3D[] aPoints = [new(13.9390666941141, 7.9420793981839504, 35.856828275703201),
                             new(13.9523335293328, 7.9409297860578096, 35.833849443048798),
                             new(13.912458477387499, 7.9435331519039503, 35.902915058972503)];
        double[] aTolerances = [1.0e-4, 1.0e-4, 1.0e-3];
        global::Kerf.Engine.Topology.Brep.BrepBuilder aBuilder = new();
        Vertex[] aVertices = new Vertex[3];
        for (int i = 0; i < 3; i++)
        {
            aBuilder.MakeVertex(ref aVertices[i], aPoints[i], aTolerances[i]);
        }
        Wire aSpine = new();
        aBuilder.MakeWire(ref aSpine);
        foreach ((int a, int b) in new[] { (0, 1), (2, 0), (2, 1) })
        {
            MakeEdge anEdge = new(aVertices[a], aVertices[b]);
            Assert.True(anEdge.IsDone);
            aBuilder.Add(aSpine, anEdge.Edge());
        }

        MakeWireOffset anOffset = new(aSpine);
        anOffset.Perform(-1.3157);
        Assert.False(anOffset.IsDone);
        Assert.Equal(OffsetWire.WrongSideCode, anOffset.RefusedBecause?.Code);
        var aPublic = global::Kerf.Offsets.OffsetOperations.Offset2D(aSpine, -1.3157);
        Assert.False(aPublic.IsSuccess);
        Assert.Equal(OffsetWire.WrongSideCode, aPublic.Error!.Code.Value);

        MakeWire anOrdered = new(new MakeEdge(aVertices[0], aVertices[1]).Edge(), new MakeEdge(aVertices[1], aVertices[2]).Edge(),
                                 new MakeEdge(aVertices[2], aVertices[0]).Edge());
        MakeWireOffset anOrderedOffset = new(anOrdered.Wire());
        anOrderedOffset.Perform(-1.3157);
        Assert.True(!anOrderedOffset.IsDone || Count(anOrderedOffset.Shape(), ShapeKind.Edge) == 0);
    }

    // tests/bugs/modalg_4/bug745_4: a rounded pocket offset inwards by 10, its parallel 511.416 long. The middle of the
    // parallel's first edge is level with two of the pocket's vertices, where a ray along the axis passes between the
    // polylines of two edges and the side check of decision 2443, with that ray alone, put the parallel outside
    [Fact]
    public void A_parallel_level_with_the_wires_vertices_is_on_its_side()
    {
        string aPath = Path.Combine(typeof(BRepFill_OffsetWireTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                        .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", "OCC745_pocket1.brep");
        if (!File.Exists(aPath) || !BrepTools.Read(out Shape aShape, aPath))
        {
            return;
        }
        MakeWireOffset anOffset = new(ShapeCasts.Face(aShape));
        anOffset.Perform(-10.0);
        Assert.True(anOffset.IsDone, anOffset.RefusedBecause?.Message);
        Assert.Equal(511.416, Length(anOffset.Shape()), 1.0e-3);
    }

    // Upstream 8f817f5da5's ClosedOffsetsKeepClosedWires, ported: the closed parallels of a square, each one closed wire,
    // valid, of the length it should be
    [Theory]
    [InlineData(-1.0)]
    [InlineData(1.0)]
    public void Closed_offsets_keep_closed_wires(double theDistance)
    {
        const double aSide = 10.0;
        MakeWireOffset anOffset = new(Square(aSide));
        anOffset.Perform(theDistance);
        Assert.True(anOffset.IsDone);
        Shape aResult = anOffset.Shape();
        Assert.False(aResult.IsDefault);
        Assert.True(new global::Kerf.Engine.Healing.Checks.Analyzer(aResult).IsValid());
        int aNbWires = 0;
        for (Explorer anExp = new(aResult, ShapeKind.Wire); anExp.More(); anExp.Next())
        {
            aNbWires++;
            Assert.Equal(global::Kerf.Engine.Healing.Checks.StatusCheck.NoError,
                         new global::Kerf.Engine.Healing.Checks.WireCheck(ShapeCasts.Wire(anExp.Current())).Closed());
        }
        Assert.Equal(1, aNbWires);
        double aLength = theDistance > 0.0 ? 4.0 * aSide + 2.0 * Math.PI * theDistance : 4.0 * (aSide + 2.0 * theDistance);
        Assert.Equal(aLength, Length(aResult), 1.0e-7);
    }

    // tests/offset/wire_closed_inside_0_025/B4 and 0_075/B4 (OCCT's known problems OCC23068 and OCC23748), and the same
    // wire at 1% and 5% of its length: the inward parallel of a closed wire had a wire that stopped at a vertex with one
    // edge, marked closed, which the closure check reads, so it was returned, a success through the public offset, a
    // wire open by up to 3.1 in a shape 5 across. Upstream 8f817f5da5 ends such a wire there, unclosed, so the offset
    // isn't done, as upstream's scripts now expect (decision 2442)
    [Theory]
    [InlineData(-0.01)]
    [InlineData(-0.025)]
    [InlineData(-0.05)]
    [InlineData(-0.075)]
    public void An_inward_offset_left_open_at_a_vertex_with_one_edge_is_refused(double theFraction)
    {
        string aPath = Path.Combine(typeof(BRepFill_OffsetWireTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                        .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", "offset_wire_018.brep");
        if (!File.Exists(aPath) || !BrepTools.Read(out Shape aShape, aPath))
        {
            return;
        }
        double aDistance = theFraction * Length(aShape);
        MakeWireOffset anOffset = new();
        anOffset.Init(global::Kerf.Geometry.JoinKind.Arc);
        anOffset.AddWire(ShapeCasts.Wire(aShape));
        anOffset.Perform(aDistance);
        Assert.False(anOffset.IsDone);
        Assert.False(global::Kerf.Offsets.OffsetOperations.Offset2D(aShape, aDistance).IsSuccess);
    }

    [Theory]
    [InlineData(global::Kerf.Geometry.JoinKind.Arc)]
    [InlineData(global::Kerf.Geometry.JoinKind.Intersection)]
    public void A_parallel_with_a_side_left_out_or_a_gap_its_corners_tolerance_hides_is_not_whole(global::Kerf.Geometry.JoinKind theJoin)
    {
        // Decision 83307. A whole parallel inside a dome, a line and a curve, lacks nothing
        Face aFace = new MakeFace(LineThenBezier(new Point3D(10, 8, 0), new Point3D(0, 8, 0), new Point3D(0, 0, 0)), true).Face();
        OffsetWire anOW = new(aFace, theJoin);
        anOW.Perform(0.5);
        Assert.True(anOW.IsDone, anOW.RefusedBecause?.Message);
        Assert.Null(anOW.Missing(anOW.Shape(), 0.5, 0, 0));

        // Without either side it lacks one, said at the spine's edge
        List<Edge> aSides = [];
        for (Explorer anExp = new(anOW.Shape(), ShapeKind.Edge); anExp.More(); anExp.Next())
        {
            aSides.Add(ShapeCasts.Edge(anExp.Current()));
        }
        Assert.Contains(aSides, e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Line);
        foreach (Edge aSide in aSides.Where(e => Length(e) > 2))
        {
            string? aLack = anOW.Missing(Compound([.. aSides.Where(e => !e.IsSame(aSide)).Select(e => (Shape)e)]), 0.5, 0, 0);
            Assert.Contains("leaves out a side", aLack);
        }

        // Two edges that share a vertex 0.02 from the end of one, its tolerance grown over it: valid, and a gap
        global::Kerf.Engine.Topology.Brep.BrepBuilder aBuilder = new();
        Vertex aCorner = new();
        aBuilder.MakeVertex(ref aCorner);
        aBuilder.UpdateVertex(aCorner, new Point3D(5, 0, 0), 0.03);
        Edge Between(Edge theEdge, Vertex theFrom, Vertex theTo)
        {
            Edge aCopy = ShapeCasts.Edge(theEdge.EmptyCopied());
            aBuilder.Add(aCopy, theFrom.Oriented(Orientation.Forward));
            aBuilder.Add(aCopy, theTo.Oriented(Orientation.Reversed));
            return aCopy;
        }
        Edge aFirst = Between(new MakeEdge(new Point3D(0, 0, 0), new Point3D(5, 0, 0)).Edge(), new MakeVertex(new Point3D(0, 0, 0)).Vertex(), aCorner);
        Edge aSecond = Between(new MakeEdge(new Point3D(5, 0.02, 0), new Point3D(5, 5, 0)).Edge(), aCorner, new MakeVertex(new Point3D(5, 5, 0)).Vertex());
        Assert.Contains("a gap of 0.02", anOW.Missing(Compound(aFirst, aSecond), 0.5, 0, 0));
    }
}
