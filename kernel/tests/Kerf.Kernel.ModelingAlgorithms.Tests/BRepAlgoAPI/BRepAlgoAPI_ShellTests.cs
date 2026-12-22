// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans;
using Kerf.Engine.Booleans.Api;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Kernel.TestHarness;
using static Kerf.Engine.Booleans.Operation;
using static Kerf.Topology.ShapeKind;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepAlgoAPI;

/// <summary>
/// The Boolean API shell of unit 6A (decision 579), now over unit 6F's builders: publication, frozen inputs,
/// histories, errors, the options struct and the functional twins, on disjoint and overlapping boxes.
/// </summary>
public class BRepAlgoAPI_ShellTests
{
    private static Shape Box(double x, double y = 0, double z = 0, double d = 1) =>
        new MakeBox(new Point3D(x, y, z), d, d, d).Shape();

    private static Shape UnfrozenBox(double x) =>
        new MakeBox(new Point3D(x, 0, 0), 1, 1, 1).InternalShape();

    private static double Volume(in Shape theShape)
    {
        Properties aProps = new();
        MassPropertiesBuilder.VolumeProperties(theShape, aProps);
        return aProps.Mass();
    }

    private static NCollection_List<Shape> List(params Shape[] theShapes) => new(theShapes);

    private static bool AllFrozen(in Shape theShape)
    {
        if (theShape.TShape() is { } aT && !aT.IsFrozen)
        {
            return false;
        }
        for (Iterator anIt = new(theShape); anIt.More(); anIt.Next())
        {
            if (!AllFrozen(anIt.Value()))
            {
                return false;
            }
        }
        return true;
    }

    private static HashSet<TShape> TShapes(in Shape theShape, ShapeKind theType)
    {
        HashSet<TShape> aSet = new(ReferenceEqualityComparer.Instance);
        for (Explorer anExp = new(theShape, theType); anExp.More(); anExp.Next())
        {
            aSet.Add(anExp.Current().TShape()!);
        }
        return aSet;
    }

    [Fact]
    public void Fuse_DisjointBoxes_SharesTheArgumentsAndFreezesTheResult()
    {
        Shape a = Box(0), b = Box(5);
        ShapeSnapshot sa = ShapeSnapshot.Of(a), sb = ShapeSnapshot.Of(b);

        var aFuse = new Fuse(a, b);
        Assert.True(aFuse.IsDone);
        Assert.False(aFuse.HasErrors);

        Shape anInternal = aFuse.InternalShape();
        Assert.False(anInternal.TShape()!.IsFrozen); // the internal read doesn't publish
        Shape aResult = aFuse.Shape();
        Assert.Equal(ShapeKind.Compound, aResult.Type);
        Assert.True(AllFrozen(aResult));

        // the result shares every argument sub-shape (nothing split)
        Assert.True(TShapes(aResult, ShapeKind.Face).SetEquals(TShapes(a, ShapeKind.Face).Concat(TShapes(b, ShapeKind.Face))));
        Assert.Equal(2, TShapes(aResult, ShapeKind.Solid).Count);

        sa.AssertUnchanged(a);
        sb.AssertUnchanged(b);
        Assert.False(aFuse.IsDeleted(a));
        Assert.False(aFuse.HasModified);
        Assert.Empty(aFuse.Modified(a));
        Assert.Empty(aFuse.Generated(a));
    }

    [Fact]
    public void Cut_DisjointTool_IsDeletedInTheHistory()
    {
        Shape a = Box(0), b = Box(5);
        var aCut = new Cut(a, b);
        Assert.True(aCut.IsDone);
        Shape aResult = aCut.Shape();
        Assert.Equal(TShapes(a, ShapeKind.Solid), TShapes(aResult, ShapeKind.Solid));
        Assert.True(aCut.IsDeleted(b));
        for (Explorer anExp = new(b, ShapeKind.Edge); anExp.More(); anExp.Next())
        {
            Assert.True(aCut.IsDeleted(anExp.Current()));
        }
        Assert.False(aCut.IsDeleted(a));
        Assert.True(aCut.HasDeleted);

        History aHistory = aCut.History()!;
        Assert.True(aHistory.IsRemoved(b));
        Assert.True(AllFrozen(aResult));
    }

    [Fact]
    public void Cut21_ThroughTheConstructorFlag_KeepsTheTool()
    {
        Shape a = Box(0), b = Box(5);
        var aFiller = new PaveFiller();
        aFiller.SetArguments(List(a, b));
        aFiller.Perform();
        Assert.False(aFiller.HasErrors);

        var aCut = new Cut(a, b, aFiller, false);
        Assert.Equal(Operation.CUT21, aCut.Operation());
        Assert.True(aCut.IsDone);
        Assert.Equal(TShapes(b, ShapeKind.Solid), TShapes(aCut.Shape(), ShapeKind.Solid));
        Assert.True(aCut.IsDeleted(a));
    }

    [Fact]
    public void Common_Disjoint_IsEmpty()
    {
        var aCommon = new Common(Box(0), Box(5));
        Assert.True(aCommon.IsDone);
        Shape aResult = aCommon.Shape();
        Assert.Equal(ShapeKind.Compound, aResult.Type);
        Assert.False(new Iterator(aResult).More());
    }

    [Fact]
    public void UnfrozenInputs_ThroughTheClassApi_AreNotWritten()
    {
        Shape a = UnfrozenBox(0), b = UnfrozenBox(5);
        string ta = BRepTextComparison.Write(a), tb = BRepTextComparison.Write(b);
        var aFuse = new Fuse(a, b);
        Assert.True(aFuse.IsDone);
        // as in OCCT, putting an unfrozen argument into the result clears its Free flag (TopoDS_Builder::Add); nothing
        // else changes
        BRepTextDiff da = BRepTextComparison.Compare(ta, BRepTextComparison.Write(a));
        Assert.True(da.IsIdenticalMaskingFree, da.ToString());
        Assert.Equal(1, da.FreeFlagDifferences);
        Assert.True(BRepTextComparison.Compare(tb, BRepTextComparison.Write(b)).IsIdenticalMaskingFree);
        Assert.False(a.TShape()!.IsFrozen); // the class API doesn't freeze its inputs until the result is published
        aFuse.Shape();
        Assert.True(a.TShape()!.IsFrozen); // the published result shares them
    }

    [Fact]
    public void ModifiedAndHistory_FreezeTheWholeResult()
    {
        var aFuse = new Fuse(UnfrozenBox(0), UnfrozenBox(5));
        Assert.False(aFuse.InternalShape().TShape()!.IsFrozen);
        aFuse.Modified(aFuse.Shape1());
        Assert.True(AllFrozen(aFuse.InternalShape()));

        var aFuse2 = new Fuse(UnfrozenBox(0), UnfrozenBox(5));
        Assert.NotNull(aFuse2.History());
        Assert.True(AllFrozen(aFuse2.InternalShape()));

        var aFuse3 = new Fuse(UnfrozenBox(0), UnfrozenBox(5));
        Assert.Empty(aFuse3.SectionEdges());
        Assert.True(AllFrozen(aFuse3.InternalShape()));
    }

    [Fact]
    public void History_NotFilled_IsNull()
    {
        var aFuse = new Fuse();
        aFuse.SetArguments(List(Box(0)));
        aFuse.SetTools(List(Box(5)));
        aFuse.SetToFillHistory(false);
        aFuse.Build();
        Assert.True(aFuse.IsDone);
        Assert.False(aFuse.HasHistory);
        Assert.Null(aFuse.History());
        Assert.False(aFuse.IsDeleted(aFuse.Shape2()));
    }

    [Fact]
    public void GeneralFuse_TwoArguments_And_OneArgumentFails()
    {
        var aGF = new BuilderAlgo();
        aGF.SetArguments(List(Box(0), Box(5)));
        aGF.Build();
        Assert.True(aGF.IsDone);
        Assert.Equal(2, TShapes(aGF.Shape(), ShapeKind.Solid).Count);

        // OCCT's BOPAlgo_Builder::CheckData wants two arguments
        var aGF1 = new BuilderAlgo();
        aGF1.SetArguments(List(Box(0)));
        aGF1.Build();
        Assert.False(aGF1.IsDone);
        Assert.True(aGF1.HasError(typeof(AlertTooFewArguments)));
    }

    [Fact]
    public void Errors_TooFewArguments_BOPNotSet_NullInput()
    {
        var aBOP = new BooleanOperation();
        aBOP.SetArguments(List(Box(0)));
        aBOP.Build();
        Assert.True(aBOP.HasError(typeof(AlertTooFewArguments)));
        Assert.True(aBOP.Shape().IsDefault); // OCCT's BRepAlgoAPI_Algo::Shape() doesn't check IsDone

        aBOP.SetTools(List(Box(5)));
        aBOP.Build();
        Assert.True(aBOP.HasError(typeof(AlertBopNotSet)));
        using (StringWriter aText = new())
        {
            aBOP.DumpErrors(aText);
            Assert.Equal("BOPAlgo_AlertBOPNotSet\n", aText.ToString());
        }

        var aFuse = new Fuse(Box(0), new Shape());
        Assert.True(aFuse.HasError(typeof(AlertNullInputShapes)));
        Assert.False(aFuse.IsDone);
    }

    [Fact]
    public void InterferingArguments_FuseOverlappingBoxes()
    {
        // unit 6E's pave filler intersects them and unit 6F's builders build the result
        Shape a = Box(0), b = Box(0.5);
        ShapeSnapshot sa = ShapeSnapshot.Of(a), sb = ShapeSnapshot.Of(b);
        var aFuse = new Fuse(a, b);
        Assert.False(aFuse.HasErrors);
        Assert.True(aFuse.IsDone);
        Shape aResult = aFuse.Shape();
        Assert.True(AllFrozen(aResult));
        Assert.Equal(1.5, Volume(aResult), 1e-9);
        Assert.Single(TShapes(aResult, ShapeKind.Solid));
        // the frozen arguments are worked on non-destructively: unchanged
        sa.AssertUnchanged(a);
        sb.AssertUnchanged(b);
        // faces crossing the other box are split (modified); a's face inside b is deleted. As in OCCT, the fused
        // solid is built by BOPAlgo_BOP::BuildSolid, not an image of an argument solid, so no solid is "modified"
        Assert.Empty(aFuse.Modified(new Explorer(a, ShapeKind.Solid).Current()));
        Assert.True(aFuse.HasModified);
        Assert.True(aFuse.HasDeleted);
    }

    [Fact]
    public void Cut_ToolOfLowerDimension_IsNotAllowed()
    {
        // OCCT's BOPAlgo_BOP::CheckData: the tools' smallest dimension must be at least the objects' largest
        Shape aFace = new MakeFace(new Plane3D(new Point3D(10, 10, 10), new Direction3D(0, 0, 1)), 0, 1, 0, 1).Shape();
        var aCut = new Cut(Box(0), aFace);
        Assert.True(aCut.HasError(typeof(AlertBopNotAllowed)));
    }

    [Fact]
    public void Splitter_KeepsTheObjects()
    {
        Shape a = Box(0), b = Box(5);
        var aSplitter = new SplitterOperation();
        aSplitter.SetArguments(List(a));
        aSplitter.SetTools(List(b));
        aSplitter.Build();
        Assert.True(aSplitter.IsDone);
        Assert.Equal(TShapes(a, ShapeKind.Solid), TShapes(aSplitter.Shape(), ShapeKind.Solid));
        Assert.True(aSplitter.IsDeleted(b));

        var aNone = new SplitterOperation();
        aNone.SetArguments(List(a));
        aNone.Build();
        Assert.True(aNone.HasError(typeof(AlertTooFewArguments)));
    }

    [Fact]
    public void Section_Constructors_DisjointGiveEmptyCompounds()
    {
        Shape a = Box(0);
        Plane3D aFar = new(new Point3D(0, 0, 10), new Direction3D(0, 0, 1));

        var s1 = new SectionOperation(a, Box(5));
        Assert.True(s1.IsDone);
        Assert.False(new Iterator(s1.Shape()).More());
        Assert.True(s1.IsDeleted(a));

        // a plane becomes an unbounded face; one far from the box doesn't interfere, one through it does
        var s2 = new SectionOperation(a, aFar);
        Assert.Equal(ShapeKind.Face, s2.Shape2().Type);
        Assert.True(s2.IsDone);
        Assert.False(new Iterator(s2.Shape()).More());

        var s2b = new SectionOperation(a, new Plane3D(new Point3D(0, 0, 0.5), new Direction3D(0, 0, 1)));
        Assert.True(s2b.IsDone);
        Assert.Equal(4, TShapes(s2b.Shape(), ShapeKind.Edge).Count);

        var s3 = new SectionOperation(new PlaneSurface(aFar), a);
        Assert.Equal(ShapeKind.Face, s3.Shape1().Type);
        Assert.True(s3.IsDone);

        var s4 = new SectionOperation(new PlaneSurface(aFar), new PlaneSurface(new Plane3D(new Point3D(), new Direction3D(1, 0, 0))), false);
        Assert.Equal(ShapeKind.Face, s4.Shape1().Type);
        Assert.False(s4.IsDone);

        var s5 = new SectionOperation(a, Box(5), false);
        Assert.False(s5.IsDone);
        s5.Approximation(true);
        s5.ComputePCurveOn1(true);
        s5.ComputePCurveOn2(true);
        s5.Init1(Box(0, 3));
        s5.Init2(Box(9));
        s5.Build();
        Assert.True(s5.IsDone);
        Assert.False(s5.HasAncestorFaceOn1(new Shape(), out Shape aF));
        Assert.True(aF.IsDefault);
    }

    [Fact]
    public void Options_DefaultsAndEquality()
    {
        AlgoApiOptions o = new();
        Assert.Equal(global::Kerf.Engine.Foundation.Precision.Confusion(), o.FuzzyValue);
        Assert.Equal(global::Kerf.Booleans.CoincidentFaces.None, o.Glue);
        Assert.False(o.UseOBB);
        Assert.True(o.CheckInverted);
        Assert.False(o.RunParallel);
        Assert.False(o.NonDestructive);
        Assert.False(o.Simplify);
        Assert.NotEqual(o, default);

        AlgoApiOptions p = new() { FuzzyValue = 1e-5, RunParallel = true };
        AlgoApiOptions q = new() { FuzzyValue = 1e-5, RunParallel = true };
        Assert.Equal(p, q);
        Assert.True(p == q);
        Assert.Equal(p.GetHashCode(), q.GetHashCode());
        Assert.NotEqual(o, p);
        Assert.True(o != p);

        AlgoApiOptions n1 = new() { FuzzyValue = double.NaN }, n2 = new() { FuzzyValue = double.NaN };
        Assert.Equal(n1, n2);

        Dictionary<AlgoApiOptions, int> aCache = new() { [p] = 1 };
        Assert.Equal(1, aCache[q]);
        Assert.Contains("FuzzyValue=1E-05", p.ToString());
        Assert.False(new AlgoApiOptions { Glue = global::Kerf.Booleans.CoincidentFaces.Full }.Equals(o));
    }

    [Fact]
    public void Twins_FrozenResultAndHistory_FreezeTheirInputs()
    {
        Shape a = UnfrozenBox(0), b = UnfrozenBox(5);
        string ta = BRepTextComparison.Write(a);
        Shape aCut = Kerf.Engine.Booleans.Api.BRepAlgoApi.Cut([a], [b], new AlgoApiOptions(), out History aHistory);
        Assert.True(AllFrozen(aCut));
        Assert.True(AllFrozen(a));
        Assert.True(AllFrozen(b));
        // frozen before the operation: not even the Free flag changes (decision 577)
        Assert.Equal(ta, BRepTextComparison.Write(a));
        Assert.True(aHistory.IsRemoved(b));
        Assert.False(aHistory.IsRemoved(a));

        Shape aFuse = Kerf.Engine.Booleans.Api.BRepAlgoApi.Fuse([Box(0)], [Box(5)], new AlgoApiOptions { RunParallel = true });
        Assert.Equal(2, TShapes(aFuse, ShapeKind.Solid).Count);
        Shape aCommon = Kerf.Engine.Booleans.Api.BRepAlgoApi.Common([Box(0)], [Box(5)], new AlgoApiOptions());
        Assert.False(new Iterator(aCommon).More());
        Shape aSplit = Kerf.Engine.Booleans.Api.BRepAlgoApi.Split([a], [b], new AlgoApiOptions(), out History aSplitHistory);
        Assert.Equal(TShapes(a, ShapeKind.Solid), TShapes(aSplit, ShapeKind.Solid));
        Assert.True(aSplitHistory.IsRemoved(b));
        Shape aSection = Kerf.Engine.Booleans.Api.BRepAlgoApi.Section([a], [b], new AlgoApiOptions(), new SectionAttribute(true, true, true));
        Assert.False(new Iterator(aSection).More());
    }

    [Fact]
    public void Twins_Errors_ThrowWithTheReport()
    {
        // FUSE needs arguments of the same dimension (BOPAlgo_BOP::CheckData)
        Shape aFace = new MakeFace(new Plane3D(new Point3D(10, 10, 10), new Direction3D(0, 0, 1)), 0, 1, 0, 1).Shape();
        var anError = EngineAssert.Throws<BooleanFailureException>(
            () => Kerf.Engine.Booleans.Api.BRepAlgoApi.Fuse([Box(0)], [aFace], new AlgoApiOptions()));
        Assert.Contains("BOPAlgo_AlertBOPNotAllowed", anError.Message);
        Assert.True(anError.Report().HasAlert(typeof(AlertBopNotAllowed), global::Kerf.Engine.Foundation.Gravity.Fail));
        Assert.IsAssignableFrom<global::Kerf.Engine.Foundation.NotDoneException>(anError);

        EngineAssert.Throws<BooleanFailureException>(() => Kerf.Engine.Booleans.Api.BRepAlgoApi.Cut([Box(0)], [], new AlgoApiOptions()));
    }

    [Fact]
    public void Twin_MatchesTheClassResult_Canonically()
    {
        Shape a = Box(0), b = Box(5), c = Box(0, 7);
        var aFuse = new Fuse();
        aFuse.SetArguments(List(a, c));
        aFuse.SetTools(List(b));
        aFuse.Build();
        Shape aClass = aFuse.Shape();
        Shape aTwin = Kerf.Engine.Booleans.Api.BRepAlgoApi.Fuse([a, c], [b], new AlgoApiOptions());
        CanonicalShapeComparer.AssertIdentical(aClass, aTwin);
    }

    [Fact]
    public void Parallel_GivesTheSerialResult()
    {
        Shape[] aBoxes = [.. Enumerable.Range(0, 12).Select(i => Box(3 * (i % 4), 3 * (i / 4)))];
        DeterminismHarness.AssertSerialEqualsParallel([.. aBoxes], () =>
        {
            var aFuse = new Fuse();
            aFuse.SetArguments(List(aBoxes[..6]));
            aFuse.SetTools(List(aBoxes[6..]));
            aFuse.SetRunParallel(true);
            aFuse.Build();
            Assert.True(aFuse.IsDone);
            return (aFuse.Shape(), aFuse.History());
        });
    }

    [Fact]
    public void Options_Forwarded()
    {
        var aFuse = new Fuse();
        Assert.Equal(global::Kerf.Engine.Foundation.Precision.Confusion(), aFuse.FuzzyValue());
        aFuse.SetFuzzyValue(1e-12);
        Assert.Equal(global::Kerf.Engine.Foundation.Precision.Confusion(), aFuse.FuzzyValue());
        aFuse.SetFuzzyValue(1e-3);
        Assert.Equal(1e-3, aFuse.FuzzyValue());
        aFuse.SetUseOBB(true);
        Assert.True(aFuse.UseOBB());
        aFuse.SetRunParallel(true);
        Assert.True(aFuse.RunParallel());
        aFuse.SetGlue(global::Kerf.Booleans.CoincidentFaces.Partial);
        Assert.Equal(global::Kerf.Booleans.CoincidentFaces.Partial, aFuse.Glue());
        aFuse.SetNonDestructive(true);
        Assert.True(aFuse.NonDestructive());
        aFuse.SetCheckInverted(false);
        Assert.False(aFuse.CheckInverted());
        Assert.False(aFuse.HasWarnings);
        aFuse.ClearWarnings();
        Assert.NotNull(aFuse.GetReport());
    }

    [Fact]
    public void BuilderSetArguments_Twice_KeepsNothing_OcctIssue()
    {
        // OCCT: BOPAlgo_Builder::SetArguments clears the arguments but not the fence of added ones, so setting the same
        // arguments again leaves none (occt-issues.md, unit 6A)
        Shape a = Box(0), b = Box(5);
        var aBuilder = new BooleanBuilder();
        aBuilder.SetArguments(List(a, b));
        Assert.Equal(2, aBuilder.Arguments().Extent());
        aBuilder.SetArguments(List(a, b));
        Assert.Equal(0, aBuilder.Arguments().Extent());
    }

    [Theory]
    [InlineData(0.05)]
    [InlineData(0.5)]
    [InlineData(1.0)]
    [InlineData(1.2)]
    [InlineData(2.0)]
    public void Cylinders_whose_axes_are_nearly_parallel_are_cut(double theDegrees)
    {
        // OCCT #1633: natively Common is empty and Cut removes nothing from about 0.05 to 1.1 degrees, with no error.
        Shape anA = new ApiMakeCylinder(new Frame3D(new Point3D(0, -20, 0), new Direction3D(0, 1, 0)), 15.0, 40.0).Shape();
        double t = theDegrees * Math.PI / 180;
        Shape aB = new ApiMakeCylinder(new Frame3D(new Point3D(-13.0, -5.5 * Math.Cos(t), -15.0 - 5.5 * Math.Sin(t)),
                                                   new Direction3D(0, Math.Cos(t), Math.Sin(t))), 7.0, 11.0).Shape();
        double aVolume = MassPropertiesBuilder.VolumeProperties(aB).Mass();
        var aCommon = new Common(anA, aB);
        var aCut = new Cut(aB, anA);
        double aCommonVolume = MassPropertiesBuilder.VolumeProperties(aCommon.Shape()).Mass();
        double aCutVolume = MassPropertiesBuilder.VolumeProperties(aCut.Shape()).Mass();
        Assert.True(new Kerf.Engine.Healing.Checks.Analyzer(aCommon.Shape()).IsValid());
        Assert.True(new Kerf.Engine.Healing.Checks.Analyzer(aCut.Shape()).IsValid());
        Assert.True(aCommonVolume > 130.0 && aCommonVolume < 150.0, $"common {aCommonVolume}");
        Assert.Equal(aVolume, aCommonVolume + aCutVolume, 1.0e-3);
    }
}
