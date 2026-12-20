// Port of: src/ModelingAlgorithms/TKOffset/GTests/BRepOffset_MakeOffset_Test.cxx
// Port of: src/ModelingAlgorithms/TKOffset/GTests/BRepOffsetAPI_MakeThickSolid_Test.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2025-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Api;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Measurement;
using Kerf.Engine.Offsets;
using Kerf.Engine.Offsets.Api;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Engine.Offsets.OffsetMode;
using static Kerf.Geometry.JoinKind;
using static Kerf.Topology.ShapeKind;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>OCCT's GTests of BRepOffset_MakeOffset: thick solids of lofts, primitives and a Boolean result.</summary>
public class BRepOffset_MakeOffset_Test
{
    //=================================================================================================
    // Helper function to create a circular wire
    //=================================================================================================
    private static Wire MakeCircularWire(in Point3D theCenter, in Direction3D theNormal, double theRadius)
    {
        Frame3D anAxis = new(theCenter, theNormal);
        Circle3D aCirc = new(anAxis, theRadius);
        MakeEdge anEdgeMaker = new(aCirc);
        if (!anEdgeMaker.IsDone)
        {
            return new Wire();
        }
        MakeWire aWireMaker = new(anEdgeMaker.Edge());
        return aWireMaker.IsDone ? aWireMaker.Wire() : new Wire();
    }

    //=================================================================================================
    // Helper function to create a rectangular wire
    //=================================================================================================
    private static Wire MakeRectangularWire(in Point3D theCenter, in Direction3D theNormal, double theWidth, double theHeight)
    {
        // Create rectangle centered at theCenter in a plane with theNormal
        Frame3D anAxis = new(theCenter, theNormal);
        Direction3D aXDir = anAxis.XDirection;
        Direction3D aYDir = anAxis.YDirection;

        double aHalfW = theWidth / 2.0;
        double aHalfH = theHeight / 2.0;

        Point3D aP1 = theCenter.Translated(new Vector3D(aXDir) * (-aHalfW) + new Vector3D(aYDir) * (-aHalfH));
        Point3D aP2 = theCenter.Translated(new Vector3D(aXDir) * (aHalfW) + new Vector3D(aYDir) * (-aHalfH));
        Point3D aP3 = theCenter.Translated(new Vector3D(aXDir) * (aHalfW) + new Vector3D(aYDir) * (aHalfH));
        Point3D aP4 = theCenter.Translated(new Vector3D(aXDir) * (-aHalfW) + new Vector3D(aYDir) * (aHalfH));

        MakeWire aWireMaker = new();
        aWireMaker.Add(new MakeEdge(aP1, aP2).Edge());
        aWireMaker.Add(new MakeEdge(aP2, aP3).Edge());
        aWireMaker.Add(new MakeEdge(aP3, aP4).Edge());
        aWireMaker.Add(new MakeEdge(aP4, aP1).Edge());
        return aWireMaker.IsDone ? aWireMaker.Wire() : new Wire();
    }

    //=================================================================================================
    // Helper function to create an elliptical wire
    //=================================================================================================
    private static Wire MakeEllipticalWire(in Point3D theCenter, in Direction3D theNormal, double theMajorRadius,
                                                  double theMinorRadius)
    {
        Frame3D anAxis = new(theCenter, theNormal);
        Ellipse3D anEllipse = new(anAxis, theMajorRadius, theMinorRadius);
        MakeEdge anEdgeMaker = new(anEllipse);
        if (!anEdgeMaker.IsDone)
        {
            return new Wire();
        }
        MakeWire aWireMaker = new(anEdgeMaker.Edge());
        return aWireMaker.IsDone ? aWireMaker.Wire() : new Wire();
    }

    //=================================================================================================
    // Helper function to create a polygonal wire (regular polygon)
    //=================================================================================================
    private static Wire MakePolygonalWire(in Point3D theCenter, in Direction3D theNormal, double theRadius, int theNbSides)
    {
        Frame3D anAxis = new(theCenter, theNormal);
        Direction3D aXDir = anAxis.XDirection;
        Direction3D aYDir = anAxis.YDirection;

        MakePolygon aPolygon = new();
        for (int i = 0; i <= theNbSides; ++i)
        {
            double anAngle = 2.0 * Math.PI * i / theNbSides;
            Point3D aPnt = theCenter.Translated(new Vector3D(aXDir) * theRadius * Math.Cos(anAngle)
                                               + new Vector3D(aYDir) * theRadius * Math.Sin(anAngle));
            aPolygon.Add(aPnt);
        }
        aPolygon.Close();
        return aPolygon.IsDone ? aPolygon.Wire() : new Wire();
    }

    private static Shape Loft(bool theRuled, params Wire[] theWires)
    {
        ThruSections aLoftMaker = new(true, theRuled);
        foreach (Wire aW in theWires)
        {
            Assert.False(aW.IsDefault, "Failed to create wire");
            aLoftMaker.AddWire(aW);
        }
        aLoftMaker.Build();
        Assert.True(aLoftMaker.IsDone, "Failed to create loft");
        Shape aShape = aLoftMaker.Shape();
        Assert.False(aShape.IsDefault, "Loft shape is null");
        return aShape;
    }

    // The thick solid, mitred (OCCT's intersection join), or null where its straight mitre can't be built exactly and the
    // engine refuses it (decision 2898; review 2 of fix/straight-mitre: the engine is strict, with no OCCT continuation to
    // fall back on): a curved loft face carried on along its tangent past its rim, whose offset surface has no B-spline within
    // the tolerance. These tests pin OCCT's mixed-connectivity regression, which a refusal doesn't hit
    private static MakeThickSolid? Thick(in Shape theShape, double theOffset, bool theInter = false)
    {
        NCollection_List<Shape> aFacesToRemove = new();
        MakeThickSolid aThickMaker = new();
        try
        {
            aThickMaker.MakeThickSolidByJoin(theShape, aFacesToRemove, theOffset, 1.0e-3, global::Kerf.Engine.Offsets.OffsetMode.Skin, theInter, false,
                                             Intersection);
            aThickMaker.Build();
        }
        catch (global::Kerf.Engine.Geometry.Library.StraightNotExactException)
        {
            return null;
        }
        return aThickMaker;
    }

    // What the engine does with a thick solid, pinned so that a move either way shows (review 3 of fix/straight-mitre, NIT 4):
    // "refused" (StraightNotExactException: a face to be carried on straight past a parting edge has no exact straight
    // continuation, decision 2898), "done" (then checked by a figure of its own) or "not done" (OCCT's own failure)
    private static string Outcome(MakeThickSolid? theMaker) => theMaker is null ? "refused" : theMaker.IsDone ? "done" : "not done";

    // Refused, and why: each of these lofts is offset outwards, so its lofted faces part at their convex edges (the rims, and
    // a ruled loft's edges from the circle to the polygon's corners) and are carried on straight past them; the lofted face's
    // offset surface (the offset of a B-spline that isn't developable: its normal turns along its lines, or its isos across
    // the edge aren't lines of curvature) has no exact straight continuation there (`ExtendSurfStraight` throws), so the
    // engine refuses it rather than build OCCT's continuation round the curve (decision 2898; review 2: no fallback)
    private const string NoExactContinuation = "refused";

    private static readonly Direction3D Z = new(0, 0, 1);

    // This test reproduces a regression introduced by commit 44be1230391
    // where a "mixed connectivity" error is incorrectly reported for valid loft geometry.
    [Fact]
    public void ThickSolid_CircleToRectangleLoft()
    {
        Shape aLoftShape = Loft(false, MakeCircularWire(new Point3D(0, 0, 0), Z, 50.0),
                                       MakeRectangularWire(new Point3D(0, 0, 100), Z, 80.0, 60.0));
        Assert.True(new Analyzer(aLoftShape).IsValid(), "Loft shape is not valid");

        MakeThickSolid? aThickMaker = Thick(aLoftShape, 2.0);
        Assert.Equal(NoExactContinuation, Outcome(aThickMaker));
        if (aThickMaker is null)
        {
            return;
        }
        Shape aThickShape = aThickMaker.Shape();
        // Note: Shape may be null even if IsDone() is true in some edge cases
        if (!aThickShape.IsDefault)
        {
            Assert.True(new Analyzer(aThickShape).IsValid(), "Thick solid shape is not valid");
        }
    }

    // Intersection mode was specifically mentioned in the original bug report (0030055)
    [Fact]
    public void ThickSolid_CircleToRectangleLoft_IntersectionMode()
    {
        Shape aLoftShape = Loft(false, MakeCircularWire(new Point3D(0, 0, 0), Z, 50.0),
                                       MakeRectangularWire(new Point3D(0, 0, 100), Z, 80.0, 60.0));
        MakeThickSolid? aThickMaker = Thick(aLoftShape, 2.0, true);
        Assert.Equal(NoExactContinuation, Outcome(aThickMaker));
        if (aThickMaker is null)
        {
            return;
        }
        Shape aThickShape = aThickMaker.Shape();
        if (!aThickShape.IsDefault)
        {
            Assert.True(new Analyzer(aThickShape).IsValid(), "Thick solid shape is not valid");
        }
    }

    [Fact]
    public void ThickSolid_SimpleBox_Baseline()
    {
        Shape aShape = Loft(true, MakeRectangularWire(new Point3D(0, 0, 0), Z, 100.0, 100.0),
                                   MakeRectangularWire(new Point3D(0, 0, 50), Z, 100.0, 100.0));
        MakeThickSolid? aThickMaker = Thick(aShape, 2.0);
        Assert.NotNull(aThickMaker);
        Assert.True(aThickMaker.IsDone, "ThickSolid on simple ruled solid failed");
        Assert.False(aThickMaker.Shape().IsDefault, "Thick solid shape is null");
    }

    [Fact]
    public void ThickSolid_CircleToEllipseLoft()
    {
        Shape aLoftShape = Loft(false, MakeCircularWire(new Point3D(0, 0, 0), Z, 50.0),
                                       MakeEllipticalWire(new Point3D(0, 0, 100), Z, 60.0, 40.0));
        Assert.Equal(NoExactContinuation, Outcome(Thick(aLoftShape, 2.0)));
    }

    [Fact]
    public void ThickSolid_CircleToHexagonLoft()
    {
        Shape aLoftShape = Loft(false, MakeCircularWire(new Point3D(0, 0, 0), Z, 50.0),
                                       MakePolygonalWire(new Point3D(0, 0, 100), Z, 50.0, 6));
        Assert.Equal(NoExactContinuation, Outcome(Thick(aLoftShape, 2.0)));
    }

    [Fact]
    public void ThickSolid_CircleToSquareLoft()
    {
        Shape aLoftShape = Loft(false, MakeCircularWire(new Point3D(0, 0, 0), Z, 50.0),
                                       MakeRectangularWire(new Point3D(0, 0, 100), Z, 80.0, 80.0));
        Assert.Equal(NoExactContinuation, Outcome(Thick(aLoftShape, 2.0)));
    }

    [Fact]
    public void ThickSolid_EllipseToRectangleLoft()
    {
        Shape aLoftShape = Loft(false, MakeEllipticalWire(new Point3D(0, 0, 0), Z, 60.0, 30.0),
                                       MakeRectangularWire(new Point3D(0, 0, 100), Z, 100.0, 50.0));
        Assert.Equal(NoExactContinuation, Outcome(Thick(aLoftShape, 2.0)));
    }

    [Fact]
    public void ThickSolid_ThreeSectionLoft()
    {
        Shape aLoftShape = Loft(false, MakeCircularWire(new Point3D(0, 0, 0), Z, 40.0),
                                       MakeEllipticalWire(new Point3D(0, 0, 50), Z, 50.0, 35.0),
                                       MakeRectangularWire(new Point3D(0, 0, 100), Z, 80.0, 60.0));
        Assert.Equal(NoExactContinuation, Outcome(Thick(aLoftShape, 2.0)));
    }

    [Fact]
    public void ThickSolid_CircleToRectangleLoft_Ruled()
    {
        Shape aLoftShape = Loft(true, MakeCircularWire(new Point3D(0, 0, 0), Z, 50.0),
                                       MakeRectangularWire(new Point3D(0, 0, 100), Z, 80.0, 60.0));
        Assert.Equal(NoExactContinuation, Outcome(Thick(aLoftShape, 2.0)));
    }

    [Fact]
    public void ThickSolid_CircleToRectangleLoft_SmallOffset()
    {
        Shape aLoftShape = Loft(false, MakeCircularWire(new Point3D(0, 0, 0), Z, 50.0),
                                       MakeRectangularWire(new Point3D(0, 0, 100), Z, 80.0, 60.0));
        Assert.Equal(NoExactContinuation, Outcome(Thick(aLoftShape, 0.5)));
    }

    [Fact]
    public void ThickSolid_CircleToRectangleLoft_LargeOffset()
    {
        Shape aLoftShape = Loft(false, MakeCircularWire(new Point3D(0, 0, 0), Z, 50.0),
                                       MakeRectangularWire(new Point3D(0, 0, 100), Z, 80.0, 60.0));
        Assert.Equal(NoExactContinuation, Outcome(Thick(aLoftShape, 10.0)));
    }

    [Fact]
    public void ThickSolid_CircleToRectangleLoft_NegativeOffset()
    {
        Shape aLoftShape = Loft(false, MakeCircularWire(new Point3D(0, 0, 0), Z, 50.0),
                                       MakeRectangularWire(new Point3D(0, 0, 100), Z, 80.0, 60.0));
        MakeThickSolid? aThickMaker = Thick(aLoftShape, -2.0);

        // Done by OCCT's account but broken, OCCT's own fault and not this branch's: inwards every edge of the loft is convex,
        // so the offsets overlap there and nothing is carried on straight. Until kernel decision 97001 the result was 4
        // faces of no volume (-2.4e-4 for a loft of 630069); now an edge whose curve on a face SameParameter kept is stated
        // at its distance measured on every knot span rather than at 23 samples, the offset goes another way and gives 7
        // faces of 549851.2, still not valid. Pinned as it is, so a fix shows
        Assert.Equal("done", Outcome(aThickMaker));
        Assert.False(new Analyzer(aThickMaker!.Shape()).IsValid(), "the inward thick loft is now valid: check its volume and pin it");
        int aFaces = 0;
        for (var anExp = new Explorer(aThickMaker.Shape(), ShapeKind.Face); anExp.More(); anExp.Next())
        {
            aFaces++;
        }
        Assert.Equal(7, aFaces);
        Assert.Equal(549851.2252, MassPropertiesBuilder.VolumeProperties(aThickMaker.Shape()).Mass(), 1e-3);
    }

    [Fact]
    public void ThickSolid_Cylinder_Baseline()
    {
        Shape aCylinder = new ApiMakeCylinder(50.0, 100.0).Shape();
        MakeThickSolid? aThickMaker = Thick(aCylinder, 2.0);
        Assert.NotNull(aThickMaker);
        Assert.True(aThickMaker.IsDone, "ThickSolid on cylinder failed");
        Assert.True(new Analyzer(aThickMaker.Shape()).IsValid(), "Thick cylinder is not valid");
    }

    [Fact]
    public void ThickSolid_Sphere_Baseline()
    {
        Shape aSphere = new MakeSphere(50.0).Shape();
        MakeThickSolid? aThickMaker = Thick(aSphere, 2.0);
        Assert.NotNull(aThickMaker);
        Assert.True(aThickMaker.IsDone, "ThickSolid on sphere failed");
        Assert.True(new Analyzer(aThickMaker.Shape()).IsValid(), "Thick sphere is not valid");
    }

    [Fact]
    public void ThickSolid_FusedBoxCylinder()
    {
        Shape aBox = new MakeBox(100.0, 100.0, 50.0).Shape();
        Shape aCyl = new ApiMakeCylinder(new Frame3D(new Point3D(50, 50, 50), new Direction3D(0, 0, 1)), 30.0, 50.0).Shape();
        Fuse aFuser = new(aBox, aCyl);
        Assert.True(aFuser.IsDone, "Failed to fuse shapes");
        MakeThickSolid? aThickMaker = Thick(aFuser.Shape(), 2.0);

        // Done, and exact: the box carried on as planes to 104 x 104 x 54, and the cylinder r 32 from the box's offset top
        // (z 52) to its own (z 102), the cylinder's lines carried on straight to its top; nothing curved need be carried on.
        // With no face removed the skin is the offset's shell, reversed (as the cylinder's: -pi 52^2 104), so its volume is
        // the closed form's, negated
        Assert.Equal("done", Outcome(aThickMaker));
        double anExact = 104.0 * 104.0 * 54.0 + Math.PI * 32.0 * 32.0 * 50.0;
        Assert.Equal(-anExact, MassPropertiesBuilder.VolumeProperties(aThickMaker!.Shape()).Mass(), 1e-9 * anExact);
    }

    // Tests that the algorithm doesn't crash on very thin lofts where edges may not have valid PCurves on all faces.
    [Fact]
    public void ThickSolid_CircleToRectangle_ThinLoft()
    {
        Shape aLoftShape = Loft(false, MakeCircularWire(new Point3D(0, 0, 0), Z, 50.0),
                                       MakeRectangularWire(new Point3D(0, 0, 10), Z, 80.0, 60.0));
        // OCCT: the operation may or may not succeed on very thin geometry, but it must not crash
        Assert.Equal(NoExactContinuation, Outcome(Thick(aLoftShape, 1.0)));
    }

    [Fact]
    public void ThickSolid_CircleToRectangle_TallLoft()
    {
        Shape aLoftShape = Loft(false, MakeCircularWire(new Point3D(0, 0, 0), Z, 50.0),
                                       MakeRectangularWire(new Point3D(0, 0, 500), Z, 80.0, 60.0));
        Assert.Equal(NoExactContinuation, Outcome(Thick(aLoftShape, 2.0)));
    }

    [Fact]
    public void ThickSolid_CircleToTriangleLoft()
    {
        Shape aLoftShape = Loft(false, MakeCircularWire(new Point3D(0, 0, 0), Z, 50.0),
                                       MakePolygonalWire(new Point3D(0, 0, 100), Z, 60.0, 3));
        // Triangle has sharp 60-degree corners
        Assert.Equal(NoExactContinuation, Outcome(Thick(aLoftShape, 2.0)));
    }

    [Fact]
    public void ThickSolid_CircleToOctagonLoft()
    {
        Shape aLoftShape = Loft(false, MakeCircularWire(new Point3D(0, 0, 0), Z, 50.0),
                                       MakePolygonalWire(new Point3D(0, 0, 100), Z, 55.0, 8));
        Assert.Equal(NoExactContinuation, Outcome(Thick(aLoftShape, 2.0)));
    }
}

/// <summary>OCCT's GTests of BRepOffsetAPI_MakeThickSolid.</summary>
public class BRepOffsetAPI_MakeThickSolidTest
{
    private static Face FirstFace(in Shape theShape)
    {
        Explorer anExp = new(theShape, ShapeKind.Face);
        Assert.True(anExp.More());
        return ShapeCasts.Face(anExp.Current());
    }

    private static double Volume(in Shape theShape)
    {
        Properties aProps = new();
        MassPropertiesBuilder.VolumeProperties(theShape, aProps);
        return aProps.Mass();
    }

    [Fact]
    public void HollowBox()
    {
        MakeBox aBoxMaker = new(20.0, 20.0, 20.0);
        Shape aBox = aBoxMaker.Shape();
        Assert.True(aBoxMaker.IsDone);

        NCollection_List<Shape> aFacesToRemove = new();
        aFacesToRemove.Append(FirstFace(aBox));

        MakeThickSolid aMaker = new();
        aMaker.MakeThickSolidByJoin(aBox, aFacesToRemove, -1.0, global::Kerf.Engine.Foundation.Precision.Confusion());
        aMaker.Build();
        Assert.True(aMaker.IsDone);

        Shape aResult = aMaker.Shape();
        Assert.False(aResult.IsDefault);
        Assert.True(new Analyzer(aResult).IsValid());
    }

    [Fact]
    public void HollowBoxVolume()
    {
        MakeBox aBoxMaker = new(20.0, 20.0, 20.0);
        Shape aBox = aBoxMaker.Shape();
        Assert.True(aBoxMaker.IsDone);
        double anOrigVolume = Volume(aBox);

        NCollection_List<Shape> aFacesToRemove = new();
        aFacesToRemove.Append(FirstFace(aBox));

        MakeThickSolid aMaker = new();
        aMaker.MakeThickSolidByJoin(aBox, aFacesToRemove, -1.0, global::Kerf.Engine.Foundation.Precision.Confusion());
        aMaker.Build();
        Assert.True(aMaker.IsDone);

        Shape aResult = aMaker.Shape();
        Assert.False(aResult.IsDefault);
        // Hollowed box must have less volume than the original solid.
        Assert.True(Volume(aResult) < anOrigVolume);
    }

    [Fact]
    public void MakeThickSolidBySimple()
    {
        MakeBox aBoxMaker = new(10.0, 10.0, 10.0);
        Shape aBox = aBoxMaker.Shape();
        Assert.True(aBoxMaker.IsDone);

        // Extract a single face (non-closed shell) for MakeThickSolidBySimple.
        MakeThickSolid aMaker = new();
        aMaker.MakeThickSolidBySimple(FirstFace(aBox), 2.0);
        aMaker.Build();
        Assert.True(aMaker.IsDone);

        Shape aResult = aMaker.Shape();
        Assert.False(aResult.IsDefault);
        Assert.True(new Analyzer(aResult).IsValid());
    }

    [Fact]
    public void ThickSolidLargerVolume()
    {
        MakeBox aBoxMaker = new(10.0, 10.0, 10.0);
        Shape aBox = aBoxMaker.Shape();
        Assert.True(aBoxMaker.IsDone);
        Face aFace = FirstFace(aBox);

        // Compute the area of the original face to estimate expected volume.
        Properties aFaceProps = new();
        MassPropertiesBuilder.SurfaceProperties(aFace, aFaceProps);
        double aFaceArea = aFaceProps.Mass();

        double anOffset = 2.0;
        MakeThickSolid aMaker = new();
        aMaker.MakeThickSolidBySimple(aFace, anOffset);
        aMaker.Build();
        Assert.True(aMaker.IsDone);

        Shape aResult = aMaker.Shape();
        Assert.False(aResult.IsDefault);
        // A planar face of area A thickened by offset d produces volume approximately A*d.
        Assert.True(Math.Abs(Volume(aResult)) > aFaceArea * anOffset * 0.5);
    }
}
