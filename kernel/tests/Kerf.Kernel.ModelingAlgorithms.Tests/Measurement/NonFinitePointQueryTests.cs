// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The public queries that classify a point against a shape or face refuse a point with a NaN or infinite coordinate (or one past OCCT's infinity, 2e100), and a
/// NaN tolerance, as the caller's argument (decision 92102), on every kind of shape, instead of throwing only on some (SW2's
/// note: a NaN tolerance threw only where the shape had a loose face) or answering from a NaN.
/// </summary>
public class NonFinitePointQueryTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private static Shape Box() => Solid.Box(10, 10, 10).Value.Shape;

    private static Face Top() => Box().AllFaces().First(f => f.TryGetSurface(out Surface? s) && s.Kind == SurfaceKind.Plane
        && Math.Abs(f.CenterOfArea().Value.Z - 10) < 1e-9);

    public static TheoryData<string> Kinds() => ["solid", "face", "compound"];

    private static Shape Of(string kind) => kind switch
    {
        "solid" => Box(),
        "face" => Top().AsShape(),
        _ => Compound.Create([Box(), Moved(Top().AsShape(), 20)]).AsShape(),
    };

    private static Shape Moved(Shape s, double x) => s.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(x, 0, 0))));

    private static readonly Point3D[] BadPoints =
    [
        new(double.NaN, 5, 5), new(5, double.NaN, 5), new(5, 5, double.NaN),
        new(double.PositiveInfinity, 5, 5), new(5, double.NegativeInfinity, 5),
        new(1e300, 5, 5), // past OCCT's infinity, 2e100: the classifier's ray threw a zero-norm direction from inside
    ];

    [Theory]
    [MemberData(nameof(Kinds))]
    public void A_non_finite_point_is_refused_as_the_callers_argument(string kind)
    {
        Shape shape = Of(kind);
        foreach (Point3D p in BadPoints)
        {
            var e1 = Assert.ThrowsAny<ArgumentException>(() => shape.ClassifyPoint(p));
            Assert.Equal("point", e1.ParamName);
            var e2 = Assert.ThrowsAny<ArgumentException>(() => shape.IsOnFace(p));
            Assert.Equal("point", e2.ParamName);
            output.WriteLine(e1.Message);
        }
    }

    [Theory]
    [MemberData(nameof(Kinds))]
    public void A_NaN_tolerance_is_refused_as_the_callers_argument_on_every_shape(string kind)
    {
        Shape shape = Of(kind);
        Assert.Equal("tolerance", Assert.ThrowsAny<ArgumentException>(() => shape.ClassifyPoint(new Point3D(5, 5, 5), double.NaN)).ParamName);
        Assert.Equal("tolerance", Assert.ThrowsAny<ArgumentException>(() => shape.IsOnFace(new Point3D(5, 5, 10), double.NaN)).ParamName);
    }

    [Fact]
    public void A_solids_and_a_faces_own_forms_refuse_the_same()
    {
        Solid solid = Box().As<Solid>();
        Assert.Equal("point", Assert.ThrowsAny<ArgumentException>(() => solid.Classify(new Point3D(double.NaN, 1, 1))).ParamName);
        Assert.Equal("tolerance", Assert.ThrowsAny<ArgumentException>(() => solid.Classify(new Point3D(1, 1, 1), double.NaN)).ParamName);
        Face top = Top();
        Assert.Equal("parameters", Assert.ThrowsAny<ArgumentException>(() => top.Classify(new Point2D(double.NaN, 1))).ParamName);
        Assert.Equal("parameters", Assert.ThrowsAny<ArgumentException>(() => top.Classify(new Point2D(1, double.PositiveInfinity))).ParamName);
        Assert.Equal("tolerance", Assert.ThrowsAny<ArgumentException>(() => top.Classify(new Point2D(1, 1), double.NaN)).ParamName);
        Assert.Equal("tolerance", Assert.ThrowsAny<ArgumentException>(() => top.ParameterClassifier(double.NaN)).ParamName);
        var classifier = top.ParameterClassifier();
        Assert.Equal("parameters", Assert.ThrowsAny<ArgumentException>(() => classifier.Classify(new Point2D(double.NaN, 1))).ParamName);
        Assert.Equal("point", Assert.ThrowsAny<ArgumentException>(() => top.ParametersOf(new Point3D(double.NaN, 1, 1))).ParamName);
    }

    [Theory] // the near misses: finite points, however far, and an infinite tolerance on a loose face, are answered as before
    [MemberData(nameof(Kinds))]
    public void Finite_points_and_an_infinite_tolerance_are_answered(string kind)
    {
        Shape shape = Of(kind);
        Assert.Equal(kind == "face" ? Containment.Out : Containment.In, shape.ClassifyPoint(new Point3D(5, 5, 5)).Value);
        Assert.Equal(Containment.Out, shape.ClassifyPoint(new Point3D(1e99, 5, 5)).Value);
        Assert.True(shape.IsOnFace(new Point3D(5, 5, 10)).Value);
        Assert.False(shape.IsOnFace(new Point3D(5, 5, 11)).Value);
        if (kind == "face")
        {
            Assert.True(shape.IsOnFace(new Point3D(5, 5, 1e6), double.PositiveInfinity).Value);
        }
    }
}
