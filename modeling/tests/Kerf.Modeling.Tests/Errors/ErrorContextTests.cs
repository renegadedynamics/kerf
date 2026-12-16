using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Errors;

using Kerf.Modeling;

/// <summary>
/// A kernel failure says what was being done, for someone reading it in a cell: the native backend's "box 0.0 × 1.0 ×
/// 1.0 failed: …", lost in unit 10B (decision 1342), restored in 10F through the kernel's diagnostics. Since unit 10M3 a
/// failure is a failed result's diagnostics (Failures.Try, as the public operations return them); the shorthands that
/// can't return one throw ModelingException (decision 2013) with the same message, the kernel's failure inside. The tests keep
/// their names, under which native OCCT's differential log is recorded.
/// </summary>
public class ErrorContextTests
{
    [Fact]
    public void A_primitives_size_out_of_range_is_the_callers_argument_error()
    {
        // Decision 3034: a size checkable without the geometry is the caller's to get right, an argument exception, as a
        // color's channel out of range is; the constructor and Make alike. Before unit ERR the layer made it a failure
        var thrown = Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new Box(0, 1, 1));
        Assert.Contains("The value must be a positive number", thrown.Message, StringComparison.Ordinal);
        // Swarf's request 80: told from a fault in Kerf, as the caller's (decision 91052)
        Assert.Equal(Whose.Caller, Diagnostic.Whose(thrown));
        foreach (Action call in new Action[] { () => _ = new Box(-1, 1, 1), () => _ = new Box(double.NaN, 1, 1), () => _ = new Cylinder(0, 5), () => _ = new Sphere(-1) })
            Assert.Equal(Whose.Caller, Diagnostic.Whose(Assert.ThrowsAny<ArgumentOutOfRangeException>(call)));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Box.Make(0, 1, 1));
    }

    [Fact]
    public void A_kernel_refusal_goes_through_the_layer_as_it_was_thrown()
    {
        // Decision 2028 made the layer tell the kernel's refusals by their type, wherever the JIT inlined the check, to make
        // them failures; since unit ERR (decision 3034) a refusal of an argument is the caller's, and every step of the
        // layer lets it through as it is, whichever frame threw it
        Exception[] refusals =
        [
            Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new Box(0, 1, 1)),
            Assert.ThrowsAny<ArgumentException>(() => new Cone(0, 0, 1)),
            Assert.ThrowsAny<ArgumentException>(() => (Solid)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value, new Vector3D(0, 0, 0)).Value.Shape),
            new Kerf.Engine.Foundation.KernelArgumentNullException("profile"),
        ];
        foreach (var refusal in refusals)
        {
            Assert.Same(refusal, Assert.ThrowsAny<ArgumentException>(() => Failures.Try<int>(() => throw refusal)));
            Assert.Same(refusal, Assert.ThrowsAny<ArgumentException>(() => Failures.Building<int>(() => "box", () => throw refusal)));
            Assert.Same(refusal, Assert.ThrowsAny<ArgumentException>(() => Failures.Doing<int>(() => "extrude", () => throw refusal)));
            Assert.Equal(Whose.Caller, Diagnostic.Whose(refusal));
        }

        // And the layer's own misuse, an argument exception of .NET's, passes through as it is
        var misuse = new ArgumentException("Locations doesn't accept type Int32");
        Assert.Same(misuse, Assert.Throws<ArgumentException>(() => Failures.Try<int>(() => throw misuse)));  // .NET's own
    }

    [Fact]
    public void A_kernel_refusal_is_an_argument_exception_once_the_JIT_has_optimized_the_call()
    {
        // The refusals that became the layer's own once hot, before decision 2028: the box and the extrusion (decision 2014),
        // and the cone, sphere, torus, circle and Bezier curve. Run long enough to be optimized (tiering waits 100 ms after
        // 30 calls), each must still be thrown as the argument exception it is, every time
        Func<object>[] refused =
        [
            () => new Box(0, 1, 1),
            () => new Cone(0, 0, 1),
            () => new Sphere(1, Angle.FromDegrees(10), Angle.FromDegrees(10)),
            () => new Torus(1, 1),
            () => new Circle(1, Angle.FromDegrees(0)),
            () => new Bezier([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(2, 0, 0)], [1, -1, 1]),
            () => (Solid)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-1 * 0.5, 1 * 0.5), new Interval(-1 * 0.5, 1 * 0.5)), checkResult: true).Value, new Vector3D(0, 0, 0)).Value.Shape,
        ];
        var watch = System.Diagnostics.Stopwatch.StartNew();
        int runs = 0;
        while (watch.ElapsedMilliseconds < 1500 || runs < 200)
        {
            foreach (var make in refused)
                Assert.ThrowsAny<ArgumentException>(() => Failures.Try(make));
            runs++;
        }
    }

    // AFeatureSaysWhichItWas, the shorthands' extrude, loft, revolve and sweep saying which failed, went with them
    // (decision 3039): their routes are the kernel's own, which say what failed without the layer's context

    [Fact]
    public void ANestedOperationSaysBoth()
    {
        // An operation inside another says both, outermost first, with the kernel's failure inside
        var failed = Failures.Try<int>(() => Failures.Doing(() => "extrude", () =>
            Failures.Doing<int>(() => "fuse of a Solid with a Solid", () =>
                throw Failures.Failed([Kerf.Diagnostic.Error(new Kerf.DiagnosticCode("engine.not-done"),
                                                             "the algorithm couldn't complete: BOPAlgo_AlertBuilderFailed")]))));
        Assert.Equal("extrude / fuse of a Solid with a Solid failed: the algorithm couldn't complete: BOPAlgo_AlertBuilderFailed",
                     failed.Error!.Message);
        Assert.Equal("engine.not-done", failed.Error.Code.Value);
    }

    [Fact]
    public void TheLayersOwnErrorsPassThrough()
    {
        // The modelling layer's own errors pass through unchanged
        var e = Assert.Throws<ArgumentException>(() => Failures.Doing<int>(() => "outer", () => throw new ArgumentException("mine")));  // .NET's own
        Assert.Equal("mine", e.Message);
    }

    [Fact]
    public void TheContextIsFormattedOnlyOnFailure()
    {
        // What was being done is only formatted on failure, and success returns the value
        bool formatted = false;
        Assert.Equal(5, Failures.Doing(() => { formatted = true; return "nothing"; }, () => 5));
        Assert.False(formatted);
    }

    [Fact]
    public void LibraryExceptionsKeepOcctsAsTheirCause()
    {
        // build123d's own messages stand, with OCCT's failure inside
        var cube = new Box(1, 1, 1);
        var fillet = Ops.Fillet(cube, cube.Edges(), 5);
        Assert.Contains("The fillet with a radius of 5 is too large", fillet.Error!.Message);
        Assert.Contains("It failed on 12 of 12 edges", fillet.Error!.Message);
        Assert.Equal(ModelingDiagnostics.FilletFailed, fillet.Error.Code);
        // The kernel's diagnostics follow the layer's own
        Assert.Contains(fillet.Diagnostics.Skip(1), d => d.IsError && !d.Code.Value.StartsWith("modeling.", StringComparison.Ordinal));
        // The shorthand throws with the same message and the kernel's diagnostics
        var box = new Box(1, 1, 1);
        var e = Assert.Throws<ModelingException>(() => box.Fillet(box.Edges(), 5));
        Assert.Contains("It failed on 12 of 12 edges", e.Message);
        Assert.Contains(e.Diagnostics.Skip(1), d => d.IsError && !d.Code.Value.StartsWith("modeling.", StringComparison.Ordinal));
    }

    [Fact]
    public void AFailedBooleanNamesOcctsReasons()
    {
        // OCCT reports why a boolean failed as alerts, which the kernel's public Booleans turn into diagnostics (unit
        // 10L1); the modelling layer reads them from the result. A Boolean without arguments is refused before OCCT
        // (its BOPAlgo_AlertTooFewArguments can't arise), and a good one has no errors
        KernelAssert.Throws<ArgumentException>(() => TopoUtil.Boolean(BooleanKind.Fuse, [], []));
        var box = new Box(1, 1, 1).Shape;
        var common = TopoUtil.Boolean(BooleanKind.Common, [box], [box]);
        Assert.True(common.IsSuccess);
        Assert.DoesNotContain(common.Diagnostics, d => d.IsError);
    }

    [Fact]
    public void A_helix_circle_or_sweep_path_that_cant_be_is_refused_up_front()
    {
        // Review 1's finding 9, the owner's ruling: each was a failure in the wrong words or the kernel's refusal; each is
        // the caller's argument error now, said before anything is built (decision 3034)
        var pitch = KerfAssert.Throws<ArgumentOutOfRangeException>(() => new Helix(0, 10, 2));
        Assert.Equal("pitch", pitch.ParamName);
        Assert.Contains("A helix's pitch must be above 0", pitch.Message, StringComparison.Ordinal);
        // The layer's own argument exception, the caller's as the kernel's are (decision 91052)
        Assert.Equal(Whose.Caller, Diagnostic.Whose(pitch));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Helix.Make(0, 10, 2));
        Assert.Equal("height", KerfAssert.Throws<ArgumentOutOfRangeException>(() => new Helix(1, 0, 2)).ParamName);
        Assert.Equal("radius", KerfAssert.Throws<ArgumentOutOfRangeException>(() => new Helix(1, 10, 0)).ParamName);
        // A cone grows from radius 0
        Assert.True(new Helix(1, 4, 0, coneAngle: Angle.FromDegrees(10)).IsValid);

        var circle = KerfAssert.Throws<ArgumentOutOfRangeException>(() => new Circle(0));
        Assert.Equal("radius", circle.ParamName);
        Assert.Contains("A circle's radius must be above 0", circle.Message, StringComparison.Ordinal);
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Circle.Make(double.NaN));

        var path = KerfAssert.Throws<ArgumentException>(() => Operations.Sweep(new List<Shape> { new Circle(1).Faces()[0] }, Array.Empty<Edge>()));
        Assert.Equal("path", path.ParamName);
        Assert.Contains("Can't sweep along an empty path", path.Message, StringComparison.Ordinal);
    }
}
