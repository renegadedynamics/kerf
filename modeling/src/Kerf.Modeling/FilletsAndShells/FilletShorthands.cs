using Kerf.Booleans;

namespace Kerf.Modeling;

/// <summary>
/// The fillet and chamfer shorthands, on Kerf.Modeling's objects only (decision 3105): <c>part.Fillet(edges, r)</c>,
/// <c>part.Chamfer(edges, d)</c>, <c>sketch.Fillet2D(vertices, r)</c> and the like. Their arguments are in the kernel's
/// order: the selection, then the sizes, then the options. Each gives what <see cref="Operations.Fillet(IShape, IEnumerable{Edge}, double, ModelFilletOptions?)"/>
/// or <see cref="Operations.Chamfer(IShape, IEnumerable{Edge}, double, Kerf.Fillets.ChamferOptions?)"/> gives, the same shape
/// with its history and warnings, and throws its failure as a <see cref="ModelingException"/>.
/// </summary>
/// <remarks>
/// <para>On a kernel shape (a <see cref="Solid"/>, <see cref="Face"/>, <see cref="Shape"/>) only the kernel's members of these
/// names exist (<c>Kerf.Fillets.FilletOperations</c>), returning a <c>Result</c>: the two sets never meet, so with both
/// <c>Kerf.Fillets</c> and <c>Kerf.Modeling</c> imported each call has one meaning. A kernel wire's corners are a
/// <see cref="Curve"/>'s: <c>new Curve(wire).Fillet2D(vertices, r)</c>.</para>
/// <para>A shorthand's object carries the warnings raised making it (<see cref="ModelShape.Warnings"/>), as every object
/// does; before 0.11 the shorthands were on the kernel's shapes, which can't carry a warning, and threw them.</para>
/// </remarks>
public static class FilletShorthands
{
    extension<T>(T part) where T : ModelShape
    {
        /// <summary>This 3D object with the edges filleted to <paramref name="radius"/>, the rounds fitted to
        /// <paramref name="options"/>' tolerance (<see cref="ModelFilletOptions.Tolerance"/>).</summary>
        /// <exception cref="ArgumentNullException"><paramref name="edges"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">No edges are given, or <paramref name="radius"/> isn't finite and more
        /// than zero.</exception>
        /// <exception cref="ArgumentException">The object isn't 3D.</exception>
        /// <exception cref="ModelingException">The fillet can't be built (<see cref="ModelingDiagnostics.FilletFailed"/>), or an
        /// edge isn't this object's own (<see cref="ModelingDiagnostics.ForeignSelection"/>).</exception>
        public Part Fillet(IEnumerable<Edge> edges, double radius, ModelFilletOptions? options = null) =>
            Shorthand(() => Operations.EdgeFilletOrThrow(part, edges, radius, options));

        /// <summary>This 3D object with the edges filleted by a radius that varies along their chains of tangent edges, as
        /// <see cref="Operations.Fillet(IShape, IEnumerable{Edge}, Kerf.Fillets.RadiusLaw, ModelFilletOptions?)"/> does.</summary>
        /// <exception cref="ArgumentNullException"><paramref name="edges"/> or <paramref name="law"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">No edges are given.</exception>
        /// <exception cref="ArgumentException">The object isn't 3D.</exception>
        /// <exception cref="ModelingException">The fillet can't be built (<see cref="ModelingDiagnostics.FilletFailed"/>), or an
        /// edge isn't this object's own (<see cref="ModelingDiagnostics.ForeignSelection"/>).</exception>
        public Part Fillet(IEnumerable<Edge> edges, Kerf.Fillets.RadiusLaw law, ModelFilletOptions? options = null) =>
            Shorthand(() => Operations.LawFilletOrThrow(part, edges, law, options));

        /// <summary>This 3D object with each edge filleted as its own spec says, as
        /// <see cref="Operations.Fillet(IShape, IEnumerable{Kerf.Fillets.EdgeFillet}, ModelFilletOptions?)"/> does.</summary>
        /// <exception cref="ArgumentNullException"><paramref name="edges"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">No edges are given, or a radius isn't finite and more than zero.</exception>
        /// <exception cref="ArgumentException">The object isn't 3D.</exception>
        /// <exception cref="ModelingException">The fillet can't be built (<see cref="ModelingDiagnostics.FilletFailed"/>), or an
        /// edge isn't this object's own (<see cref="ModelingDiagnostics.ForeignSelection"/>).</exception>
        public Part Fillet(IEnumerable<Kerf.Fillets.EdgeFillet> edges, ModelFilletOptions? options = null) =>
            Shorthand(() => Operations.EdgeFilletsOrThrow(part, edges, options));

        /// <summary>This 3D object with the edges chamfered by <paramref name="distance"/> on both faces.</summary>
        /// <exception cref="ArgumentNullException"><paramref name="edges"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">No edges are given, or <paramref name="distance"/> isn't finite and more
        /// than zero.</exception>
        /// <exception cref="ArgumentException">The object isn't 3D.</exception>
        /// <exception cref="ModelingException">The chamfer can't be built (<see cref="ModelingDiagnostics.ChamferFailed"/>), or an
        /// edge isn't this object's own (<see cref="ModelingDiagnostics.ForeignSelection"/>).</exception>
        public Part Chamfer(IEnumerable<Edge> edges, double distance, Kerf.Fillets.ChamferOptions? options = null) =>
            Shorthand(() => Operations.EdgeChamferOrThrow(part, edges, distance, null, null, null, options));

        /// <summary>
        /// This 3D object with the edges chamfered by <paramref name="distance"/> on <paramref name="reference"/> (by default each
        /// edge's first face) and <paramref name="secondDistance"/> on the other face.
        /// </summary>
        /// <exception cref="ArgumentNullException"><paramref name="edges"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">No edges are given, or a distance isn't finite and more than zero.</exception>
        /// <exception cref="ArgumentException">The object isn't 3D, or an edge isn't on <paramref name="reference"/>.</exception>
        /// <exception cref="ModelingException">The chamfer can't be built (<see cref="ModelingDiagnostics.ChamferFailed"/>), or an
        /// edge or the face isn't this object's own (<see cref="ModelingDiagnostics.ForeignSelection"/>).</exception>
        public Part Chamfer(IEnumerable<Edge> edges, double distance, double secondDistance, Face? reference = null,
                            Kerf.Fillets.ChamferOptions? options = null) =>
            Shorthand(() => Operations.EdgeChamferOrThrow(part, edges, distance, secondDistance, null, reference, options));

        /// <summary>
        /// This 3D object with the edges chamfered by <paramref name="distance"/> on <paramref name="reference"/> (by default each
        /// edge's first face), the chamfer's face at <paramref name="angle"/> from it, whatever angle the faces meet at.
        /// </summary>
        /// <exception cref="ArgumentNullException"><paramref name="edges"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">No edges are given, <paramref name="distance"/> isn't finite and more
        /// than zero, or <paramref name="angle"/> isn't between 0° and 90° (both excluded).</exception>
        /// <exception cref="ArgumentException">The object isn't 3D, or an edge isn't on <paramref name="reference"/>.</exception>
        /// <exception cref="ModelingException">The chamfer can't be built (<see cref="ModelingDiagnostics.ChamferFailed"/>), or an
        /// edge or the face isn't this object's own (<see cref="ModelingDiagnostics.ForeignSelection"/>).</exception>
        public Part Chamfer(IEnumerable<Edge> edges, double distance, Angle angle, Face? reference = null,
                            Kerf.Fillets.ChamferOptions? options = null) =>
            Shorthand(() => Operations.EdgeChamferOrThrow(part, edges, distance, null, angle, reference, options));
    }

    extension(Sketch sketch)
    {
        /// <summary>This sketch with the corners at <paramref name="vertices"/> filleted to <paramref name="radius"/>.</summary>
        /// <exception cref="ArgumentNullException"><paramref name="vertices"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or <paramref name="radius"/> isn't finite and
        /// more than zero.</exception>
        /// <exception cref="ModelingException">A corner can't be filleted, or the sketch mixes faces with loose points
        /// (<see cref="ModelingDiagnostics.MixedDimensions"/>) or has only points (<see cref="ModelingDiagnostics.NoFaces"/>).</exception>
        public Sketch Fillet2D(IEnumerable<Vertex> vertices, double radius) =>
            Shorthand(() => Operations.VertexFilletOrThrow(sketch, vertices, radius).As<Sketch>());

        /// <summary>
        /// This sketch with the corners at <paramref name="vertices"/> chamfered: <paramref name="distance"/> along
        /// <paramref name="reference"/> (by default each corner's first edge) and <paramref name="secondDistance"/> (by default
        /// the same) along the other.
        /// </summary>
        /// <exception cref="ArgumentNullException"><paramref name="vertices"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or a distance isn't finite and more than zero.</exception>
        /// <exception cref="ModelingException">A corner can't be chamfered, or the sketch mixes faces with loose points
        /// (<see cref="ModelingDiagnostics.MixedDimensions"/>) or has only points (<see cref="ModelingDiagnostics.NoFaces"/>).</exception>
        public Sketch Chamfer2D(IEnumerable<Vertex> vertices, double distance, double? secondDistance = null, Edge? reference = null) =>
            Shorthand(() => Operations.VertexChamferOrThrow(sketch, vertices, distance, secondDistance, null, reference).As<Sketch>());
    }

    extension(Curve curve)
    {
        /// <summary>
        /// This curve (a planar wire) with the corners at <paramref name="vertices"/> filleted to <paramref name="radius"/>. The
        /// vertices at the ends of an open wire are skipped.
        /// </summary>
        /// <exception cref="ArgumentNullException"><paramref name="vertices"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or <paramref name="radius"/> isn't finite and
        /// more than zero.</exception>
        /// <exception cref="ModelingException">A corner can't be filleted, or the curve mixes curves with loose points
        /// (<see cref="ModelingDiagnostics.MixedDimensions"/>) or has only points (<see cref="ModelingDiagnostics.NoFaces"/>).</exception>
        public Curve Fillet2D(IEnumerable<Vertex> vertices, double radius) =>
            Shorthand(() => Operations.VertexFilletOrThrow(curve, vertices, radius).As<Curve>());

        /// <summary>
        /// This curve (a planar wire) with the corners at <paramref name="vertices"/> chamfered: <paramref name="distance"/> along
        /// <paramref name="reference"/> (by default each corner's first edge) and <paramref name="secondDistance"/> (by default
        /// the same) along the other. The vertices at the ends of an open wire are skipped.
        /// </summary>
        /// <exception cref="ArgumentNullException"><paramref name="vertices"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">No vertices are given, or a distance isn't finite and more than zero.</exception>
        /// <exception cref="ModelingException">A corner can't be chamfered, or the curve mixes curves with loose points
        /// (<see cref="ModelingDiagnostics.MixedDimensions"/>) or has only points (<see cref="ModelingDiagnostics.NoFaces"/>).</exception>
        public Curve Chamfer2D(IEnumerable<Vertex> vertices, double distance, double? secondDistance = null, Edge? reference = null) =>
            Shorthand(() => Operations.VertexChamferOrThrow(curve, vertices, distance, secondDistance, null, reference).As<Curve>());
    }

    // An operation's body run as a shorthand's step: the object carries the step's warnings and a failure is thrown with
    // them (ERR), the Booleans' checks shared within it as an operation's are (Failures.Try)
    private static TMade Shorthand<TMade>(Func<TMade> operation) where TMade : ModelShape =>
        Failures.Step(() =>
        {
            using var checks = BooleanChecks.Use();
            return operation();
        });
}
