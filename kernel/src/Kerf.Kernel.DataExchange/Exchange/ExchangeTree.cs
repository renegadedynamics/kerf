// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Exchange.Documents;
using Kerf.Engine.Exchange.Mesh;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Exchange;

/// <summary>
/// The public model tree and the engine's assembly tree (XdeDoc's <see cref="Tree"/>, which the STEP, glTF, 3MF and OBJ
/// readers and writers take), with the shared helpers of the format classes: diagnostics, limits on streams.
/// </summary>
internal static class ExchangeTree
{
    /// <summary>
    /// The failure of a writer given a coordinate past <see cref="Stl.MaxCoordinate"/> once in the file's unit
    /// (<paramref name="scale"/> from the model's): <c>exchange.out-of-range</c> (decision 2816), with the mesh's
    /// <c>point</c> (from 0) and the <c>limit</c>; null where every number fits. A file holds single precision (STL, 3MF,
    /// glTF), whose range ends at about 3.4e38, past which a number is written as infinity; and Kerf's readers refuse a
    /// corner past the limit, so no writer writes a file Kerf would refuse. A shape part is judged by its bounding box
    /// where that is known, or is an enclosure within the limit; otherwise by its points meshed as the writer meshes it,
    /// with <paramref name="meshing"/>, as a box that isn't known is no figure to judge by (decision 2682: a damaged part's box
    /// is the whole space, and was refused as reaching infinity though its mesh fits); its meshing's failure where it can't
    /// be meshed. A part judged by its mesh adds the box's reason to <paramref name="warnings"/>, naming the part
    /// (<c>measurement.box-fallback</c>: a damaged face, say), so the file's result says the part couldn't be bounded;
    /// the writer's own meshing (<see cref="ToTree(IReadOnlyList{ModelNode}, MeshOptions?, List{Diagnostic}?, OpenFaces.Asked?)"/>) says
    /// which of its faces have no triangles.
    /// </summary>
    public static Diagnostic? OutOfRange(IReadOnlyList<ModelNode> roots, double scale, string format, MeshOptions meshing, List<Diagnostic> warnings)
    {
        foreach (ModelNode root in roots)
        {
            if (OutOfRange(root, new Placement(), scale, format, meshing, warnings) is { } failure)
            {
                return failure;
            }
        }

        return null;
    }

    private static Diagnostic? OutOfRange(ModelNode node, Placement placement, double scale, string format, MeshOptions meshing,
                                          List<Diagnostic> warnings)
    {
        if (node.Mesh is { } mesh)
        {
            return OutOfRange(placement.IsIdentity ? mesh : mesh.Placed(placement.Transform), scale, format, node.Name);
        }

        if (node.Shape is { } shape)
        {
            Shape placed = placement.IsIdentity ? shape : global::Kerf.Engine.Construction.Api.Transform.Placed(shape, placement);
            Kerf.Geometry.ShapeBox checkedBox = Kerf.Measurement.MeasureOperations.CheckedBounds(placed, optimal: false);
            double furthest;
            if (checkedBox.TryGetEnclosure(out Kerf.Geometry.BoundingBox box)
                && (box.IsEmpty || checkedBox.IsKnown || Furthest(box, scale) <= Stl.MaxCoordinate))
            {
                if (box.IsEmpty)
                {
                    return null;
                }

                furthest = Furthest(box, scale);
            }
            else
            {
                // No box to judge by: its points, meshed as the writer will mesh it. One that can't be meshed can't be judged,
                // and fails with its meshing's error (a part on a whole plane, which can't be meshed, was refused as
                // reaching infinity, and a writer writes a part with no triangles without a word)
                Result<ShapeMesh> meshed = Mesher.MeshUnchecked(placed, meshing with { LooseFacesToAsked = false });
                if (!meshed.TryGetValue(out ShapeMesh? points))
                {
                    return meshed.Error;
                }

                // Written, but not in silence: the box's reason says the part couldn't be bounded (a damaged face,
                // which may also have no triangles: the writer's meshing says so). Its meshing's other warnings are the
                // writer's own to give, as it meshes the part again with the same options. A measured box (decision 2798) past the
                // limit is judged by the mesh as an enclosure is, but it is a size to within its tolerance, so
                // there is no unknown box to say
                if (checkedBox.Reason is { } reason && checkedBox.Kind != Kerf.Geometry.ShapeBoxKind.Measured)
                {
                    warnings.Add(reason with
                    {
                        Message = $"{node.Name ?? "A part"} was judged by its mesh, as its box isn't known: {reason.Message}",
                    });
                }

                furthest = 0;
                foreach (Kerf.Geometry.Point3D p in points.ToPointArray())
                {
                    furthest = Math.Max(furthest, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))) * Math.Abs(scale));
                }
            }

            return furthest > Stl.MaxCoordinate
                ? Diagnostic.Error(ExchangeDiagnostics.OutOfRange, FormattableString.Invariant(
                    $"{node.Name ?? "A part"} reaches {furthest:G} from the origin in the {format} file's unit, past the {Stl.MaxCoordinate:G} a mesh file may hold and Kerf reads back, so it isn't written."))
                    .WithValue(DiagnosticValue.Limit, Stl.MaxCoordinate)
                : null;
        }

        Placement inner = placement * node.Placement;
        foreach (ModelNode child in node.Children)
        {
            if (OutOfRange(child, inner, scale, format, meshing, warnings) is { } failure)
            {
                return failure;
            }
        }

        return null;
    }

    // The furthest a box reaches from the origin along an axis, scaled
    private static double Furthest(in Kerf.Geometry.BoundingBox box, double scale) =>
        new[] { box.Minimum.X, box.Minimum.Y, box.Minimum.Z, box.Maximum.X, box.Maximum.Y, box.Maximum.Z }.Max(v => Math.Abs(v)) * Math.Abs(scale);

    /// <summary>A mesh's first coordinate past <see cref="Stl.MaxCoordinate"/> once scaled, as <see cref="OutOfRange(IReadOnlyList{ModelNode}, double, string, MeshOptions, List{Diagnostic})"/>.</summary>
    public static Diagnostic? OutOfRange(TriangleMesh mesh, double scale, string format, string? name)
    {
        ReadOnlySpan<double> p = mesh.PointPositions.Span;
        double factor = Math.Abs(scale);
        for (int i = 0; i < p.Length; i++)
        {
            double v = Math.Abs(p[i]) * factor;
            if (!(v <= Stl.MaxCoordinate))
            {
                return Diagnostic.Error(ExchangeDiagnostics.OutOfRange, FormattableString.Invariant(
                        $"Point {i / 3} of {name ?? "the mesh"} is {v:G} from the origin in the {format} file's unit, past the {Stl.MaxCoordinate:G} a mesh file may hold and Kerf reads back, so it isn't written."))
                    .WithValue("point", i / 3).WithValue(DiagnosticValue.Limit, Stl.MaxCoordinate);
            }
        }

        return null;
    }

    /// <summary>Whether meshing a part for a writer stopped at a limit: the mesh's size, or a face refused (decision 1942); or
    /// failed, as no face of the part could be meshed (decision 2742).</summary>
    internal static bool IsMeshRefused(Exception e) => e is MeshTooLargeException or MeshFaceRefusedException or PartNotMeshedException;

    /// <summary>The error of a writer whose meshing of a part stopped (<see cref="IsMeshRefused"/>): the part's meshing
    /// failure where no face of it could be meshed, otherwise <see cref="ExchangeDiagnostics.WriteFailed"/>.</summary>
    internal static Diagnostic RefusalOf(Exception e) =>
        e is PartNotMeshedException failed ? failed.Error : Diagnostic.Error(ExchangeDiagnostics.WriteFailed, e.Message);

    // No face of a part could be meshed, so it would be written as nothing: its writer fails with the mesher's error, as
    // Mesher.Mesh and the STL writer do (decision 2742)
    private sealed class PartNotMeshedException(Diagnostic error) : Exception(error.Message)
    {
        public Diagnostic Error { get; } = error;
    }

    /// <summary>
    /// The warning (<see cref="ExchangeDiagnostics.PartNotWritten"/>) for a part a mesh writer writes nothing of, as it has no faces, though it
    /// has edges or vertices; null for a part with faces, or with nothing (decision 2743). Kerf's mesh writers write faces'
    /// triangles only, though glTF and OBJ can hold lines.
    /// </summary>
    internal static Diagnostic? NothingWritten(in Shape shape, string? name)
    {
        if (new Explorer(shape, ShapeKind.Face).More()
            || !(new Explorer(shape, ShapeKind.Edge).More() || new Explorer(shape, ShapeKind.Vertex).More()))
        {
            return null;
        }

        return Diagnostic.Warning(ExchangeDiagnostics.PartNotWritten,
            $"{name ?? "A part"} has no faces, so nothing of it is written: Kerf's mesh writers write only faces' triangles, not edges or points.");
    }

    /// <summary>The exceptions a reader throws on bad data (rather than misuse).</summary>
    public static bool IsBadData(Exception e)
        => (Refusal.IsFailure(e) || e is InvalidDataException or FormatException or EndOfStreamException or OverflowException
                or IndexOutOfRangeException or IOException or InsufficientExecutionStackException);

    /// <summary>The diagnostic of a reader's exception on bad data.</summary>
    public static Diagnostic BadData(Exception e, string format)
        => e is InsufficientExecutionStackException
            ? Diagnostic.Error(ExchangeDiagnostics.LimitExceeded, $"The {format} data is nested too deep to read: its curves, surfaces or representations refer to each other in too long a chain.")
            : e is InvalidDataException
            ? Diagnostic.Error(ExchangeDiagnostics.LimitExceeded, $"The {format} data is larger than the limits: {FailureDiagnostics.PublicText(e)}")
            : Diagnostic.Error(ExchangeDiagnostics.Malformed, $"The {format} data couldn't be read: it is malformed or truncated ({FailureDiagnostics.PublicText(e)}).");

    /// <summary>
    /// The failure of a reader that met a fault of its own (<see cref="FailureDiagnostics.IsBug"/>: a null reference, a bad
    /// cast, an index out of range): <c>kerf.engine-fault</c>, the kernel's code for a bug in the port, naming the exception's
    /// kind, and that the data may be damaged too. The exception's own text says nothing to the reader of the message, so
    /// it is left out.
    /// </summary>
    public static Diagnostic ReaderFault(Exception e, string format)
        => Diagnostic.Error(DiagnosticCode.EngineFault,
            $"The {format} data couldn't be read: Kerf's reader met a fault of its own (a {e.GetType().Name}), which is a bug in Kerf. The data may also be damaged: saving it again from the program that made it may help, and the fault is worth reporting with the data.");

    /// <summary>The stream read to its end, refusing more than <paramref name="maxBytes"/>.</summary>
    /// <exception cref="InvalidDataException">The stream holds more.</exception>
    public static MemoryStream ReadAll(Stream stream, long maxBytes, CancellationToken cancellationToken)
    {
        var memory = new MemoryStream();
        var buffer = new byte[81920];
        long total = 0;
        int n;
        while ((n = stream.Read(buffer, 0, buffer.Length)) > 0)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            total += n;
            if (total > maxBytes)
            {
                throw new InvalidDataException($"more than {maxBytes} bytes");
            }

            memory.Write(buffer, 0, n);
        }

        memory.Position = 0;
        return memory;
    }

    /// <summary>
    /// The engine's tree of a model: a product per part and assembly, the parts of one shape, name and colour shared (as
    /// XCAF's AddShape shares a compound's equal shapes), so a part placed many times is written once. Parts of one
    /// shape with other names or colours get copies of it: STEP's writer maps shapes to products. With
    /// <paramref name="mesh"/>, each part's shape is meshed first (the mesh formats), as drawn, its own rigid placement
    /// left to its instance (decision 2704); a mesh part is written as one face holding its triangles on its points, in
    /// its order (decision 2812). A part whose faces are meshed further from their surfaces than the deflection adds a
    /// warning to <paramref name="warnings"/> (<c>mesh.deflection-exceeded</c>, decision 2071), one with faces
    /// that couldn't be meshed, so the file lacks them, <c>mesh.faces-not-meshed</c>, and one with a closed solid whose
    /// mesh holds noticeably less than it, <c>mesh.volume-short</c> (decision 3095), as the mesher and the STL writer
    /// say.
    /// </summary>
    public static Tree ToTree(ModelNode root, MeshOptions? mesh, List<Diagnostic>? warnings = null, OpenFaces.Asked? open = null)
        => ToTree([root], mesh, warnings, open);

    /// <summary><see cref="ToTree(ModelNode, MeshOptions?, List{Diagnostic}?, OpenFaces.Asked?)"/> of several roots, the parts of one
    /// shape shared between them. With <paramref name="open"/>, the faces of the parts' shapes that enclose nothing (decision
    /// 3670) are added to it, as their products hold them, each part once, with its warning where it asks for them; a part given as a mesh is written as it is, and isn't asked.</summary>
    public static Tree ToTree(IReadOnlyList<ModelNode> roots, MeshOptions? mesh, List<Diagnostic>? warnings = null, OpenFaces.Asked? open = null)
    {
        var products = new Products { Open = open };
        return new Tree(roots.Select(root => ToInstance(root, products, mesh, warnings)));
    }

    private readonly record struct ProductKey(object TShape, Orientation Orientation, string? Name, Color? Color);

    private sealed class Products
    {
        public readonly Dictionary<ProductKey, DocumentProduct> ByKey = [];
        public readonly HashSet<object> Shapes = new(ReferenceEqualityComparer.Instance);
        public OpenFaces.Asked? Open { get; init; }
    }

    private static Instance ToInstance(ModelNode node, Products products, MeshOptions? mesh, List<Diagnostic>? warnings)
    {
        Shape? part = node.Shape;
        if (node.Mesh is { } triangles)
        {
            // One face holding the triangles on the points, so a mesh closed by its points' indices is closed by their
            // indices in the file (decision 2704), its points and triangles in its order (decision 2812)
            Face face = triangles.MeshOnlyFace();
            face.TShape()!.FreezeGraph();
            part = face;
        }
        else if (part is { } shape && mesh is not null)
        {
            ToolParameters parameters = mesh.ToEngine();
            // Meshed as drawn, its own rigid placement its instance's (decision 2704): the same triangles wherever it is
            Placement own = shape.Placement;
            bool rigid = !own.IsIdentity && Math.Abs(own.Transform.ScaleFactor) == 1.0;
            // The solids' coarse volumes, measured beside the mesher, as the mesher's own check does (decision 3096)
            using MeshVolumes.CoarseMeasure? coarse = warnings is not null && mesh.Parallel ? MeshVolumes.StartCoarse(shape, Cancellation.Current) : null;
            Shape meshed = IncrementalMesh.Meshed(rigid ? shape.Located(new Placement()) : shape, parameters, out _, out ImmutableArray<ExceededFace> exceeded,
                                                  out int status, out ImmutableArray<UnmeshedFace> unmeshed);
            part = rigid ? meshed.LocatedAsPlacement(own) : meshed;
            if (rigid)
            {
                exceeded = [.. exceeded.Select(f => f with { Face = f.Face.MovedAsPlacement(own) })];
                unmeshed = [.. unmeshed.Select(f => f with { Face = f.Face.MovedAsPlacement(own) })];
            }

            if (parameters.Budget is { RefusedFaces: > 0 and int refused })
            {
                // Kerf: a part written with faces missing would be a success for an invalid result (decision 1942)
                throw new MeshFaceRefusedException($"{refused} {(refused == 1 ? "face" : "faces")} of {node.Name ?? "a part"} couldn't be meshed: "
                                                   + "their mesh would take far more memory than their size and the deflection justify, as a damaged surface or range does.");
            }

            if ((status & (int)Engine.Meshing.Model.StatusModel.Failure) != 0)
            {
                // No face of the part holds a triangle of any area: it would be written as nothing, so the writer fails, as
                // the mesher and STL do (decision 2742). A face not meshed, a step of the mesher said so or not, leaves the
                // part written with a hole: said, naming the faces, as the mesher says it, so a 3MF, glTF or OBJ of a
                // damaged part isn't written in silence where its STL is warned of
                int faces = MeshExtraction.Faces(shape).Count;
                if (!unmeshed.IsEmpty && unmeshed.Count(f => f.Empty) >= faces)
                {
                    throw new PartNotMeshedException(Diagnostic.Error(MeshDiagnostics.Failed,
                        $"No face of {node.Name ?? "a part"} could be meshed: it has no triangle of any area, so it isn't written.")
                        .WithShapes(unmeshed.Select(f => f.Face)));
                }

                warnings?.Add(Mesher.NotMeshedWarning(unmeshed, node.Name ?? "a part"));
            }
            else if (warnings is not null && NothingWritten(shape, node.Name) is { } nothing)
            {
                // A part with no faces (a wire, an edge, a line) puts nothing in a mesh file: said (decision 2743)
                warnings.Add(nothing);
            }

            if (!exceeded.IsEmpty)
            {
                warnings?.Add(Mesher.DeflectionWarning(exceeded, mesh.IsRelative, node.Name ?? "a part"));
            }

            // A closed solid whose mesh holds noticeably less than it says so, as the mesher does (decision 3095)
            if (warnings is not null && MeshVolumes.Read(meshed, mesh.IsRelative ? null : mesh.Linear) is { Count: > 0 } solids)
            {
                warnings.AddRange(MeshVolumes.Warnings(shape, solids, mesh.Linear, mesh.IsRelative, node.Name ?? "a part", Cancellation.Current, coarse));
            }

            // Edges whose points the writer can't share between their faces leave its file open there: said, as the
            // mesher says it (decision 2704)
            if (warnings is not null && SharedPoints.UnsharedOf(meshed) is { Count: > 0 } unshared)
            {
                warnings.Add(Mesher.UnsharedWarning(rigid ? [.. unshared.Select(e => e.Moved(own))] : unshared, node.Name ?? "a part"));
            }
        }

        if (part is not { } partShape)
        {
            var assembly = DocumentProduct.Assembly(node.Name, node.Children.Select(child => ToInstance(child, products, mesh, warnings)));
            if (node.Color is { } c)
            {
                assembly = assembly.WithColor(ColorType.ColorSurf, c.ToEngine());
            }

            return new Instance(assembly, node.Placement);
        }

        // A part: its shape at the origin, placed by the instance, as XCAF holds a located shape
        Shape origin = partShape.Located(new Placement());
        var key = new ProductKey(origin.TShape()!, origin.Orientation, node.Name, node.Color);
        if (!products.ByKey.TryGetValue(key, out DocumentProduct? product))
        {
            if (!products.Shapes.Add(key.TShape))
            {
                origin = new Copy(origin).Shape();
            }

            product = DocumentProduct.Part(origin, node.Name);
            if (node.Color is { } c)
            {
                // A colour of faces, or of curves for a shape without faces
                bool faces = new Explorer(origin, ShapeKind.Face).More();
                product = product.WithColor(faces ? ColorType.ColorSurf : ColorType.ColorCurv, c.ToEngine());
            }

            if (products.Open is { } open && node.Mesh is null)
            {
                List<Face> found = OpenFaces.Of(product.Shape);
                open.Faces.UnionWith(found.Select(f => (Shape)f));
                if (open.Warns && OpenFaces.Warning(found, node.Name) is { } warning)
                {
                    warnings?.Add(warning);
                }
            }

            products.ByKey[key] = product;
        }

        return new Instance(product, partShape.Placement);
    }

    /// <summary>
    /// The model of an engine tree read: its roots, one as it is or several in an assembly; null for none. Nodes are
    /// named by their products, else their instances (<paramref name="productNames"/>, STEP), or the other way (glTF,
    /// whose nodes name instances); coloured by the instance's surface, generic or curve colour, else the product's.
    /// With <paramref name="meshes"/>, parts are meshes (the mesh formats), each its faces' triangles in one
    /// <see cref="TriangleMesh"/>; a triangle with two corners at one node is left out, and said in
    /// <paramref name="warnings"/> (<c>exchange.triangles-dropped</c>, decision 2814). With <paramref name="share"/>, an
    /// instance placed in several assemblies gives one node, held by each (decision 2888): the model is the same in value,
    /// built once an instance rather than once a place.
    /// </summary>
    /// <exception cref="InvalidDataException">The tree's assemblies are nested more than <see cref="ModelNode.MaxNesting"/> deep.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static ModelNode? FromTree(Tree tree, bool productNames, bool meshes, List<Diagnostic>? warnings = null, bool share = false)
    {
        Dictionary<Instance, ModelNode>? built = share ? new(ReferenceEqualityComparer.Instance) : null;
        List<ModelNode> roots = [.. tree.Roots.Select(r => FromInstance(r, productNames, meshes, 0, warnings, built))];
        return roots.Count switch
        {
            0 => null,
            1 => roots[0],
            _ => ModelNode.Assembly(roots),
        };
    }

    /// <summary>
    /// The nodes <see cref="FromTree"/> makes of <paramref name="tree"/>, each shared product counted at every place it is
    /// placed (as a walk of the model meets them), saturating at <see cref="long.MaxValue"/>; and how deep it nests its
    /// assemblies (a part at the root is 0). The same walk as <see cref="FromTree"/>'s over the same tree, memoised by
    /// product, so linear in the products and their components (Swarf's request 70, decision 2888).
    /// </summary>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static (long Nodes, int Nesting) Measure(Tree tree)
    {
        var known = new Dictionary<DocumentProduct, (long Nodes, int Height)>(ReferenceEqualityComparer.Instance);
        long nodes = tree.Roots.Length > 1 ? 1 : 0;
        int nesting = 0;
        foreach (Instance root in tree.Roots)
        {
            (long rootNodes, int height) = Measure(root.Product, known);
            nodes = Add(nodes, rootNodes);
            nesting = Math.Max(nesting, height);
        }

        return (nodes, nesting);

        static long Add(long a, long b) => a > long.MaxValue - b ? long.MaxValue : a + b;

        // Children before their parent, without recursion: FromInstance recurses only after this has bounded the nesting
        static (long Nodes, int Height) Measure(DocumentProduct product, Dictionary<DocumentProduct, (long Nodes, int Height)> known)
        {
            var stack = new Stack<(DocumentProduct Product, bool Expanded)>();
            stack.Push((product, false));
            while (stack.Count > 0)
            {
                (DocumentProduct current, bool expanded) = stack.Pop();
                if (known.ContainsKey(current))
                {
                    continue;
                }

                Cancellation.ThrowIfRequested();
                if (!current.IsAssembly)
                {
                    known[current] = (1, 0);
                    continue;
                }

                if (!expanded)
                {
                    stack.Push((current, true));
                    foreach (Instance component in current.Components)
                    {
                        stack.Push((component.Product, false));
                    }

                    continue;
                }

                // An assembly is a node of its own and its components'; FromInstance goes a level deeper for each
                long count = 1;
                int height = 0;
                foreach (Instance component in current.Components)
                {
                    (long Nodes, int Height) below = known[component.Product];
                    count = Add(count, below.Nodes);
                    height = Math.Max(height, below.Height + 1);
                }

                known[current] = (count, height);
            }

            return known[product];
        }
    }

    private static ModelNode FromInstance(Instance instance, bool productNames, bool meshes, int depth, List<Diagnostic>? warnings,
                                          Dictionary<Instance, ModelNode>? built)
    {
        if (depth > ModelNode.MaxNesting)
        {
            throw new InvalidDataException($"Its assemblies are nested more than {ModelNode.MaxNesting} deep.");
        }

        if (built is not null && built.TryGetValue(instance, out ModelNode? known))
        {
            return known;
        }

        Cancellation.ThrowIfRequested();
        ModelNode node = Build(instance, productNames, meshes, depth, warnings, built);
        built?.Add(instance, node);
        return node;
    }

    private static ModelNode Build(Instance instance, bool productNames, bool meshes, int depth, List<Diagnostic>? warnings,
                                   Dictionary<Instance, ModelNode>? built)
    {
        string? name = productNames ? instance.Product.Name ?? instance.Name : instance.DisplayName;
        DocumentProduct product = instance.Product;
        ColorWithAlpha? colour = instance.Attributes.SurfaceColor ?? instance.Attributes.GenericColor ?? instance.Attributes.CurveColor
                                 ?? product.Attributes.SurfaceColor ?? product.Attributes.GenericColor ?? product.Attributes.CurveColor;
        Color? color = colour is { } rgba ? Color.FromEngine(rgba) : null;
        if (!product.IsAssembly)
        {
            Shape placed = global::Kerf.Engine.Construction.Api.Transform.Placed(product.Shape, instance.Location);
            if (!meshes)
            {
                return ModelNode.Part(placed, name, color);
            }

            TriangleMesh? triangles = TriangleMesh.FromMeshOnlyShape(placed, out int dropped, out long first);
            if (dropped > 0)
            {
                warnings?.Add(Diagnostic.Warning(ExchangeDiagnostics.TrianglesDropped, FormattableString.Invariant(
                        $"{dropped} of the triangles of {name ?? "a mesh"} {(dropped == 1 ? "has" : "have")} two corners at one point (the first is triangle {first}), so {(dropped == 1 ? "it has" : "they have")} no area, and {(dropped == 1 ? "it is" : "they are")} left out."))
                    .WithValue("triangle", first).WithValue("count", dropped));
            }

            // A part with no triangle (a glTF mesh of points or lines) is an assembly of nothing, as there is no mesh to hold
            return triangles is null ? ModelNode.Assembly([], name, null, color) : ModelNode.Part(triangles, name, color);
        }

        return ModelNode.Assembly(product.Components.Select(c => FromInstance(c, productNames, meshes, depth + 1, warnings, built)), name, instance.Location, color);
    }
}
