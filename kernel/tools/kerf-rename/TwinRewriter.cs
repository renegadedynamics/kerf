// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using System.Text;
using System.Text.RegularExpressions;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.CSharp;
using Microsoft.CodeAnalysis.CSharp.Syntax;
using Microsoft.CodeAnalysis.Operations;
using Microsoft.CodeAnalysis.Text;

namespace Kerf.Tools.Rename;

/// <summary>
/// <c>rewrite-twins</c> (unit R2): merges types into survivors that have other constructors and members, binding every site
/// on the code as it is, before the merge, in one pass. A table (<c>docs/name-map/renames/0.11.0-twins.tsv</c>) has two
/// kinds of row:
/// <list type="bullet">
/// <item><c>type</c>, old full name, new full name: every reference to the type is written as the survivor (with a
/// <c>using</c> of its namespace where none is in scope, or in full where its simple name means something else there).</item>
/// <item><c>member</c>, the member's key (<c>Type.Name(ParameterTypes)</c>, a constructor as <c>Type.Type(…)</c>, a property
/// or field <c>Type.Name</c>), and a template the use is written as. <c>KEEP</c> leaves it (the survivor has it by that
/// name); <c>HAND</c> lists it for hand work.</item>
/// </list>
/// Templates: <c>{this}</c> is the receiver (<c>{0}</c> and <c>{1}</c> an operator's operands); <c>{p:name}</c> the argument
/// given for parameter <c>name</c>; <c>{pp:name}</c> the same, parenthesised where a member access would bind into it;
/// <c>{deg:name}</c> it as <c>Angle.FromDegrees(…)</c>; <c>!text</c> after a name gives the text used when the argument is left
/// out; <c>«…»</c> is written only if the arguments it names were given; <c>{args:a,b=c:deg!d,…}</c> writes the given
/// arguments in order, positionally until one is left out and by name (<c>c</c> where renamed) after it; <c>{cast}</c> casts
/// back to the type the use had (<c>(Face)</c>), where a survivor's member returns the kernel's Shape (nothing where it was
/// Shape already); <c>{arguments}</c> the call's argument list as written (names and all, rewritten inside). A member row's key
/// <c>Type.Name(*)</c> stands for every overload without a row of its own (unit D3: <c>Operations.MakeBox(*)</c>, written
/// <c>Box.Make({arguments})</c>). The kernel's classes of Kerf.Construction and Kerf.Healing a template names
/// (<c>ShapeFactory.Line</c>, <c>Sweeps.Extrude(x, d)</c>) are written in full where their names aren't in scope, never
/// imported: a <c>using</c> of those namespaces would bring their extension methods (<c>Mirrored</c>, <c>Scaled</c>) in
/// beside Kerf.Modeling's, and calls elsewhere in the file could bind to them. A spread of a collection expression,
/// <c>[.. [a, b]]</c>, is written <c>[a, b]</c>.
/// A row may give alternatives, <c>[given:a][absent:b] template || … || HAND</c>: the first whose conditions the call's
/// arguments meet is written (see <see cref="Choose"/>).
/// Arguments are rewritten first, so nested uses compose. Equality on the merged types (<c>==</c>, <c>Equals</c>,
/// <c>Assert.Equal</c>, hash sets, records holding them) is listed, never changed: rounded equality may be exact now.
/// </summary>
internal static class TwinRewriter
{
    private sealed record Edit(TextSpan Span, Func<Func<TextSpan, string>, string> Text, string Row);

    // The types a template may write by their simple names, each written in full where that name means something else
    // (unit D3 added the objects and the kernel's shapes and factories its routes write)
    private static readonly HashSet<string> ModelingTypes = new(StringComparer.Ordinal)
    {
        "Operations", "Box", "Cone", "Cylinder", "Sphere", "Torus", "Wedge", "ConvexPolyhedron", "Hole", "CounterBoreHole", "CounterSinkHole",
        "Circle", "Ellipse", "Polygon", "Rectangle", "RectangleRounded", "RegularPolygon", "SlotCenterPoint", "SlotCenterToCenter", "SlotCurve",
        "SlotOverall", "Superellipse", "Trapezoid", "Triangle", "Text", "Airfoil", "BSpline", "Bezier", "BlendCurve", "BridgeCurve", "CenterArc", "ConstrainedArcs",
        "ConstrainedLines", "DoubleTangentArc", "EllipticalCenterArc", "EllipticalStartArc", "FilletPolyline", "Helix", "HyperbolicCenterArc",
        "IntersectingLine", "Line", "ParabolicCenterArc", "PolarLine", "Polyline", "RadiusArc", "SagittaArc", "Spline", "TangentArc",
        "TangentRadiusArc", "ThreePointArc",
    };

    private static readonly Dictionary<string, string> KernelTypes = new(StringComparer.Ordinal)
    {
        ["Vertex"] = "Kerf.Topology.Vertex", ["Edge"] = "Kerf.Topology.Edge", ["Wire"] = "Kerf.Topology.Wire", ["Face"] = "Kerf.Topology.Face",
        ["Shell"] = "Kerf.Topology.Shell", ["Solid"] = "Kerf.Topology.Solid", ["Compound"] = "Kerf.Topology.Compound",
        ["Sweeps"] = "Kerf.Construction.Sweeps", ["Surfaces"] = "Kerf.Construction.Surfaces", ["HealingOperations"] = "Kerf.Healing.HealingOperations",
        ["GeometryOperations"] = "Kerf.Geometry.GeometryOperations", ["Circle3D"] = "Kerf.Geometry.Circle3D", ["Ellipse3D"] = "Kerf.Geometry.Ellipse3D",
        ["LineCurve3D"] = "Kerf.Geometry.LineCurve3D", ["PlaneSurface"] = "Kerf.Geometry.PlaneSurface", ["Plane3D"] = "Kerf.Geometry.Plane3D",
        ["Interval"] = "Kerf.Geometry.Interval", ["BezierSurface"] = "Kerf.Geometry.BezierSurface", ["BSplineSurface"] = "Kerf.Geometry.BSplineSurface",
        ["BSplineCurve3D"] = "Kerf.Geometry.BSplineCurve3D", ["ShapeFactory"] = "Kerf.Construction.ShapeFactory",
        ["Primitives"] = "Kerf.Construction.Primitives", ["SphereOptions"] = "Kerf.Construction.SphereOptions", ["WedgeOptions"] = "Kerf.Construction.WedgeOptions",
        ["TorusOptions"] = "Kerf.Construction.TorusOptions", ["LoftOptions"] = "Kerf.Construction.LoftOptions", ["SewOptions"] = "Kerf.Healing.SewOptions",
        ["EllipseCurve3D"] = "Kerf.Geometry.EllipseCurve3D", ["TrimmedCurve3D"] = "Kerf.Geometry.TrimmedCurve3D",
    };

    // Namespaces whose types a template writes in full where they aren't in scope, rather than importing them
    private static readonly string[] NeverImported = ["Kerf.Construction", "Kerf.Healing"];

    private static readonly Regex WrittenNames = new(
        @"(?<![\w.])(Placement|Frame3D|Axis3D|EulerSequence|Angle|Point3D|Vector3D|Direction3D|Transform3D|CoordinateSystem|Constants|FrameExtensions|"
        + string.Join("|", ModelingTypes.Concat(KernelTypes.Keys)) + @")(?=[.(\s<])", RegexOptions.CultureInvariant);

    // Kerf.Modeling's static extension members on the survivors (AxisExtensions, FrameExtensions): a template calling one
    // needs Kerf.Modeling in scope
    private static readonly Regex ModelingStatics = new(@"\bAxis3D\.(?:Through|FromPoints|Of)\(|\bFrame3D\.(?:At|Of|FromXAndYDirections|ThroughPoints)\(", RegexOptions.CultureInvariant);

    private static readonly Regex Placeholder = new(@"\{(?<kind>this|0|1|p|pp|deg|args|arguments|cast)(?::(?<arg>[^{}]*))?\}", RegexOptions.CultureInvariant);

    public static async Task<int> RunAsync(Loaded loaded, string tablePath, bool dryRun, string? reportPath, TextWriter log)
    {
        var types = new Dictionary<string, string>(StringComparer.Ordinal);
        var members = new Dictionary<string, string>(StringComparer.Ordinal);
        foreach (string raw in File.ReadLines(tablePath))
        {
            string line = raw.TrimEnd('\r');
            if (line.Length == 0 || line.StartsWith('#') || line.StartsWith("kind\t", StringComparison.Ordinal))
            {
                continue;
            }

            string[] f = line.Split('\t');
            if (f.Length < 3 || f[0] is not ("type" or "member"))
            {
                throw new FormatException("rewrite-twins: bad row: " + raw);
            }

            (f[0] == "type" ? types : members)[f[1]] = f[2];
        }

        var used = new ConcurrentDictionary<string, int>();
        var notices = new ConcurrentBag<string>();
        var results = new ConcurrentBag<(string Path, string Text, int Count)>();
        await Parallel.ForEachAsync(loaded.Documents, async (document, ct) =>
        {
            SemanticModel model = (await document.GetSemanticModelAsync(ct))!;
            SyntaxNode root = (await document.GetSyntaxRootAsync(ct))!;
            string text = (await document.GetTextAsync(ct)).ToString();
            string Where(SyntaxNode n) => $"{document.FilePath}({n.GetLocation().GetLineSpan().StartLinePosition.Line + 1})";
            var edits = new List<Edit>();
            var namespaces = new HashSet<string>(StringComparer.Ordinal);

            bool IsTwin(ITypeSymbol? t) => t is not null && types.ContainsKey(Full(t.OriginalDefinition));
            // The twins whose equality changes (rounded before, exact after): not the enums, whose equality doesn't
            bool RoundedTwin(INamedTypeSymbol t) => IsTwin(t) && t.TypeKind != TypeKind.Enum && t.Name != "RotationOrder";
            string? TwinIn(ITypeSymbol? t) => TwinInDepth(t, 0);
            // A twin class whose survivor is a struct (Location, Translation, Rotation, Plane, Axis): never null after R2
            bool BecomesStruct(ITypeSymbol? t) => t is INamedTypeSymbol { TypeKind: TypeKind.Class } n && IsTwin(n)
                && types[Full(n.OriginalDefinition)] is var survivor
                && (survivor is "Kerf.Topology.Placement" or "Kerf.Geometry.Frame3D" or "Kerf.Geometry.Axis3D"
                    || model.Compilation.GetTypeByMetadataName(survivor) is { IsValueType: true });
            string? TwinInDepth(ITypeSymbol? t, int depth) => depth > 3 ? null : t switch
            {
                null => null,
                INamedTypeSymbol n when RoundedTwin(n) => n.Name,
                INamedTypeSymbol n when n.IsTupleType => n.TupleElements.Select(e => TwinInDepth(e.Type, depth + 1)).FirstOrDefault(x => x is not null),
                INamedTypeSymbol n when n.IsGenericType && n.TypeArguments.Select(a => TwinInDepth(a, depth + 1)).FirstOrDefault(x => x is not null) is { } inArgument => inArgument,
                // A record, or a type equal by its values, that holds one: its equality is the twin's
                INamedTypeSymbol n when (n.IsRecord || n.AllInterfaces.Any(i => i.Name == "IEquatable")) && n.Locations.Any(l => l.IsInSource)
                    && n.GetMembers().Select(m => m switch { IFieldSymbol { IsStatic: false } f => f.Type, _ => null })
                        .Select(mt => TwinInDepth(mt, depth + 1)).FirstOrDefault(x => x is not null) is { } held => $"{n.Name} (holding a {held})",
                IArrayTypeSymbol a => TwinInDepth(a.ElementType, depth + 1),
                _ => null,
            };

            // A survivor's simple name, or its full name where the simple one means something else here
            string Name(string fullName, int position)
            {
                int dot = fullName.LastIndexOf('.');
                string simple = fullName[(dot + 1)..], ns = fullName[..dot];
                var found = model.LookupNamespacesAndTypes(position, name: simple);
                if (found.Length > 0 && !found.All(s => s is INamedTypeSymbol n && Full(n) == fullName))
                {
                    return "global::" + fullName;
                }

                // A member of that name in scope (a test's method Text()) hides the type in an expression
                if (model.LookupSymbols(position, name: simple).Any(s => s is not (INamedTypeSymbol or INamespaceSymbol)))
                {
                    return "global::" + fullName;
                }

                if (found.Length == 0 && !InNamespace(model, position, ns))
                {
                    // A using that would make a name the file already uses ambiguous (Kerf.Topology's Orientation beside
                    // Avalonia's, SWA 9 December 2026): the survivor in full instead
                    if (NeverImported.Contains(ns) || Collides(ns))
                    {
                        return "global::" + fullName;
                    }

                    namespaces.Add(ns);
                }

                return simple;
            }

            // Whether a namespace is in scope at a position: the file's or a global using, or an enclosing namespace
            bool Imported(string ns, int position) => InNamespace(model, position, ns)
                || model.GetImportScopes(position, ct).Any(scope => scope.Imports.Any(i => i.NamespaceOrType is INamespaceSymbol n && n.ToDisplayString() == ns));

            // Whether importing a namespace would make one of the type names this file uses (bound elsewhere) ambiguous
            Dictionary<string, bool>? collisions = null;
            HashSet<(string Name, string Namespace)>? usedTypes = null;
            bool Collides(string ns)
            {
                collisions ??= new(StringComparer.Ordinal);
                if (collisions.TryGetValue(ns, out bool known))
                {
                    return known;
                }

                // A name reached through an alias (a global using Selector = …;, as Swarf's tests have) or declared in
                // the file's own namespace or one enclosing it is found before any namespace a using imports: it can't
                // be made ambiguous (SWA's ThreadCarryTests, re-run 9 December 2026)
                string fileNamespace = root.DescendantNodes().OfType<BaseNamespaceDeclarationSyntax>().FirstOrDefault()?.Name.ToString() ?? "";
                usedTypes ??= root.DescendantNodes().OfType<IdentifierNameSyntax>()
                    .Where(n => n.Parent is not QualifiedNameSyntax q || q.Left == n)
                    .Where(n => model.GetAliasInfo(n, ct) is null)
                    .Select(n => model.GetSymbolInfo(n, ct).Symbol as INamedTypeSymbol)
                    .Where(t => t is not null)
                    .Select(t => (t!.Name, t.ContainingNamespace?.ToDisplayString() ?? ""))
                    .Where(u => u.Item2.Length > 0 && fileNamespace != u.Item2 && !fileNamespace.StartsWith(u.Item2 + ".", StringComparison.Ordinal))
                    .ToHashSet();
                INamespaceSymbol? target = model.Compilation.GlobalNamespace;
                foreach (string part in ns.Split('.'))
                {
                    target = target?.GetNamespaceMembers().FirstOrDefault(m => m.Name == part);
                }

                bool collides = target is not null && usedTypes.Any(u => u.Namespace != ns
                    && target.GetTypeMembers(u.Name).Any(t => t.DeclaredAccessibility == Accessibility.Public));
                collisions[ns] = collides;
                return collides;
            }

            // The names a template writes, each in scope or written in full (the template's own text: never an argument's)
            string Scoped(string written, int position)
                => WrittenNames.Replace(written, m => Name(m.Value switch
                    {
                        "Placement" => "Kerf.Topology.Placement",
                        "Constants" => "Kerf.Modeling.Constants",
                        "FrameExtensions" => "Kerf.Modeling.FrameExtensions",
                        var other when ModelingTypes.Contains(other) => "Kerf.Modeling." + other,
                        var other when KernelTypes.TryGetValue(other, out string? full) => full,
                        var other => "Kerf.Geometry." + other,
                    }, position));

            bool InsideTwin(SyntaxNode node) => node.Ancestors().OfType<BaseTypeDeclarationSyntax>()
                .Any(d => model.GetDeclaredSymbol(d, ct) is INamedTypeSymbol t && IsTwin(t));

            void Notice(SyntaxNode node, string what) => notices.Add($"{Where(node)}: {what}: {Flat(node)}");

            // The struct a call's member is called on, and the member's name: x.M(…), or x?.M(…) (its type unwrapped)
            (INamedTypeSymbol? Type, string Called) CapturedReceiver(InvocationExpressionSyntax call)
            {
                ExpressionSyntax? receiver = call.Expression switch
                {
                    MemberAccessExpressionSyntax access => access.Expression,
                    MemberBindingExpressionSyntax => call.Ancestors().OfType<ConditionalAccessExpressionSyntax>().FirstOrDefault()?.Expression,
                    _ => null,
                };
                string called = call.Expression switch
                {
                    MemberAccessExpressionSyntax access => access.Name.Identifier.Text,
                    MemberBindingExpressionSyntax binding => binding.Name.Identifier.Text,
                    _ => "",
                };
                ITypeSymbol? type = receiver is null ? null : model.GetTypeInfo(receiver, ct).Type;
                if (type is INamedTypeSymbol { OriginalDefinition.SpecialType: SpecialType.System_Nullable_T } nullable)
                {
                    type = nullable.TypeArguments[0];
                }

                return (type is INamedTypeSymbol { IsValueType: true } named ? named : null, called);
            }

            // Documentation too: crefs name the merged types and their members
            foreach (SyntaxNode node in root.DescendantNodes(descendIntoTrivia: true))
            {
                if (node is not (ExpressionSyntax or TypeSyntax or CrefSyntax or PatternSyntax) || InsideTwin(node))
                {
                    continue;
                }

                // Equality on the merged types, and the uses whose meaning a type rewrite changes: listed
                Listed(node);

                switch (node)
                {
                    case BaseObjectCreationExpressionSyntax creation when model.GetSymbolInfo(creation, ct).Symbol is IMethodSymbol ctor && IsTwin(ctor.ContainingType):
                        Member(creation, ctor, null, model.GetOperation(creation, ct) is IObjectCreationOperation c ? c.Arguments : []);
                        break;
                    case InvocationExpressionSyntax captured when model.GetSymbolInfo(captured, ct).Symbol is IMethodSymbol extension && !IsTwin(extension.ContainingType)
                                                                && extension.Parameters.Any(p => TwinIn(p.Type) is not null)
                                                                && CapturedReceiver(captured) is ({ } receiverType, var called)
                                                                && receiverType.GetMembers(called).OfType<IMethodSymbol>().Any(m => !m.IsStatic && m.DeclaredAccessibility == Accessibility.Public
                                                                    && m.Parameters.Length > 0 && types.ContainsValue(Full(m.Parameters[0].Type)))
                                                                && !SymbolEqualityComparer.Default.Equals(model.GetTypeInfo(captured, ct).Type, receiverType.GetMembers(called).OfType<IMethodSymbol>().First(m => !m.IsStatic).ReturnType):
                        // The survivor's own instance member (the kernel's Face.Moved(in Placement), returning Shape) will bind
                        // where the merged type's extension (returning the receiver's type) did: the result is cast back
                        {
                            string cast = receiverType.Name;
                            SyntaxNode outer = captured.Parent!;
                            while (outer is ParenthesizedExpressionSyntax)
                            {
                                outer = outer.Parent!;
                            }

                            if (captured.Expression is MemberBindingExpressionSyntax)
                            {
                                // After ?. the cast would have to take in the whole access, and to a nullable type: by hand
                                Notice(captured, $"{called} after ?.: the kernel's member returns Shape, so cast back to {cast}? by hand");
                            }
                            else if (outer is CastExpressionSyntax already && SymbolEqualityComparer.Default.Equals(model.GetTypeInfo(already.Type, ct).Type, receiverType))
                            {
                                // Cast to the type already (the code read the extension's result as its own type): nothing to add
                                used.AddOrUpdate("capture " + called, 1, (_, n) => n + 1);
                            }
                            else
                            {
                                bool member = captured.Parent is MemberAccessExpressionSyntax or ElementAccessExpressionSyntax or ConditionalAccessExpressionSyntax
                                              or PrefixUnaryExpressionSyntax or PostfixUnaryExpressionSyntax;
                                edits.Add(new Edit(captured.Span, render => member ? $"(({cast}){render(captured.Span)})" : $"({cast}){render(captured.Span)}", "capture " + called));
                                used.AddOrUpdate("capture " + called, 1, (_, n) => n + 1);
                            }
                        }

                        break;
                    case InvocationExpressionSyntax invocation when model.GetSymbolInfo(invocation, ct).Symbol is IMethodSymbol method
                                                                   && (IsTwin(method.ContainingType) || RowOf(members, method) is not null):
                        Member(invocation, method, invocation.Expression is MemberAccessExpressionSyntax calledAccess ? calledAccess.Expression : null,
                               model.GetOperation(invocation, ct) is IInvocationOperation inv ? inv.Arguments : [], invocation.ArgumentList);
                        break;
                    case MemberAccessExpressionSyntax access when access.Parent is not InvocationExpressionSyntax { Expression: var e } || e != access:
                        if (model.GetSymbolInfo(access, ct).Symbol is { Kind: SymbolKind.Property or SymbolKind.Field } property
                            && (IsTwin(property.ContainingType) || members.ContainsKey(KeyOf(property))))
                        {
                            Member(access, property, property.IsStatic ? null : access.Expression, []);
                        }

                        break;
                    case BinaryExpressionSyntax binary when model.GetSymbolInfo(binary, ct).Symbol is IMethodSymbol { MethodKind: MethodKind.UserDefinedOperator } op && IsTwin(op.ContainingType)
                                                         && op.Name != "op_Equality" && op.Name != "op_Inequality":
                        Operator(binary, op, [binary.Left, binary.Right]);
                        break;
                    case PrefixUnaryExpressionSyntax unary when model.GetSymbolInfo(unary, ct).Symbol is IMethodSymbol { MethodKind: MethodKind.UserDefinedOperator } op && IsTwin(op.ContainingType):
                        Operator(unary, op, [unary.Operand]);
                        break;
                    case MemberBindingExpressionSyntax binding when model.GetSymbolInfo(binding, ct).Symbol is { } bound
                                                                && (IsTwin(bound.ContainingType) || members.ContainsKey(KeyOf(bound)))
                                                                && members.GetValueOrDefault(KeyOf(bound)) is not (null or "KEEP"):
                        Notice(binding, $"{KeyOf(bound)} after ?., by hand");
                        break;
                    case IdentifierNameSyntax name when !name.IsVar && name.Parent is not QualifiedNameSyntax
                                                     && model.GetSymbolInfo(name, ct).Symbol is INamedTypeSymbol type && IsTwin(type):
                        TypeReference(name, type);
                        break;
                    case QualifiedNameSyntax qualified when model.GetSymbolInfo(qualified, ct).Symbol is INamedTypeSymbol type && IsTwin(type):
                        edits.Add(new Edit(qualified.Span, _ => "global::" + types[Full(type)], "type " + Full(type)));
                        used.AddOrUpdate("type " + Full(type), 1, (_, n) => n + 1);
                        break;
                }
            }

            if (edits.Count == 0)
            {
                return;
            }

            // The outermost edits, each rendering the edits inside its arguments and receiver; an argument rewritten itself
            // has an edit of the argument's own span, applied when that span is rendered (never the edit being written)
            edits.Sort((a, b) => a.Span.Start != b.Span.Start ? a.Span.Start.CompareTo(b.Span.Start) : b.Span.Length.CompareTo(a.Span.Length));
            var writing = new HashSet<Edit>();
            string Render(TextSpan span)
            {
                var builder = new StringBuilder();
                int at = span.Start;
                foreach (Edit edit in edits)
                {
                    if (edit.Span.Start < at || !span.Contains(edit.Span) || writing.Contains(edit))
                    {
                        continue;
                    }

                    builder.Append(text, at, edit.Span.Start - at);
                    writing.Add(edit);
                    builder.Append(edit.Text(Render));
                    writing.Remove(edit);
                    at = edit.Span.End;
                }

                builder.Append(text, at, span.End - at);
                return builder.ToString();
            }

            string newText = Render(new TextSpan(0, text.Length));
            foreach (string ns in namespaces.Order(StringComparer.Ordinal))
            {
                newText = AddUsing(newText, ns);
            }

            results.Add((document.FilePath!, newText, edits.Count));
            return;

            // An argument's value where it is known: a constant (a number as double), or Angle.FromDegrees/FromRadians of one
            // (as "degrees:x"/"radians:x"); and its text where it reads the same however often it is evaluated ("" otherwise)
            (string Text, object? Value) Known(ExpressionSyntax expression)
            {
                ExpressionSyntax bare = expression;
                while (bare is ParenthesizedExpressionSyntax p)
                {
                    bare = p.Expression;
                }

                object? value = Number(bare);
                if (value is null && bare is InvocationExpressionSyntax { Expression: MemberAccessExpressionSyntax { Name.Identifier.Text: "FromDegrees" or "FromRadians" } from } call
                    && call.ArgumentList.Arguments.Count == 1 && model.GetSymbolInfo(call, ct).Symbol is IMethodSymbol { ContainingType.Name: "Angle" }
                    && Number(call.ArgumentList.Arguments[0].Expression) is double number)
                {
                    value = (from.Name.Identifier.Text == "FromDegrees" ? "degrees:" : "radians:") + number.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
                }

                bool settled = Settled(bare) || bare is InvocationExpressionSyntax { Expression: MemberAccessExpressionSyntax { Name.Identifier.Text: "FromDegrees" or "FromRadians" } } angle
                    && model.GetSymbolInfo(angle, ct).Symbol is IMethodSymbol { ContainingType.Name: "Angle" } && angle.ArgumentList.Arguments.All(a => Settled(a.Expression));
                return (settled ? Regex.Replace(bare.ToString(), @"\s+", "") : "", value);

                object? Number(ExpressionSyntax e) => model.GetConstantValue(e, ct) is { HasValue: true, Value: var v and not null }
                    ? v is string or bool ? v : System.Convert.ToDouble(v, System.Globalization.CultureInfo.InvariantCulture) : null;
            }

            // Whether an expression reads the same however often it is evaluated, with no effect
            bool Settled(ExpressionSyntax expression) => expression switch
            {
                ParenthesizedExpressionSyntax p => Settled(p.Expression),
                LiteralExpressionSyntax or ThisExpressionSyntax => true,
                PrefixUnaryExpressionSyntax { RawKind: (int)SyntaxKind.UnaryMinusExpression or (int)SyntaxKind.UnaryPlusExpression } u => Settled(u.Operand),
                BinaryExpressionSyntax { RawKind: (int)SyntaxKind.AddExpression or (int)SyntaxKind.SubtractExpression or (int)SyntaxKind.MultiplyExpression or (int)SyntaxKind.DivideExpression } b
                    when model.GetSymbolInfo(b, ct).Symbol is null or IMethodSymbol { MethodKind: MethodKind.BuiltinOperator } => Settled(b.Left) && Settled(b.Right),
                IdentifierNameSyntax or MemberAccessExpressionSyntax when model.GetSymbolInfo(expression, ct).Symbol is ILocalSymbol or IParameterSymbol
                    or IFieldSymbol { IsReadOnly: true } or IFieldSymbol { IsConst: true } or IFieldSymbol { IsStatic: false } =>
                    expression is not MemberAccessExpressionSyntax m || Settled(m.Expression) || model.GetSymbolInfo(m.Expression, ct).Symbol is ITypeSymbol,
                ObjectCreationExpressionSyntax { ArgumentList: { } list, Initializer: null } o when model.GetTypeInfo(o, ct).Type is { IsValueType: true } =>
                    list.Arguments.All(a => Settled(a.Expression)),
                _ => false,
            };

            // A rewrite's text, parenthesized where it isn't a primary expression and its place could bind into it
            static string Placed(SyntaxNode node, string written)
            {
                ExpressionSyntax parsed = SyntaxFactory.ParseExpression(written);
                bool primary = parsed is IdentifierNameSyntax or GenericNameSyntax or MemberAccessExpressionSyntax or InvocationExpressionSyntax
                    or ElementAccessExpressionSyntax or BaseObjectCreationExpressionSyntax or LiteralExpressionSyntax or ParenthesizedExpressionSyntax
                    or ThisExpressionSyntax or TypeOfExpressionSyntax or DefaultExpressionSyntax or AliasQualifiedNameSyntax or QualifiedNameSyntax
                    or CollectionExpressionSyntax or TupleExpressionSyntax;
                bool free = node.Parent is ArgumentSyntax or EqualsValueClauseSyntax or ReturnStatementSyntax or ArrowExpressionClauseSyntax
                    or ParenthesizedExpressionSyntax or ExpressionElementSyntax or ExpressionStatementSyntax or InitializerExpressionSyntax
                    or AnonymousFunctionExpressionSyntax or YieldStatementSyntax or ThrowStatementSyntax
                    || node.Parent is AssignmentExpressionSyntax assignment && assignment.Right == node;
                return primary || free ? written : $"({written})";
            }

            void Listed(SyntaxNode node)
            {
                switch (node)
                {
                    case BinaryExpressionSyntax { RawKind: (int)SyntaxKind.EqualsExpression or (int)SyntaxKind.NotEqualsExpression } equality:
                    {
                        string? held = model.GetSymbolInfo(equality, ct).Symbol is IMethodSymbol { ContainingType: var opType } && TwinIn(opType) is { } t ? t
                            : TwinIn(model.GetTypeInfo(equality.Left, ct).Type) ?? TwinIn(model.GetTypeInfo(equality.Right, ct).Type);
                        if (held is not null && equality.Right is not LiteralExpressionSyntax { RawKind: (int)SyntaxKind.NullLiteralExpression })
                            Notice(equality, $"== on {held}: rounded before, exact after (IsNear is the tolerant test, a distance and an angle)");
                        break;
                    }

                    case InvocationExpressionSyntax { Expression: IdentifierNameSyntax { Identifier.Text: "nameof" } } nameOf
                        when nameOf.ArgumentList.Arguments.Any(a => a.Expression.DescendantNodesAndSelf().Any(n => model.GetSymbolInfo(n, ct).Symbol is INamedTypeSymbol t && IsTwin(t))):
                        Notice(nameOf, "nameof a merged type: the name written changes");
                        break;
                    // A test for null on a twin that becomes a struct: `{ }`, `not null`, `null` or a type pattern always (or never)
                    // matches a struct, its default value too (SWA, 9 December 2026: `FirstOrDefault(…) is { Plane: { } plane }`
                    // matched the default tuple, so an unknown plane name gave a default frame instead of none)
                    case PatternSyntax pattern when TestsNull(pattern) && model.GetOperation(pattern, ct) is IPatternOperation { InputType: var input }
                                                   && BecomesStruct(input):
                        Notice(pattern, $"a test for null on {input.Name}, a struct after R2: it matches the default value too (test another member, or make it nullable)");
                        break;
                    case InvocationExpressionSyntax { Expression: IdentifierNameSyntax { Identifier.Text: "ReferenceEquals" } or MemberAccessExpressionSyntax { Name.Identifier.Text: "ReferenceEquals" } } same:
                        // Reference equality isn't the twins' rounded equality: listed only where an argument becomes a struct
                        if (same.ArgumentList.Arguments.Any(a => BecomesStruct(model.GetTypeInfo(a.Expression, ct).Type)))
                            Notice(same, "ReferenceEquals on a type that becomes a struct: always false after R2 (each is boxed apart); compare the values");
                        break;
                    case InvocationExpressionSyntax call when model.GetSymbolInfo(call, ct).Symbol is IMethodSymbol called:
                    {
                        ITypeSymbol? receiverType = call.Expression is MemberAccessExpressionSyntax ma ? model.GetTypeInfo(ma.Expression, ct).Type : null;
                        if (called.ContainingType?.ToDisplayString() == "System.Enum"
                            && (called.TypeArguments.Any(IsTwin) || call.ArgumentList.Arguments.Any(a => a.Expression is TypeOfExpressionSyntax to && IsTwin(model.GetTypeInfo(to.Type, ct).Type))))
                        {
                            Notice(call, "Enum's members on a merged enum: EulerSequence has 24 members, in another order");
                            break;
                        }

                        if (called.Name is "Equals" or "GetHashCode" or "ReferenceEquals" or "Equal" or "NotEqual" or "Contains" or "DoesNotContain" or "Distinct"
                                or "DistinctBy" or "ToHashSet" or "GroupBy" or "IndexOf" or "LastIndexOf" or "Remove" or "Single" or "ToDictionary" or "ToLookup"
                                or "SequenceEqual" or "Except" or "ExceptBy" or "Union" or "UnionBy" or "Intersect" or "IntersectBy" or "ContainsKey" or "TryAdd"
                                or "Add" or "Equivalent" or "CountBy" or "AggregateBy"
                            && (called.Name is not ("Add" or "TryAdd" or "Remove") || receiverType?.Name is "HashSet" or "Dictionary" or "ConcurrentDictionary" or "SortedSet" or "ISet" or "IDictionary"
                                || called.ContainingType?.Name is "HashSet" or "Dictionary" or "ConcurrentDictionary" or "ISet" or "IDictionary")
                            && (called.Name is "Equals" or "GetHashCode" or "ReferenceEquals" || ComparesByEquality(called.ContainingType))
                            && (called.TypeArguments.Select(TwinIn).FirstOrDefault(x => x is not null)
                                ?? TwinIn(called.ContainingType) ?? TwinIn(receiverType)
                                ?? called.Parameters.Select(p => TwinIn(p.Type)).FirstOrDefault(x => x is not null)
                                ?? call.ArgumentList.Arguments.Select(a => TwinIn(model.GetTypeInfo(a.Expression, ct).Type)).FirstOrDefault(x => x is not null)) is { } compared)
                        {
                            Notice(call, $"{called.ContainingType?.Name}.{called.Name} compares {compared} by its equality: rounded before, exact after");
                        }

                        break;
                    }

                    case MemberAccessExpressionSyntax { Name.Identifier.Text: "Default" } comparer when model.GetTypeInfo(comparer.Expression, ct).Type is INamedTypeSymbol { Name: "EqualityComparer" } ec
                                                                                                  && TwinIn(ec) is { } compared:
                        Notice(comparer, $"EqualityComparer of {compared}: rounded before, exact after");
                        break;
                    case BaseObjectCreationExpressionSyntax or CollectionExpressionSyntax when model.GetTypeInfo(node, ct).ConvertedType is INamedTypeSymbol { IsGenericType: true } made
                                                                                           && made.Name is "HashSet" or "Dictionary" or "ConcurrentDictionary" or "SortedSet" or "SortedDictionary" or "ImmutableHashSet" or "ImmutableDictionary" or "FrozenSet" or "FrozenDictionary"
                                                                                           && TwinIn(made.TypeArguments[0]) is { } key:
                        Notice(node, $"{made.Name} keyed by {key}: rounded before, exact after (PlacementComparer.Rounded keeps the rounding)");
                        break;
                    case CastExpressionSyntax cast when IsTwin(model.GetTypeInfo(cast.Type, ct).Type):
                        Notice(cast, "a cast to a merged type: an enum's numbers aren't EulerSequence's; a conversion may not exist");
                        break;
                    case TypeOfExpressionSyntax typeOf when IsTwin(model.GetTypeInfo(typeOf.Type, ct).Type):
                        Notice(typeOf, "typeof a merged type: it is the survivor's now (its assembly is the kernel's)");
                        break;
                }
            }

            // A collection, LINQ or Assert: the members of these names there compare their items or arguments by equality, where
            // the model's own members of the names (ShapeList.GroupBy(axis), Axis.Intersect, Plane.Contains) are geometry
            static bool ComparesByEquality(INamedTypeSymbol? type)
            {
                string ns = type?.ContainingNamespace?.ToDisplayString() ?? "";
                return ns.StartsWith("System.Collections", StringComparison.Ordinal) || ns.StartsWith("System.Linq", StringComparison.Ordinal)
                    || type?.Name is "Assert" or "Enumerable" or "Queryable" or "MemoryExtensions" or "CollectionExtensions";
            }

            void TypeReference(SimpleNameSyntax name, INamedTypeSymbol type)
            {
                string survivor = types[Full(type)];
                if (name.Parent is MemberAccessExpressionSyntax { Expression: var qualifier } access && qualifier == name
                    && model.GetSymbolInfo(access, ct).Symbol is { } member && IsTwin(member.ContainingType) && member.IsStatic
                    && members.ContainsKey(KeyOf(member)) && members[KeyOf(member)] != "KEEP")
                {
                    return;   // a static member's template writes its type itself
                }

                int position = name.SpanStart;
                edits.Add(new Edit(name.Span, _ => Name(survivor, position), "type " + Full(type)));
                used.AddOrUpdate("type " + Full(type), 1, (_, n) => n + 1);
            }

            void Operator(ExpressionSyntax node, IMethodSymbol op, ExpressionSyntax[] operands)
            {
                string key = KeyOf(op);
                if (!members.TryGetValue(key, out string? template))
                {
                    Notice(node, $"no row for {key}");
                    return;
                }

                used.AddOrUpdate(key, 1, (_, n) => n + 1);
                if (template == "KEEP")
                {
                    return;
                }

                if (template == "HAND")
                {
                    Notice(node, $"{key}, by hand");
                    return;
                }

                int position = node.SpanStart;
                edits.Add(new Edit(node.Span, render => Placed(node, Placeholder.Replace(Scoped(template, position), m => m.Groups["kind"].Value switch
                {
                    "0" => Primary(operands[0], render),
                    "1" => Primary(operands[1], render),
                    var k => throw new FormatException($"rewrite-twins: {k} in an operator's template: {template}"),
                })), key));
            }

            void Member(ExpressionSyntax node, ISymbol symbol, ExpressionSyntax? receiver, IEnumerable<IArgumentOperation> arguments,
                        ArgumentListSyntax? argumentList = null)
            {
                string key = RowOf(members, symbol) ?? KeyOf(symbol);
                if (!members.TryGetValue(key, out string? template))
                {
                    Notice(node, $"no row for {key}");
                    return;
                }

                used.AddOrUpdate(key, 1, (_, n) => n + 1);
                var given = arguments.Where(a => a.ArgumentKind != ArgumentKind.DefaultValue && a.Parameter is not null && a.Syntax is ArgumentSyntax)
                                     .ToDictionary(a => a.Parameter!.Name, a => ((ArgumentSyntax)a.Syntax).Expression);

                // Alternatives, the first whose conditions the call meets: [given:a,b] (each given), [absent:c] (none given),
                // [same:a,b] (both given, the same value), [differ:a,b] (both given, known values that differ)
                if (Choose(template, given, Known) is not { } chosen)
                {
                    Notice(node, $"{key}: no alternative fits the arguments given ({string.Join(", ", given.Keys)}), by hand");
                    return;
                }

                template = chosen;
                if (template == "KEEP")
                {
                    // A twin's member the survivor keeps may be Kerf.Modeling's extension member on it (Frame3D.Offset,
                    // Axis3D.Through): a file that reached it through the twin's own member needs Kerf.Modeling imported
                    // (SWA, 9 December 2026)
                    if (IsTwin(symbol.ContainingType) && !Imported("Kerf.Modeling", node.SpanStart))
                    {
                        if (Collides("Kerf.Modeling"))
                            Notice(node, $"{key} may be Kerf.Modeling's extension member after R2, and a using of Kerf.Modeling would make a name here ambiguous: by hand");
                        else
                            namespaces.Add("Kerf.Modeling");
                    }

                    return;
                }

                if (template == "HAND")
                {
                    Notice(node, $"{key}{(given.Count > 0 ? $" ({string.Join(", ", given.Keys)})" : "")}, by hand");
                    return;
                }

                if (!symbol.IsStatic && symbol is not IMethodSymbol { MethodKind: MethodKind.Constructor } && receiver is null)
                {
                    Notice(node, $"{key} without a receiver written, by hand");
                    return;
                }

                // A ?. access: the receiver is the binding's; by hand
                if (node.Ancestors().OfType<ConditionalAccessExpressionSyntax>().FirstOrDefault()?.WhenNotNull.Span.Contains(node.Span) == true && receiver is null)
                {
                    Notice(node, $"{key} after ?., by hand");
                    return;
                }

                // An argument a template needs (a placeholder with no default) that the call doesn't bind (code that doesn't
                // compile, an argument the binder couldn't match): by hand, never a guess
                var unbound = Placeholder.Matches(Regex.Replace(template, "«[^«»]*»", ""))
                    .Where(m => m.Groups["kind"].Value is "p" or "pp" or "deg" && !m.Groups["arg"].Value.Contains('!'))
                    .Select(m => m.Groups["arg"].Value).Where(name => !given.ContainsKey(name)).Distinct().ToList();
                if (unbound.Count > 0)
                {
                    Notice(node, $"{key}: {string.Join(", ", unbound)} not bound, by hand");
                    return;
                }

                // A template that calls one of Kerf.Modeling's static extension members on a survivor (Axis3D.Through,
                // Frame3D.At, Frame3D.Of, …) needs Kerf.Modeling imported, as KEEP does: a file that wrote the twin in full
                // (new Kerf.Modeling.Axis(…)) had no using of it (SWA's ThreadCarryTests, re-run 9 December 2026)
                if (ModelingStatics.IsMatch(template) && !Imported("Kerf.Modeling", node.SpanStart))
                {
                    if (Collides("Kerf.Modeling"))
                    {
                        Notice(node, $"{key}'s template calls Kerf.Modeling's extension member, and a using of Kerf.Modeling would make a name here ambiguous: by hand");
                        return;
                    }

                    namespaces.Add("Kerf.Modeling");
                }

                // A collection expression has no type of its own: where a template reads a member of one ({pp:…}), it is
                // cast to the parameter's type
                var typed = arguments.Where(a => a.Parameter is not null && a.Syntax is ArgumentSyntax { Expression: CollectionExpressionSyntax })
                                     .ToDictionary(a => a.Parameter!.Name, a => a.Parameter!.Type.ToMinimalDisplayString(model, node.SpanStart));

                // A placeholder the template writes more than once evaluates its expression as often: only a value that
                // reads the same each time (a local, a parameter, a literal, a field, a new point of those) is written so
                if (receiver is not null && Placeholder.Matches(template).Count(m => m.Groups["kind"].Value == "this") > 1 && !Settled(receiver))
                {
                    Notice(node, $"{key} writes its receiver more than once: hoist it to a local, by hand");
                    return;
                }

                foreach (var repeated in Placeholder.Matches(template).Where(m => m.Groups["kind"].Value is "p" or "pp" or "deg")
                             .GroupBy(m => m.Groups["arg"].Value.Split('!')[0]).Where(g => g.Count() > 1))
                {
                    if (given.TryGetValue(repeated.Key, out ExpressionSyntax? argument) && !Settled(argument))
                    {
                        Notice(node, $"{key} writes its {repeated.Key} more than once: hoist it to a local, by hand");
                        return;
                    }
                }

                int position = node.SpanStart;
                string cast = model.GetTypeInfo(node, ct).Type is { Name: not ("" or "Shape") } had ? $"({had.ToMinimalDisplayString(model, position)})" : "";
                TextSpan? written = argumentList is null ? null : TextSpan.FromBounds(argumentList.OpenParenToken.Span.End, argumentList.CloseParenToken.SpanStart);
                edits.Add(new Edit(node.Span, render => Placed(node, Fill(Scoped(template, position), given, receiver, render, cast, written, typed)), key));
            }
        });

        int files = 0, changes = 0;
        foreach ((string path, string newText, int count) in results.OrderBy(r => r.Path, StringComparer.Ordinal))
        {
            files++;
            changes += count;
            if (!dryRun)
            {
                File.WriteAllText(path, newText, Program.EncodingOf(path));
            }
        }

        var report = new StringBuilder();
        report.AppendLine($"kerf-rename rewrite-twins {tablePath}: {(dryRun ? "would change" : "changed")} {files} files, {changes} edits");
        report.AppendLine();
        report.AppendLine("Rows and the sites they matched:");
        foreach (string key in used.Keys.Where(k => k.StartsWith("capture ", StringComparison.Ordinal)).Order(StringComparer.Ordinal))
        {
            report.AppendLine($"  {used[key],6}  {key}  ->  cast back to the receiver's type");
        }

        foreach (string key in types.Keys.Select(k => "type " + k).Concat(members.Keys).Order(StringComparer.Ordinal))
        {
            string row = key.StartsWith("type ", StringComparison.Ordinal) ? types[key[5..]] : members[key];
            report.AppendLine($"  {used.GetValueOrDefault(key),6}  {key}  ->  {row}");
        }

        report.AppendLine();
        report.AppendLine($"Left for hand work, or to judge ({notices.Count}):");
        foreach (string notice in notices.Order(StringComparer.Ordinal))
        {
            report.AppendLine("  " + notice);
        }

        if (reportPath is not null)
        {
            File.WriteAllText(reportPath, report.ToString());
        }

        log.WriteLine(report.ToString().Split('\n')[0]);
        return 0;
    }

    /// <summary>A template filled from a call's arguments (by parameter name) and receiver.</summary>
    private static string Fill(string template, Dictionary<string, ExpressionSyntax> given, ExpressionSyntax? receiver, Func<TextSpan, string> render, string cast,
                               TextSpan? arguments = null, Dictionary<string, string>? typed = null)
        => Unspread(FillTemplate(template, given, receiver, render, cast, arguments, typed));

    /// <summary><c>[.. [a, b]]</c>, a spread of a collection expression into one, as <c>[a, b]</c>: the inner has no type of its own.</summary>
    private static string Unspread(string text)
    {
        int at;
        while ((at = text.IndexOf("[.. [", StringComparison.Ordinal)) >= 0)
        {
            int depth = 0, end = -1;
            for (int i = at + 4; i < text.Length; i++)
            {
                depth += text[i] switch { '[' or '(' or '{' => 1, ']' or ')' or '}' => -1, _ => 0 };
                if (depth == 0)
                {
                    end = i;
                    break;
                }
            }

            if (end < 0 || end + 1 >= text.Length || text[end + 1] != ']')
            {
                break;
            }

            text = text[..at] + text[(at + 4)..(end + 1)] + text[(end + 2)..];
        }

        return text;
    }

    private static string FillTemplate(string template, Dictionary<string, ExpressionSyntax> given, ExpressionSyntax? receiver, Func<TextSpan, string> render, string cast,
                                       TextSpan? arguments, Dictionary<string, string>? typed)
    {
        // «…»: written only if every argument named in it was given
        template = Regex.Replace(template, "«(?<body>[^«»]*)»", m =>
            Placeholder.Matches(m.Groups["body"].Value).All(p => p.Groups["kind"].Value is "this" or "args" or "arguments" or "cast"
                || given.ContainsKey(p.Groups["arg"].Value.Split('!')[0])) ? m.Groups["body"].Value : "");
        return Placeholder.Replace(template, m =>
        {
            string kind = m.Groups["kind"].Value, arg = m.Groups["arg"].Value;
            if (kind == "this")
            {
                return Primary(receiver!, render);
            }

            if (kind == "cast")
            {
                return cast;
            }

            if (kind == "arguments")
            {
                return arguments is { } span ? render(span).Trim() : throw new FormatException("rewrite-twins: {arguments} outside a call: " + template);
            }

            if (kind == "args")
            {
                var parts = new List<string>();
                bool named = false;
                foreach (string entry in arg.Split(','))
                {
                    var e = Regex.Match(entry.Trim(), @"^(?<old>\w+)(=(?<new>\w+))?(:(?<conv>\w+))?(!(?<default>.+))?$");
                    string old = e.Groups["old"].Value, name = e.Groups["new"].Success ? e.Groups["new"].Value : old;
                    if (given.TryGetValue(old, out ExpressionSyntax? value))
                    {
                        string written = Convert(render(value.Span), e.Groups["conv"].Value);
                        parts.Add(named ? $"{name}: {written}" : written);
                    }
                    else if (e.Groups["default"].Success)
                    {
                        parts.Add(named ? $"{name}: {e.Groups["default"].Value}" : e.Groups["default"].Value);
                    }
                    else
                    {
                        named = true;
                    }
                }

                return string.Join(", ", parts);
            }

            string[] pair = arg.Split('!', 2);
            if (!given.TryGetValue(pair[0], out ExpressionSyntax? argument))
            {
                return pair.Length > 1 ? Convert(pair[1], kind == "deg" ? "deg" : "") : throw new FormatException($"rewrite-twins: {pair[0]} isn't given: {template}");
            }

            return kind switch
            {
                "p" => render(argument.Span),
                "pp" when typed?.TryGetValue(pair[0], out string? type) == true => $"(({type}){render(argument.Span)})",
                "pp" => Primary(argument, render),
                "deg" => Convert(render(argument.Span), "deg"),
                _ => throw new FormatException("rewrite-twins: " + m.Value),
            };
        });
    }

    private static string Convert(string text, string conversion) => conversion switch
    {
        "" => text,
        "deg" => $"Angle.FromDegrees({text})",
        _ => throw new FormatException("rewrite-twins: conversion " + conversion),
    };

    /// <summary>An expression's text, parenthesised unless a member access after it binds to all of it.</summary>
    private static string Primary(ExpressionSyntax expression, Func<TextSpan, string> render)
    {
        // As written, rewrites inside it included: a member access after it binds to all of it only if it is primary
        string text = render(expression.Span);
        ExpressionSyntax parsed = SyntaxFactory.ParseExpression(text);
        return parsed is IdentifierNameSyntax or GenericNameSyntax or MemberAccessExpressionSyntax or InvocationExpressionSyntax or ParenthesizedExpressionSyntax
            or ElementAccessExpressionSyntax or ThisExpressionSyntax or LiteralExpressionSyntax or QualifiedNameSyntax or AliasQualifiedNameSyntax
            or BaseObjectCreationExpressionSyntax
            && !parsed.ContainsDiagnostics
            ? text : $"({text})";
    }

    /// <summary>
    /// A row's template for a call: the first of its alternatives (<c> || </c>) whose conditions the call meets, each
    /// <c>[given:a,b]</c> (those arguments given), <c>[absent:c,d]</c> (none of those given), <c>[same:a,b]</c> (both given
    /// and certainly the same value: the same constant, or the same text read with no effect) and <c>[differ:a,b]</c> (both
    /// given as known constants that differ); null where none does. D3's <c>Edge.MakeCircle</c> needs the last two: equal
    /// angles were the whole circle, which an arc between them isn't (SWA, 9 December 2026: <c>Arc(360, 360)</c>).
    /// </summary>
    private static string? Choose(string template, Dictionary<string, ExpressionSyntax> given, Func<ExpressionSyntax, (string Text, object? Value)> known)
    {
        var names = given.Keys.ToHashSet(StringComparer.Ordinal);
        foreach (string alternative in template.Split(" || "))
        {
            string text = alternative;
            bool fits = true;
            Match condition;
            while ((condition = Regex.Match(text, @"^\[(?<kind>given|absent|same|differ):(?<names>[\w,]+)\]\s*")).Success)
            {
                var listed = condition.Groups["names"].Value.Split(',');
                fits &= condition.Groups["kind"].Value switch
                {
                    "given" => listed.All(names.Contains),
                    "absent" => !listed.Any(names.Contains),
                    var kind => listed.All(names.Contains) && Compare(listed.Select(n => known(given[n])).ToList()) == (kind == "same" ? true : false),
                };
                text = text[condition.Length..];
            }

            if (fits)
            {
                return text;
            }
        }

        return null;
    }

    /// <summary>
    /// Whether known arguments are the same (true), differ (false) or can't be told (null): the same value where each has
    /// one and they are equal, or the same settled text; different only where each has a value and they aren't equal.
    /// </summary>
    private static bool? Compare(List<(string Text, object? Value)> arguments)
    {
        if (arguments.All(a => a.Value is not null))
        {
            if (arguments.All(a => Equals(a.Value, arguments[0].Value)))
            {
                return true;
            }

            // Different only in one kind and unit: 180 degrees and pi radians aren't told apart here
            static string Unit(object? v) => v is string text && text.IndexOf(':') is > 0 and var colon ? text[..colon] : v?.GetType().Name ?? "";
            if (arguments.All(a => Unit(a.Value) == Unit(arguments[0].Value)))
            {
                return false;
            }
        }

        return arguments.All(a => a.Text.Length > 0 && a.Text == arguments[0].Text) ? true : null;
    }

    /// <summary>The row a member has: its own key's, or its owner's <c>Type.Name(*)</c> for a method (every overload), or none.</summary>
    private static string? RowOf(Dictionary<string, string> members, ISymbol symbol)
    {
        string key = KeyOf(symbol);
        if (members.ContainsKey(key))
        {
            return key;
        }

        string any = key.Contains('(') ? key[..key.IndexOf('(')] + "(*)" : key;
        return symbol is IMethodSymbol && members.ContainsKey(any) ? any : null;
    }

    /// <summary>A member's key: its type's full name and its name, with its parameters' types for a method or constructor.</summary>
    private static string KeyOf(ISymbol symbol)
    {
        // An extension block's member under its static class, as the baselines print it
        static string Owner(INamedTypeSymbol type) => Full(type.IsExtension ? type.ContainingType : type);
        if (symbol is IMethodSymbol method)
        {
            method = (method.ReducedFrom ?? method).OriginalDefinition;
            string name = method.MethodKind == MethodKind.Constructor ? method.ContainingType.Name : method.Name;
            return $"{Owner(method.ContainingType)}.{name}({string.Join(",", method.Parameters.Select(p => p.Type.ToDisplayString(SymbolDisplayFormat.MinimallyQualifiedFormat)))})";
        }

        return symbol.ContainingType is { } owner ? Owner(owner) + "." + symbol.Name : symbol.Name;
    }

    /// <summary>Whether a pattern tests for null: <c>{ … }</c> with no type, <c>null</c>, <c>not null</c>, or a type or declaration pattern.</summary>
    private static bool TestsNull(PatternSyntax pattern) => pattern switch
    {
        RecursivePatternSyntax { Type: null } => true,
        ConstantPatternSyntax { Expression: LiteralExpressionSyntax { RawKind: (int)SyntaxKind.NullLiteralExpression } } => true,
        UnaryPatternSyntax { Pattern: var inner } => TestsNull(inner),
        ParenthesizedPatternSyntax { Pattern: var inner } => TestsNull(inner),
        TypePatternSyntax or DeclarationPatternSyntax => true,
        _ => false,
    };

    private static bool InNamespace(SemanticModel model, int position, string name)
    {
        for (INamespaceSymbol? ns = model.GetEnclosingSymbol(position)?.ContainingNamespace; ns is { IsGlobalNamespace: false }; ns = ns.ContainingNamespace)
        {
            if (ns.ToDisplayString() == name)
            {
                return true;
            }
        }

        return false;
    }

    private static string Full(ITypeSymbol type) => type.ToDisplayString(SymbolDisplayFormat.FullyQualifiedFormat).Replace("global::", "");

    private static string Flat(SyntaxNode node)
    {
        string text = Regex.Replace(node.ToString(), @"\s+", " ");
        return text.Length > 160 ? text[..160] + "…" : text;
    }

    private static string AddUsing(string text, string ns)
    {
        if (Regex.IsMatch(text, $@"^using {Regex.Escape(ns)};", RegexOptions.Multiline))
        {
            return text;
        }

        // In order among the plain usings (System's first, then by name); after the last where none sorts after it
        static bool IsSystem(string name) => name == "System" || name.StartsWith("System.", StringComparison.Ordinal);
        static bool Before(string a, string b) => IsSystem(a) != IsSystem(b) ? IsSystem(a) : string.CompareOrdinal(a, b) < 0;
        string newline = text.Contains("\r\n", StringComparison.Ordinal) ? "\r\n" : "\n";
        int at = 0;
        foreach (Match m in Regex.Matches(text, @"^using (?<name>[^=\r\n( ]+);\r?\n", RegexOptions.Multiline))
        {
            if (Before(ns, m.Groups["name"].Value))
            {
                return text[..m.Index] + $"using {ns};" + newline + text[m.Index..];
            }

            at = m.Index + m.Length;
        }

        if (at == 0)
        {
            int namespaceAt = text.IndexOf("namespace ", StringComparison.Ordinal);
            at = namespaceAt < 0 ? 0 : namespaceAt;
            return text[..at] + $"using {ns};" + newline + newline + text[at..];
        }

        return text[..at] + $"using {ns};" + newline + text[at..];
    }
}
