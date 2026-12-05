// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using System.Text;
using System.Text.RegularExpressions;
using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Topology;

namespace Kerf.Kernel.DataExchange.Tests.STEPControl;

/// <summary>
/// STEP data a few kilobytes long that places a box many times through shared structure, written every way the review of
/// Swarf's request 70 found Kerf reads (Swarf's probes `asmgen.py`, `repgen.py` and `variants.py`, ported): assemblies
/// whose levels each place the one below <c>fan</c> times, by occurrences in long or short names or by the simple form of
/// the placing relationship; a representation whose items map the one below, by <c>MAPPED_ITEM</c> or a subtype, through
/// <c>REPRESENTATION_MAP</c> or a subtype, with or without a scale; and any of them with its entity numbers padded.
/// </summary>
internal static partial class HostileStep
{
    private static readonly Lazy<string> BoxStep = new(() =>
    {
        var stream = new MemoryStream();
        Assert.True(Step.Write(Solid.Box(10, 10, 10).Value.Shape, stream).IsSuccess);
        return Encoding.ASCII.GetString(stream.ToArray());
    });

    /// <summary>The nodes of an assembly of <paramref name="fans"/> (innermost first): the root and every placing.</summary>
    public static long Nodes(params int[] fans)
    {
        long nodes = 1;
        foreach (int fan in fans)
        {
            nodes = 1 + fan * nodes;
        }

        return nodes;
    }

    /// <summary>The spellings of an assembly's records.</summary>
    public sealed record Names(string Occurrence = "NEXT_ASSEMBLY_USAGE_OCCURRENCE", string Placing = "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION",
                               string DefinitionShape = "PRODUCT_DEFINITION_SHAPE", string DefinitionRepresentation = "SHAPE_DEFINITION_REPRESENTATION")
    {
        public static Names Long { get; } = new();

        public static Names Short { get; } = new("NAUO", "CDSR", "PRDFSH", "SHDFRP");
    }

    /// <summary>An assembly over the box, each level placing the one below <c>fans[i]</c> times (innermost first).</summary>
    /// <param name="names">How the occurrences and their shapes are spelt.</param>
    /// <param name="simpleRelationship">The placing written <c>REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION('','',#a,#b,#t)</c>, not the complex form.</param>
    public static string Assembly(Names names, bool simpleRelationship, params int[] fans)
    {
        var box = new Box(BoxStep.Value);
        int childDefinition = box.Definition, childRepresentation = box.Representation;
        double step = 30.0;
        for (int level = 1; level <= fans.Length; level++)
        {
            int fan = fans[level - 1];
            int definition = box.Product($"L{level}");
            int shape = box.New($"{names.DefinitionShape}('','',#{definition})");
            var axes = new List<int>();
            for (int i = 0; i < fan; i++)
            {
                int point = box.New(FormattableString.Invariant($"CARTESIAN_POINT('',({i * step:0.0###},0.,0.))"));
                axes.Add(box.New($"AXIS2_PLACEMENT_3D('',#{point},#{box.Z},#{box.X})"));
            }

            int representation = box.New($"SHAPE_REPRESENTATION('',(#{box.Origin},{string.Join(",", axes.Select(a => $"#{a}"))}),#{box.Context})");
            box.New($"{names.DefinitionRepresentation}(#{shape},#{representation})");
            for (int i = 0; i < fan; i++)
            {
                int transformation = box.New($"ITEM_DEFINED_TRANSFORMATION('','',#{box.Origin},#{axes[i]})");
                int relationship = simpleRelationship
                    ? box.New($"REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION('','',#{childRepresentation},#{representation},#{transformation})")
                    : box.New($"( REPRESENTATION_RELATIONSHIP('','',#{childRepresentation},#{representation}) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{transformation}) SHAPE_REPRESENTATION_RELATIONSHIP() )");
                int occurrence = box.New($"{names.Occurrence}('{level}-{i}','','',#{definition},#{childDefinition},$)");
                int placed = box.New($"{names.DefinitionShape}('Placement','Placement of an item',#{occurrence})");
                box.New($"{names.Placing}(#{relationship},#{placed})");
            }

            childDefinition = definition;
            childRepresentation = representation;
            step *= fan;
        }

        return box.Text();
    }

    /// <summary>
    /// One part whose shape representation maps the one below <c>fans[i]</c> times at each level (innermost first), by
    /// <paramref name="item"/> through <paramref name="map"/>; with a <paramref name="scale"/> other than 1, each placing a
    /// <c>CARTESIAN_TRANSFORMATION_OPERATOR_3D</c> of that scale, whose copies are geometry (decision 2452).
    /// </summary>
    public static string Mapped(string item, string map, double scale, params int[] fans) => Mapped(item, map, scale, 0, fans);

    /// <summary>
    /// <see cref="Mapped(string, string, double, int[])"/> by <c>MAPPED_ITEM</c>, with <paramref name="products"/> more
    /// products given the same shape representation, each a root of its own (decision 7007's case).
    /// </summary>
    public static string MappedForProducts(int products, params int[] fans) => Mapped("MAPPED_ITEM", "REPRESENTATION_MAP", 1.0, products, fans);

    private static string Mapped(string item, string map, double scale, int products, int[] fans)
    {
        var box = new Box(BoxStep.Value);
        int child = box.Representation;
        for (int level = 1; level <= fans.Length; level++)
        {
            int fan = fans[level - 1];
            int representationMap = box.New($"{map}(#{box.Origin},#{child})");
            var items = new List<int>();
            for (int i = 0; i < fan; i++)
            {
                double x = i * 2.0 * Math.Pow(fan, level - 1) * 15;
                int point = box.New(FormattableString.Invariant($"CARTESIAN_POINT('',({x:0.0###},0.,0.))"));
                int target = scale == 1.0
                    ? box.New($"AXIS2_PLACEMENT_3D('',#{point},#{box.Z},#{box.X})")
                    : box.New(FormattableString.Invariant($"CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',$,#{box.X},$,#{point},{scale:0.0###},$)"));
                items.Add(box.New($"{item}('',#{representationMap},#{target})"));
            }

            child = box.New($"SHAPE_REPRESENTATION('',(#{box.Origin},{string.Join(",", items.Select(a => $"#{a}"))}),#{box.Context})");
        }

        box.Represent(child);
        for (int i = 0; i < products; i++)
        {
            int definition = box.Product($"X{i}");
            int shape = box.New($"PRODUCT_DEFINITION_SHAPE('','',#{definition})");
            box.New($"SHAPE_DEFINITION_REPRESENTATION(#{shape},#{child})");
        }

        return box.Text();
    }

    /// <summary>
    /// One part whose representation lists a mapped item of a representation of two boxes (the box and a mapped copy of
    /// it) and then, with <paramref name="piece"/>, the box's solid itself, which OCCT's reader passes over as a piece of
    /// the first item; else the mapped copy's own mapped item, which isn't one. Decision 7002's case that asks OCCT's map.
    /// </summary>
    public static string PieceListed(bool piece)
    {
        var box = new Box(BoxStep.Value);
        int Placed(double x, double y)
        {
            int point = box.New(FormattableString.Invariant($"CARTESIAN_POINT('',({x:0.0###},{y:0.0###},0.))"));
            return box.New($"AXIS2_PLACEMENT_3D('',#{point},#{box.Z},#{box.X})");
        }

        int boxMap = box.New($"REPRESENTATION_MAP(#{box.Origin},#{box.Representation})");
        int copy = box.New($"MAPPED_ITEM('',#{boxMap},#{Placed(30, 0)})");
        int two = box.New($"SHAPE_REPRESENTATION('',(#{box.Origin},#{box.Solid},#{copy}),#{box.Context})");
        int twoMap = box.New($"REPRESENTATION_MAP(#{box.Origin},#{two})");
        int placedTwo = box.New($"MAPPED_ITEM('',#{twoMap},#{Placed(0, 60)})");
        box.Represent(box.New($"SHAPE_REPRESENTATION('',(#{box.Origin},#{placedTwo},#{(piece ? box.Solid : copy)}),#{box.Context})"));
        return box.Text();
    }

    /// <summary>The data with every entity number written with leading zeros to <paramref name="digits"/> digits.</summary>
    public static string Padded(string step, int digits) => Reference().Replace(step, m => "#" + m.Groups[1].Value.PadLeft(digits, '0'));

    [GeneratedRegex(@"#(\d+)")]
    private static partial Regex Reference();

    [GeneratedRegex(@"#(\d+)\s*=\s*(.*?);\s*(?=#\d+\s*=|$)", RegexOptions.Singleline)]
    private static partial Regex Record();

    // The box's data, with records added after it
    private sealed class Box
    {
        private readonly string _head;
        private readonly string _data;
        private readonly List<string> _added = [];
        private readonly Dictionary<int, string> _records;
        private int _top;

        public Box(string text)
        {
            int at = text.IndexOf("DATA;", StringComparison.Ordinal) + "DATA;".Length;
            _head = text[..at];
            _data = text[at..text.LastIndexOf("ENDSEC;", StringComparison.Ordinal)];
            _records = Record().Matches(_data).ToDictionary(m => int.Parse(m.Groups[1].Value, CultureInfo.InvariantCulture),
                                                            m => Regex.Replace(m.Groups[2].Value, @"\s+", ""));
            _top = _records.Keys.Max();
            Definition = Find("PRODUCT_DEFINITION(");
            Solid = Find("MANIFOLD_SOLID_BREP(");
            Representation = Find("ADVANCED_BREP_SHAPE_REPRESENTATION(");
            Context = int.Parse(Regex.Match(_records[Representation], @",#(\d+)\)$").Groups[1].Value, CultureInfo.InvariantCulture);
            Origin = Reference().Matches(_records[Representation]).Select(m => int.Parse(m.Groups[1].Value, CultureInfo.InvariantCulture))
                                .First(id => _records[id].StartsWith("AXIS2_PLACEMENT_3D(", StringComparison.Ordinal));
            Z = New("DIRECTION('',(0.,0.,1.))");
            X = New("DIRECTION('',(1.,0.,0.))");
        }

        public int Definition { get; }

        public int Representation { get; }

        public int Solid { get; }

        public int Context { get; }

        public int Origin { get; }

        public int Z { get; }

        public int X { get; }

        private int Find(string start) => _records.Where(r => r.Value.StartsWith(start, StringComparison.Ordinal)).Min(r => r.Key);

        public int New(string body)
        {
            _top++;
            _added.Add($"#{_top} = {body};");
            return _top;
        }

        // A product with its definition, in the box's contexts
        public int Product(string name)
        {
            int productContext = Find("PRODUCT_CONTEXT(");
            int definitionContext = Find("PRODUCT_DEFINITION_CONTEXT(");
            int product = New($"PRODUCT('{name}','{name}','',(#{productContext}))");
            int formation = New($"PRODUCT_DEFINITION_FORMATION('','',#{product})");
            return New($"PRODUCT_DEFINITION('design','',#{formation},#{definitionContext})");
        }

        private int? _represented;

        // The box's product given another shape representation
        public void Represent(int representation) => _represented = representation;

        public string Text()
        {
            string data = _data;
            if (_represented is { } representation)
            {
                int sdr = Find("SHAPE_DEFINITION_REPRESENTATION(");
                data = Regex.Replace(data, $@"#{sdr}\s*=\s*SHAPE_DEFINITION_REPRESENTATION\(#(\d+),#\d+\);",
                                     m => $"#{sdr} = SHAPE_DEFINITION_REPRESENTATION(#{m.Groups[1].Value},#{representation});");
            }

            return _head + data + string.Join("\n", _added) + "\nENDSEC;\nEND-ISO-10303-21;\n";
        }
    }
}
