// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Text.RegularExpressions;
using System.Xml.Linq;

namespace Kerf.Tests.Shared;

/// <summary>
/// The guard of unit ANG (decision 41006): every public angle in Kerf is a <c>Kerf.Geometry.Angle</c>, never a bare number
/// whose unit the reader must guess. By reflection over an assembly's public surface, with its XML documentation: a public
/// or protected parameter, property, field or result typed as a number (<c>double</c>, <c>double?</c>, a list or array
/// of them, a tuple element of them) or as a <c>Vector3D</c> (a triple of angles), whose name reads as an angle or whose
/// documentation gives it in degrees or radians, is a finding, unless the allow-list names it with its reason.
/// </summary>
public static partial class AngleGuard
{
    [GeneratedRegex("angle|angular|radian|degree|rotation|orientation|taper|twist|sweep|latitude|longitude|tilt|yaw|roll|alpha|beta|gamma|arcsize|revolutionarc", RegexOptions.IgnoreCase)]
    private static partial Regex AngleName();

    // A tolerance of a parallel or normal test is angular whatever it is called
    [GeneratedRegex("Parallel|Normal|Coaxial|Opposite|Perpendicular|Coplanar|Skew")]
    private static partial Regex AngularTest();

    [GeneratedRegex(@"\b(degrees|radians?|°)", RegexOptions.IgnoreCase)]
    private static partial Regex UnitWord();

    /// <summary>
    /// The findings in <paramref name="assemblies"/> not on the allow-list at <paramref name="allowListPath"/>, and the
    /// allow-list's entries that name nothing found (stale: the member went, or is an <c>Angle</c> now).
    /// </summary>
    public static (IReadOnlyList<string> Findings, IReadOnlyList<string> Stale) Check(IEnumerable<Assembly> assemblies, string allowListPath)
    {
        var allowed = File.ReadAllLines(allowListPath)
            .Select(l => l.Split('#')[0].Trim())
            .Where(l => l.Length > 0)
            .Select(l => l.Split('\t')[0].Trim())
            .ToHashSet(StringComparer.Ordinal);
        var found = new SortedSet<string>(StringComparer.Ordinal);
        foreach (Assembly assembly in assemblies)
        {
            string xml = Path.ChangeExtension(assembly.Location, ".xml");
            if (!File.Exists(xml))
            {
                throw new InvalidOperationException($"{assembly.GetName().Name}'s XML documentation isn't beside it ({xml}): the guard reads it.");
            }

            ILookup<string, XElement> docs = XDocument.Load(xml).Descendants("member")
                .ToLookup(m => DocKey((string)m.Attribute("name")!), StringComparer.Ordinal);
            foreach (Type type in VisibleTypes(assembly))
            {
                Scan(type, docs, found);
            }
        }

        return ([.. found.Where(f => !allowed.Contains(f))], [.. allowed.Where(a => !found.Contains(a)).Order(StringComparer.Ordinal)]);
    }

    private const BindingFlags Declared = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance | BindingFlags.Static | BindingFlags.DeclaredOnly;

    private static void Scan(Type type, ILookup<string, XElement> docs, SortedSet<string> found)
    {
        string typeName = Name(type);
        foreach (MethodBase method in type.GetConstructors(Declared).Cast<MethodBase>().Concat(type.GetMethods(Declared)))
        {
            if (!IsVisible(method) || method is MethodInfo { IsSpecialName: true } && (method.Name.StartsWith("get_", StringComparison.Ordinal)
                    || method.Name.StartsWith("set_", StringComparison.Ordinal) || method.Name.StartsWith("op_", StringComparison.Ordinal)))
            {
                continue;
            }

            string member = method is ConstructorInfo ? type.Name.Split('`')[0] : method.Name;
            XElement[] doc = [.. docs[$"M:{typeName}.{(method is ConstructorInfo ? "#ctor" : method.Name)}"]];
            foreach (ParameterInfo parameter in method.GetParameters())
            {
                string paramDoc = string.Concat(doc.SelectMany(d => d.Elements("param")).Where(p => (string?)p.Attribute("name") == parameter.Name).Select(p => p.Value));
                bool named = AngleName().IsMatch(parameter.Name!)
                             || parameter.Name!.Equals("tolerance", StringComparison.OrdinalIgnoreCase) && AngularTest().IsMatch(member + typeName);
                if (IsNumber(parameter.ParameterType, TupleNames(parameter.GetCustomAttributesData()), out bool tupleAngle) && (named || tupleAngle || UnitWord().IsMatch(paramDoc) && !IsVector(parameter.ParameterType)))
                {
                    found.Add($"{typeName}.{member}({parameter.Name})");
                }
            }

            if (method is MethodInfo info)
            {
                string returns = string.Concat(doc.SelectMany(d => d.Elements("returns").Concat(d.Elements("summary"))).Select(e => e.Value));
                if (IsNumber(info.ReturnType, TupleNames(info.ReturnParameter.GetCustomAttributesData()), out bool tupleAngle)
                    && (AngleName().IsMatch(member) || tupleAngle || UnitWord().IsMatch(returns) && !IsVector(info.ReturnType)))
                {
                    found.Add($"{typeName}.{member}");
                }
            }
        }

        foreach (PropertyInfo property in type.GetProperties(Declared))
        {
            if (!(property.GetMethod is { } get && IsVisible(get) || property.SetMethod is { } set && IsVisible(set)))
            {
                continue;
            }

            string summary = string.Concat(docs[$"P:{typeName}.{property.Name}"].Select(d => d.Value));
            if (IsNumber(property.PropertyType, TupleNames(property.GetCustomAttributesData()), out bool tupleAngle)
                && (AngleName().IsMatch(property.Name) || tupleAngle || UnitWord().IsMatch(summary) && !IsVector(property.PropertyType)
                    || property.Name == "Tolerance" && AngularTest().IsMatch(typeName)))
            {
                found.Add($"{typeName}.{property.Name}");
            }
        }

        foreach (FieldInfo field in type.GetFields(Declared))
        {
            if (!(field.IsPublic || field.IsFamily || field.IsFamilyOrAssembly) || field.IsSpecialName)
            {
                continue;
            }

            string summary = string.Concat(docs[$"F:{typeName}.{field.Name}"].Select(d => d.Value));
            if (IsNumber(field.FieldType, TupleNames(field.GetCustomAttributesData()), out bool tupleAngle)
                && (AngleName().IsMatch(field.Name) || tupleAngle || UnitWord().IsMatch(summary) && !IsVector(field.FieldType)))
            {
                found.Add($"{typeName}.{field.Name}");
            }
        }
    }

    // A vector holds angles (Euler angles in degrees) only where its name says so: its documentation's units are its
    // components' turning, not its own
    private static bool IsVector(Type type) => (Nullable.GetUnderlyingType(type) ?? type).FullName == "Kerf.Geometry.Vector3D";

    // A number, a list or array of numbers, a vector (Euler angles in a Vector3D), or a tuple holding numbers: then
    // tupleAngle says whether a numeric element's name reads as an angle
    private static bool IsNumber(Type type, IReadOnlyList<string?> tupleNames, out bool tupleAngle)
    {
        tupleAngle = false;
        if (type.IsByRef)
        {
            type = type.GetElementType()!;
        }

        type = Nullable.GetUnderlyingType(type) ?? type;
        if (type == typeof(double) || type == typeof(float) || type.FullName == "Kerf.Geometry.Vector3D")
        {
            return true;
        }

        if (type.IsArray)
        {
            return IsNumber(type.GetElementType()!, [], out _);
        }

        if (type.IsGenericType && type.GetGenericTypeDefinition().FullName?.StartsWith("System.ValueTuple`", StringComparison.Ordinal) == true)
        {
            Type[] elements = type.GetGenericArguments();
            bool any = false;
            for (int i = 0; i < elements.Length; i++)
            {
                if (IsNumber(elements[i], [], out _))
                {
                    any = true;
                    tupleAngle |= i < tupleNames.Count && tupleNames[i] is { } name && AngleName().IsMatch(name);
                }
            }

            return any;
        }

        if (type.IsGenericType && type.GetGenericArguments() is [Type element]
            && type.GetGenericTypeDefinition() is var definition
            && (definition == typeof(IReadOnlyList<>) || definition == typeof(IEnumerable<>) || definition == typeof(ImmutableArray<>)
                || definition == typeof(List<>) || definition == typeof(IList<>) || definition == typeof(IReadOnlyCollection<>)))
        {
            return IsNumber(element, [], out tupleAngle);
        }

        return false;
    }

    private static IReadOnlyList<string?> TupleNames(IEnumerable<CustomAttributeData> attributes)
        => attributes.FirstOrDefault(a => a.AttributeType == typeof(TupleElementNamesAttribute)) is { } names
           && names.ConstructorArguments[0].Value is IReadOnlyCollection<CustomAttributeTypedArgument> values
            ? [.. values.Select(v => (string?)v.Value)]
            : [];

    // "M:Kerf.Geometry.Vector3D.Rotated(Kerf.Geometry.Axis3D@,Kerf.Geometry.Angle)" -> "M:Kerf.Geometry.Vector3D.Rotated"
    private static string DocKey(string id)
    {
        int paren = id.IndexOf('(', StringComparison.Ordinal);
        string key = paren < 0 ? id : id[..paren];
        return Regex.Replace(key, "``?[0-9]+", "");
    }

    private static string Name(Type type)
    {
        string name = type.Name.Split('`')[0];
        return type.DeclaringType is { } outer ? Name(outer) + "." + name : type.Namespace + "." + name;
    }

    private static IEnumerable<Type> VisibleTypes(Assembly assembly)
    {
        Type[] types;
        try
        {
            types = assembly.GetTypes();
        }
        catch (ReflectionTypeLoadException e)
        {
            types = [.. e.Types.Where(t => t is not null)!];
        }

        return types.Where(t =>
        {
            if (t.Name.Contains('<'))
            {
                return false;
            }

            for (Type? outer = t; outer is not null; outer = outer.DeclaringType)
            {
                if (!(outer.IsPublic || outer.IsNestedPublic || outer.IsNestedFamily || outer.IsNestedFamORAssem))
                {
                    return false;
                }
            }

            return true;
        });
    }

    private static bool IsVisible(MethodBase method)
        => method.IsPublic || (method.IsFamily || method.IsFamilyOrAssembly) && !method.DeclaringType!.IsSealed && !method.DeclaringType.IsValueType;
}
