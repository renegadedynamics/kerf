# kerf-rename

Renames Kerf's code to .NET conventions from a reviewed name map (phase10-plan.md 2.3, docs/design-rules.md section 1).
Unit 10E ran it assembly by assembly over Kerf.slnx and the benchmarks (docs/api/kerf.map, with the renames it dropped in
docs/api/kerf-keeps.map); Bento is updated afterwards with the same maps (10N).

It is a Roslyn tool: it loads a solution with MSBuildWorkspace, binds every name that could refer to something renamed,
and rewrites the text. It never guesses: a rename that would collide is dropped and reported.

```sh
dotnet build kernel/tools/kerf-rename -c Release
TOOL=kernel/tools/kerf-rename/bin/Release/net10.0/kerf-rename.dll
PROPS='-p:OcctSourceDir=…\occt-src\ -p:OcctTestDataDir=…\opencascade-dataset-7.9.0\'

# Draft the systematic part of a map, for review
dotnet $TOOL draft --solution Kerf.slnx --assembly Kerf.Kernel.Foundation --package gp --package math \
    --seed seed.map --out draft.map $PROPS

# Apply a reviewed map (--dry-run to see the report only)
dotnet $TOOL apply --solution Kerf.slnx --assembly Kerf.Kernel.Foundation [--package gp …] --map reviewed.map \
    --report report.txt --applied applied.map --rename-files $PROPS
```

- `--solution` (or one or more `--project`) is the code whose **references** are updated: every project in it.
- `--assembly` (and optionally `--package`, OCCT's package prefixes) is the **scope**: only symbols declared there are
  renamed. One assembly or one package at a time.
- `-p:Name=Value` passes MSBuild properties to the load (Configuration is Release).
- **Another repository** (Bento): `--solution` is that repository's solution and `--assembly` names Kerf's assemblies,
  which it references as packages or projects; the map is the *applied* map of the kernel's run (below).

## The release form: `apply-tsv` (unit R1)

The public renames of a release are kept as a TSV (`docs/name-map/renames/<release>.tsv`: `kind`, `old`, `new`, `note`,
names as the public API baselines print them). `apply-tsv` resolves its rows to ids against the loaded code, writes the
map beside it (`--map`, with a `.resolution.txt` listing unresolved rows and hand work), and applies it:

```sh
dotnet $TOOL apply-tsv --solution Kerf.slnx --tsv renames.tsv --map r1.map \
    --assembly Kerf.Kernel.Foundation --assembly Kerf.Kernel.ModelingData --assembly Kerf.Kernel.ModelingAlgorithms \
    --assembly Kerf.Kernel.DataExchange --assembly Kerf.Modeling --assembly Kerf.Sketching \
    [--overload Kerf.Offsets.OffsetOperations.ThickSolid] [--dry-run] --verify --report report.txt
```

- `type`, `member`, `enum-member` and `parameter` rows become the map's entries: every overload of a member (or the ones a
  parameter list in `old` names), extension block members as their type's, a positional record's parameter with its
  property, and interface members with their implementations.
- `diagnostic` rows become **`move`** entries: the declaration leaves its type for the area's holder (which must exist),
  made public, a field made a get-only property; where several declarations go to one name the defining one (`= new(...)`)
  is kept and the others dropped, and a conflict of strings is reported. References through the old type are written
  through the holder, with a using where needed.
- `merge-type` rows become **`merge`** entries: references go to the survivor (its final name, qualified where its simple
  name would mean something else); the merged type's members follow the survivor's renames; its declaration is left to
  delete by hand.
- `--overload` allows a rename that makes an overload on purpose (the tool otherwise drops it, as 10E's rule says).
- `code`, `remove`, `make-internal` and `(remove)` rows are listed as hand work.

**`--verify`** compiles the solution with the new text in memory and reports the errors the renames made (with each
line's new text), then the **rebinding check**: every name whose text is an old or a new name of the plan is bound before
and after; a site whose symbol after isn't the one before, renamed (found by the declaration's position mapped through
the edits), is listed. That is where a new name captures a call that meant another member (rename spec, risk 2).

### A lane branched before R1

In the lane's worktree, on its branch (the lane doesn't have the script, so it is read from R1's branch):

```sh
bash <(git show rename/public-r1:kernel/tools/kerf-rename/r1-lane.sh)     # or pass a report folder
```

It renames the lane's code as R1 renamed Kerf, before the lane merges R1: it takes R1's map and holders from
`rename/public-r1` (`R1_REF` for another ref), renames the internal exchange status bridge as R1 did by hand, restores
the solution, runs `apply-tsv --verify`, and reports (by default into `kerf-tools/work/r1-lane-<branch>-<time>` beside
the main checkout, a folder per run). The lane must contain R1's base (2d6473cfb) first.

**Before renaming**, list the lane's own box calls, which the build can't judge:

```sh
git diff 2d6473cfb -- '*.cs' | grep '^+.*BoundingBox('                       # loose before R1: give them optimal: false
git diff 2d6473cfb -- 'modeling/*.cs' | grep -E '^\+.*\.(Bounds|CheckedBounds|OrientedBounds)\('
```

The first: `Bounds()` (was `BoundingBox()`) is tight by default now. The second: in Kerf.Modeling's code a kernel shape's
`.Bounds()`, `.CheckedBounds()` or `.OrientedBounds()` was Kerf.Modeling's before R1 (with the measured fallback and its
warnings); after R1 Kerf.Modeling's are on its own shapes only, so in a file that imports `Kerf.Measurement` the call
binds the kernel's silently. Write those as `BoxWithWarnings()` and `CheckedBox()` (internal to Kerf.Modeling).

Keep the renamed tree aside as a folder (`$lane` below): commit it on a scratch branch and check that out in a second
worktree (`git worktree add`; a stash won't do, `$lane` must be a folder), then put the lane's branch back as it was and
merge R1 into it. For each file the lane changed since 2d6473cfb, merge three ways with R1's mechanical commit as the
base, so that only the lane's own change, renamed, lands on R1's text (the rest of the lane's renamed tree is
discarded). R1's side is `MERGE_HEAD` when merging on the lane's branch, `HEAD` when merging on R1's:

```sh
git merge --no-commit rename/public-r1
t=$(mktemp -d)                                                      # ours, base and theirs, outside the repository
git diff --name-only 2d6473cfb ORIG_HEAD | while read f; do         # the lane's own files
  git show MERGE_HEAD:$f > $t/ours 2>/dev/null || { cp $lane/$f $f; continue; }   # new in the lane: its renamed file
  git show b6d7ee53c:$f > $t/base; tr -d '\r' < $lane/$f > $t/theirs  # b6d7ee53c: R1's mechanical commit
  git merge-file -p $t/ours $t/base $t/theirs > $f
done
rm -r $t
```

Expect conflicts in the generated and listing files: take R1's `public-api.txt` and regenerate it with
`KERF_API_UPDATE=1` (the baseline test), and in docs such as `measurement.md` keep R1's lines and add the lane's. Where a
line the lane changed is one R1 changed by hand after its tool run (ShellReferee's `f.Bounds()`, which R1 made
`f.BoxWithWarnings()`, beside the lane's new `Uv: Classifier(f)`), the merge marks a conflict: keep both changes on the
one line. Build with warnings as errors and fix what remains: calls to members R1 removed or merged by hand
(`FilletLimit` is `FilletRadiusBound(…)?.Value`), and names in comments and strings. A type that a member's new name
would capture (the engine's class `Bounds` inside `MeasureOperations`, whose `BoundingBox` is `Bounds`) is written in
full by the tool; in a comment or a doc it isn't, so read those.

## Angles: `wrap-angles` (unit ANG)

0.11.0 makes every public angle a `Kerf.Geometry.Angle`, made only by `Angle.FromDegrees`/`FromRadians` and read only by
`.Degrees`/`.Radians`. The signatures change by hand; `wrap-angles` rewrites their call sites, binding them on the code
*before* the signatures change (so run it first, on a tree that compiles):

```sh
dotnet $TOOL wrap-angles --solution Kerf.slnx --table angles.tsv     [--internal-callers Kerf.Kernel.Foundation ...] [--dry-run] --report report.txt
```

The table (`docs/name-map/renames/0.11.0-angles.tsv`) has one row per angle: `member` (as the baselines print it, a
constructor as `Type.Type`, an extension block's member as its static class's), `slot` (a parameter's name, `return`
for a method's result, `value` for a property or field), `unit` (`degrees` or `radians`, the number's unit before ANG)
and an optional flag: `keeps-double` (the kernel keeps an internal `double` overload of that member), `retype` (the
member is the code's own: its parameter becomes `Angle`, and each use in its body reads the number it read before), or
`report` with the slot `call` (every call with a number is listed for hand work, never changed: a call that compiles
but may be refused at run time, as `ConstrainedSketch.WithValue(id, number)` on an angle's constraint). `--renames
<release.tsv>` lets a row match its member's or parameter's new name too, for a tree already renamed by `apply-tsv`.

- An argument bound to a listed parameter, and the right side of an assignment or initializer of a listed property,
  is written `Angle.FromDegrees(e)` or `Angle.FromRadians(e)`.
- A listed result or property read used as a number gets `.Degrees` or `.Radians` (`?.` when it is nullable).
- A listed result passed straight to a listed parameter in the same unit is left alone: the angle flows.
- `x * DegToRad` (or `* (Math.PI / 180)`) given in radians becomes `Angle.FromDegrees(x)`, and a radian result times
  `RadToDeg` becomes `.Degrees`: the same multiplication the angle makes, so the same bits. Nothing else is collapsed.
- `keeps-double` rows aren't wrapped in the `--internal-callers` assemblies, which see the internal overload.
- `default`/`null` arguments and compound assignments are listed for hand work. Where `Angle` means something else at the
  point (a member, local or parameter called `Angle` not of type Angle, or another type of the name) the factory is
  written `Kerf.Geometry.Angle.FromDegrees(…)`.
- `using Kerf.Geometry;` is added only to a file that has neither the type nor the namespace in scope (its usings, its
  namespace's, the global usings), so a tree without ANG (Bento, Swarf) gets no duplicate (CS0105, CS8933).

### A lane branched before ANG

`ang-lane.sh` renames the lane's angle parameters with `apply-tsv` (while its tree compiles), then runs `wrap-angles`
with `--renames`, binding on the lane's tree. The tree then waits for `Angle`, which ANG's merge brings:

```sh
bash <(git show rename/ang:kernel/tools/kerf-rename/ang-lane.sh)     # report into kerf-tools/work/ang-lane-<branch>-<time>
```

Keep the rewritten tree aside as a folder (`$lane`: commit it on a scratch branch, check that out in a second worktree),
put the lane's branch back as it was, and merge ANG, each file the lane changed three ways. The base is the merge-base
of the lane and ANG, never a fixed commit: a lane forked after ANG's own base has files ANG's base never had.

```sh
fork=$(git merge-base HEAD rename/ang)                           # the lane's fork point from ANG's line
git merge --no-commit rename/ang
base=$(git merge-base ORIG_HEAD MERGE_HEAD)                      # the three-way base: the same commit
t=$(mktemp -d)
git diff --name-only $fork ORIG_HEAD | while read f; do          # the lane's own files
  git show MERGE_HEAD:$f > $t/ours 2>/dev/null || { cp $lane/$f $f; continue; }   # new in the lane: its rewritten file
  git show $base:$f > $t/base 2>/dev/null || : > $t/base
  tr -d '\r' < $lane/$f > $t/theirs
  git merge-file -p $t/ours $t/base $t/theirs > $f
done
rm -r $t
```

Then build with warnings as errors and do the hand work `wrap-report.txt` lists. Bento and Swarf run `ang-lane.sh` with
`SOLUTION` set (below, "Another repository"): `wrap-angles` first, with no `--internal-callers`, then the renames; Kerf's
members are metadata there, so only their call sites change.
## Results: `a1bk-lane.py` (unit A1b-K, members that return a `Result` since 0.11)

Unit A1b-K changed signatures, not names (decisions 42001 to 42003; its rows in `0.11.0.tsv` are kind `returns`, which
`apply-tsv` lists as hand work): 31 members that threw an expected failure return a `Result` of what they returned, and
`Face.OuterWire`, `Face.UVBounds`, `Edge.TryGetCurveOnFace` and `TryGetCurveOnPlane` became `OuterWire()`, `UVBounds()`,
`CurveOnFace` and `CurveOnPlane`. After merging it, build, and let the recipe add the reads the build asks for:

```sh
A1BK_BEFORE_BUILD='source …/offline/win/slot.sh && slot' python kernel/tools/kerf-rename/a1bk-lane.py Kerf.slnx
python kernel/tools/kerf-rename/a1bk-lane.py modeling/src/Kerf.Modeling/Kerf.Modeling.csproj --read ".ValueOrFailure()"
```

Round after round it builds, and on each line the build flags appends `.Value` to a call of those members whose value is
used as before (or, through a variable, on the line that declared it), until the build is clean or a round changes
nothing; what's left is printed. Kerf.Modeling's own code reads with `.ValueOrFailure()` instead (internal), which throws
the failure as the kernel's exception was, so that the operation round it says it in its context as before. Then read
what it did, as the build can't judge three things: a `.Value` on a member of the same name that isn't the kernel's (one
of the layer's own `Bounds()`, which doesn't compile: take it off); a catch of `ArithmeticException` or
`InvalidOperationException` round a measure, which `.Value` turns into a different exception (read the `Result` instead:
`Shape.Booleans`' `Unconfirmed`); and `Try…` calls of the curves on faces, which it leaves for hand work.

**Then run the analyzer.** The recipe sees only what doesn't compile, and a `Result` compiles wherever an object does:
`Assert.IsType<BoundingBox>(v.Bounds())` fails at run time, and `Assert.Equal(Containment.In, s.Classify(p))` compares two
`Result`s (the value made one), passing until either carries a warning. `resultscan/` is a Roslyn analyzer, a tool that
no product project references, which lists each `Kerf.Result` boxed to `object` or an interface, made from a value for a
generic method, interpolated, compared or formatted (`Equals`, `ToString`, an operator), used as an `Assert` or LINQ type
argument, or discarded (A1b-K review 1):

```sh
kernel/tools/kerf-rename/resultscan/scan.sh Kerf.slnx resultscan.txt
```

It builds the solution once more with the analyzer added (warning `RSCAN1`, never an error; warnings aren't errors for
that build, so a repository that builds with warnings as errors still gets the list) and writes one line a finding.
Arguments after the output go to the build (`--no-restore`). Read each: most at the A1b-K commit were results already (a sketch's `Solve()` in an `Assert.Throws`, an export
discarded in a size test); those on the converted members were `Assert.Equal` of a value and a result, now `.Value`, and
the forms test's, which writes the result itself.

## Twins: `rewrite-twins` (unit R2)

0.11.0 merges Kerf.Modeling's `Location` (with `Translation` and `Rotation`), `Plane`, `Axis` and `RotationOrder`/`Intrinsic`/
`Extrinsic` into the kernel's `Placement`, `Frame3D`, `Axis3D` and `EulerSequence`. The survivors have other constructors and
some other members, so the merge can't be a rename: `rewrite-twins` binds every site on the code *before* the merge and
writes it as the survivor's, in one pass, from a table:

```sh
dotnet $TOOL rewrite-twins --solution Kerf.slnx --table 0.11.0-twins.tsv [--dry-run] --report report.txt
```

The table (`docs/name-map/renames/0.11.0-twins.tsv`) has `type` rows (a reference to the old type is written as the survivor,
with a `using` of its namespace where none is in scope, or in full where its simple name means something else there) and
`member` rows, keyed `Type.Name(ParameterTypes)` (a constructor as `Type.Type(…)`, an operator as `Type.op_Multiply(…)`, a
property or enum member as `Type.Name`), each with a template:

- `KEEP`: the survivor has it by that name (an extension member where the kernel doesn't); `HAND`: listed for hand work.
- `{this}` is the receiver, `{0}` and `{1}` an operator's operands; `{p:name}` the argument given for parameter `name`,
  `{pp:name}` the same parenthesised where a member access follows, `{deg:name}` it as `Angle.FromDegrees(…)`; `!text` after
  a name is written when the argument is left out; `«…»` is written only if the arguments it names were given;
  `{args:a,b=c:deg!d}` writes the given arguments in order, positionally until one is left out and by name after it.
- Arguments and receivers are rewritten first, so nested uses compose (`new Location(new Plane(face))` is
  `Placement.FromFrame(Frame3D.Of(face))`); documentation crefs are rewritten too.

It also casts where the merge changes what a call binds to: a kernel shape struct's own `Moved(in Placement)` and
`Located(in Placement)` (returning `Shape`) take the place of the modeling layer's typed extensions (returning the shape's
own type), so `face.Moved(at)` is written `(Face)face.Moved(at)` where the result was a `Face`.

It never guesses. The report lists every row's sites, and as hand work: members with no survivor (`Location.Orientation`,
the unary minus, the twins' formatted `ToString`), every `?.` use, and **every equality on the merged types** (`==`,
`Equals`, `Assert.Equal`, hash sets): the twins' equality was rounded to five places, the kernel's is exact, so each is
judged: `IsNear` is the tolerant test (a distance and an angle) where a tolerance was meant, and
`PlacementComparer.Rounded` keeps the rounding for a set. That change shows at run time,
not in the build.

### A lane, Swarf or Bento before R2

`r2-lane.sh` rewrites a tree that builds before R2, in two steps: `apply-tsv` with R2's rename rows first (the "Location"
word, `plane`→`frame`, `location`→`placement`, the part objects' `rotation`→`placement`), while the tree compiles and the old
declarations are there to bind; then `rewrite-twins`. It waits for a build slot before each `dotnet` command, with the heap
capped, where the machine's `slot.sh` is; `SOLUTION` names another solution (Swarf's, Bento's).

```sh
bash <(git show rename/r2:kernel/tools/kerf-rename/r2-lane.sh)     # report into kerf-tools/work/r2-lane-<branch>-<time>
```

Then merge R2 three ways, file by file, as for ANG above, with two differences:

- **The base is the merge-base rewritten by the same script**, not the merge-base as it is: R2's tool rewrote most lines of
  the files it touched, so against the plain merge-base every such line conflicts. Check the merge-base out in a second
  worktree, run `r2-lane.sh` there too (into its own report folder), and use that tree as `$rebase`.
- **What R2 deleted or renamed stays deleted.** A file the lane changed that R2's side no longer has (the twins'
  `Location.cs`, `Plane.cs`, `Axis.cs`, `RotationOrder.cs`, and `LocationList.cs`, now `PlacementList.cs`) is not copied
  back: it is listed and removed (`git rm`, so that a later `git add -A` doesn't bring the lane's copy back), and its
  changes are moved by hand to where R2 put them, from `$lane`. `rewrite-twins` doesn't rewrite inside the
  twins' own declarations.

`$lane` is the lane's rewritten tree kept aside as a folder, as for ANG: commit it on a scratch branch, check that out in
a second worktree, and put the lane's branch back as it was. The merge-base's worktree builds, so it needs the kernel's
dependencies: link its `kernel/.deps` to the main checkout's, as the other worktrees have it (on Windows a junction,
`cmd /c mklink /J ..\rebase-r2\kernel\.deps <main checkout>\kernel\.deps`), before running the script there.

```sh
fork=$(git merge-base HEAD rename/r2)
git worktree add --detach ../rebase-r2 "$fork"                      # then link ../rebase-r2/kernel/.deps, as above
(cd ../rebase-r2 && bash <(git show rename/r2:kernel/tools/kerf-rename/r2-lane.sh))
rebase=../rebase-r2                                                 # the merge-base, rewritten (not committed)
git merge --no-commit rename/r2
t=$(mktemp -d)
git diff --name-only $fork ORIG_HEAD | while read f; do             # the lane's own files
  if ! git cat-file -e MERGE_HEAD:$f 2>/dev/null; then
    if git cat-file -e $fork:$f 2>/dev/null; then echo "R2 deleted or moved $f: move the lane's change by hand"; git rm -q "$f"; continue; fi
    cp $lane/$f $f; continue                                        # new in the lane: its rewritten file
  fi
  git show MERGE_HEAD:$f > $t/ours
  tr -d '\r' < $rebase/$f > $t/base 2>/dev/null || : > $t/base
  tr -d '\r' < $lane/$f > $t/theirs
  git merge-file -p $t/ours $t/base $t/theirs > $f
done
rm -r $t
```

Build with warnings as errors, and do the hand work both reports list: above all every equality on the merged types
(rounded before, exact after; `IsNear` is the tolerant test, `PlacementComparer.Rounded` keeps the rounding for a set).
Swarf and Bento run `r2-lane.sh` with `SOLUTION` set, before taking 0.11.0; Kerf's members are metadata there, so only
their call sites change, and the steps run the other way round (below, "Another repository").

`rewrite-twins` also lists, never changes:

- **A test for null on a twin that becomes a struct**: `{ }`, `not null`, `null` or a type pattern on a `Location`,
  `Plane` or `Axis` (a member, a tuple's element). A struct is never null, so after R2 the pattern matches its default
  value too: `Standard.FirstOrDefault(…) is { Plane: { } plane }` matched the default tuple, and an unknown plane's name
  gave a default frame instead of none (SWA). Test another member (`Key: not null`), or make the member nullable.
- **`ReferenceEquals`** where an argument becomes a struct: always false after R2.

A `using` it would add (`Kerf.Topology` for `Placement`) is left out where it would make a type name the file already
uses ambiguous (Avalonia's `Orientation` beside `Kerf.Topology.Orientation`): the survivor is written in full there. Added
`using`s go in order. A twin's member that the survivor keeps by name may be Kerf.Modeling's extension member on it
(`Frame3D.Offset`, `Axis3D.Through`): the file gets `using Kerf.Modeling;` where it has none.

## One tolerant comparison: `IsNear` (unit NEAR)

The kernel's public `Point3D`/`Point2D.IsEqual(other, tolerance)` and `Direction3D`/`Direction2D.IsEqual(other, Angle)`
are `IsNear(other, tolerance)` (the owner, 9 December; decision 53001), and the public `Vector3D`/`Vector2D.IsEqual(other,
linear, Angle)` goes. The `member` and `parameter` rows of `renames/0.11.0.tsv` rename the first four with `apply-tsv`;
the engine's own calls bind the internal `IsEqual` bodies, which keep the name, so nothing in the kernel's sources moves.
The vectors' `remove` rows are hand work: `v.IsEqual(w, d, a)` compared the lengths within `d` and the directions within
`a`, a different test; `v.IsNear(w, d)` (the length of the difference) is the usual replacement, written out where the old
meaning matters. Outside the kernel the call sites are few: Kerf's own tests (the kernel's public-API tests, by the
same rows), Swarf's two (`Inspector.cs` and `AssistantTools.cs`, `Point3D.IsEqual(…, BuiltIn.ClosedTolerance)`), and
none in Bento. A negative or NaN tolerance now throws where it answered false.

## Factories: `rewrite-twins` tables and `strip-casts` (unit D3)

0.11.0 gives each object its own `Make` (`Box.Make(…)`, a `Result<Box>`), takes the object factories out of `Operations`,
and deletes the static factories Kerf.Modeling put on the kernel's shapes (`Solid.MakeBox`, `Edge.MakeLine`, …): each has
a public route (decisions 52001 to 52005). The call sites are rewritten with `rewrite-twins` and two tables, bound on the
code before D3:

- `docs/name-map/renames/0.11.0-factories.tsv`, for everything but Kerf.Modeling's own code: `Operations.MakeX(…)` as
  `X.Make(…)`, and each factory as its public route, chosen by a probe of each against the factory (decision 52003).
- `docs/name-map/renames/0.11.0-factories-internal.tsv`, for Kerf.Modeling's own code: the factories' shared code is
  `ShapeBuilders`' (internal), and a factory that fronted a helper is that helper. A factory with one user was inlined
  into it by hand and has no row: a lane's new code calling one is hand work.

D3 added to the table's template language:

- A row keyed `Type.Name(*)` stands for every overload without a row of its own; `{arguments}` is the call's argument
  list as written.
- **Alternatives:** `[given:a,b][absent:c] template || … || HAND`, the first whose conditions the call's arguments meet.
  `[same:a,b]` holds where both are given and certainly equal (the same constant, `Angle.FromDegrees` of the same
  constant, or the same text read with no effect), `[differ:a,b]` where both are known constants that differ.
  `Edge.MakeCircle` is a kernel circle where no angle is given or both are the same, a kernel arc where they are
  constants that differ, and hand work otherwise: equal angles were the whole circle, and an arc between them isn't
  (SWA found `Arc(360, 360)` where the table wrote an arc whatever the angles). `Edge.MakeEllipse` the same.
- **The kernel's Kerf.Construction and Kerf.Healing classes are written through their class** (`ShapeFactory.Line(a, b)`,
  `Sweeps.Extrude(x, d)`), in full where their names aren't in scope, never imported. A `using Kerf.Construction;` would
  bring the kernel's extension methods (`Mirrored`, `Scaled`) in beside Kerf.Modeling's, and other calls in the file
  could bind to them. Calling a C# 14 static extension member through its class is allowed.
- A collection expression read as a receiver (`{pp:shapes}.Select(…)`) is cast to the parameter's type, and
  `[.. [a, b]]` is written `[a, b]`.
- `--only-project <name>` and `--skip-project <name>` limit the documents rewritten.

`strip-casts` removes the casts R2 wrote round a typed shape's `Moved` or `Located` (`(Face)face.Moved(p)`), which are
identity conversions since the kernel's typed shapes return their own type (decision 52006). It compiles the solution a
second time with those members returning `Shape` (in memory) and lists every call, operator, indexer and inferred type that
binds differently; the target is none:

```sh
dotnet $TOOL strip-casts --solution Kerf.slnx [--dry-run] --report report.txt
```

### A lane, Swarf or Bento before D3

The earlier lanes come first, in order: R1's, ANG's, R2's and A1b-K's recipes above, each merged (or, in another
repository, built on the packages after it) before the next runs; `d3-lane.sh` expects their names.

`d3-lane.sh` rewrites a tree that builds before D3:

1. `apply-tsv` with D3's rename rows (the four verbs: `MakeFace` is `FillOutline`, and so on);
2. the public table on all but Kerf.Modeling's project, bound while the tree still compiles;
3. on Kerf's tree, the internal table on Kerf.Modeling's project (which then doesn't compile until D3's merge).

A call whose arguments a template needs but the binder didn't match is listed as hand work, never guessed.

`SOLUTION` names Swarf's or Bento's solution, which have no Kerf.Modeling project, so only the public table applies,
and it runs before step 1 (below, "Another repository").

```sh
bash <(git show rename/d3:kernel/tools/kerf-rename/d3-lane.sh)     # report into kerf-tools/work/d3-lane-<branch>-<time>
```

Then merge D3 three ways, file by file, as for R2 above: the base is the merge-base rewritten by the same script (in a
second worktree, its `kernel/.deps` linked), and what D3 deleted (`Operations/OperationsObjects.cs`) stays deleted.

After that:

1. Build with warnings as errors.
2. Do the hand work the reports list; the routes are in D3's changelog fragment. For Swarf, D3's PR body lists the rest:
   the export strings that name the old functions, and `BuiltIn.Holes`' switch on the old factories.
3. Run `strip-casts`.

`Result<Part> r = Operations.MakeBox(…)` becomes `Result<Part> r = Box.Make(…)`, which doesn't compile (`Result<Box>`):
the compiler lists each such site.

## Another repository: the 0.11.0 lanes in order (Swarf, Bento)

A repository that takes Kerf as packages runs the lanes with `KERF` (a Kerf checkout), `*_REF` (the commit whose tables
and tool are read: the release's tag, or `integration/offline`) and `SOLUTION` (its solution). Each lane binds the tree
as it compiles, so each needs a tree that **builds on the packages after the unit before it**. No release has those
packages: pack them from the commits after each unit into a scratch feed, never the shared one, and restore with a
`nuget.config` that lists it (`RESTORE_ARGS='--configfile <it>'`; the repository's own file unchanged). Swarf's lane did
this on 9 December 2026 (`0.11.0-swa-a.1` to `-c.1`, SWA's findings):

```sh
k=../kerf; feed=../kerf-tools/work/<lane>/feed
PACK_PREFIX=0.11.0 PACK_LABEL=after-r1  PACK_REV=19b1003dc bash $k/kernel/tools/offline-pack.sh 1 $feed
PACK_PREFIX=0.11.0 PACK_LABEL=after-ang PACK_REV=d132ebb8c bash $k/kernel/tools/offline-pack.sh 1 $feed
PACK_PREFIX=0.11.0 PACK_LABEL=after-r2  PACK_REV=86cebf81a bash $k/kernel/tools/offline-pack.sh 1 $feed   # R2, A1b-K and NEAR
```

Then, with `export KERF=$k SOLUTION=Swarf.slnx R1_REF=… ANG_REF=… R2_REF=… D3_REF=…` (one ref for all is fine: each
lane takes its own rows), on the tree as it builds on the release before 0.11.0:

| Step | Run | Then, on the packages | Build and do by hand |
|---|---|---|---|
| R1 | `r1-lane.sh` | after R1 | `r1-build-fixes.py` with each build's output, until it changes nothing; `r1-fixups.py`; `old-strings.py codes … --apply` |
| ANG | `ang-lane.sh` | after ANG | the wrap report's list |
| R2 (and NEAR) | `r2-lane.sh` | after R2 | the reports' lists: equalities and null tests on the merged types |
| A1b-K | `a1bk-lane.py <solution>` | after R2 | its list; run it again after that hand work (a failed project hides the projects behind it); `resultscan/scan.sh <solution> <out> --no-restore` |
| D3 | `d3-lane.sh` | the release | the factories report's list; then `strip-casts` |

Why the order inside a lane differs from Kerf's: in Kerf's tree a rename changes the declaration too, so the tree still
compiles and the binding step after it (`wrap-angles`, `rewrite-twins`) sees it whole. In another repository the
declarations are metadata, so a renamed call no longer binds against the packages it is built on, and a binding step
after it misses what that call held (SWA: R2's renames broke 10 Swarf sites before `rewrite-twins`, D3's verbs 14
before the factories table). So there the binding step runs first, on the tree that builds, and `apply-tsv` after it:
it binds a call the first step broke by its candidates. `r1-lane.sh` leaves NEAR's renames (`IsEqual` as `IsNear`) to
`r2-lane.sh`, whose tree builds next on packages that have them.

Re-run on a fresh copy of Swarf at ca791bf3 (9 December 2026), the lanes and scripts left these compile errors for hand
work, each kind in the lane's PR body: R1, about 15 lines in 10 files (`LinearDeflection` reads, `MassProperties`,
`shape.Shape.Bounds()` in a `Func<ModelShape, …>`); ANG, 6 files of `SketchConstraint.Value` and `SketchMeasure`; R2
and A1b-K, 8 lines (a Result that flows on before it is read, a `Frame3D?` given where a `Frame3D` is taken); D3, 4
files (arcs whose angles are worked out at run time, `Shell.Make` as `Sew`, `BuiltIn.Holes`' switch). Mechanically each
lane matched SWA's own run, less what SWA then did by hand. What was left against SWA's finished tree is what no build
sees (below): exported C# text, `Warned.Kept`, the Results SWA reads instead of catching, and how names are written
(qualified or imported).

### What no build sees

- **Diagnostic codes compared as strings.** 0.11.0.tsv's 47 `code` rows change a code's value (`engine.fault` is
  `kerf.engine-fault`, `meshing.*` is `mesh.*`, `measurement.unconfirmed` is `measurement.accuracy-unconfirmed`). Code
  that compares `d.Code` with a string, or matches a pattern of codes, compiles and stops matching (Swarf's Explain,
  KerfFaults, Refused and their tests did). `old-strings.py codes <0.11.0.tsv> <root>` lists every literal holding an
  old code, and every data or document file; `--apply` rewrites the literals that are exactly one. A longer text holding
  one, a prefix (`"meshing."`, `"meshing.*"`) and a code a saved file keeps are by hand.
- **C# in string literals.** Code a program writes out (Swarf's exported programs: `Planes.ExportedCode`, the `BuiltIn`
  export lambdas, `ModelEdges.CSharpHelper`) is text to every recipe: after the units, about 300 compile errors came from
  it when Swarf's tests compiled it. `old-strings.py names <renames folder> <root>` lists the literals that look like
  C# and name a type or member 0.11.0 renamed, merged, removed or rewrote, with what it became (the names 0.11.0's API
  still has are left out). Every unit's changes are there: R1's names, ANG's angles (`Angle.FromDegrees(…)` around each
  angle, which no name shows), R2's `Plane`/`Axis`/`Location` as `Frame3D`/`Axis3D`/`Placement` (`Rotate` is
  `Rotated(axis, Angle)`, `Rotation(x, y, z)` is `Placement.Rotation(Angle…)`), D3's factories, and A1b-K's results (a
  `.Value` there drops warnings, below). Text that is data, not code (a selector saved in a file), must keep its old
  form: `--skip=Axis,GeomType` leaves out names such text uses.
- **Source guards.** A test that reads the repository's own sources with a regular expression (Swarf's
  KerfEntryPointTests, BoxSeamTests, ErrorsAsDataTests) sees the old names: `Common` is `Intersect` (which LINQ has too),
  `CheckedBoundingBox` is `CheckedBounds`, `MeshTolerances.For` is `MeshOptions.For`, `SketchSolution.Issues` is
  `Diagnostics`, `SketchCodes` is `SketchingDiagnostics`. Widen or narrow each guard by hand.
- **A1b-K's `.Value`.** `a1bk-lane.py` writes `.Value` where a member now returns a `Result`. `.Value` throws a failure
  as an `InvalidOperationException` that carries no diagnostic (until unit ERR), so code that read a kernel failure's
  code from the exception (`Diagnostic.FromException`) says `kerf.engine-fault` instead: read the `Result` where the
  code matters (Swarf's `Volumes.Coarser` and `AlongAPath` read `AccuracyUnconfirmed` and `LengthPastEnd`). And `.Value`
  drops a success's warnings, which the member used to raise into its context: where warnings matter, read them
  through a helper that keeps them (Kerf.Modeling's `ValueOrFailure()`; Swarf's `Warned.Kept(result)`, which relays
  them to the node). Exported code needs the same: Swarf's ExportedWarningsTests found 95 sites.

## The map

A text file, one entry per line, sorted by kind and id, so a review is a diff. `#` starts a comment.

```text
rule parameters on                  # theX -> x, and OCCT's older PascalCase parameters -> camelCase
rule fields on                      # non-public instance fields: myX -> _x, coord -> _coord
rule statics on                     # non-public static fields: s_x if mutable, X if constant or read-only
rule locals on                      # aX, anX -> x, and PascalCase locals -> camelCase
rule methods on                     # camelCase methods (file-static helpers) -> PascalCase

package gp Kerf.Geometry            # where the drafter puts a package's types

alias math_Vector RealVector        # a using alias, in C# and in MSBuild's <Using> items

type T:Occt.gp_Pnt Kerf.Geometry.Point3D
member F:Occt.gp_TrsfForm.gp_Identity Identity
member M:Occt.gp_Pnt.Distance(Occt.gp_Pnt@)~System.Double DistanceTo
property M:Occt.math_FunctionRoot.NbIterations~System.Int32 IterationCount
param M:Occt.gp_Mat.SetCross(Occt.gp_XYZ@)#theRef other
keep F:Occt.gp.s_Origin             # no rule applies to this symbol
```

- **Ids** are Roslyn's documentation comment ids of the original definitions: the same for source and for metadata, so
  the map applies to Bento's references to Kerf's packages. A parameter is its method's id, `#`, its declared name.
- **type** gives the new full name; the namespace part moves the type. A file's namespace declaration moves when all
  its types move to the same place; otherwise the type keeps its namespace and the report says why.
- **property** turns a parameterless method into a get-only property: declarations (expression, block and abstract
  bodies), overrides in any assembly, calls (`x.IsDone()` → `x.IsDone`; a call made as a statement becomes `_ = …`) and
  crefs.
- **keep** exempts a symbol from the rules. The applied map adds one, with its reason, for every rename the run dropped.

`draft` writes the systematic part for review: each type of a package under the package's namespace, without its
prefix (`--seed` gives the `package` lines and any names already reviewed); enum members without the prefix; and the
parameterless `NbXxx` (→ `XxxCount`), `IsXxx` and `HasXxx` methods that are cheap getters as properties. Methods that
compute, or can't become properties, are listed commented out with the reason.

## What it updates

Every reference in the solution, found by binding, not by text:

- declarations and uses, including overrides (renamed with their root), named arguments, `nameof`, attributes,
  `using static` and `using` aliases, qualified names (`Occt.gp_Pnt`, `global::Occt.gp_Pnt`, an alias `O.gp_Pnt`);
- XML documentation: crefs and `<param>`/`<paramref>` names;
- `[UnsafeAccessor(Name = "…")]` strings naming a renamed member (the modelling layer's 15);
- MSBuild `<Using Include="…" Alias="…">` items (global usings);
- `using` directives: added where a moved type is now needed, or the reference qualified in full where a new `using`
  would make another name ambiguous, or where the new name would mean something else at that point (a member called
  `Scale` hiding the enum member `TransformForm.Scale`);
- committed generated files (the forwarding layer's `*.g.cs`), which it reports, since their generator still writes the
  old names;
- with `--rename-files`, a file named after a renamed type.

## Collisions: reported, not guessed

A rename is dropped, and listed in the report and the applied map, when:

- a parameter or local would take a name another symbol in the same body already has (`aP` and `theP` both becoming
  `p`), or a reserved word (`theRef`, `anObject`); locals give way before parameters;
- a member would share its name with another member of its type, a base or a derived type, or with its type; or a
  method would become a property beside an overload of the same name. Two methods of different names never become
  overloads of one name (unit 10E: `length(…, double?)` beside `Length(…, double)` changed which one a call bound to);
  10E gave such methods a `Core` suffix in the map;
- a method would become a property but is used as a delegate, has attributes, implements an interface, or overrides a
  method the map doesn't convert;
- two types would get one full name.

## What it doesn't do

- **Strings.** A string naming a renamed type (`ToString()`'s `"gp_Pnt(…)"`, exception messages, `"Occt.NCollection_Map`1"`
  in an analyzer) is reported, never changed: messages, logs and reflection need judgement.
- **Reflection and runtime type names:** `GetType().Name`, `UnsafeAccessorType("Occt.BRep_Builder, …")` strings (reported),
  Bento's reflection over property names.
- **Generators:** the forwarding layer's generator and stepgen still write OCCT's names; their output is renamed.
- **Code outside the solution:** the oracle tests and benchmarks (kernel/OcctNet.slnx) need their own run, with
  `--project`.
- **Extension methods of a type that moves** aren't followed to their callers' `using`s (none in gp and math).
- **Comments** other than XML documentation's crefs and parameter names.

## Speed

Measured on the owner's machine (shared with other helpers), Kerf.slnx (16 projects, about 5,800 files):

| Run | Planned renames | Edits | Files | Time |
|---|---:|---:|---:|---:|
| gp and math (the pilot), applied | 5,500 | 102,513 | 2,421 | 33 s |
| All of OcctNet.Foundation (123k lines), a drafted map, `--dry-run` | 20,100 | 257,774 | 4,716 | 45 s |
| All of OcctNet.ModelingAlgorithms (576k lines), a drafted map, `--dry-run` | 83,900 | 456,113 | 1,991 | 47 s |

About 25 s of each run is loading and compiling the solution; the scan takes 13 to 25 s. **The whole kernel**, four
runs, takes about four minutes of the tool's time; each step's build (a minute) and tests (about ten minutes without the
corpus) cost far more.

It is one pass: load and compile the solution once, scan every document in parallel, binding only tokens whose text
is a name the plan renames, then write. Roslyn's `Renamer.RenameSymbolAsync` was measured too: once warm, it
renames one symbol in 0.1 to 3 s (`gp_Pnt`, 1,458 documents, took 32 s cold), but each call returns a new solution
whose changed projects must be recompiled before the next, and a run renames tens of thousands of symbols (84,000 for
ModelingAlgorithms). It also can't turn methods into properties, move types between namespaces, add `using`s or apply
the collision rules, which are most of the work.
