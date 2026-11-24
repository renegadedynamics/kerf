- **Set `TieredCompilationQuickJitForLoops` to false in your own program until .NET fixes its JIT** (decision 10101).
  .NET 10.0.11's JIT on arm64 (Apple silicon, found on macOS) miscompiles a method swapped for optimised code part way
  through a long loop (on-stack replacement): a struct whose last field is a `Vector3` is stored with a 16-byte store
  that overwrites the local beside it, so a value read afterwards is wrong, with no error. It was found in Swarf's code
  and reproduced in 70 lines with neither Swarf nor Kerf (`kernel/tools/jit-osr-repro`, with the disassembly and a bug
  report ready for dotnet/runtime). Kerf's own code holds `System.Numerics` vectors only in its renderer (`Drawing`'s `Renderer` and `Png`), and its tests
  give the same outcome for every one of 17,180 tests in eight projects with the setting and without it, on this Mac; but the fault's cause in the JIT isn't known to be confined to `Vector3`, so a program that runs Kerf on arm64
  should set, in its project, `<TieredCompilationQuickJitForLoops>false</TieredCompilationQuickJitForLoops>`
  (or `System.Runtime.TieredCompilation.QuickJitForLoops` false in its `runtimeconfig.json`): methods with loops are then
  compiled optimised from their first call, with no on-stack replacement. A library can't set it for its callers, so
  Kerf's packages don't; Kerf's test, benchmark and sample projects now do. It costs some start-up (unit 11C measured
  opening Bento's examples 597 ms against 512, performance.md). `DOTNET_TC_OnStackReplacement=0` also avoids it, but only in the
  environment. WebAssembly (Mono, no tiered JIT) is not affected. The kernel README's "Runtime settings for a host" says
  the same.
