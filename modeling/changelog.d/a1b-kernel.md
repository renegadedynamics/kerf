- **Breaking: `Face.OuterWire()` is the kernel's, a `Result<Wire>`** (the kernel's decision 42002): the kernel's `Face`
  has an `OuterWire()` method now, which hides this layer's extension of the same name, so the extension is gone (one
  name per concept). Read `.Value`, or `.TryGetValue`. Kernel members this layer calls that return a result since 0.11
  (`IntegrateVolume`, `Bounds`, `ParameterAtLength`, …, decision 42001) fail as before: their failure is said in the
  context of the operation round them ("volume failed: …"), with the same diagnostics, as when the kernel threw it.
