### Fixed

- **Importing a STEP solid on a closed B-spline sphere whose end weights differ gave an open shell, silently** (kernel
  decision 96801): it now imports as the solid. A STEP solid that still reads back open (a shell that isn't closed in
  the file) comes with the kernel's warning `exchange.solid-not-closed` (decision 96802), where the import said nothing.
