- **`Importers.ImportStep` no longer imports a face whose bound isn't in the file as its whole surface** (the kernel's
  decision 8001): it is left out, and the import's `exchange.entity-skipped` warning names it; a file left with nothing
  fails, as any import that reads nothing does. A curve, point or surface placed straight in a shape representation,
  which isn't read, is named in the same warning (decision 8002).
