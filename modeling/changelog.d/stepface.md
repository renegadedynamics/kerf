- **`Importers.ImportStep` no longer imports a face whose bound isn't in the file as its whole surface** (the kernel's
  decision 8001): it is left out, and the import's `exchange.entity-skipped` warning names it; a file left with nothing
  fails, as any import that reads nothing does. A curve, point or surface placed straight in a shape representation,
  which isn't read, is named in the same warning (decision 8002).
- The import's `exchange.entity-skipped` warning lists the entities the reader refused first and says whose its reason is
  ("The first (#n) says: …"), so a face left out is found by its number (the kernel's decision 8001).
