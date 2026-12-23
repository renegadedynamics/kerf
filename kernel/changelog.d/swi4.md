### Fixed

- **STL and 3MF exports warn of faces that enclose nothing, `exchange.surface-not-closed`** (decision 83305). The files are
  as before.
- **glTF exports draw open faces from both sides** (decision 83305): their material is `doubleSided`. Closed parts' files are byte for
  byte as before.
