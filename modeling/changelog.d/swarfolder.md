- Results change: were wrong. `ExportStep` of a turned or extruded face whose basis curve is trimmed short of the face
  writes the surface over the whole face (kernel decision 91151; Swarf's request 67): read back with `ImportStep` it was
  a valid face whose edges lay up to 3.57 mm off its surface, its loose box short and its volume off by up to 2.1%,
  unsaid. `ImportStep` now warns `exchange.tolerance-grown` where a file's edges or vertices need tolerances above 1 mm
  to reach its surfaces, naming the parts (decision 91152).
