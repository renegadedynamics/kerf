### Documented: `Tessellate`'s deflection is relative

- `Tessellate`'s `linearDeflection` is relative to each edge's size, not a distance in the model's units. Neither its
  documentation nor the guide said so. Nothing in what it does has changed. To mesh to a distance, use `Triangulate`.
