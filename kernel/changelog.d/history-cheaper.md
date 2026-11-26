- **`WeakShape` names a shape without keeping its data alive** (decision 32713): `new WeakShape(shape)`, and
  `TryGetShape(out shape)` gives the shape back, as it was named, while anything else holds its data, and nothing once
  nothing does. For a record that names shapes which may since have gone and is only compared with shapes its reader
  holds, as Kerf.Modeling's `Trace` is. New public API.
