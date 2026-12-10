### Named products, a rotation between directions, deterministic defaults (unit OPS-B)

- **Breaking: two vectors or directions no longer multiply with `*` or `^`** (decision 67001). `v1 * v2` is
  `v1.Dot(v2)` and `v1 ^ v2` is `v1.Cross(v2)`, on `Vector2D`, `Vector3D`, `Direction2D` and `Direction3D`; scaling by a
  number (`v * 2`) and `Transform3D * v` are unchanged. Every result is the same to the bit.
