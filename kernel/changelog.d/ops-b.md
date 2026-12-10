### Named products, a rotation between directions, deterministic defaults (unit OPS-B)

- **Breaking: two vectors or directions no longer multiply with `*` or `^`** (decision 67001). `v1 * v2` is
  `v1.Dot(v2)` and `v1 ^ v2` is `v1.Cross(v2)`, on `Vector2D`, `Vector3D`, `Direction2D` and `Direction3D`; scaling by a
  number (`v * 2`) and `Transform3D * v` are unchanged. Every result is the same to the bit.
- **Breaking: a chamfer has no time limit by default** (decision 67003). `ChamferOptions.Timeout` was 20 s and is now
  `Timeout.InfiniteTimeSpan`, so a chamfer's result no longer depends on how busy the machine is; the caller's
  cancellation token is the bound. To keep the old limit, set `Timeout = TimeSpan.FromSeconds(20)`. `fillet.timed-out`
  and the refusals are unchanged.
- **Breaking: STEP files have a fixed time stamp by default** (decision 67004). `StepWriteOptions.Timestamp` is a
  non-null `string`, by default `StepWriteOptions.FixedTimestamp` (`"2000-01-01T00:00:00"`), so a shape written twice is
  the same bytes. It was null for the time of writing; to write that, set
  `Timestamp = DateTime.UtcNow.ToString("s", CultureInfo.InvariantCulture)`. Setting it to null throws
  `ArgumentNullException`.
- **New: the rotation from one direction to another** (decision 67002). `Transform3D.Rotation(from, to)` and
  `Placement.Rotation(from, to)` are the shortest arc that turns `from` onto `to`, accurate to an ulp or two even within
  1e-12 rad of opposite. Exactly opposite directions turn half a turn about OCCT's axis (`from × X` when
  `from.Z² > from.X²`, else `from × Z`); `Transform3D.Rotation(from, to, aboutIfOpposite)` names the axis for that case
  and refuses one parallel to `from`.
