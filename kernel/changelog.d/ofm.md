### Fixed: faces moved through what is in their way

- **`OffsetFaces` no longer gives a solid that passes through itself** (issue 192, decision 83101). A pocket's floor moved through the
  bottom of its plate, or onto it, or one solid's face moved into another, came back valid with a wrong volume and no word. It is now
  refused, `offset.faces-meet`, naming the face reached and, where it is proved, how far the faces can go (`limit`). It makes no hole.
- **`OffsetFaces` no longer leaves out a boss or a pocket without a word:** a face gone from the result that the moved faces didn't
  sweep over is refused, as is a small face that a round put back covers. Where Kerf can't tell whether they did, the result has the
  warning `offset.unverified`.
- **`offset.unverified` is new on `OffsetFaces`:** a warning naming two faces it couldn't tell to be apart, or that already met, or a round
  put back that runs into another's.

### Fixed: right results of `OffsetFaces` refused

- **Faces can be moved to leave a step, slot or floor under 0.001** (decision 83103): corners that near were joined, whatever the part's
  size, which left them loose by as much, or made no valid solid beside a round face.
- **A face whose area grows and then shrinks on the way can be moved** (issue 183, decision 83102): a block's top between a side leaning
  out and one leaning in was refused for a volume its own check bounded wrongly.
- **So can a flat face with a spline for its outline** (issue 199): the check measured its area up to 1.3e-4 out.
