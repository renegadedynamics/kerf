## Rounds put back beside a moved face (placeholder 195601)

195601. **A face moved beside rounds is refused where the rounds put back would round edges that weren't rounded** (`OffsetOperations`, faces). The
rounds beside a moved face are taken off, the face is moved, and they are put back; the fillet carries a round over every edge that runs on
smoothly from its own, and where the rounds left on beside it end at a sharp edge, that edge is one. A 0.14.0 fault: 0.13.1 refused these.
**Now** a face of the result that comes neither from the edges rounded again nor from the solid before them refuses the move. In 2,400 random
rounded parts 1,101 were right with and without it, 327 that were wrong are refused, and none that was right is.

**Every round taken off must also come back, on its own edges.** Where a block's end is in two halves by a notch, the history of taking the
rounds off gives both halves as the same face, so one round was put back twice and the other not at all. Two rounds that claim one edge are refused,
unless they are pieces of one round between the same two faces; so is a round put back that makes no face. Of 2,400 random rounded parts none right was lost.
