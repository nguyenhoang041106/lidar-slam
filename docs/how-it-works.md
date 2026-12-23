# How it works

This page explains the program without assuming that you know SLAM. The
[questions](#questions-and-answers) at the end go deeper.

## The problem

To draw a map from laser measurements you must know where the scanner stood. To know where
it stood you need a map. SLAM solves both together, a bit like a jigsaw: each new piece is
placed against the pieces already on the table, and now and then you notice that two far
ends belong together and shift everything a little.

Wheel sensors alone will not do. A wheel that is 1.5 % larger than thought, and a small slip
at every turn, add up. Heading errors are the worst: one degree wrong means 17 cm off after
ten metres. In the office simulation the wheels are off by metres at the end.

## Step 1: a map as a grid

Space is cut into cells of 5 cm. Each cell holds how likely it is to be a wall. A laser beam
that ends in a cell makes that more likely, and a beam that passes through makes it less
likely. The number stored is the *log-odds* of the probability, so an update is one
addition, and it is limited at both ends, so that a cell can change its mind when a door
closes. See [`occupancy_grid.hpp`](../src/core/occupancy_grid.hpp).

## Step 2: scan matching

When a new scan comes in, the wheels (or the gyroscope, or simply the last speed) give a
guess of the new position. Laid over the map from there, the scan's points will nearly fall
on walls. The program then moves the scan by small amounts in x, y and heading until they
fall on walls as well as possible.

"As well as possible" is a sum of squares: one minus the wall probability under each point.
*Levenberg-Marquardt* finds the lowest value by following the slope downhill. To have a
slope at all, the grid is smoothed between its cells with a bicubic curve. As it goes
downhill, it finds only the nearest valley, so the guess has to be good to a few cells.
Heading errors move far points by the most, so a few headings around the guess are tried
first. See [`scan_matcher.hpp`](../src/core/scan_matcher.hpp).

## Step 3: small maps instead of one

Each scan is matched against a *submap*, a map drawn from only the last few metres of the
way. Within one, there is hardly any drift, so it can be treated as a rigid sheet. If the
program later finds that the track was bent, it moves the sheets and does not have to redraw
anything. Two submaps are filled at a time and overlap by half, so there is always a mature
one to match against.

## Step 4: recognising a place

After a long way the error may be metres, too much for step 2. So the program takes a scan
and tries *all* positions in a window of up to 12 m to each side and 30 degrees either way,
on an older submap. At a resolution of 10 cm that can be millions of positions, with up to
180 points each.

*Branch and bound* makes this affordable. For every submap there are coarser copies, where
each cell holds the *highest* value in a block of 2×2, 4×4, up to 64×64 cells. The score of
a scan on a coarse copy is then never lower than its score at any position in that block. If
a block cannot beat the best match found so far, all positions in it are ruled out in one
go. The result is the same as from trying everything.
[`test_matching.cpp`](../tests/test_matching.cpp) checks exactly that. See
[`loop_matcher.hpp`](../src/core/loop_matcher.hpp).

## Step 5: is it really the same place?

A wrong match can fold a building in half, and buildings are full of rooms that look alike.
A good score is not enough: a scan of a small room fits well into the corner of a hall. So
the program also counts how many beams *contradict* the old map, because they go through one
of its walls or end where it saw open floor. A match that moves the robot by more than half
a metre must be clean. If it is only fairly clean, the scans taken shortly before and after
are asked: moved in the same way, do they fit too? One room may look like another, but the
way in and out seldom does.

## Step 6: making everything agree

Now there are a few thousand positions, with measurements between them: small steps from
scan matching and long-distance links from recognised places. They do not quite agree. The
program looks for the positions that break all the measurements as little as possible, each
weighted by how certain it is. This is the *pose graph*.

It is another least-squares problem, now with up to 29 000 unknowns for the museum. Each
round solves a system of linear equations. Written out in full its matrix would take almost
7 GB, but nearly all of it is zero, as each position is linked to only a few others. The
solver stores and works on only the blocks that are not zero, and first picks an order in
which few new ones appear. See [`pose_graph.hpp`](../src/core/pose_graph.hpp) and
[`block_cholesky.hpp`](../src/core/block_cholesky.hpp).

In case a wrong match got through step 5, links have a limited say: the more one disagrees
with the rest, the less it counts (a *Cauchy* loss). The limit starts out generous and is
tightened in three rounds, as after a long drift even a true link looks wrong at first.

## Exploring

The simulated robot chooses its own way. It looks for *frontiers*, where floor it has seen
borders on the unknown, plans a path to one with Dijkstra's algorithm while keeping away
from walls, and drives there. When there are none left, the map is complete. It only ever
uses its own estimate of where it is. If SLAM fails, the robot really does get lost.

## Checking without the truth

The simulator knows the true position, a museum does not. Two checks help there:

- **Second visits.** Take a scan that was never used for a link, at a place that was seen
  much earlier, and match it to the old submap. The match says where the scan should be, and
  the map says where it is. The distance is the error of the map between the two visits.
- **Contradictions.** Lay late scans over old submaps where the map puts them, and count
  those with more than 35 % impossible beams. This catches what the first check cannot see:
  a room that was put so far from its true place that nobody noticed it is the same one.

## Questions and answers

**Why not one big map?**
Once a scan is drawn into a grid it cannot be taken out again. After a correction the whole
map would have to be drawn anew. Submaps move as sheets, and the final map is drawn once at
the end.

**Why log-odds?**
Bayes' rule for a cell becomes an addition instead of a product with a division, and values
near 0 and 1 do not lose precision. One byte per cell is enough.

**Is branch and bound an approximation?**
No, it returns the best position on its search grid, as long as the bound really is an upper
bound. Taking the maximum over each block guarantees that. The rounding is in the search
grid itself (10 cm), and fine matching removes it afterwards.

**What does the uncertainty of a match depend on?**
On the walls in view. The second derivatives of the matching error say how firmly the scan
is held in each direction. In a corner it is held in all of them. In a bare corridor nothing
holds it lengthwise, and that direction gets almost no weight in the pose graph, so that the
wheels decide there. Without this, the matcher would claim to know that the robot had not
moved.

**Why Cholesky, and why does the order matter?**
The matrix is symmetric and positive definite, so Cholesky works without pivoting and needs
half the work of general elimination. Eliminating a position links all its neighbours with
each other. A bad order creates links between everything. Minimum degree always takes the
position with the fewest neighbours next.

**What makes the pose graph nonlinear?**
The headings. If they were known, the positions would follow from one linear system. That
gives a start without a guess: solve first for the cosine and sine of all headings as if
they were free numbers, bring them back to length one, then solve for the positions.

**What if a wrong link is accepted all the same?**
Its error is large next to its uncertainty, so the Cauchy loss takes most of its weight
away, and it is marked as an outlier. `robust_loss_contains_a_wrong_loop_closure` in the
tests shows this. A whole group of wrong links that agree with each other could still win.
Step 5 has to stop those.

**What takes the time?**
In the long museum run, 73 of 104 seconds go into place recognition, 13 into scan matching
and 6 into the solver.

**Does it run in real time?**
In the simulator and the shorter recordings, easily: 2.2 s of computing for 150 s of
walking. In the long recording the total is 18 times shorter than the walk, but that is an
average. Some of the search is done after the last scan, and nothing here guarantees that a
single step finishes in time.

**What would be needed on a real robot?**
A driver for the scanner, correct time stamps, correction for the robot's motion during a
sweep (the converter does that for the recordings, the simulator takes its scans in an
instant), a second thread for place recognition, and a safety system that does not depend on
any of this.
