# Decisions

What was chosen, what else was tried, and what the measurements said.

## No libraries

The point of the project is to show how SLAM works down to the arithmetic, so there is no
Eigen, no Ceres and no ROS. That is affordable because the problem is small in the right
way: all blocks are 3×3, and the matrix has the one structure that the solver is made for.
It also keeps the web version at 160 KB. For a product, a tested library would be the better
choice.

## Submaps, and a graph over scans

Cartographer's graph has two kinds of unknowns, scans and submaps. Here the submap hangs on
the scan in its middle, so scans are the only unknowns. That makes the matrix smaller and
simpler. The price is that an error in that one scan's position moves its whole submap.

## Uncertainty comes from the match

First, every step in the graph had the same fixed uncertainty. In the long corridors that
was wrong in a way that hurt: a match between two parallel walls says nothing about the
distance along them, yet the graph believed it. Now the weight of each measurement comes
from the second derivatives of the matching error, so the graph knows which direction a scan
leaves open.

## Trying a few headings first

The fine matcher alone lost the map of the office when the wheels were three times worse: a
turn that is off by a few degrees moves far points past the walls, into the wrong valley.
Trying 13 headings before the fine step fixed it. `very_poor_wheels_do_not_bend_the_map`
keeps it fixed.

## Search windows that grow with the way

How far off can the guess be when the robot returns to a place? Not further than the drift
since the last time both places were tied together. The program looks for the shortest way
through the graph between scan and submap, links included, and sets the window from its
length. Close by, a small window will do, which is many times faster. Large windows, up to
12 m, are tried for only one scan in three. Once one is found, small windows serve the
others.

With 12 m for every scan, the long museum run did not finish in ten minutes. Now it takes
under two.

## Two kinds of evidence for a match

This took the most work, and the long museum recording showed why it matters.

1. **Score only.** Offices that look alike get linked, and the map folds by metres.
2. **Score and contradiction**, with a strict limit of 8 % for matches that move the robot
   far. The office was right, but one wing of the museum hung in the wrong place. The
   correct matches *had been found*, and were refused: in a real building 11 to 26 % of the
   beams disagreed even at the right spot.
3. **A looser limit** of 25 %. The offices are linked wrongly again.
4. **Asking the neighbours** (now). A match between the two limits counts only if the scans
   before and after fit when moved in the same way: at least four of them, spread over six
   metres, and three times as many as there are against it. This passes both.

The simulated office shows the difference. These are eight runs with the settings for
recordings and wheels three times worse than usual, each up to 400 seconds long:

| Position error, office | Median | Worst |
|---|---|---|
| No place recognition | 7.7 cm | 13 cm |
| 1. Score only | 2.83 m | 6.1 m |
| 2. Strict limit | 5.6 cm | 10 cm |
| 3. Looser limit | 31 cm | 3.2 m |
| 4. Asking the neighbours | 6.2 cm | 11 cm |

A wrong match is far worse than none. A test compares 1 and 4 on one of these runs. The rest
of the table, and the numbers below, were measured with throwaway programs that are not in
this repository.

No rule here helps when the scan matcher itself slips, and in the simulator without wheels it
sometimes does. Eight such runs of the office ended 0.2 to 3.3 m off (median 0.4 m). The
warehouse with its identical racks is worse: 0.2 to 11.6 m (median 1.5 m), and 0.4 to 11.6 m
(median 4.3 m) without place recognition. With wheels, even three times worse ones, both stay
within centimetres.

## Steps that deserve less trust

After that one museum room was still turned by 10 degrees. The matches on both sides of it
were right, but 4 m of error had to go somewhere, and the solver spread it over the rooms in
between. It probably arose in a stretch of about 60 scans, in most of which half the beams
or more contradicted the map they were matched to. Such steps are now taken as ten times
less certain. In the same change the program stopped entering the same link more than once.
The room is straight now, and 7 of 953 links disagree with the final map, against 16 of 999
before.

## Looking twice

A room that is put down 5 m from its true place looks like a new room. At the end of a run,
the program lays all scans over the older submaps where the map puts them. Those that see
through walls are searched for again in the largest window, for up to four rounds, as each
correction can bring other places within reach.

## Rooms the robot missed

The robot heads for places where free floor borders on the unknown, and used to ignore any
border of fewer than six cells. From the side, a doorway shows only a few cells that the robot
fits into. So it sometimes declared the building explored with a whole room missing: in office
runs 3 and 5 it had seen only 93 % of the floor. The first version of the results counted those
runs as fully explored, because it took the robot's word for it.

A test failed when another compiler rounded differently and sent the robot on another route,
and that brought it to light. Now three cells are enough, and the evaluation measures how much
of the floor is on the map.

## Checking the solver

`results/solver.md` compares the solver with GTSAM on public graphs, using a formula for the
error that is written a second time, in Python. GTSAM starts from this solver's answer, so
if there were something better nearby it would move there.

- On `CSAIL`, `intel`, `kitti_00`, `ais2klinik` and `city10000` both end in the same place.
- On `manhattan` the poses agree to 6 mm, though the error differs by 10 %. The two programs
  define the error of a measurement a little differently, and this graph has large errors,
  where that shows.
- On `MIT` GTSAM moves up to 2.9 m away to a solution that is worse by this formula. The
  definitions may be the reason here too, but that has not been checked.

So this shows that the solver finds a good minimum of its own formula. It does not show that
it is better than GTSAM.

## A page without a framework

The page is plain JavaScript. The engine runs in a worker, so that the page stays smooth
while it calculates. The same JavaScript that draws the page also draws the animations in
the README, with the same compiled engine, so they show what the page shows.

## Left out

- **Moving things.** People are not recognised as such. They fade from the grid as later
  beams pass through.
- **Forgetting.** The graph grows with the track. For a robot that works in one building for
  months, old scans would have to be thinned out.
- **3D.** Everything is in one plane. The museum's stairs and ramps are only levelled with
  the motion sensor.
