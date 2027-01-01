# LiDAR SLAM from scratch

A robot is put down in a building it has never seen. It has a laser scanner that turns in a
circle and measures distances, and wheels that slip. It has to draw a map and know where it
is on that map, at the same time. This problem is called SLAM, *simultaneous localisation
and mapping*.

This is a complete solution in C++20 with nothing but the standard library: scan matching, place
recognition, a sparse solver, a simulator, exploration, and a page that runs the same engine
in the browser.

**[Try it in the browser](https://nguyenhoang041106.github.io/lidar-slam/)**

![A simulated robot explores an office. The track by the wheels alone drifts out of the building, the SLAM track stays right](docs/images/simulation.gif)

*Orange: where the robot would believe it is with its wheels alone. Blue: this program.
Green: places it recognised.*

## On real data

The map below comes from 32 minutes and 2.2 km of walking through the Deutsches Museum in
Munich, with a laser scanner in a backpack. The program got the laser and the backpack's
motion sensor, no floor plan and no step counter. It took 104 seconds on one processor core.

![The finished map of the museum](docs/images/museum.png)

Recognising places is what makes this possible. On the left is a round hall that the walk
passes more than once, mapped without that step. On the right is the same hall with it.

![Left: the hall appears twice, metres apart. Right: one round hall](docs/images/round-hall.png)

## Results

**Simulator**, where the true position is known. Each number is the median of five runs with
different random errors: the root mean square distance between the estimated and the true
track.

| Building | Driven | Wheels alone | Laser, no loops | SLAM | Worst SLAM run | SLAM, wheels three times worse | Worst of those |
|---|---|---|---|---|---|---|---|
| office | 390 m | 8.64 m | 9.6 cm | 4.8 cm | 5.7 cm | 3.6 cm | 12.8 cm |
| warehouse | 278 m | 5.64 m | 7.0 cm | 2.7 cm | 9.4 cm | 5.2 cm | 6.0 cm |
| corridors | 131 m | 6.29 m | 10.6 cm | 9.6 cm | 11.0 cm | 43.2 cm | 50.6 cm |

In each of the 45 runs behind this table, the robot stopped by itself once it saw nothing left to
visit. At least 98.2 % of the floor it could reach was then on the map.

**Recordings**, where nobody knows the true position. When the walk returns to a place, how
far does the new scan have to move to line up with the old map? Only scans that the program
itself had not used for this are asked.

| Recording | Walked | Places checked | Without place recognition | With it | Nine in ten within, with it |
|---|---|---|---|---|---|
| Museum, whole visit | 2243 m | 137 | 1.50 m | 1.4 cm | 3.2 cm |
| Museum, 21 July | 250 m | 88 | 83 cm | 0.9 cm | 1.6 cm |
| Museum, 11 July | 178 m | 41 | 1.16 m | 1.1 cm | 5.7 cm |

**Solver**, on seven public pose graphs, compared with [GTSAM](https://gtsam.org): on five
of them both agree on the error to 0.05 %, with no pose further apart than 3.3 mm. On the
other two (`manhattan` and `MIT`) this solver ends with the lower error; [the
notes](docs/decisions.md#checking-the-solver) say what that does and does not mean.

All output is in [`results/`](results).

## What it cannot do

- **Bare corridors.** Between two parallel walls every scan looks the same, so distance
  along the corridor comes from the wheels only. With wheels three times worse the error
  there grows from 10 to 43 cm.
- **Simulated buildings without wheels.** With only the laser and the turning measured, the
  scan matcher can slip and nothing notices. Eight runs of the office ended 0.2 to 3.3 m off
  (median 0.4 m), eight of the warehouse with its identical racks 0.2 to 11.6 m (median
  1.5 m). With wheels, both stay within centimetres.
- **The recordings have no ground truth.** The check above shows that places seen twice fit
  together. It does not prove that the shape of the whole building is right to the
  centimetre. A second check lays late scans over the older map and counts those that see
  through its walls: 28 % in the long museum walk, against 72 % without place recognition.
  People, doors and stairs probably explain part of the rest, but that was not checked.
- **It can miss a place.** In a fourth recording (`b2-2014-12-12`, 220 m) it recognised no
  place at all, although five spots look like second visits. They stay 2 m apart.
- **Flat worlds only.** One floor, a level laser, and walls that stay where they are.

## Try it

You need CMake 3.20 and a C++20 compiler (GCC 13 to 15 and Clang 18 were used).

```sh
cmake -B build
cmake --build build -j
build/slam sim --world office --seed 1 --out office     # writes office.png
ctest --test-dir build -j4
```

The live page needs only Python to serve the files, since the compiled engine is included:

```sh
python3 -m http.server -d web 8000                      # then open http://localhost:8000
```

There you can let the robot explore or send it somewhere by clicking on the map, make its
wheels worse while it drives, switch place recognition off, or replay four minutes of the
real museum walk. `python3 tools/bundle_web.py demo.html` packs all of that into a single
file that opens with a double click.

![The museum walk replayed](docs/images/recording.gif)

To repeat the museum map (a download of about 640 MB):

```sh
pip install rosbags numpy
tools/get_recordings.sh
build/slam run data/cartographer_paper_deutsches_museum.scans --out museum
```

`tools/get_recordings.sh short` fetches only the four-minute walk. `python3
tools/evaluate.py` repeats the simulator table.

## How it works

```
laser scan ─┐
            ├─► scan matching ─► submaps ─► place recognition ─► pose graph ─► map and track
wheels/gyro ┘    (every scan)               (branch and bound)   (sparse solver)
```

1. **Scan matching** slides and turns each new scan until its points fall on walls that are
   already on the map. That is accurate to centimetres, but small errors add up.
2. **Place recognition** compares scans with older pieces of map. Branch and bound rules out
   most positions without testing them one by one.
3. **The pose graph** treats all this as one large least-squares problem, and moves the
   whole track so that every measurement is met as well as possible. False matches lose
   their weight.

- [How it works](docs/how-it-works.md): the ideas in plain language, with questions and
  answers
- [Decisions](docs/decisions.md): what was tried, what failed, and why it is built this way

| Folder | Contents |
|---|---|
| `src/core` | the SLAM engine: grid, scan matcher, loop matcher, pose graph, sparse Cholesky |
| `src/sim`, `src/nav` | simulated robot and buildings; exploration and path planning |
| `src/io` | scan logs, pose graph files, PNG images |
| `apps` | command line program and the interface to the web page |
| `web` | the page, in plain JavaScript |
| `tests`, `tools` | tests; converting recordings, evaluation, figures |

## Sources

The overall design follows W. Hess, D. Kohler, H. Rapp and D. Andor, *Real-Time Loop Closure
in 2D LIDAR SLAM* (ICRA 2016), the paper behind Google's Cartographer. The code was written
for this project and contains none of theirs. Exploration by frontiers is from B. Yamauchi
(1997).

The museum recordings were published with that paper under the Apache 2.0 licence. A
shortened one is included in `web/data`; [NOTICE](NOTICE) has the details.

MIT licence, see [LICENSE](LICENSE).
