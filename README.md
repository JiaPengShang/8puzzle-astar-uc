# 8-Puzzle Solver (Uniform Cost & A\*)

C++ implementations of **Uniform Cost Search** and **A\*** (with **Manhattan distance** and **misplaced tiles** heuristics) for the 8-puzzle, with an optional SDL_bgi animation of the solution.

## Highlights

* **Strict expanded list**: a state is never expanded twice
* Fixed successor order **URDL** (Up, Right, Down, Left)
* A\* tie-breaker: **if `f` ties, prefer the larger `g`**
* Binary-heap frontier (`std::push_heap` / `pop_heap`) with a hash-set expanded list and an index of frontier states: a state that is already queued or expanded is never added again, so nothing is deleted from the middle of the heap
* Per-run statistics: path length, states expanded, peak frontier size, running time, local loops avoided and attempted re-expansions

## Results

Batch run on five start states (goal `123456780`), from [`results_run.txt`](results_run.txt). All three searches return the same path length.

| Start state | Path length | Expansions: UC | A\* misplaced tiles | A\* Manhattan |
|---|---:|---:|---:|---:|
| `120483765` | 6 | 53 | 7 | 6 |
| `208135467` | 15 | 5,179 | 224 | 26 |
| `704851632` | 19 | 32,181 | 1,076 | 19 |
| `536407182` | 22 | 89,412 | 6,523 | 593 |
| `638541720` | 28 | 178,416 | 52,135 | 3,366 |

On the hardest case, A\* with Manhattan distance expands **53x fewer states than UC** and 15x fewer than A\* with misplaced tiles. The full table, including running times and paths, is also in [`results.xlsx`](results.xlsx).

## Requirements

* C++14 compiler (e.g. **Apple clang ≥ 15** / **g++ ≥ 8.1**)
* **SDL2**
* **SDL_bgi** (built for your CPU architecture; on Apple Silicon: `arm64`)

## Build

```bash
make            # produces search.out on macOS/Linux, search.exe on Windows
```

Or build directly on macOS (Apple Silicon):

```bash
clang++ -O2 -std=c++14 \
  -I/opt/homebrew/include -I/opt/homebrew/include/SDL2 \
  -I/usr/local/include    -I/usr/local/include/SDL2 \
  main.cpp algorithm.cpp puzzle.cpp \
  -L/opt/homebrew/lib -L/usr/local/lib \
  -lSDL_bgi -lSDL2 \
  -Wl,-rpath,/usr/local/lib -Wl,-rpath,/opt/homebrew/lib \
  -o search.out
```

> If you see “Library not loaded: libSDL_bgi…”, run:
> `export DYLD_LIBRARY_PATH="/usr/local/lib:/opt/homebrew/lib:$DYLD_LIBRARY_PATH"`

## Run

### Single run (text mode)

```bash
./search.out "single_run" <algorithm> <start> <goal>
# Example:
./search.out "single_run" astar_explist_manhattan "608435127" "123456780"
```

### Animated run

```bash
./search.out "animate_run" <algorithm> <start> <goal>
# Example:
./search.out "animate_run" astar_explist_manhattan "608435127" "123456780"
# Focus the SDL window and press any key to start the animation.
```

### Batch experiments

```bash
./search.out "batch_run" all > results_run.txt
```

**Algorithms:**

* `uc_explist`
* `astar_explist_manhattan`
* `astar_explist_misplacedtiles`

Output rows have the columns
`ALGORITHM, INIT_STATE, GOAL_STATE, PATH_LENGTH, STATE_EXPANSIONS, MAX_QLENGTH, RUNNING_TIME, DELETIONS_MIDDLE_HEAP, LOCAL_LOOPS_AVOIDED, ATTEMPTED_REEXPANSIONS, PATH`.

## Repository Layout

```
.
├─ algorithm.cpp / algorithm.h   # UC and A* search, heuristics, heap frontier
├─ puzzle.cpp / puzzle.h         # board class used by the runner and animation
├─ main.cpp                      # command-line runner and animation
├─ graphics.cpp / graphics.h     # BGI graphics (Windows build)
├─ makefile
├─ results_run.txt               # batch output
└─ results.xlsx                  # batch output as a spreadsheet
```

## Heuristics

* *Misplaced tiles*: number of tiles 1–8 out of place (the blank is not counted)
* *Manhattan distance*: sum of |dx| + |dy| over tiles 1–8

Both heuristics are admissible, and in every case above both A\* variants find a path as short as Uniform Cost Search's. Manhattan distance is never smaller than misplaced tiles, which is why it expands fewer states.

## Acknowledgements

The search algorithms and both heuristics in `algorithm.cpp` are our own work. The board class, command-line runner, animation code and BGI graphics files are adapted from third-party start-up code (credited in the file headers).

## Authors

* **Jiapeng Shang**
* **Yuchen Dou**
