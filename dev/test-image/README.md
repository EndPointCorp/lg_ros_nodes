# dev/test-image — test a checkout as the image would run it, without building one

A full `lg_ros_nonfree` build is slow and needs private repos plus a
`CI_JOB_TOKEN`. Everything slow in it (Chrome, the globe, vpbridge,
visionport, vpext) is already in the released image, so this harness runs that
image as throwaway containers, puts this checkout into one of them the way the
build would, and checks it. It needs no token and no network for the code
under test, and it never touches a display node.

```bash
dev/test-image/run.sh                      # every step: ~2 min the first time, then ~20 s
dev/test-image/run.sh -s imports,tests     # some steps (stage always runs)
dev/test-image/run.sh -T planet            # only tests whose name matches
dev/test-image/run.sh -o /tmp/lgti-out     # keep results and logs
dev/test-image/run.sh -b endpoint/lg_ros_nonfree:1.2.39-rc3   # another base
dev/test-image/run.sh -a                   # check everything again, reuse no kept result
dev/test-image/run.sh clean                # remove leftovers of killed runs
dev/test-image/run.sh clean-cache          # forget the kept results
```

Exit status is 0 only if every step passed.

## Why it is quick, and what is kept

- What the released image does never changes, so the **base** results are made
  once per image and kept in `~/.cache/lg-test-image/<image id>/`.
- A module's result in the checkout is kept under a hash of the module and
  everything it imports from the install space, plus the data files of those
  packages. Only modules whose hash changed are imported and started again. A
  change to `lg_common` therefore reruns most of them (~50 s); a change to one
  node reruns one.
- Only passes, and failures the released image has too, are kept. A new failure
  is checked again every time, and once more alone before it counts.
- The effect of the `sysdeps` step is kept for 7 days per dependency list and
  replayed; the cache holds the 4 newest images.
- `imports`, `nodes` and `tests` run at the same time, `tests` with a broker of
  its own.

## Steps

Containers come from the base image: **base** stays as shipped (started only
when its results are not kept yet), **new** gets this checkout. Checks run in both, and only the differences are reported,
so failures the image already has don't hide the ones a change adds.

| step | what it does | catches |
|---|---|---|
| `stage` | copies every ROS package of the checkout, runs the build's converters (`rospy_to_vpros`, `roslib_to_vpbridge`, `transform_ros_pkg`) from the visionport already in the base, and swaps the result in as the install space and `/catkin/src` | conversion failures |
| `sysdeps` | checks the new `sys.deps` set resolves with apt, installs what was added, purges what was dropped (plus what only that pulled in), then lets pip fill in whatever a build's `pip install visionport/vpext` would | a dependency trim that removes something still needed at runtime |
| `imports` | imports every installed module (all packages, lg_unity/lg_pannellum/lg_cesium too), each in a process of its own forked from one that has only `visionport.vpros` loaded, and resolves every `from X import name` even inside function bodies | removed helpers still used, bad imports |
| `nodes` | starts every `<pkg>.scripts.*` of the checkout's packages like vplaunch does (`python3 -m … __name:=…`) and checks which stay up for `-t` seconds | nodes that now crash at startup |
| `tests` | runs `tests/test_*.py` in the new container | behaviour regressions |

Unlike `dev/build-image.sh`, `stage` installs into a copy of the install space
with the checkout's packages removed first, so a file deleted in the checkout
is really gone, as in a full build.

"removed" in a report means *present in the base image, absent from this
checkout*. That includes upstream commits the checkout doesn't have yet; the
run prints a note when the checkout is behind `origin/master`.

## Writing a behaviour test

A test is a plain Python script in `tests/` named `test_*.py`, written against
the converted code (vpros dialect: `import visionport.vpros as rospy`, models
from `visionport.vpros.models.<pkg>.msg`). Exit 0 = pass, 1 = fail, 77 =
skip; `tests/_util.py` has `run()`, `Node` (starts a node with `_param:=value`
args), `Collector` (records a topic), `late_subscribe()` and `wait_until()`.
`MQ_HOST` points at the run's own broker and `DISPLAY` at its own Xvfb.

## Isolation and cleanup

- Containers sit on an `--internal` Docker network with their own mosquitto,
  so nothing under test can reach the production broker or anything else on
  this host or network. `lg-head` resolves to `127.0.0.1` inside them. Only
  the `sysdeps` step gets a second network with a way out (for apt/pip), and
  it is detached before anything runs.
- Every container runs with CPU and memory limits; this host serves production.
- Every object carries `com.visionport.lg-test-image.run=<run id>` and is
  removed by that label when the run ends: success, failure, Ctrl-C, SIGTERM
  or SIGHUP. The host scratch dir `${TMPDIR:-/tmp}/lg-test-image.<run id>` goes
  too. Nothing else is ever removed: no `prune`, no image is built, nothing is
  pulled (`--pull never`; pull the base yourself if it is missing).
- SIGKILL skips any trap. The next run, or `run.sh clean`, removes leftovers
  of runs whose `run.sh` process is gone, and leaves running ones alone.
- A signal that lands during a long foreground `docker exec` (mostly the ~25s
  stage step) is acted on when that exec returns.

## Limits

- Not a test of the Dockerfile itself or of the apt/pip layering beyond
  `sys.deps`; the real build in CI still covers that.
- No GPU: Earth, Unity and the globe don't render under Xvfb. Their nodes fail
  the same way in both containers and so are not reported.
- Node startup uses default params, so nodes that need config fail the same
  way in both; a crash only counts when it's new.
- `.msg`/`.srv` changes need vpros model regeneration, which ships in the
  visionport wheel; not handled here.
- The display node is still the last word on what the screen shows.
