# dev/ — running local lg_ros_nodes changes on a display node

> **Test before you deploy:** `dev/test-image/run.sh` checks this checkout
> against the released image in throwaway containers on the headnode
> (conversion, sys.deps, imports, node startup, behaviour tests), with no
> image build and nothing on a display node. See
> [`test-image/README.md`](test-image/README.md). To see it draw without taking
> over the screens, test the checkout on virtual walls beside the real one, about
> a minute: `run_test.py --image <released> --headless --quick --checkout <this repo>`
> in `vp-display-test`.

Four ways to get this checkout onto `42-a`, in increasing order of how long they
last. The real change still ships via a `lg_version` manifest → Jenkins.

| | script | cost | what it writes | survives a node reboot? |
|---|---|---|---|---|
| **Hot-patch** | `hotpatch-42a.sh` | ~5s, only the patched nodes blink | container's writable layer | no — `lg-ros` recreates the container at boot |
| **Bind-mount** | `deploy-42a.sh` | ~20s, container recreates (**display blanks**) | compose `volumes:` + files in `/tmp` | no — both are on the RAM overlay |
| **Private image tag** | `build-image.sh` + `deploy-image.sh` | ~5s | a real image, plus that node's `image:` line | image yes, pointer **no** |
| **Promote to `:lg`** | `build-image.sh` + `deploy-image.sh -L` | ~5s | the fleet tag in the head registry | **yes** |

### Why a reboot is the thing that resets a display node

There is **no chef-client on a display node.** It boots from a live ISO: `/` is
a RAM overlay on `/cow` and `/tmp` is `tmpfs`, so every file on the node —
including `/etc/lg-ros/docker-compose.yml` — is restored from the squashfs at
boot. Only `/mnt/docker` (the image store, an ext4 LVM volume) is real disk.

That is why `-L` is the only one that sticks: it changes what
`lg-head:5000/lg_ros_nonfree:lg` *means*, and the `lg-ros` unit does
`ExecStartPre=/usr/bin/docker compose pull`, so nothing has to survive on the
node. The catch is that it is fleet-wide, and the head's `pull-docker.timer`
restores `:lg` from `endpoint/lg_ros_nonfree:$DOCKER_VERSION` every 5 minutes
unless `liquid_galaxy.lg_ros_nonfree.docker_pull_ignore` is `"true"` for this
head in `lg_chef`.

Reach for **hot-patch** by default — fastest loop, least disruptive. Move up the
table only when you need the change to outlive something specific.

Then drive it with `send-director.sh` (below) to publish a test scene.

---

# Hot-patch (fastest)

Deploy into the **running** container: `docker cp` each transpiled file over its
install-space copy, then `SIGTERM` only the vplaunch nodes that run that module.
Those nodes have `respawn = true`, so they come back on the new code. Nothing
else on the display is disturbed.

```bash
dev/hotpatch-42a.sh                                    # all uncommitted *.py changes
dev/hotpatch-42a.sh lg_media/scripts/image_viewer.py   # specific files
dev/hotpatch-42a.sh -a <files>                         # respawn every vplaunch node
dev/hotpatch-42a.sh -N <files>                         # copy only, respawn nothing
LG_NODE=42-b dev/hotpatch-42a.sh                       # different node
ssh root@42-a systemctl restart lg-ros                 # undo (recreates from the image)
```

It figures out what to respawn by matching each file's module path against
`path = "..."` in `/lg/vplaunch.toml`:

- **a node's own module** (`lg_media/scripts/image_viewer.py` →
  `lg_media.scripts.image_viewer`) — respawns exactly the nodes running it;
- **a library module** (`lg_media/src/lg_media/mplayer_pool.py`) — no node runs
  it directly, so it respawns every node in that package and says so. Nodes in
  *other* packages that import it keep the old code; use `-a`, or the bind-mount
  path, for something as widely imported as `lg_common`.

Respawn is verified by polling for a changed PID (up to 60s, `WAIT_SECS` to
override) rather than a fixed sleep: vplaunch only respawns after it drains the
dead process's stdio, and a node that leaves children behind (`image_viewer` →
`feh`, browsers, players) holds those pipes open, so a respawn can take ~20s.

This is the most ephemeral tier — the edit lives in the container's writable
layer, so `systemctl restart lg-ros` (compose `down` + `up --force-recreate`),
chef-client and reboots all wipe it.

---

# Sending a test scene

There is no ROS master on the headnode, so a director message has to be
published from inside the container. `send-director.sh` transpiles
`dev/send_director.py` (kept in ROS dialect like the rest of the repo), copies
it in, and runs it there:

```bash
# synthesize a one-window image scene with per-asset timing
dev/send-director.sh --url http://lg-head:8088/roscoe_assets/nps-biho-qr.png \
                     --viewport center --delay 2 --duration 3 --transparent

# or publish a scene file (any argument that is a local file is shipped along)
dev/send-director.sh my_scene.json

dev/send-director.sh --help        # all options, incl. --activity/--topic/geometry
```

Asset URLs like `http://lg-head:8088/roscoe_assets/<hash>.png` are served from
`/media/lgmedia/ros_cms_default_assets/<hash>.png` on the headnode.

**The attract loop will replace whatever you send.** Synthesized scenes default
to `--scene-duration 666` (the "do not advance" sentinel), but that is not a
hard freeze. For an unambiguous read of the timing, watch the logs rather than
the screen:

```bash
ssh root@42-a "docker logs -f --since=10s lg-ros" | grep -iE 'scene asset|elapsed'
```

---

# Bind-mount

Iterate on ROS node code against the **live** `lg-ros` container on `42-a`
without a full image rebuild.

## Why none of this is just `scp`

The display image is **not raw ROS**. Its install space
(`/opt/visionport/lib/python3/site-packages`) is transpiled to the visionport
**`vpros`** shim — `import rospy` becomes `import visionport.vpros as rospy`,
`from <pkg>.msg` becomes `from visionport.vpros.models.<pkg>.msg`, etc. Copying a
raw-ROS file in crash-loops the node (`No module named 'rospy'`). These scripts
run the **authoritative transpiler**
(`visionport/vpros/scripts/rospy_to_vpros.py`) so any ROS imports are rewritten
exactly the way the image build does.

## Usage

```bash
dev/deploy-42a.sh                          # deploy all uncommitted *.py changes
dev/deploy-42a.sh lg_media/scripts/image_viewer.py   # deploy specific files
dev/deploy-42a.sh -r <files>               # replace: these become the ONLY mounts
LG_NODE=42-b dev/deploy-42a.sh             # target a different node
dev/revert-42a.sh                          # remove all dev mounts, back to stock
```

Deploys are **additive**. Files already mounted stay mounted, and re-deploying a
file updates it in place rather than duplicating it — mounts are keyed on the
container-side path. So you can build up a set one package at a time:

```
$ dev/deploy-42a.sh lg_earth/src/lg_earth/kmlsync_state.py
compose: 1 new/updated, 10 carried over
compose: 11 dev mount(s) active
```

Use `-r` when you want the set to be exactly what you just passed, and
`revert-42a.sh` to drop everything. One wrinkle: an already-mounted file keeps
whatever content it was last deployed with, so re-pass a file to refresh it.

Then verify (logs / screenshot):

```bash
ssh root@42-a 'docker logs --since=1m lg-ros | grep image_viewer'
ssh 42-a 'DISPLAY=:0 import -window root /tmp/s.png' && scp 42-a:/tmp/s.png /tmp/
```

## How it works

1. `stage.py` maps each changed repo path to its install-space path
   (`<pkg>/scripts/x.py` → `<pkg>/scripts/x.py`; `<pkg>/src/<pkg>/x.py` →
   `<pkg>/x.py`), transpiles it, and writes it into a mirror tree.
2. The tree is rsync'd to `42-a:/tmp/lg_ros_dev/tree/`.
3. `_remote_apply.sh` rewrites a managed block in `/etc/lg-ros/docker-compose.yml`
   (between `# >>> lg-ros-dev ... >>>` / `# <<< lg-ros-dev <<<`) that bind-mounts
   each transpiled file over its install-space copy, then restarts `lg-ros` and
   checks the logs for import/crash tracebacks.

The compose file is backed up once to `docker-compose.yml.pre-lg-ros-dev.bak`.

## Limits

- Only `*.py` under `<pkg>/scripts/` or `<pkg>/src/<pkg>/` are deployable.
- Changing a `.msg`/`.srv` needs vpros **model** regeneration
  (`visionport/vpros/scripts/convert_lg_ros.py`) — not handled here. Prefer
  carrying new per-asset fields in `activity_config` to avoid message changes.
- Restarting `lg-ros` briefly blanks the display.

---

# Image build

```bash
dev/build-image.sh                        # -> lg_ros_nonfree:<branch>-<sha>
dev/build-image.sh -b endpoint/lg_ros_nonfree:1.2.36-rc2 -t my_tag
dev/deploy-image.sh -i lg_ros_nonfree:<branch>-<sha>      # push + roll 42-a
dev/deploy-image.sh -r                                    # put 42-a back on :lg
```

## Why not `lg_version/lg_image_build.py`?

That is the real build and you should use it whenever anything **other** than
lg_ros_nodes moves. It clones each component at the version its manifest pins,
then runs `docker/Dockerfile.<ver>`. On this head it needs credentials we do not
have in-tree:

- `lg_cesium`, `lg_unity_ros`, `lg-live-image` — private on GitHub; only
  `lg_ros_nodes` and `appctl` are anonymously cloneable.
- `lg_pannellum` — private on `bits.endpointdev.com`.
- `CI_JOB_TOKEN` — GitLab token for `pip install visionport==… / vpext==…` and
  `npm i @lg/vpbridge`.

With those in the environment: add a manifest to
`lg_version/releases/lg-ros-nonfree/` with your `lg_ros_nodes:` ref and run
`./lg_image_build.py releases/lg-ros-nonfree/<ver>.yml` from the repo root
(`-p` also pushes to the head registry as `:lg`, which the whole fleet pulls).

## What `build-image.sh` does instead

For a lg_ros_nodes-only change, none of the above content changes — so it
inherits it. Starting `FROM` an existing `lg_ros_nonfree` image it re-runs
exactly the lg_ros_nodes stages of the upstream Dockerfile, using the
`visionport` library **already installed in that base**, i.e. the exact
`visionport_library` version the base's manifest pinned:

1. copy every ROS package in this checkout (dirs with a `package.xml`, plus
   `lg_ros_nodes_base`) into the image as untranspiled source;
2. `rospy_to_vpros` → `roslib_to_vpbridge` → `transform_ros_pkg` into
   `/opt/visionport/lib/python3/site-packages`;
3. re-sync `/catkin/src` (what `sys.deps`, `lg_earth/python_scripts` and runtime
   package-data lookups read), re-running the `sys.deps` apt install only if the
   dependency set actually changed.

`dev/convert.py` does steps 1 to 3 without starting Python for every step and package, and writes
only the files that differ from the base, so the added layer holds just the
change. No credentials, no network beyond the base image; about 4 s, plus the
apt time when `sys.deps` grew.

To confirm it is faithful, diff the install space against the base — for a
one-file change, exactly one file should differ:

```bash
diff -rq <(docker-export base) <(docker-export new)   # see git history for the one-liner
```

## Limits

- Only rebuilds lg_ros_nodes. Moving chrome, google earth, `visionport`,
  `vpext`, `vpbridge`, `lg_cesium`, `lg_pannellum` or `lg_unity` needs the real
  `lg_image_build.py`.
- A package directory **removed** from the checkout stays in a derived image (a
  full build would drop it). Single files removed from a package do go.
- A dependency **removed** from `sys.deps` stays installed. The `sysdeps` step
  of `test-image` checks a removal properly.
- `.msg`/`.srv` changes still need vpros model regeneration — those models ship
  inside the `visionport` wheel, not from this repo.
