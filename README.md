# Liquid Galaxy

![liquidgalaxy](liquidgalaxy.jpg "lg image")

This repo contains ROS software for running Liquid Galaxy applications.

It allows for displaying engaging content in an immersive environment.
Currently it supports:
- [Google Earth](https://earth.google.com/) with KML support
- [Streetview](https://www.google.com/maps/streetview/)
- [mplayer](https://www.mplayerhq.hu/)
- [Chrome](https://www.google.com/chrome)
and...
- every asset that is supported by above apps

# General requirements

NOTE: all requirements specific to ros_nodes are in their respective
README.md files

- [Ubuntu 20.04 LTS](http://releases.ubuntu.com/20.04/)
- [ros-noetic](http://wiki.ros.org/noetic)
- [awesome window manager](http://awesome.naquadah.org/) on the top of
  [Xorg](https://wiki.archlinux.org/index.php/Xorg) for automatic window positioning
- only Nvidia hardware was tested but it should be running with whatever
  decent accelerated graphics card
- possibility to modify [udev
  configuration](https://en.wikipedia.org/wiki/Udev)
- [spacenavigator](http://www.3dconnexion.com/products/spacemouse/spacenavigator.html)
- industry standard touchscreen like [elo
  touch 2201L](http://www.elotouch.com/products/lcds/2201L/) is also a good input device
- it's also good to manage your stack with [chef](https://www.chef.io/chef/)

## Running LG

- Pull docker image
`docker pull endpoint/lg_ros_nodes`

- On linux
`docker run -i -t lg_ros_nodes /bin/bash`

- On OSX
 - in Xquartz settings go to Security and check `Authenticate
   connections` checkbox
 - get your IP and set `$ip` var
 `ip=$(ifconfig en0 | grep inet | awk '$1=="inet" {print $2}')`
 - allow connections to your Xquartz X server
 `xhost + $ip`
 - run it!
 `docker run -i -t lg_ros_nodes /bin/bash`


## Making it running old-fashioned way

First, clone the repos (you can replace ~/src if you want).

```bash
$ cd ~/src
$ git clone https://github.com/EndPointCorp/lg_ros_nodes.git
$ git clone https://github.com/EndPointCorp/appctl.git
```

Then run the init script.

```bash
$ cd ~/src/lg_ros_nodes/
$ ./scripts/init_workspace
```

Then re-run the init script with arguments to direct the script to those new repos

```bash
$ cd ~/src/lg_ros_nodes
$ ./scripts/init_workspace --appctl ~/src/appctl/appctl
```

Install system dependencies with `rosdep`.

```bash
$ cd ~/src/lg_ros_nodes/catkin
$ rosdep install --from-paths src --ignore-src --rosdistro noetic -y
```

Build the project.

```
$ cd ~/src/lg_ros_nodes/catkin
$ catkin_make
```

Run Google Earth, Streetview and Panoviewer sample .launch file:

```bash
roslaunch --screen lg_common/launch/dev.launch
```

NOTE: As new ros nodes are added to this git repo, re-run `./scripts/init_workspace` and the `rosdep install` command.

## Timed scene assets

A window in a director scene can appear partway through the scene, leave
before it ends, or both, by setting two keys in its `activity_config`:

- `delay_seconds` - seconds after the scene arrives before the asset appears.
- `duration_seconds` - seconds the asset stays up once it has appeared.

Either may be left out or set to `0`, which means no delay or no limit.

```json
{
  "activity": "image",
  "activity_config": {"delay_seconds": 5, "duration_seconds": 10},
  "assets": ["http://lg-head:8088/roscoe_assets/caption.png"],
  "presentation_viewport": "center",
  "width": 742,
  "height": 609,
  "x_coord": 350,
  "y_coord": 437
}
```

These activities honour them: `browser` (adhoc_browser), `video` (mplayer and
gstreamer), `browser_video` (browser_player and browser_launcher) and `image`
(image_viewer). Earth KML and Cesium do not.

A timed asset never carries over to the next scene. Untimed assets that match
between two scenes are left running to avoid a flicker, but a timed one is
torn down and started again with a fresh clock. A new scene also cancels any
appearances and removals still pending from the old one. A browser with
`preload` set ignores `delay_seconds`, since readiness has to reveal it with
the rest of the scene; its `duration_seconds` still applies.

## Development

If you have Liquid Galaxy hardware (headnode + displaynodes), you may
want to do the development on it. There's a sync script that will
automatically build and transfer your artifact to display nodes and run
it afterwards.

To use it:
- make sure that your local `catkin/src/` has all nodes that are configured to
  run on your dispnodes (in their respective roslaunch xml files) - if there
are any nodes lacking, they will be ran from /opt/ros directory instead of
`/home/lg/catkin_ws/` directory where your development build  is going to be copied to

- run sync script (do it everytime you want to test sth):

```bash
./scripts/sync_to_disp_nodes.sh
```

This script will build ROS nodes from your locally checked out branch,
transfer it to dispnodes and run it by restarting `roslaunch` service,
thanks to the fact that `roslaunch` service on dispnodes is configured
in such way that it attempts to run any development artifact (in /home/lg/catkin_ws)
that it finds before launching production ROS nodes that are located under /opt/ros.

## Running the tests

### Offline suite, without a ROS toolchain

`scripts/test_local.sh` runs every test registered with `catkin_add_nosetests`
against your working tree, on any machine with docker and no ROS installed:

```bash
./scripts/test_local.sh                      # whole offline suite
./scripts/test_local.sh -x -k handle_scene   # extra args are passed to pytest
LG_TEST_IMAGE=endpoint/lg_ros_nonfree:1.2.36 ./scripts/test_local.sh
```

It runs inside the `lg_ros_nonfree` image, which carries the visionport runtime
the display nodes use. `scripts/test_local_run.py` stages the working tree into
that image's install-space layout (flattening `<pkg>/src/<pkg>/` to `<pkg>/`,
copying `config/` alongside), transpiles it to the `vpros` dialect with the
image's own transpiler, and puts the result first on `PYTHONPATH` -- so the
tests exercise your checkout, not the code baked into the image.

A throwaway MQTT broker runs beside it on a private docker network. `vpros`
hands out no parameters or publishers without a node, and a node needs a
broker; nothing in this path reaches the production broker.

### Full suite, with ROS

The rostest-driven online tests still need a real ROS toolchain. CI builds the
image from the repo `Dockerfile` and runs `scripts/run_tests.sh` inside it:
catkin's registered tests (nosetests and rostests), pycodestyle, cppcheck and
eslint. It runs on every pull request and every push to `master`, as the GitHub
Actions workflow in `.github/workflows/tests.yml`.

To run the same thing locally (a 5-6 GB image):

```shell
docker build -t lg_ros_nodes:ci .
docker run --rm -u 0 lg_ros_nodes:ci /src/lg_ros_nodes/scripts/run_tests.sh
docker rmi lg_ros_nodes:ci
```

The build also leaves about as much again in Docker's build cache.
`scripts/test_docker.sh` builds the same image but opens a shell in it rather
than running the tests.

## Making new release

- newly created ROS nodes need to be listed in the `pack-debs` script for CI
server to build them and distribute to the `aptly` repository, after CI build
is finished, check that the debs exist in `aptly` under an URL corresponding
to the release tag

- release from the `master` branch

- to make new release you need to:

```shell
touch catkin/CATKIN_IGNORE
touch docker_nodes/CATKIN_IGNORE
```

- make sure your tags are pulled - otherwise you'll generate a duplicate

```shell
git remote update
```

- generate changelog:
```shell
catkin_generate_changelog
```

- edit all your `.rst` changelogs - remove unwanted or bogus messages
and make them look pretty. Use `catkin_generate_changelog --all` to
create `CHANGELOG.rst` for a new package.

- commit it to prepare for creating new release artifact:
```
git commit -am "updated changelogs for new release"
```

- once that's done, prepare release and send it to the build farm:

```shell
catkin_prepare_release
```
NOTE, catkin_prepare_relase ight be a bit broken, so patch
/opt/ros/noetic/lib/python3/dist-packages/catkin/package_version.py with the below
```diff
@@ -127,8 +127,8 @@ def update_changelog_sections(changelogs, new_version):
         new_changelog_data[changelog_path] = data
 
     for changelog_path, data in new_changelog_data.items():
-        with open(changelog_path, 'w') as f:
-            f.write(data)
+        with open(changelog_path, 'wb') as f:
+            f.write(data.encode('utf-8'))
 
 
 def rename_section(data, old_label, new_label):
```

- remove the `CATKIN_IGNORE` file, otherwise e.g. `catkin_make` will
ignore packges to compile ...

## Global parameters

These are read from the global namespace, so one setting serves every node
that reads it. A node's own `~` parameter of the same name, where it has one,
takes precedence.

- `/logging/level`: sets the minimum log level.
  Valid values are from 0 to 3: INFO = 0, WARNING = 1, LOG_ERROR = 2,
  LOG_FATAL = 3. This is **not** rospy log level but an argument passed
  to applications managed by appctl
- `/viewport/<name>` [string] - Geometry of each viewport, as
  `WIDTHxHEIGHT+X+Y`. Nodes look a viewport up by name and raise `KeyError`
  if it is not set, so every viewport a scene mentions needs one. No default.
- `/global_dependency_timeout` [int] - Seconds a node waits for the services
  it depends on, such as rosbridge or the scene repository, before giving up.
  Default: `15`
- `/readiness/timeout` [int] - Seconds the readiness node waits for a scene's
  windows to report themselves ready before publishing a window error.
  Default: `10`
- `/remove_default_args` [bool-ish string] - Strip Chrome's default argument
  list when launching a browser. A node's own `~remove_default_args`
  overrides it. Compared as a lowercased string, so `"true"` enables it.
  Default: `"false"`
- `/kmlsync_server/port` [int] - Port the Earth client fetches its KML from,
  which must match the port `lg_earth`'s kmlsync server binds. Default: `8765`
- `/google/maps_api_key` [string] - Maps API key passed to the Street View and
  panoviewer web apps. Default: `None`
