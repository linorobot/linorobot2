# Supporting Multiple ROS 2 Releases

This page explains how linorobot2 supports several ROS 2 releases (currently Jazzy, Lyrical and Rolling), and why it is done this way. It is written for maintainers and contributors. If you only want to run linorobot2, pick the branch named after your ROS 2 release and follow [Installation](installation.md).

## Summary

- There is one branch per release: `jazzy`, `lyrical` and `rolling`.
- `jazzy` and `lyrical` point at **the same commit** for as long as that stays practical. Every change goes to both. If they ever have to separate, changes land on the oldest supported release and are merged forward (see [If the branches separate](#if-the-branches-separate)).
- Where a release needs something different, the difference lives in a file or code path that is chosen at run time from `ROS_DISTRO`, or better, by checking what the installed packages support. On other releases that file does nothing.
- `rolling` is `lyrical` plus a few commits that only make sense on Rolling. Changes move forward into it by merging `lyrical` into `rolling`.
- Rolling support is best effort.

## Status

The branch rules on this page are agreed. Some of the parts that make them work are still being built:

- [x] Shared fixes, Docker files and CI made the same for Jazzy and Lyrical. The remaining difference is the Nav2 parameters that Nav2 renamed or moved
- [x] CI builds both Jazzy and Lyrical on every PR and in the scheduled build
- [x] Nav2 parameters split into layers
- [x] `jazzy` and `lyrical` brought to the same commit
- [x] `rolling` branch created from `lyrical` (`install.bash` clones the branch named by `ROS_DISTRO`, so it picks it up)
- [x] CI builds `rolling` (build only: Nav2, slam_toolbox and joy_linux have no Rolling packages yet, see [Rolling](#rolling))

Until these are done, some sections below describe the plan rather than what the code does today.

## Why we do it this way

### What we tried before

- **Separate branches that drift apart.** `jazzy` and `lyrical` used to differ by hand-edited changes in the same files (`navigation.yaml`, Docker files, CI). Each new feature had to be ported to each branch, and the ports drifted. Bug fixes landed on one branch and not the other.
- **Merging between drifting branches.** At one point `jazzy` and `lyrical` were merged, which put Lyrical-only changes on Jazzy. It had to be reverted (PR #245). After that, lyrical was an ancestor of jazzy with a revert on top, so a later merge could have silently removed Lyrical support.
- **A single branch for all releases** (PR #247). This made one branch adapt to Jazzy, Lyrical and Rolling. It was not accepted as the only branch, because each release still needs a branch where a problem with that release can be fixed and released without touching the others.

### What we kept from each

- Separate branches per release, as ROS packages do, so each release has its own install target, CI, and place to fix problems.
- Release differences handled in the code and config, not in the branch history, so the branches can share a commit. This is how [linorobot2_hardware](https://github.com/linorobot/linorobot2_hardware) works, where `jazzy` and `lyrical` are fast-forwarded together as features land.

## How release differences are handled

In order of preference:

1. **Write it so it works on every release.** Many apparent differences are just bug fixes or tuning that apply everywhere.
2. **Check what the installed packages support.** For example, `bringup.launch.py` checks whether `robot_localization` provides a lifecycle `ekf_node` and launches the matching node type. A check like this keeps working when Rolling becomes the next release, with no edits.
3. **Choose a file by `ROS_DISTRO`.** Use this when there is nothing to check for, such as renamed Nav2 parameters. Name the file after the release (for example `jazzy.yaml`, `lyrical.yaml`). If a release has no file of its own, use the file of the nearest older release.

Avoid code that compares the release name against a list (`if distro in ('lyrical', 'rolling')`). Every new release means editing those lists.

Do **not** write code that rewrites one release's config into another's at run time. We tried a converter that turned Jazzy's `navigation.yaml` into Lyrical's. It broke whenever Nav2 renamed or moved a parameter, and it was already out of date when it was written. Separate files are easier to read, review and test.

### Nav2 parameters

The Nav2 parameters used to be one file, `navigation.yaml`, which changed for two reasons: Nav2 changes its parameters between releases, and each robot needs its own size, speed and tolerance values. To keep those apart, the Nav2 parameters are split into layers that `navigation.launch.py` and `slam.launch.py` merge in this order (later files override earlier ones):

1. `config/nav2/common.yaml`: parameters that are the same on every release (most of them).
2. `config/nav2/distro/<release>.yaml`: only the parameters that differ on that release, such as the `bt_navigator` error code names and the `FollowPath` controller block.
3. The robot's own parameters: `config/nav2/robots/${LINOROBOT2_BASE}.yaml` if it exists, or a file given with a launch argument.

A robot file should only set simple values (footprint or radius, goal tolerances, AMCL update thresholds, velocity limits). Keep speed limits in `velocity_smoother` instead of the controller block where you can. The controller block is the part Nav2 changes most between releases, so a robot file that sets values there may need one version per release.

The merging is done by `linorobot2_navigation/nav2_params.py`. The launch log lists the files it merged. The per-robot files are described in [Navigation](navigation.md#configuration) and `config/nav2/robots/README.md`.

## Where each kind of change goes

| Kind of change | Where it goes |
|---|---|
| Features and bug fixes | `jazzy` and `lyrical` (same commit), then merged into `rolling`. If the branches have separated, the oldest supported release, then merged forward |
| A difference a release needs, such as a renamed parameter | A file or code path chosen at run time, committed to all branches |
| A fix that only one of Jazzy or Lyrical needs | Still committed to both, written so it does nothing on the other release |
| A temporary Rolling workaround, such as building a package from source because its apt package is missing | `rolling` only |
| A difference the next release will also need | A release-named file, committed to all branches |

If something urgent can only be fixed on one of `jazzy` or `lyrical`, it is acceptable to commit it to that branch alone. That fix must still do nothing harmful on the other release, so that the other branch can fast-forward to include it and both point at the same commit again.

## Merging

1. Open the PR against `jazzy` or `lyrical`. Either works, because they are the same commit.
2. CI on the PR builds and tests both Jazzy and Lyrical.
3. After merging, fast-forward the other branch to the same commit:

    ```bash
    git fetch origin
    git push origin origin/jazzy:refs/heads/lyrical   # or the other way round
    ```

    Here `origin` is the linorobot/linorobot2 remote. The push is refused if it is not a fast-forward, which means the branches have drifted apart and need fixing first.

4. Bring the change into Rolling with a PR that merges `lyrical` into `rolling`, so that Rolling CI runs on it. Rolling-only commits are never merged back.

### If the branches separate

Sharing a commit is the goal, not a promise. A newer release may one day change so much that handling it at run time is no longer reasonable, and `lyrical` (or a later release branch) needs commits of its own that cannot go on `jazzy`. If that happens:

- Features and fixes land on the **oldest supported release** that needs them.
- They move to newer releases by merging forward (`jazzy` into `lyrical`, then `lyrical` into `rolling`), with each merge done as a PR so the newer release's CI runs on it.
- Nothing is merged backwards. A change that lands on a newer release and is also needed on an older one should be moved to the older branch (change the PR's base and rebase it) before it is merged. Cherry-picking it back afterwards leaves duplicate commits that make later merges harder to follow.
- Release differences still go into release-named files where possible. That keeps each forward merge small, and keeps the door open to bringing the branches back to one commit later.
- The newer branch may then set its own release as the Docker default, since it no longer needs to match `jazzy`.

Record the decision to separate, and the reason, on this page.

Robot-specific branches (for your own robot) can be based on either `jazzy` or `lyrical` and rebased after each update.

## Docker

The Docker files default to Jazzy on every branch, so that `jazzy` and `lyrical` can share a commit. To build a Lyrical image, set the release in `docker/.env`:

```
DOCKER_ROS_DISTRO=lyrical
```

See [Docker](docker.md#1-configure-dockerenv).

## CI

- `build.yml` builds both Jazzy and Lyrical on every push and PR to `jazzy` or `lyrical`, because the two branches are the same commit.
- GitHub only runs scheduled workflows on the default branch (`jazzy`). The weekly build runs from `jazzy`, and covers `lyrical` because the trees are the same.
- `build-rolling.yml` builds Rolling on every push and PR to `rolling`. It is a separate workflow so that a Rolling failure never turns the Jazzy and Lyrical build red. Its weekly run starts from `jazzy` and checks out the `rolling` branch, as linorobot2_hardware does.
- The Sim MCU test checks out the linorobot2_hardware branch with the same name as the release.
- Rolling failures never block Jazzy or Lyrical changes.

## Rolling

Rolling changes all the time and can break for reasons outside this repository, such as packages that are missing from the Rolling apt repository. Support is best effort: it is built and tested, but a working robot is not promised, and fixes depend on someone needing them.

Rolling CI is a build check. It builds the hardware install (the micro-ROS agent and sensor drivers, built from source) and every linorobot2 package against Rolling, which catches breaks such as rosidl changes early. It does not start Nav2:

- althack's Rolling images are still on Ubuntu 24.04, which no longer gets Rolling packages, so Rolling uses the `hardware-ros-base` image, built on the official `ros:rolling-ros-base` image (Ubuntu 26.04).
- Some run-time dependencies have no Rolling packages on Ubuntu 26.04 yet: Nav2, slam_toolbox and joy_linux. linorobot2 only needs them at run time, so the build skips their rosdep keys with `ROSDEP_SKIP_KEYS`. The current list is in `.github/workflows/build-rolling.yml`; remove each key once it is released for Rolling.

Rolling gets its own Nav2 parameter file only once its parameters differ from Lyrical's. Until then it uses Lyrical's file.

## Adding a new release

When a new ROS 2 release comes out:

1. Create its branch from `rolling`, and remove the Rolling-only workarounds that are no longer needed.
2. Copy any `rolling` release files to files named after the new release.
3. Add the release to the CI matrix and to the release lists in the docs.
4. Decide whether the oldest release is still supported. If it is not, stop updating its branch and remove its release files from the others.
