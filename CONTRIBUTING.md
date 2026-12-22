# Contributing

Changes land on `main` through a pull request. Keep the change small enough that someone else can review it, and make sure you can explain what it does.

The project is licensed under the GNU General Public License v3.0 or later. Contributions are made under that license.

## Setup

Install ROS 2 Jazzy on Ubuntu 24.04. From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths . --ignore-src -r -y --rosdistro jazzy
```

Build with `colcon build` and source `install/setup.bash`. The root README has the full command list.

## Branches

Branch from `main` using the commit type as the prefix:

```text
feat/waypoint-navigation
fix/ekf-localization
refactor/mission-manager
docs/contributing
```

Use lowercase words separated by hyphens. A pre-push hook in `.githooks/pre-push` checks the name. Enable it once per clone with `git config core.hooksPath .githooks`.

## Commits

This project uses [Conventional Commits](https://www.conventionalcommits.org/). The scope is optional. The subject is an imperative sentence, lowercase, with no trailing period. A `commit-msg` hook in `.githooks/commit-msg` checks each commit locally. Commitlint checks the latest commit on GitHub.

### Types

| Type | Use for |
|---|---|
| `feat` | A new capability |
| `fix` | A bug fix |
| `refactor` | A behavior-preserving restructure |
| `perf` | A performance change |
| `docs` | Documentation only |
| `test` | Tests only |
| `ci` | Continuous integration |
| `build` | Build system or dependencies |
| `chore` | Everything else that ships in the repo |
| `revert` | Reverting an earlier commit |

### Scopes

A scope is optional and names the part of the stack you changed, such as `nav` or `localization`.

```text
feat(nav): implement waypoint navigation
fix(localization): correct EKF covariance
```

## Pull requests

Open a pull request against `main`. Fill in the template.

- At least one approval.
- Review conversations resolved before merge.
- CI passes.
- The branch is deleted after it merges.

`main` does not accept direct pushes, force pushes, or deletion.

## What stays out of Git

`colcon` outputs (`build/`, `install/`, `log/`), Python virtual environments, and editor files are ignored. Do not commit them.
