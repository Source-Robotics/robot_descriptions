# Publishing a description release

This repository is the source for ten model distributions, two MoveIt
configuration distributions and one pip package made from the ten. Model changes and
generation tools belong here. Hardware repositories contain product guides,
previews and release links. Software consumers can pin this repository as a
submodule when they load models directly from a source checkout.

## Prepare and verify

Use the environment in `docs/maintenance/BUILDING.md`. Update the PAR6 URDF `package.xml` and
both PAR6 `sim2bot.robot.json` package versions together. The build propagates
that version to PAROL6, both standalone grippers and both MoveIt packages. Add notes at `docs/releases/vVERSION.md` and update the
changelog. Run:

```bash
python -I tools/build.py
python -I -m pytest tests -q -p no:cacheprovider
python -I tools/prepare_release.py --tag v2.13.0
```

Review the twelve model configurations using the dimensioned review sheets.
Commit the model source, generated packages, documentation and cached PDF.
`dist/` is ignored; release ZIPs are built from the committed package files.

## Publish

After the branch build passes, create an annotated tag for that exact commit:

```bash
git tag -a v2.13.0 -m "Source Robotics robot descriptions v2.13.0"
git push origin main
git push origin v2.13.0
```

The GitHub Actions workflow tests and builds that tag, checks every ZIP's
version against it, and publishes ten model ZIPs, two MoveIt ZIPs, the pip wheel, the review PDF, a source
manifest and SHA-256 checksums. Only the tag's release job has repository
write permission. Release publishing waits for the portable build, ROS display
tests and MoveIt planning/mock-execution tests on both Humble and Jazzy.
Existing releases are not overwritten.

## The pip package

`python -I tools/prepare_release.py` also writes
`dist/source_robotics_descriptions-VERSION-py3-none-any.whl`, the pip package
`source-robotics-descriptions`. [tools/build_wheel.py](../../tools/build_wheel.py)
makes it from the ten model ZIPs, so pip and a downloaded ZIP hold the same
bytes under the same version. It is listed in `release_manifest.json` and
`SHA256SUMS` and attached to the GitHub release, where a computer without
access to PyPI can take it from (`pip install FILE.whl`).

What is in it besides the model packages:

| Part | Source |
| --- | --- |
| The Python module `source_robotics_descriptions` | [tools/pip_support/source_robotics_descriptions/](../../tools/pip_support/source_robotics_descriptions/) |
| The page shown on PyPI | [tools/pip_support/README.md](../../tools/pip_support/README.md) |
| Name, summary, licenses, links | the constants at the top of `tools/build_wheel.py` |

The two MoveIt configurations are not in it. A new product needs its name in
`PRODUCTS` of the module; the build refuses ZIPs the module does not name.

### Uploading to PyPI

The workflow's `pypi` job uploads the release's wheel by PyPI trusted
publishing: PyPI accepts the upload because GitHub proves which repository and
workflow sent it, and no password or token is stored. The job runs only for a
`v*` tag, after the GitHub release, and only when it is switched on. Set up
once:

1. On pypi.org, in the account that will own the project, add a trusted
   publisher (a "pending" one before the first upload) with: project name
   `source-robotics-descriptions`, owner `Source-Robotics`, repository
   `robot_descriptions`, workflow `models.yml`, environment `pypi`.
2. In this repository's settings, create the environment `pypi`. Adding
   yourself as a required reviewer makes every upload wait for your approval;
   a deployment rule for tags `v*` keeps a branch from using it.
3. In this repository's settings, add the Actions variable `PYPI_PUBLISH` with
   the value `true`. Without it the job is skipped and nothing is uploaded.

All three are in place for this repository since 3.1.0: the `pypi` environment
waits for the maintainer's approval and accepts only tags `v*`. After a tag's
release job, approve the waiting `pypi` job in the workflow run; the package is
on PyPI a minute later.

A version on PyPI can never be replaced, only withdrawn ("yanked"): a mistake
is fixed by a new version. The package's name is permanent.

### A trial upload

TestPyPI (test.pypi.org) is a separate practice copy of PyPI with its own
accounts. Register the same trusted publisher there with the environment
`testpypi`, then start the workflow by hand on a branch (Actions, "Build and
release description packages", "Run workflow") with `testpypi` ticked. The
`testpypi` job uploads that branch's wheel. A version can be uploaded there
only once too. Install it for a look with:

```bash
pip install --index-url https://test.pypi.org/simple/ source-robotics-descriptions
```

## Update hardware-repository guides

Hardware repositories contain guide folders, without model copies or submodules:

| Product | Guide folder |
| --- | --- |
| PAR6 | `par6_description/` |
| PAROL6 | `parol6_description/` |
| MSG | `msg_description/` |
| SSG48 | `ssg48_description/` |
| RAFT | `raft_description/` |

Keep the canonical guide in `guides/` here. After publishing the model release,
export its guide and local previews to the corresponding hardware checkout:

```bash
python tools/export_hardware_guide.py --product par6 --revision CENTRAL_COMMIT --output /path/to/PAR6-Collaborative-Robot-Arm/par6_description
```

Use `parol6`, `msg`, `ssg48` or `raft` for the other products. `--revision` selects the
central commit/tag for documentation and model-file links. The tool exports
only README and preview images; it does not copy model packages. Review and
commit those documentation files in the hardware repository. Model ZIP links
remain direct downloads from the central release.

## Pin models in a software project

Use a submodule when a software application actually loads these model files
from its checkout. From that software repository:

```bash
git submodule add https://github.com/Source-Robotics/robot_descriptions.git external/robot_descriptions
git -C external/robot_descriptions checkout v2.13.0
git add .gitmodules external/robot_descriptions
git commit -m "Pin tested robot description models"
```

The application can select `external/robot_descriptions/mujoco/par6`,
`mujoco/parol6`, `mujoco/msg`, `mujoco/ssg48` or `mujoco/raft`, or the corresponding
`urdf/PRODUCT_description` package. Every path is relative to that submodule's
root. Clone these software consumers with `git clone --recurse-submodules URL`,
or initialize an existing clone with `git submodule update --init --recursive`.

Update deliberately by fetching tags inside the submodule, checking out the
new tested release and committing its pointer in the consuming software
repository. The hardware guide repositories do not need that dependency.
