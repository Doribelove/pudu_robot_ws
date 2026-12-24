# Humble source checks

The workflow uses disposable Ubuntu 22.04 runners. The dependency installer uses the official Humble rosdep rules. It is restricted to those runners.

With Humble and the declared dependencies already installed, run `bash release/ci/build-and-test.sh` from this branch. The tests use synthetic maps. The results in `ARCHITECTURE_VALIDATION.json` apply only to the historical commits named there.
