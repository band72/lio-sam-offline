# tests/

Regression tests comparing results with LIO-SAM-V2 on the sample bags, plus per-stage unit tests.

Unit tests cover every part of the library. [baseline/](baseline/) holds LIO-SAM-V2's results and comparison tools; see [../TODO.md](../TODO.md).

[CI](../.github/workflows/ci.yml) builds everything, runs the unit and viewer tests, and checks formatting on every pull
request. To format your changes: `git ls-files '*.cpp' '*.hpp' | xargs clang-format-18 -i`.

## Independent check of the adjustment
`python3 tests/independent/check_adjustment.py MAP_FOLDER` solves **Adjust map** again without this program or GTSAM, and compares the
path. It needs NumPy and a map whose last step was **Adjust map**. The mathematics: [methodology](../docs/guide/methodology.md).
Run it after changing `src/adjustment.cpp`.

## Independent check of the audit trail
`python3 tests/independent/check_audit.py MAP_FOLDER` checks the chain of hashes and the files of the map. It needs only Python.

## Campus regression check
CI does not have the campus bag (1.7 GB), so run this before merging anything that can affect the map:

```bash
python3 -m venv ~/lio-sam-checks && . ~/lio-sam-checks/bin/activate   # activate it in each new terminal
pip install numpy pyproj rosbags                                       # once
cmake -S . -B build -DLIO_SAM_CAMPUS_BAG=BAG_FOLDER && cmake --build build -j4
ctest --test-dir build -R campus --output-on-failure                   # about 5 minutes
```

It fails if the median GPS error reaches 0.35 m, or if the path differs from `baseline/accepted.csv`. If you meant to change
the path, store the new one with `tests/baseline/check_campus.py BAG_FOLDER --accept` and commit it.
