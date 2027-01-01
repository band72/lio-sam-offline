# Localize a LAS or LAZ file (step 1: command line)

**Intent:** give a finished point cloud from any maker the coordinates it must have, without losing points or their attributes.

**Approaches considered:** (A) rewrite the file record by record, keeping every byte but X, Y and Z: chosen. (B) import as a map
and use Localize: points are thinned and attributes lost. (C) report the transform only: the user must apply it elsewhere.

**Design**
- `lio-sam-offline localize-las IN.las|.laz --control TARGETS.csv --source NOW.csv --out OUT.las [--scale yes] [--epsg CODE]`
- The Localize solver: turn about the vertical, shift, optional horizontal scale. Never tilts.
- Both CSV files are in the IN file's own units. Points are matched by name.
- Every record is kept, noise and withheld too. The header's offset and bounds follow. LAZ comes out as LAS.
- The coordinate system record is kept, unless the points move more than 100 m (it is removed) or `--epsg` names one.
- `OUT.txt` beside the file: parameters, residuals, warnings, and the SHA-256 of both files.

**Not in this step:** picking points in the viewer; writing LAZ; longitude and latitude files.
