# Trajectory errors at surveyed points: design

**Purpose:** show how far the scans are from the surveyed points, and where along the path that happens, so that a client or the
surveyor knows which parts of the path to trust. The survey report lists each point's error already, but as the average of all
passes and without saying when, where along the path, or from how far away the point was scanned.

**What it does**
- A section **Trajectory errors at surveyed points** in the survey report. One line for each pass by a point: time, distance along the
  path, range, the error in east, north and height, and the same error ahead and to the left of the direction of travel.
- The same errors before Adjust, which are those of the path itself: Adjust pulls the map onto the control points.
- A graph of the errors along the path, the typical and largest errors, and a remark where the error keeps growing.
- The table as CSV, from the viewer and the command line.
- If the reference trajectory came in another coordinate system, the report names that system.

**Rules**
- Errors are map minus survey, as everywhere in the report, in the map's coordinate system and units.
- "Before" exists only for maps that Adjust changed. It is with the map only turned and shifted into place.
- A point without a surveyed height has no height error.
- The errors include how exactly each point was picked in the map. The report says so.
- Nothing is shown for a map without survey coordinates; the report already says that its accuracy cannot be stated.
- A growing error is only reported over at least four points in a row, as three can easily be chance.

**Approaches considered**
- **Extend the survey report (chosen):** all statements about accuracy stay in one document.
- **A second report:** two documents about the same errors, which can then disagree.

**Not included:** finding surveyed points in the scans automatically, and comparing with another scan.
