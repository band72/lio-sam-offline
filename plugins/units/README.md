# Units

A map is in one unit, decided by where its data came from:

| What was brought in | The map is in |
|---|---|
| A LAS or LAZ file | the file's own unit |
| Survey control | the unit stated for the control file |
| A coordinate system, without control | that system's unit |
| Only a rosbag | meters |

Nothing converts a map from one unit to the other on request. Inside the program, in map folders and in settings files
everything stays in meters: convert with `unitOf()` only where lengths are shown, typed, read or written.
