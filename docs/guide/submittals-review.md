# How a submittal is checked

Page 3 of 4 of [Submittals for Board review](submittals.md).

## Steps for the reviewer

1. Confirm that all items are there and that the certification is signed.
2. Confirm that every file uses the same coordinate system, units, height datum and offset.
3. Confirm that the check points were surveyed independently and never used to adjust or edit the map.
4. Look at their number and spread. ASPRS asks for at least 30; with fewer it requires other wording for the result.
5. Confirm that control and check points are about twice as accurate as the map is meant to be.
6. Work out the check point errors again from the CSV and compare them with the report.
7. Plot the trajectory: look for gaps, jumps and long stretches without control.
8. Read the audit trail: every edit by hand, and its reason.
9. Lay the lines and the imagery over the point cloud, and check distances and heights here and there.
10. Verify the file fingerprints (Tools → Check sealed files).

Steps 4 and 5 follow the [ASPRS Positional Accuracy Standards, Edition 2, Version 1.0
(2023)](https://www.aagsmo.org/wp-content/uploads/2023/03/ASPRS_PosAcc_Edition2_MainBody.pdf). The [automatic check](certifying-map.md)
uses the later Version 2 (2024): confirm the figures against the one your Board uses.

## What the program cannot yet supply

| Missing | Until then |
|---|---|
| 3D edges and lines other than walls, corners and poles | Draw them in other software |
| Imagery | Use the camera's software |
| Writing LAZ | Compress the LAS with other software |
| Recording or converting the vertical datum | State it in the metadata |
| Classified points | Classify in other software |

## For the Board to decide

- Which standard applies, and which accuracy class for each use of a map.
- Whether imagery and drawn lines are required for every map.
- Whether DXF is accepted or required as well as PLY. PLY does not reliably carry layers or a coordinate system.
- Whether LAS is enough, or LAZ with classified points is required.

Next: [Checking a folder of submittals automatically](certifying-map.md)
