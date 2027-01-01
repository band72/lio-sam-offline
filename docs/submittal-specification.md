# Specification for survey map submittals

**Version 0.1 (draft), 31 December 2026**

This says what to hand in so that a 3D survey map or point cloud can be checked for accuracy automatically, and how it is
judged. Anyone may follow it, with any maker's equipment and software. It may be copied and changed under this repository's
[license](../LICENSE).

It is not a standard of any Board or standards body. The accuracy figures follow the **ASPRS Positional Accuracy Standards for
Digital Geospatial Data, Edition 2, Version 2 (2024)** and the **NSSDA** (FGDC-STD-007.3-1998). The other rules are those of
the reference checker, `certifying-map`, in LIO-SAM Viewer. What your Board requires comes first.

**Must** marks a rule that the reference checker applies. **Should** marks advice that it does not enforce.

## 1. A submittal

A submittal **must** be one folder. It holds either of these:

| Kind | Holds | Who can make it |
|---|---|---|
| **Point cloud submittal** | One or more `.las` or `.laz` files | Anyone |
| **Map submittal** | A map folder saved by LIO-SAM Viewer (it has `GlobalMap.pcd`) | Users of that program |

If there is a map folder, the map is checked and any cloud beside it is not. Each submittal **should** have a folder of its own,
and a folder of such folders is checked one submittal at a time.

```
job-1234/
  control.csv              required: control and check points
  cloud.las                required (or a map folder)
  certifying-map.yaml      optional: targets, and what to measure
  approved-area.csv        optional: the part to certify
```

Files **must** be in the submittal folder or in folders at most four deep in it. Folders that start with a dot, folders called
`previous-version` and links to folders are not read.

## 2. What to hand in

The checker needs the first two. It reports which of the others are present, **by name only**: it does not open them to judge
them.

| | Item | Named |
|---|---|---|
| 1 | Control and check points | A `.csv`, see section 3. Put `control` or `check` in its name |
| 2 | Point cloud | `.las` or `.laz` |
| 3 | 3D edges and lines | A `.ply` with line segments (`element edge`) |
| 4 | Imagery | `.jpg`, `.jpeg`, `.png`, `.tif` or `.tiff` in a folder called `imagery` or `images` |
| 5 | Adjusted trajectory | A `.csv` with `trajectory` and `adjusted` in its name |
| 6 | Trajectory before adjustment | A `.csv` with `before` in its name |
| 7 | Survey report | `.pdf` or `.html` with `report` in its name |
| 8 | Audit trail | `audit-trail.csv`, in the map folder (map submittals) |
| 9 | Datum and metadata statement | A name that starts with `datum` or `metadata` (not `metadata.yaml`) |
| 10 | Certification | A name that starts with `certification` |

The datum and metadata statement **should** give the horizontal datum and projection, the vertical datum, the units, the survey
dates, the equipment with serial numbers and calibration, and how the control and check points were surveyed and by whom.

## 3. Control and check points

A comma-separated text file, with a decimal point, one point to a line, under a heading:

```
name,easting,northing,height,use
CP1,436481.214,3352160.402,12.337,control
CK1,436502.877,3352171.950,12.105,check
CK2,436519.030,3352190.118,,check
```

| Column | Rule |
|---|---|
| `name` | **Must** be unique in the file, and hold no comma, quote or line break |
| `easting` | x. **Must** come before northing: a heading that puts northing (or `y`) second is refused |
| `northing` | y |
| `height` | May be empty for a point with x and y only |
| `use` | `control`, `check`, `horizontal` or `vertical`, in lower case. **Empty or left out means control** |

- **Control** points were used to make or adjust the map. `horizontal` and `vertical` are control in x and y, or in height, only.
- **Check** points test it. Without points marked `check`, no accuracy is verified.
- Several files may be used. A name that is control in any of them is control, and differing coordinates are reported.
- A file that cannot be read is reported. In a point cloud submittal it also stops a pass.

## 4. Coordinates and heights

- The points **must** be in the **same coordinate system and height system** as the cloud or map. The checker converts
  neither, and cannot tell that they differ. A wrong height system can show only as a systematic error.
- Point cloud: the points are read in the horizontal unit of the first cloud, and their heights in the unit that a cloud
  states for heights, else in `height_unit`, else in the horizontal unit. If no unit of height is stated and x and y are not in
  meters, no pass is given.
- A cloud that states no coordinate system is read as meters, so a cloud in feet **must** state it.
- Longitude and latitude are refused. Use a projected system, such as UTM or a State Plane zone.
- Map submittal: the points are in the map's unit.
- LAS 1.0 to 1.4. LAZ only of point formats 0 to 3 and 6 to 8. Points of class 7 or 18 (noise) and withheld points are
  left out.

## 5. Check points

**Independence.** A check point **must not** have been used to make, adjust, place, level, localize or edit the map.

- Map submittal: the checker tests this against the map's history. A point surveyed within 5 cm of a control point is the same
  mark, whatever its name.
- Point cloud: **nothing in the file can show it.** The report says that independence was declared, not verified. The
  certification **should** state it.

**Number.** ASPRS asks for at least 30, and NSSDA for 20. Fewer than 30 is reported. **A pass needs at least 20 check points**
(inside the approved area, if there is one). With fewer the result is **not verified**, also where no target is given.

| Submittal | Of those 20 |
|---|---|
| Point cloud | All need a measured height. To judge x and y, 20 must be measured in x and y; else the result is height only |
| Map | All need a height if a vertical target is set, and x and y if a horizontal target is set |

**Placing.** Check points **should** be spread over the whole site, and surveyed at least twice as accurately as the map is
meant to be.

- Point cloud: they must not all lie within a third of both the width and the length of the cloud.
- Point cloud: check points within 1 m of each other count once, by the worst of them.
- For height, survey them on open, even ground, seen on three sides.
- For x and y, survey building corners or poles that the scan shows from the side, within 0.5 m.

## 6. Settings

`certifying-map.yaml`, in the submittal folder. The file and every line in it are optional.

```yaml
project: Elm Street
surveyor: J. Smith
target_horizontal_cm: 5       # accuracy class asked for (RMSE)
target_vertical_cm: 3
survey_horizontal_cm: 1       # accuracy of the check point survey (RMSE)
survey_vertical_cm: 1.5
# Point cloud submittals only:
corners_and_poles: all        # or [CK1, CK2]: points that are at a corner or pole
height_unit: us_survey_foot   # m, ft or us_survey_foot
```

Without targets the accuracy is measured and stated, and nothing is passed or failed. In a point cloud, x and y are measured
**only** at the points listed in `corners_and_poles`, and every listed check point must be found.

## 7. Certifying a part of a site

`approved-area.csv`, in the submittal folder itself, outlines the area to certify, in the units of the points:

```
x,y
436470,3352155
436530,3352155
436530,3352205
436470,3352205
```

There **must** be at least three corners and no crossing sides. Only check points inside count; those outside are listed with
their errors, and the result is stated as **certified only within the outline**. For a pass:

- at least 20 check points inside (with heights, and with x and y, for the targets set);
- they reach across at least a third of the outline's width **and** of its length;
- the scan reaches at least two thirds of the outline;
- the outline is not cut around bad points: no check point outside it, within 3 m of a side and within its overall span, may be
  off by more than twice a target.

An area file that cannot be used stops a pass. Whoever draws the outline chooses what is certified, so a reviewer **should**
confirm it is the area meant.

## 8. How it is measured

- **Height, point cloud:** a surface fitted to the points classed as ground (class 2) within 1 m, or else 2 m. Where the files
  class no ground near the point, to the lowest surface there. Where neither gives a sound surface, the point is unmeasured.
- **Several clouds** must agree within 5 cm at a point, or it is not measured.
- **x and y:** the building corner or pole within 0.5 m of the surveyed place.
- **Map submittal:** where the point is marked in the map, else the corner or pole within 0.5 m, which counts and is listed as
  found automatically. Else, for a point with a height on open ground (nothing rising from it within 0.5 m), the ground there,
  which tests the height only.

The figures, from the differences (map minus survey) at the independent check points:

| Figure | Is |
|---|---|
| RMSE<sub>H</sub>, RMSE<sub>V</sub> | Root mean square of the horizontal, and of the vertical differences |
| With the survey's error | √(RMSE² + survey²). This is compared with the target |
| ASPRS accuracy class | That, rounded up to a whole cm |
| NSSDA horizontal, 95% | 2.4477 × the mean of the RMSE of x and of y; 1.96 × RMSE<sub>H</sub> if one is under 0.6 of the other |
| NSSDA vertical, 95% | 1.96 × RMSE<sub>V</sub> |

No accuracy class is stated if a check point could not be measured, or if an error is over 3 times the RMSE, or over 6 times
that of the other points and over 1 cm. An error in one direction throughout is reported as systematic.

## 9. Results

| Result | Meaning |
|---|---|
| **Meets the target** | Every target is met, and nothing above stops a pass |
| **Does not meet the target** | A target is missed. This stands whatever else is wrong |
| **Measured; no target given** | The accuracy is stated |
| **Not verified** | It could not be shown: see the deficiencies in the report |
| **Failed** | The files could not be opened |

A result ending in **(height only)** states no horizontal class.

```
lio-sam-offline certifying-map job-1234 --out results
```

The results folder **must** be new or empty. Nothing in the submittal is changed. See
[Checking submittals automatically](guide/certifying-map.md) for the files that are written.

## 10. What a pass does not show

- That the check points were independent, for a point cloud.
- That the coordinate and height systems named are the right ones.
- That the map is accurate away from the check points, or complete.
- Anything about imagery, drawings, statements or certifications, which are not judged.
- That a licensed surveyor has accepted the work.
