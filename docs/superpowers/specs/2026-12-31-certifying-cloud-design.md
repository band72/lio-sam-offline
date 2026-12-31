# Certifying any vendor's LAS or LAZ

## Intent
A reviewing board can check any submitter's map, not only maps made by this program. It is cheap: automatic, no paid software, no
point picking.

## Approaches
- **A. Height from the ground around each surveyed point, horizontal where a corner or pole is there.** Works for aerial and ground
  scans; open-ground points give height only. **Chosen by the user.**
- B. Corners and poles only: little new work, but aerial deliveries mostly cannot be checked.
- C. The reviewer clicks each point: any target, but not automatic, and the reviewer's eye affects the result.

## Design
- A plugin, `plugins/certifying-cloud/`. certifying-map calls it for a submittal that has a `.las` or `.laz` and no map folder. A
  map folder takes priority. All LAS and LAZ files of the submittal are searched together. Nothing is changed.
- All points of the files within 6.5 m of a surveyed point are read, at full density; noise and withheld points are left out.
- **Height:** a plane through the ground points within 1 m (else 2 m) of the point: class 2 where the file has it there, else the
  lowest surface. At least 5 points on three sides of it, else no height. The lowest points are
  below the ground by the scanner's noise, so it is fitted again through all near that level, leaving out where something rises.
- **Horizontal:** the building corner or pole within 0.5 m, if there is one.
- The CSV's coordinates are read in the file's own units, horizontal and vertical, also feet the program does not show.
- A control point listed as a check point too is control. Check points that could not be measured leave the result not verified.
- **Result.** Horizontal passes only with at least 20 horizontal check points (NSSDA's minimum; a call made while writing this);
  below that the result says "height only" and states no horizontal class. A measured miss counts however few points.
- The report and summary say: "Independence of the check points is declared by the submitter, not verified."
- A file in longitude and latitude, or that cannot be read, fails with the reason. One that states no units says so.
- Not in it: intensity targets, vegetated accuracy, DXF, checking a submitted LAS against a map folder, edges-and-lines from a LAS.

## Left to the builder
How points are streamed and held.
