# Viewing LAS and LAZ files

## Why
A finished model in LAS or LAZ needs to be looked at and measured, not processed. The program writes LAS but opens neither.

## What
- File → LAS or LAZ file…, and a `.las`/`.laz` path opened by name. LAS 1.2 to 1.4, point formats 0 to 10 for LAS; what laz-perf
  reads for LAZ (0 to 3 and 6 to 8).
- Viewing only: Top, Side, Perspective, the height slice, colour by height, intensity, class or the file's own colour (each only
  if the file has it), and Measure in 2D and 3D. No adjusting, landmarks, path editing, saving or exporting.
- At most 20 million points are drawn: every k-th of the file, and the window says "1 in k of N". Noise (classes 7 and 18) and
  withheld points are left out and counted. The file is not changed.
- Units from the file's coordinate system (WKT, else GeoTIFF keys): metres or US survey feet, shown as in the file. Other units
  are shown in metres, and it says so. None stated: metres, and it says so. Longitude and latitude: refused, saying why.
- LAZ is read with laz-perf 3.4.0, downloaded at build time (as mcap is), so nothing needs installing.

## Not in it
Writing LAZ, processing or checking a LAS map, showing more than one file at once, reading a submitted LAS in certifying-map.

## Approaches
laz-perf built in (chosen: nothing to install) or Ubuntu's liblaszip (needs sudo, and another package to ship).
