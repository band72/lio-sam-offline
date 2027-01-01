# Merge two drives

```
lio-sam-offline merge FIRST SECOND --out FOLDER
```

The second map is placed by two or more landmarks named the same in both, or by the survey coordinates of both, and then fitted
to the first where their scans overlap. It is turned and shifted as a whole, not bent, so each map's own drift remains:
adjust the merged map to control afterwards. The command prints how far the second map's points lie from the nearest of the first's where
they overlap; that includes the spacing of the points themselves.

The merged map has no SLAM log or misclosure: those belong to one run.
