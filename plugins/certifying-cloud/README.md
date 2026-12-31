# Certifying cloud

Checks a submittal that has no map folder: any maker's LAS or LAZ, with a CSV of surveyed points. Used by
[certifying-map](../certifying-map/). How to use it: [docs/guide/certifying-map.md](../../docs/guide/certifying-map.md).

| File | Purpose |
|---|---|
| [cloud](cloud.hpp) | `measureCloud()`: the ground height and any corner or pole at each surveyed point, at full density. No Qt |
