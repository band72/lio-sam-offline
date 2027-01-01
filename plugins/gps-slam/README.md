# GPS inside SLAM

Holds the path to the recorded GPS (`sensor_msgs/NavSatFix`) in the same factor graph as the scan matching and loop closures.
Off unless the params file says `gpsFactors: true`.

| Setting | Default | Meaning |
|---|---|---|
| `gpsFactors` | `false` | Use the GPS |
| `gpsFixTopic` | empty | The NavSatFix topic; empty takes any |
| `gpsCovThreshold` | `2.0` | A fix with a larger variance east or north (m²) is left out |
| `gpsSampleDistance` | `5.0` | One fix is used every so many metres |
| `useGpsElevation` | `false` | Hold heights to the GPS too |
| `gpsAntenna` | `[0, 0, 0]` | The antenna, in the lidar's frame, metres |

After the last scan the fixes are turned and shifted onto the path, so the map keeps its own frame and the GPS bends the path
within it. Georeference the map afterwards, as before. A fix that jumps away from its neighbours is left out. Where the path
still stays far from the GPS, the SLAM warnings say so.

`gpsTopic` of a ROS params file names a `nav_msgs/Odometry` topic made by `navsat_transform`, and is not used.
