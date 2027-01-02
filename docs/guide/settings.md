# Settings

[Guide](README.md) · Before: [Sensors](sensors.md) · Next: [The viewer](viewer.md)

In the viewer, choose a group from the **Settings** menu. It opens the settings on that page, in the
[map's units](georeference.md#units). The menu is always open, also before a bag is imported and while a run is going on.
Changes apply to the next **Run**, not to a map already made or being made. Point at a field for an explanation and its name in
the settings file.

- **OK** remembers the settings. The next **Import bag…** offers them first, as **Settings I last used**, above the lidar
  models, so they come back also after the viewer is closed.
- **Save as sensor model…** keeps them under a name of your own, such as "OS1-64 + 3DM-GX5-25". It is listed with the lidar
  models when importing, marked "(yours)", and `lio-sam-offline sensors` lists it for `--sensor` (as `mine/os1-64-3dm-gx5-25`).
  A name already used asks before it is replaced.
- During a run, the topics and the sensor cannot be changed: they need the bag read again.
- **Restore** goes back to the settings the bag was imported with.
- **Load…** and **Save as…** read and write a settings file, such as LIO-SAM's `params.yaml`.
- Your sensor models are in `~/.local/share/lio-sam-offline/sensors`, one `.yaml` each; the settings last used are
  `~/.local/state/lio-sam-offline/last-settings.yaml`. On Windows both are in `%LOCALAPPDATA%\lio-sam-offline`. Updates of the program never change them.
- A value that cannot work is named at the bottom, and **OK** stays off until it is fixed.

## Presets

**Preset**, at the top, fills in ten tuning values at once. Everything else stays as it is, including the lidar model, IMU noise and
IMU mounting. You can still change any value afterward; the list then shows **Your own values**. **Restore** goes back.

Measured on our campus recording (Velodyne, 4043 scans), against the values the sensor model starts with:

| Preset | Time | Map folder | Keyframes | Middle GPS error |
|---|---|---|---|---|
| None (sensor model) | 369 s | 53 MB | 585 | 0.319 m |
| Medium accuracy, fast | 364 s | 104 MB | 1135 | 0.318 m |
| Medium accuracy, slow | 468 s | 204 MB | 2226 | 0.304 m |
| Survey grade | 878 s | 519 MB | 3968 | 0.302 m |

**The names promise more than we measured.** The path was about equally accurate with all of them: 2 cm is too little to tell apart
with this GPS and one recording. What you get is a denser map. For survey accuracy, use [control points](control-points.md).
All four ran at the same time with 2 cores each, so compare the times with each other only.

| In the file | Survey grade | Medium, slow | Medium, fast |
|---|---|---|---|
| `surroundingkeyframeAddingDistThreshold` | 0.1 m | 0.2 m | 0.5 m |
| `surroundingkeyframeAddingAngleThreshold` | 0.05 rad | 0.05 rad | 0.1 rad |
| `odometrySurfLeafSize`, `mappingSurfLeafSize` | 0.2 m | 0.3 m | 0.3 m |
| `mappingCornerLeafSize` | 0.1 m | 0.15 m | 0.15 m |
| `mappingProcessInterval` | 0 s | 0 s | 0.1 s |
| `surroundingKeyframeSearchRadius` | 50 m | 50 m | 30 m |
| `historyKeyframeSearchRadius` | 15 m | 15 m | 10 m |
| `historyKeyframeSearchNum` | 25 | 25 | 15 |
| `lidarMaxRange` | 1000 m | 50 m | 50 m |

The two medium presets drop points beyond 50 m. The range is never set beyond that of the imported sensor.

## What to change first

| To… | Change |
|---|---|
| Map indoors or in narrow places | Halve the three spacings: 0.2 for surfaces, 0.1 for edges. Lower **Nearest point** to 0.5 |
| Get a denser map | Lower **New keyframe every** to 0.5 m. Slower, and larger files |
| Go faster | Raise **New keyframe every**, or set **Least time between scans** to 0.15 |
| Remove yourself or the vehicle | Raise **Nearest point** until it is gone |
| Stop wrong corrections where places look alike | Lower **Search within**, or turn off **Correct drift where the path returns** |
| Join the end to the start when the program does not | Turn on **Force closure: the recording ends where it started**. See [below](#forcing-the-closure) |
| Fix a map that breaks apart in fast turns | Check the [IMU mounting](sensors.md#how-the-imu-is-mounted), then raise the IMU noise values |

## All settings

### Mapping
| In the file | Default | Meaning |
|---|---|---|
| `surroundingkeyframeAddingDistThreshold` | 1.0 m | Add a keyframe after moving this far |
| `surroundingkeyframeAddingAngleThreshold` | 0.2 rad | … or turning this much |
| `odometrySurfLeafSize` | 0.4 m | Thin each scan's surface points to this |
| `mappingCornerLeafSize` | 0.2 m | Thin edge points to this for matching |
| `mappingSurfLeafSize` | 0.4 m | Thin surface points to this for matching |
| `surroundingKeyframeSearchRadius` | 50 m | Match against keyframes this near |
| `surroundingKeyframeDensity` | 2.0 m | Thin those keyframes to this |
| `mappingProcessInterval` | 0.15 s | Shortest time between scans used; 0 uses all. The sensor models use 0 |
| `numberOfCores` | 4 | Processor cores. The map is the same for any number |

### Units
| In the file | Default | Meaning |
|---|---|---|
| `units` | system | Units of the results: `system`, `meters` or `us-survey-feet`. See [Units](georeference.md#units). All settings here stay in meters |

### Loop closure
| In the file | Default | Meaning |
|---|---|---|
| `loopClosureEnableFlag` | true | Correct drift where the path returns |
| `historyKeyframeSearchRadius` | 15 m | How far off the path may be and still be recognized |
| `historyKeyframeSearchTimeDiff` | 30 s | Only places seen at least this long ago |
| `historyKeyframeSearchNum` | 25 | Keyframes on each side to compare with |
| `historyKeyframeFitnessScore` | 0.3 m² | Largest mismatch accepted |
| `loopClosureFrequency` | 1.0 | Searches per second of recording |
| `loopClosureForce` | false | The recording ends where it started: join the two |
| `misclosureDistribute` | false | Spread `misclosure` along the path. Not together with `loopClosureForce` |
| `misclosure` | 0, 0, 0 m | The amount to spread: where the end was mapped minus where it should be, as x, y, z |

#### Spreading the misclosure
If a recording ends where it started, the end of the path should come out on the start. The distance it misses by is the
**misclosure**. Every run that reads the whole recording measures it, by matching the last scans to the first:

> Misclosure 0.320 m (1:1700).

1:1700 means 1 m of error in 1700 m of path. To take the error out:

1. **Run**, and read the misclosure in the message or at the left under **Map**.
2. Open **Settings → Loop closure…**. Turn on **Spread the misclosure along the path**. That fills in the misclosure of
   this map; change the amount afterward if you want another.
3. **Run** again. The end moves by the whole amount, and every earlier place by its share of the distance traveled: half way
   along, half of it. The start stays. The message and the [survey report](report.md) say how much was spread and how much is left.

Good to know:
- A few centimeters may be the error of the scan match itself. Below 5 cm the program does not suggest spreading.
- "The loop is closed. The recording ended 7.72 m from its start" means that there is nothing to correct: the scanner really stopped that
  far away. For a closed outline in a drawing, use [**Close it**](trajectory.md#formats) when you export the path.
- Turning on spreading turns off **Force closure**, and the other way round.
- Only positions are corrected, not headings. If walls are still doubled near the start, use **Force closure** below, which also turns the path.
- Normal loop closure comes first, so the amount is only what that left over. For the raw drift, turn off **Correct drift where the path returns**.
- The amount belongs to one recording and one set of settings. If you change other settings, turn spreading off, **Run** to measure again,
  and turn it on again.
- "The end does not look like the start" means it was not measured. Turning on spreading then fills in the distance between the two,
  which is right only if you stopped exactly on the starting point.
- **Use the misclosure of this map** fills the amount in again, for example after another run while spreading was on.
- Stopping early measures and spreads nothing.

#### Forcing the closure
Normally a loop is closed only where the scans clearly match. If you know that you finished where you began, turn on
**Force closure: the recording ends where it started**, then map the recording again. It works even with **Correct drift where the
path returns** turned off. When the mapping ends, the program says what it did:

| Message | Meaning |
|---|---|
| already matched to the start | Nothing was left to do |
| the scans match clearly | As good as a normal closure |
| on a weak match | The scans matched only in part. Look for doubled walls near the start |
| by position only | The scans did not match, so the last position was put exactly on the first. Any real distance between them becomes an error |
| too short | The recording is shorter than `historyKeyframeSearchTimeDiff` |

It also says how far the end moved. **Use it only if you really came back to the start.** Otherwise it bends the whole map
to fit something that is not true. Stopping the mapping early never forces a closure.

### Lidar
| In the file | Default | Meaning |
|---|---|---|
| `sensor` | required | `velodyne`, `ouster` or `livox` |
| `pointCloudTopic` | `points` | Lidar topic |
| `N_SCAN` | 64 | Rings, or lines for Livox |
| `Horizon_SCAN` | 512 | Points per ring. Livox: the most points per line in one scan |
| `downsampleRate` | 1 | Use every n-th ring |
| `lidarMinRange`, `lidarMaxRange` | 5.5, 1000 m | Drop points nearer or farther. The sensor models use 0.5 or 1.0 for the nearest |
| `edgeThreshold`, `surfThreshold` | 1.0, 0.1 | How rough an edge is, and how smooth a surface |
| `edgeFeatureMinValidNum`, `surfFeatureMinValidNum` | 10, 100 | A scan with fewer is not matched |

### IMU
| In the file | Default | Meaning |
|---|---|---|
| `imuTopic` | `imu/data` | IMU topic |
| `imuHasOrientation` | true | False for IMUs that do not measure it |
| `imuAccelerationInG` | false | True for the IMUs in Livox scanners |
| `imuAccNoise`, `imuGyrNoise` | 0.0009, 0.00016 | Noise, from the data sheet or a calibration |
| `imuAccBiasN`, `imuGyrBiasN` | 0.0005, 0.00007 | How fast the zero point drifts |
| `imuGravity` | 9.80511 m/s² | Local gravity |
| `imuRPYWeight` | 0.01 | Trust in the IMU's roll and pitch, 0 to 1 |
| `useImuHeadingInitialization` | false | Start with the IMU's heading; needs a compass |
| `extrinsicTrans`, `extrinsicRot`, `extrinsicRPY` | none | [How the IMU is mounted](sensors.md#how-the-imu-is-mounted) |

### Limits
| In the file | Default | Meaning |
|---|---|---|
| `z_tollerance` | 1000 m | Keep the path within this height; 1000 is no limit |
| `rotation_tollerance` | 1000 rad | Keep roll and pitch within this; 1000 is no limit |

The two misspelled names are LIO-SAM's own, kept so that its files still work.

## Vehicle box
`selfBox: [xmin, xmax, ymin, ymax, zmin, zmax]`, in meters as the lidar sees it, drops the returns from your own vehicle while
mapping. In Settings: **Box around the vehicle**, on the Lidar tab. All 0, the default, drops none. Maps already made can be
[cleaned](viewer.md#clean-map).

## GPS while mapping
Holds the path to the recording's GPS fixes (`NavSatFix`), which limits drift. It is no more accurate than the GPS. Off unless
you turn it on, on the GPS tab of Settings.

| In the file | Default | Meaning |
|---|---|---|
| `gpsFactors` | `false` | Use the GPS |
| `gpsFixTopic` | empty | The fix topic; empty takes any |
| `gpsCovThreshold` | 2.0 m² | A fix less certain than this is left out |
| `gpsSampleDistance` | 5.0 m | One fix is used every so many meters |
| `useGpsElevation` | `false` | Hold heights to the GPS too |
| `gpsAntenna` | `[0, 0, 0]` | The antenna, in the lidar's frame, meters |

The map keeps its own frame: [georeference](georeference.md) it afterward as before.

## Your own settings file
Start from a model and change what you need:

```bash
lio-sam-offline settings velodyne/vlp16 --out my.yaml
lio-sam-offline process survey.mcap --config my.yaml --out maps/run1
```

Files from LIO-SAM-V2 (`params*.yaml`) work as they are. Unknown names are reported, not silently ignored. Some of those files
set `surroundingkeyframeAddingDistThreshold: 0.1`. Use `1.0`: on our test recording it was as accurate, about twice as fast,
and made a map seven times smaller.
