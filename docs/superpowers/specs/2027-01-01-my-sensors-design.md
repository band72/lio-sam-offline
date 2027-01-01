# My sensors: keep the sensor settings for next time

## Why
Importing set the settings from a lidar model every time, so a rig's own IMU mounting and topics were lost unless saved to a
file and chosen again at each import.

## What the user gets (both, as chosen)
- **Save as sensor model…** in Settings: a name of one's own, listed with the lidar models at import ("(yours)"), and
  `--sensor mine/NAME` on the command line. Kept in `~/.local/share/lio-sam-offline/sensors`; a name already used asks first.
- **OK** in Settings remembers the settings; the next import offers **Settings I last used (make, IMU axes)** first, picked by
  default, with the models below it. Kept in `~/.local/state/lio-sam-offline/last-settings.yaml`.

## Approaches
- Save as a sensor model: for a rig used again and again.
- Remember the last settings: no step to forget; shown as a choice so it never carries over unseen.
- Keep only Save to a file: what there was.
The user chose both.

## Builder's calls
- Library code in `plugins/my-sensors`; `presetConfig` and `lio-sam-offline sensors` include one's own models.
- Environment variables `LIO_SAM_SENSORS` and `LIO_SAM_LAST_SETTINGS` for tests.
