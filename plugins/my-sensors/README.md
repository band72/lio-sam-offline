# My sensors

Settings kept for next time, in two ways:

- **Save as sensor model…** in the viewer's settings keeps them under a name of your own. It is listed with the lidar models
  when importing, marked "(yours)", and on the command line `lio-sam-offline sensors` lists it and `--sensor mine/NAME` uses it.
- **OK** in the settings remembers them. The next **Import bag…** offers them first, as **Settings I last used**.

| File | Purpose |
|---|---|
| [my_sensors](my_sensors.hpp) | Where they are kept, saving and listing the models, remembering the settings last used |

- Models: one `.yaml` each in `$XDG_DATA_HOME/lio-sam-offline/sensors`, or `~/.local/share/lio-sam-offline/sensors`; the first
  line is the name. `LIO_SAM_SENSORS` names another folder. The file name is the name in lower case with dashes: "OS1-64 +
  3DM-GX5-25" is `os1-64-3dm-gx5-25.yaml`, so names that differ only in case or punctuation are the same model.
- Settings last used: `$XDG_STATE_HOME/lio-sam-offline/last-settings.yaml`, or `~/.local/state/…`. `LIO_SAM_LAST_SETTINGS`
  names another file. Not being able to write it stops nothing; a damaged file is as if there were none.
- On Windows both are in `%LOCALAPPDATA%\lio-sam-offline`.
- Both are written whole or not at all. Updates of the program never change them.

How to use it: [docs/guide/settings.md](../../docs/guide/settings.md).
Tests: `MySensors*` in [tests/test_my_sensors.cpp](../../tests/test_my_sensors.cpp) and `savesMySensorAndTheSettingsLastUsed`
in the viewer's tests.
