# Sensors

Everything that differs between makes of lidar: one folder per make, with its reader and one settings file per model.

| Folder | Models | State |
|---|---|---|
| [velodyne/](velodyne/) | VLP-16, VLP-32C, HDL-32E, VLS-128 | VLP-16 checked on a real recording; the others are settings only |
| [ouster/](ouster/) | 32, 64 and 128 channels; 64 also indoors or with an external IMU | Tested with made-up data only |
| [livox/](livox/) | Mid-360, Avia, HAP | Tested with made-up data only |
| [riegl/](riegl/) | none | Proprietary, and will not be supported; its README says why |

How to choose and adjust a model: [docs/guide/sensors.md](../../docs/guide/sensors.md).

## Adding a model
Copy the closest `.yaml` in the make's folder and change it. The first line is the name people see. Build again: the
files are compiled into the programs, and `lio-sam-offline sensors` lists the new one. A test checks that every file loads.

## Adding a make
1. Add it to `SensorType` in [messages.hpp](../../src/include/lio_sam_offline/messages.hpp) and to `sensor` in
   [config.cpp](../../src/config.cpp).
2. Add a folder with a `.cpp` that fills in a `Sensor` ([sensors.hpp](sensors.hpp)): what its driver calls the ring and
   time fields, or a function that reads its own message type.
3. List it in `allSensors()` in [sensors.cpp](sensors.cpp), and add the `.cpp` to [CMakeLists.txt](../../CMakeLists.txt).
4. Add tests to [test_sensors.cpp](../../tests/test_sensors.cpp).
