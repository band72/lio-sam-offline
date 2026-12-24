# Install

[Guide](README.md) · Next: [Quick start](quick-start.md)

You need Ubuntu 24.04 (x86_64). ROS is not needed.

## 1. Install the libraries

```bash
sudo apt install build-essential cmake git libgtsam-dev libpcl-dev libopencv-dev libeigen3-dev \
                 libyaml-cpp-dev liblz4-dev libzstd-dev libsqlite3-dev libbz2-dev libgtest-dev pkg-config \
                 libproj-dev libmetis-dev libtbb-dev libsuitesparse-dev \
                 qtbase5-dev libvtk9-qt-dev
```

The last line is for the viewer. Leave it out if you only want the command line.

Ubuntu's GTSAM package refers to a test library, `libCppUnitLite.a`, that it does not include, and CMake then refuses to use
GTSAM. This creates an empty one if it is missing:

```bash
[ -e /usr/lib/x86_64-linux-gnu/libCppUnitLite.a ] || sudo ar rcs /usr/lib/x86_64-linux-gnu/libCppUnitLite.a
```

## 2. Get the source

```bash
git clone https://github.com/band72/lio-sam-offline.git
cd lio-sam-offline
```

## 3. Install for yourself, with a desktop icon

```bash
./install-local.sh
```

This needs no root. It installs:

| What | Where |
|---|---|
| The programs `lio-sam-viewer` and `lio-sam-offline` | `~/.local/bin` |
| **LIO-SAM Viewer** in the application menu | `~/.local/share/applications` |
| An icon on the desktop | your desktop folder |

- **Update:** `git pull`, then run it again.
- **Remove:** `./install-local.sh --uninstall`. Your maps are not touched.
- The build uses four processor cores. With little memory, use fewer: `JOBS=2 ./install-local.sh`.
- If the terminal cannot find `lio-sam-offline`, log out and in again: Ubuntu adds `~/.local/bin` to the path at login.

## Or build without installing

```bash
cmake -S . -B build && cmake --build build -j4
build/plugins/viewer/lio-sam-viewer      # the viewer
build/lio-sam-offline                    # the command line
```

The first build downloads the MCAP library, so it needs the internet. The viewer is left out if Qt or VTK is missing, or with
`-DLIO_SAM_BUILD_VIEWER=OFF`.
