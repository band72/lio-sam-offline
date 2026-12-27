# Install

[Guide](README.md) · Next: [Quick start](quick-start.md)

| Your computer | Version | Go to |
|---|---|---|
| Ubuntu 24.04 | [lio-sam-offline](https://github.com/band72/lio-sam-offline), the Linux version | [Linux](#linux-ubuntu-2404) |
| Windows 10 or 11 | [lio-sam-win](https://github.com/band72/lio-sam-win), the Windows version | [Windows](#windows-10-and-11) |

Both have the same two programs: **LIO-SAM Viewer** and the command line `lio-sam-offline`. Neither needs ROS.

## Linux (Ubuntu 24.04)
You need Ubuntu 24.04 (x86_64).

### 1. Install the libraries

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

### 2. Get the source

```bash
git clone https://github.com/band72/lio-sam-offline.git
cd lio-sam-offline
```

### 3. Install for yourself, with a desktop icon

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

### Or build without installing

```bash
cmake -S . -B build && cmake --build build -j4
build/plugins/viewer/lio-sam-viewer      # the viewer
build/lio-sam-offline                    # the command line
```

The first build downloads the MCAP library, so it needs the internet. The viewer is left out if Qt or VTK is missing, or with
`-DLIO_SAM_BUILD_VIEWER=OFF`.

## Windows 10 and 11
You need 64-bit Windows and a processor with AVX2 (Intel since 2013, AMD since 2015). 16 GB of memory is recommended for long
recordings. Administrator rights are not needed.

### 1. Download
Open the [latest release](https://github.com/band72/lio-sam-win/releases/latest) and download `lio-sam-win-….zip`, under **Assets**. It
has everything in it: there is nothing else to install.

### 2. Use it without installing
1. Right-click the zip and choose **Extract All…** Do not start the program from inside the zip.
2. Open the new folder and double-click **LIO-SAM Viewer.cmd**.

You may move or rename the folder, but keep the files in it together. For the command line, open a terminal in the folder and type
`.\lio-sam-offline.cmd` where this guide says `lio-sam-offline`.

### 3. Or install it for yourself
This puts **LIO-SAM Viewer** in the Start menu and on the desktop, and lets you type `lio-sam-offline` in any terminal.

1. Download [install-local.ps1](https://github.com/band72/lio-sam-win/blob/main/installer/install-local.ps1) into the same folder as the zip,
   with the download button at the top right of the file.
2. Open that folder in File Explorer, click the address bar, type `powershell` and press Enter.
3. Type this, with the name of your zip. The Tab key completes the name once you have typed its beginning:

   ```powershell
   powershell -ExecutionPolicy Bypass -File .\install-local.ps1 -Zip .\lio-sam-win-VERSION-x64.zip
   ```

It installs into `%LOCALAPPDATA%\Programs\LIO-SAM`. Terminals that were open already do not know the new command: open a new one.

- **Update:** close the viewer, then do the same with the new zip. It replaces the old version.
- **Remove:** in Windows' **Settings**, under **Apps**, find **LIO-SAM (lio-sam-win)** and uninstall it. Your maps are not touched. If you only
  extracted the zip, delete the folder.

### If Windows stops it

| What you see | What to do |
|---|---|
| "Windows protected your PC" | The program is not signed yet, so Windows does not know who made it. If you downloaded it from the release page above, click **More info**, then **Run anyway** |
| You want to be sure that the download is complete and unchanged | Type `Get-FileHash` and the name of the zip in PowerShell, and compare the result with the SHA-256 on the release page |
| It closes at once, or says that it needs AVX2 | The processor is too old for this version |
| "LIO-SAM is running" while installing | Save your map, close the viewer, and install again |
| Files with very long paths cannot be opened | Use a shorter path, such as `C:\maps`. An administrator can also turn on long paths in Windows |

To build it from its source, see [lio-sam-win](https://github.com/band72/lio-sam-win#build-it).
