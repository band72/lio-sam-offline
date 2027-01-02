# Error log

Every error that stopped something, in one file on this computer, so it can be looked up later or sent with a report.

- **Viewer:** every error message is added, with what was being done and the file it was reading or writing (else the map or recording that was open).
  Help → Error log… lists them, newest first. **Export log…** saves CSV or HTML.
- **Command line:** the error that ends a command is added, with the command and the map or recording it was given.
  Mistakes in the command itself are not.

The file is `errors.csv` in `$XDG_STATE_HOME/lio-sam-offline`, or in `~/.local/state/lio-sam-offline`;
on Windows in `%LOCALAPPDATA%\lio-sam-offline`.
`LIO_SAM_ERROR_LOG` names another file. Its columns are `time_utc,where,about,message`; the last 2000 are kept.
Paths are cut to file names, in the message too. A folder is cut only if it is on this computer, so a topic such as
`/imu/data` stays as it is. Writing the log never stops anything, and nothing is sent anywhere.

Warnings are not errors: those of a run are in the [SLAM log](../slam-log/README.md).
