# Error log

Every error that stopped something, in one file on this computer, so it can be looked up later or sent with a report.

- **Viewer:** every error message is added, with what was being done and which map or recording was open.
  Help → Error log… lists them, newest first. **Export log…** saves CSV or HTML.
- **Command line:** the error that ends a command is added, with the command and the map or recording it was given.
  Mistakes in the command itself are not.

The file is `errors.csv` in `$XDG_STATE_HOME/lio-sam-offline`, or in `~/.local/state/lio-sam-offline`.
`LIO_SAM_ERROR_LOG` names another file. Its columns are `time_utc,where,about,message`; the last 2000 are kept.
Paths are cut to file names. Writing the log never stops anything, and nothing is sent anywhere.

Warnings are not errors: those of a run are in the [SLAM log](../slam-log/README.md).
