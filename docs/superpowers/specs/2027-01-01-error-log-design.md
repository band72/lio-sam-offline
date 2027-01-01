# One error log for the whole program

## Intent
Every error that the viewer or the command line reports is kept, so that a surveyor can see later what went wrong, when, and
doing what, and hand that on. Today an error is shown once, in the status bar or a box, or printed after `error:`, and is gone.

## Approaches
- **A. One error log for the program (chosen by the user).** Every error from the viewer and every command is appended to one
  file kept by the program. Covers failed runs, which have no map folder, and everything else.
- B. Run errors in the SLAM log of the run. Only runs, and a failed run would have to keep a partial map.

## Design
- New plugin `plugins/error-log`: writing, reading and exporting the log, without Qt, and the viewer's window.
- The file: `errors.csv` in `$XDG_STATE_HOME/lio-sam-offline/`, or `~/.local/state/lio-sam-offline/`. `LIO_SAM_ERROR_LOG` names
  another file; the tests use it so that they never write to the real one.
- One line for each error: `time_utc,where,about,message`. `where` is what was being done: `viewer: Adjusting` or
  `lio-sam-offline adjust`. `about` is the name of the map or recording, not its whole path.
- Writing the log never fails loudly: an error log that cannot be written must not cause a second error.
- It keeps the last 2,000 errors.
- Viewer: every `failed()` is logged, with what was being done. **Help → Error log…** lists them, newest first, with **Export
  log…** to `.csv` or `.html`, as the SLAM log does.
- Command line: the error that ends a command is logged before it is printed.

## Non-goals
Warnings, notes and the SLAM log stay as they are. Nothing is sent anywhere: the log stays on the computer.

## My calls
The place and name of the file, the 2,000 limit, and that `about` is a name only.
