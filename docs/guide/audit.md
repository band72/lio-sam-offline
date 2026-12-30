# Audit trail

[Guide](README.md) · See also: [Editing the path](editing.md) · [Survey report](report.md) · [Method and mathematics](methodology.md)

The audit trail records every step that changed a map: when, by whom, with which version, where, by how much, and why. It is a record of its
own, for when a court, a state board or a client asks how the result came about. The [survey report](report.md) only names it.

> It is a record, not legal advice. Ask your lawyer and your state board what they need and for how long to keep it.

## Using it
**Tools → Audit trail…** shows the steps of the open map. You do not have to turn it on.

1. **Your name:** type it once. It goes into each later step, together with the login and the name of the computer.
2. **Reasons:** after you [change the path by hand](editing.md), a line below the map asks why. One reason can cover several edits in a row.
   **Later** puts it off: the window lists the edits that have none, and you can choose any steps there and add a reason or a note.
3. **Save the map.** The trail is saved with it, and carries on in every map made from it.
4. **Copy the fingerprint** and keep it outside the map folder: see [below](#keep-the-fingerprint-elsewhere).

## What is recorded

| Step | With |
|---|---|
| Mapping run, points rebuilt | All settings, and the size and SHA-256 of the recording |
| Landmarks | Each point added, placed, changed or removed, with coordinates and use. For a control file, its SHA-256 |
| Adjust map, move whole map, placed by GPS, corrected to a reference | The errors at the points before and after, or what was used, and how far the path moved |
| Path moved, smoothed or deleted by hand, [heights](trajectory.md#correct-the-heights) changed | Which positions, when they were recorded, how far, and the reason |
| Undone, reset | Which step. The step itself stays in the trail |
| Saved | The SHA-256 of every file of the map |
| Exported | The name, size and SHA-256 of each file written: points, path, landmarks, control lines, errors, survey report. Also units, coordinate system and how many points |
| Signature file made | Its SHA-256 and that of each file it lists: see [Sealing files](#sealing-files) |
| Changed outside the program | Files that were not as last saved when the map was opened, or a trail that was not whole |

For each step that moves the path, the trail has the errors of the surveyed points that moved with it, before and after. So it shows if a **check
point** came to fit better because of an edit by hand.

Lengths are always in metres. Times are UTC, by the clock of the computer.

**Exports** of a saved map go into the trail in its folder at once. If the map has changes that are not saved, save it to keep them.

**Not recorded:** exports of the trail itself, work that was closed without saving, and what was done before the map had a trail. For an older map the
trail begins with a step that says so, and exports are kept only once you save it.

## Keep the fingerprint elsewhere
Each line of the trail includes a hash of itself and of the line before. If someone changes, removes or adds a line in the middle, it shows.

**That alone does not show** if the last steps were cut off, or if the whole trail was written anew. For that, the fingerprint of the last step must
also be somewhere that nobody can change later:

- The survey report contains it. Save the map first, then make, sign and deliver the report.
- Or send it to the client or your lawyer in a message, with the date.

Later, compare it: `lio-sam-offline audit MAP --expect FINGERPRINT` says which step it belongs to.

## Handing it over
- **Export…** writes a web page to read and print, with the edits by hand first, or the trail itself as `.csv`.
- Hand over the **map folder** as well, unchanged, and the recording. The trail has their hashes.
- Work on a copy. **Do not open and save `audit-trail.csv` in a spreadsheet:** that changes it, and the check then fails.

## Checking it
**Check saved files** in the window, or on the [command line](command-line.md):

`lio-sam-offline audit MAP --recording BAG --expect FINGERPRINT --out trail.html`

This checks the chain, the files of the map, whether the recording is the one that was mapped, and the fingerprint. The program ends with 3 if something
is wrong.

**Is this the file we handed over?** `lio-sam-offline audit MAP --file FILE.las` says in which step it was exported, or that it is another one.

**Without this program:** `tests/independent/check_audit.py MAP` is a short Python script that does the same for the chain and the files. The hash
at the end of a line is the SHA-256 of all bytes before the last comma. The cell before it is the hash of the line before.

## Sealing files
Florida allows a surveyor and mapper to sign and seal electronic files of any kind with a **signature file** (Rule 5J-17.062(4), Florida
Administrative Code). It lists the files with their SHA-256. A printed page has the SHA-256 of the signature file, and is signed, dated and sealed by
hand.

> Have your board or a lawyer confirm that this suits your work. Other states have other rules.

1. Export what you deliver, and the survey report. Put all of it in one folder.
2. **Tools → Seal files…** lists what was exported from the open map. Add other files, or remove some.
3. Enter the surveyor and mapper's name, PSM number and a brief description. The name, number and business are kept for the next time.
4. **Make signature file…** writes `signature-file.txt`, and opens `signature-file-to-sign.html`.
5. **Print that page, and sign, date and seal it by hand.** Until then nothing is sealed. A scanned picture of a signature does not count.
6. Deliver the files, the signature file and the signed page.

- **Do not change or rename a sealed file.** If you do, make a new signature file and sign its page.
- The signature file also has the fingerprint of the audit trail. So the signed page shows later that the trail up to then was not written anew.
- Do not list `audit-trail.csv` in the map folder: it changes with the next step. To seal the trail, export it first.
- If a file is no longer as it was exported, the program says so.

**To check,** put the files beside the signature file and choose **Tools → Check sealed files…** Then compare the SHA-256 it shows with the signed page.
On the command line: `lio-sam-offline check-seal signature-file.txt --expect "SHA-256 on the page"`. Without this program:
`sha256sum signature-file.txt`, then `sha256sum -c signature-file.txt`.

## Limits
- The program cannot check who sat at the computer, whether a reason is true, or whether the clock was right.
- Someone who can program can write a false trail. Only a fingerprint kept elsewhere at the time speaks against that.
- Other programs can change the files of a map. The trail then says that they changed, but not how.
