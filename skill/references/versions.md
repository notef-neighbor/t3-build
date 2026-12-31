# Versions, the studio and changes

A project folder:

```
design.py          the source
inputs/            data files, optional
settings.json      printer, parameters set by hand, colors
index.html         studio page of the last version, works offline
kit.zip            all files of the last version
versions/v001/     every published version with index.html, kit.zip and files/
.live/             session, notes and pictures. Can be deleted, the design stays
```

`files/` holds `assembly.step`, `parts/` (STEP and STL, SVG, DXF or PDF), `plate-01.3mf`, `model.glb` (meters, Y up), `scene.npz` (all parts, references too, in mm. Physics and the studio read it), `bom.csv`, `make.md`, `report.json` and `source/`.

## Continue a project

```sh
t3build open builds/desk-hook
t3build status builds/desk-hook
t3build history builds/desk-hook
```

Read `design.py`, `settings.json` and the last `report.json` before you change anything. Change the parameter or the lines concerned and keep the rest, the IDs and the values the person set. Never delete old versions to hide a failure. Do not run a `design.py` from a stranger before you have read it. It is a program.

## Values

`step --set wall=3` and `build --set wall=3` store a value that wins over the default in the code. To give it back to the code, set it to the default. `build --reset` forgets all stored settings, also the printer.

## Go back

```sh
t3build restore builds/desk-hook v001
t3build restore builds/desk-hook v001 --to builds/desk-hook-old
```

The first form publishes the old settings as a new version. It works while `design.py` is still the same. The second copies the old source and settings into a new folder and always works.

## T3 Build Studio

Each build saves the dark T3 Build Studio in the new version folder, for example `versions/v001/index.html`. The project’s `index.html` is a copy of the latest version.

**Offline.** Open the HTML file in a WebGL 2 browser. Inspect parts in `Editor`, try motion in `Try it`, and open `Build it` to save **Complete Kit (ZIP)** directly from the page. The kit includes the print plates, CAD files, parts list, instructions and source. To continue from a kit, extract it and keep `report.json` beside the `source/` folder.

**Pin-to-Edit.** Choose `Change`, click the part at the spot you want changed, and type a request. Offline, copy the note with its part label and coordinates in mm and paste it into the chat. The file cannot send notes or write to the project.

**Live.** From the project’s parent directory, run the following commands to start Studio and read feedback.

```sh
t3build studio desk-hook --no-browser
t3build notes desk-hook --all
```

Open the returned URL for individual downloads, live tools and direct note delivery. A note sent with `Change` appears in the project. Read it, edit `design.py`, check the change with `t3build step desk-hook`, and reply using the note ID. Run `t3build build desk-hook` to publish a new version. Stop Studio with `t3build studio desk-hook --stop`.
