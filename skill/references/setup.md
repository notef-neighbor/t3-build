# Installation, remote computers and trouble

- [First use](#first-use)
- [Sandboxes](#sandboxes)
- [Remote computers and containers](#remote-computers-and-containers)
- [What the person can do](#what-the-person-can-do)
- [Pictures](#pictures)
- [Trouble](#trouble)

## First use

`open` starts the installation of the CAD engine in the background. Until it is done, `step` waits up to 90 seconds and then asks you to run the same command again. That is not an error in the design.

- With [uv](https://docs.astral.sh/uv/) nothing else is needed. Without uv there must be a `python3.12`.
- The engine goes to `~/.cache/open3dbuilds` (`OPEN3DBUILDS_CACHE` changes that) and touches no other Python installation. Deleting the folder removes it.
- `t3build setup` installs it ahead of time and waits until it is done.
- `OPEN3DBUILDS_PYTHON` names an interpreter that already has the packages from `scripts/requirements.txt`.
- `t3build selftest` builds and checks a small project in a temporary folder.

## Sandboxes

`open` and `studio` need permission for a server on 127.0.0.1, and `open` on the first use for the download. If your shell is sandboxed, request permission for these commands. The others only read the skill and the engine and write inside the project folder, so they work without network access.

If no server is possible at all, `step`, `look`, `build` and `verify` still work, after someone has run `setup` once. Show the person `t3_preview.html`.

## Remote computers and containers

The Studio only answers on the computer it runs on. Forward the port:

```sh
t3build studio builds/desk-hook --no-browser --port 8765
```

The person then runs `ssh -L 8765:127.0.0.1:8765 user@host` and opens the address that `studio` printed. In editors with port forwarding, forward the port there. Never bind it to a public address and never put the address into public places. Whoever has it can change the design.

Without any way to a browser, send `t3_preview.html`. It is one file that works without a server or network. It contains the shapes and the instructions, but not `design.py`. Look through it before you share it.

## What the person can do

- Click a part and write a note, or write a general remark.
- Move a slider under `Parameters` in the `Editor`. The value is saved, and you get a note. The model stays as it is until you run `step`.
- Play the motion, try the physics, look at the plates, download the files.

The line at the top says what you are doing: what you named with `--next` or `doing`, or that you wait for notes. Name long work with `doing` from time to time, so that the person knows that you are still there.

`open` or `studio` again on the same project keeps the address and everything on it. `open --fresh` clears the session and keeps `design.py` and all versions. `--lang ja`, `--lang en` or `--lang zh` sets the language and is remembered. `close` ends the server. Several projects can be open at once, each has its own address.

## Pictures

`look` draws the model of the last `step` by itself. It needs neither the Studio nor a browser. The answer has the path of a PNG file of 1400 × 1000 in `.live/shots/`. `stale` in the answer means that `design.py` changed after that step, so run `step` first.

Reference parts can be cut off by the edge of the picture. `--all` gets them in completely. `--plates` draws the print plates of the last build.

Use the numbers from `step` for dimensions. Use pictures for proportions, direction and forgotten details.

## Trouble

| Problem | What to do |
| --- | --- |
| "still being installed in the background" | Run the same command again in a minute |
| "could not be installed" | The message has the reason: no network, no Python 3.12, disk full. Fix it, then `t3build setup` |
| The Studio does not start | The sandbox forbids it, see above. Or the port is taken, leave out `--port` |
| The browser does not open | Give the person the address from `studio` |
| "WebGL 2 is not available" | Hardware acceleration is off, or the browser is old. Send pictures from `look` |
| "Another run is still working" | Something else is changing the project. Wait a moment and repeat |
| "The CAD kernel crashed" | The last operation was too much for the geometry kernel. Undo it and find a simpler way |
