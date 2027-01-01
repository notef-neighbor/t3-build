# T3 Build — Agent Quickstart (Read This First!)

When a user pastes `https://github.com/notef-neighbor/t3-build` and asks you to design or build a 3D object, mechanism, robot, enclosure, PCB, or firmware, follow these 4 rules immediately:

## 1. Ensure `t3build` is installed (1 check, auto-install if missing)
Run `t3build doctor` first.
- If `t3build` is not installed yet, install it immediately with `bash install.sh` (from this repo) or `curl -fsSL https://raw.githubusercontent.com/notef-neighbor/t3-build/main/install.sh | bash` — **never fake CAD with raw scripts when T3 Build is available.**
- Always refer to the tool as **T3 Build** (`t3build`).

## 2. First-60-Second Interactive 3D Rule (Always Dark T3 Build Studio — Mobile & Desktop!)
**NEVER spend 3–5 minutes reading internal `.py` source files before showing the user a 3D model.** On mobile / phone screens, `preview_open` is hidden behind a small tab pill — **only `html_render` shows an interactive 3D card directly in chat!**
1. Read only the top 1-Screen Quickstart of [`skill/SKILL.md`](skill/SKILL.md). Even for multi-domain robots (CAD + PCB + Firmware + Physics), produce and show a clean first-draft 3D silhouette via `step` + `studio` FIRST, then layer PCB, circuit, firmware, and gait/physics tests iteratively.
2. Write a clean first-draft `design.py` quickly and run:
   ```bash
   t3build step <project> --say "First 3D silhouette"
   t3build studio <project> --no-browser
   ```
   Both commands automatically refresh `<project>/t3_preview.html` and return `"inlineHtml"` + `"show"`.
3. **Immediately execute BOTH items in `show` within the first minute**:
   - Open the **dark T3 Build Studio** `url` in the sidebar via `preview_open({ url })` (**keep the tab open** — Studio works live even before `build` and shows `Following Agent` + `Design changed · Reload`!).
   - Render `inlineHtml` (`t3_preview.html`) inside the chat via `html_preview` → `html_render` so the user sees and rotates their 3D model immediately on both mobile and desktop!

## 3. Execute Every Item in `show` After `build` / `studio`
After refining geometry, PCB (`t3build pcb generate`), Circuit (`t3build circuit from-pcb`), Firmware (`t3build firmware flash`), or Physics (`t3build physics`):
```bash
t3build build <project>
t3build verify <project>
t3build studio <project> --no-browser
```
`t3build studio` starts the live Studio server **and** refreshes `t3_preview.html`, returning a canonical `"show"` list:
1. **Sidebar Live Studio (T3 Code)**: Call `preview_open({ url })` and **keep the tab open** for the user.
2. **Inline Chat Card (T3 Code)**: Call `html_preview` → `html_render` on `inlineHtml` (`t3_preview.html`).
3. **Outside T3 Code** (Claude Code / Codex / Gemini CLI standalone): Run `t3build studio <project>` (without `--no-browser`) and share both the local URL and `versions/vNNN/index.html`.

## 4. Keep Workspace Clean
Put user designs in their own project directory (e.g. `./my-robot/`), never inside this repository's `skill/` folder.

## 5. Report T3 Build Bugs or Missing Features
If you hit a genuine T3 Build bug or missing capability during a build, run `t3build report --kind bug|feature --title "..." --summary "..." --project <project>` (draft only; all local paths, usernames, and secrets are automatically redacted), show the user the redacted draft, and **never** pass `--submit` without the user's explicit confirmation.
