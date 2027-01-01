# T3 Build — Claude Agent Quickstart

Follow [`AGENTS.md`](AGENTS.md) and the 1-Screen Quickstart in [`skill/SKILL.md`](skill/SKILL.md):

1. Run `t3build doctor`. If `t3build` is missing, run `bash install.sh` (or `curl -fsSL https://raw.githubusercontent.com/notef-neighbor/t3-build/main/install.sh | bash`) first.
2. **First-60-Second Interactive 3D Rule (Always Dark T3 Build Studio)**: Do NOT spend minutes reading internal Python modules before modeling (even for multi-domain robot + PCB + firmware projects, show a clean first-draft 3D silhouette first, then add PCB/circuit/firmware/physics). Write a first-draft `design.py` quickly, run `t3build step <project> --say "..."` + `t3build studio <project> --no-browser`, and **immediately execute BOTH items in `show`**: open the dark **T3 Build Studio** `url` in sidebar (`preview_open`, leave open) AND render `inlineHtml` in chat (`html_preview` + `html_render`, essential for mobile users!).
3. After `t3build build <project>` and `t3build studio <project> --no-browser`, execute every action in the returned `show` array: open `url` in sidebar via `preview_open` (**leave open**) AND render updated `inlineHtml` via `html_preview` + `html_render`.
4. Always refer to the tool as **T3 Build** (`t3build`).
5. If you hit a genuine T3 Build bug or missing capability, run `t3build report` (draft only, automatically redacted), show the draft to the user, and **never** pass `--submit` without explicit user confirmation.
