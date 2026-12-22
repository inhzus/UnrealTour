# Sketchfab candidate evaluation for the SU7 Ultra

Date: 2026-12-22. Tooling used read-only from
`C:\Users\suun\orca\workspaces\UnrealTour\sketchfab-tools\Tools\Sketchfab\sketchfab.ps1`
(branch `orca/sketchfab-tools`, commit `9af9741`). The API token was never
printed, logged or committed. Only public preview thumbnails were saved under
git-ignored `Saved/Sketchfab/thumbs/`; no third-party model package was
downloaded into the worktree.

## Searches

| Query | Licences | Downloadable result |
|---|---|---:|
| `Xiaomi SU7 Ultra` | CC0, CC-BY | 7 |
| `Xiaomi SU7` | CC0, CC-BY | 16 |
| `Xiaomi` (max 300k faces) | CC0, CC-BY | 22 (mostly phone/tool spam) |
| `SU7 Ultra wheel`, `U-spoke forged wheel` | CC0, CC-BY | 0 |

## Candidates inspected

| UID | Title / author | Licence | Geometry | Evaluation | Decision |
|---|---|---|---:|---|---|
| `15e59bd8148f4a49ba1676590fce0cb4` | `2025_xiaomi_su7_ultra` by 007 (@tangwang920) | CC-BY | 687,325 faces, 70 textures | Preview shows the yellow Classic production SU7 Ultra, visually close to the owner's target. Provenance is unclear: empty tags, AI-style product blurb, no build/source note, and the same 687k geometry is re-uploaded by `Tech_Freak-2511` (`6faff0d4860e41bba003905570b8a24d` 687,326 faces, `19da48fdd841430b90046c7ed43b3cc8` 687,326 faces, plus a 747,247-face "production version" `d445072537e94dcfa7a2819e880c68c5`) with blank "thank you for choosing me" descriptions. That pattern is typical of a ripped/shared third-party game car. | Not downloaded or adopted (tooling policy: do not use doubtful/ripped car assets). |
| `df6d8c7af9764d31a4ecef61925c13bb` | `Xiaomi Su7 Ultra Nurburgring` by MattDoesBlender | CC-BY | 469,492 faces, 41 materials, 51 textures | Preview is a crude/low-detail yellow race build; no description or provenance. | Not adopted; not better than current refined model. |
| `3aaba113ebfa4075b4be397a90f0fac6` | `Xiaomi Su7 Ultra` by MattDoesBlender | CC-BY | 482,434 faces, 55 materials, 0 textures | Untextured white WIP preview; no materials/textures; no description. | Not adopted. |
| `7b5feac3e32940b1a66b9a46fbb7122e` | `2025 Xiaomi SU7 Ultra` by Dave Love SketchFab (@Tyler_Dave) | CC-BY | 469,387 faces, 41 materials, 51 textures | Preview is a heavily modified widebody race car with a large swan-neck wing and fantasy livery, not the production Classic-livery car the owner specified. | Not adopted; wrong reference model. |
| `fc11f10908494d2a81fcbb5ce0d4affc` | `Xiaomi SU7 (2024)` by MimmoLagonigro | CC-BY | 299,932 faces, 1 material, 4 textures | Tagged `createdwithai` and `ia`; description states Tencent Hunyuan 3D multi-view generation; base SU7 (not Ultra), single material, low visual fidelity. | Not adopted. |
| `6faff0d4860e41bba003905570b8a24d`, `19da48fdd841430b90046c7ed43b3cc8`, `d445072537e94dcfa7a2819e880c68c5` | `xiaomi SU7 Ultra` / `2025 xiaomi su7 ultra production version` by Tech_Freak-2511 | CC-BY | 687k / 687k / 747k faces | Blank descriptions, identical geometry counts to the tangwang920 upload; suspected re-upload/rip. | Not adopted. |

## Outcome

No CC0/CC-BY Sketchfab candidate was both clearly original/licensed and a
genuine quality improvement over the verified model at commit `ec50727`, so the
branch keeps the existing CC-BY SU7 base (`Xiaomi SU7` by Mona x Supercars,
already credited in `Tools/Vehicle/SU7.md`) with the refined Ultra body, wing,
livery and materials. No new third-party assets or attribution obligations were
added.

Recommendation if a full production-grade U-spoke/Ultra mesh is still required:
either obtain an original/commissioned model or have the owner confirm
provenance and permission for a specific asset before download/adoption; the
remaining high-value shape gap (21" U-spoke forged rim) can also be authored
procedurally in Blender without third-party assets.
