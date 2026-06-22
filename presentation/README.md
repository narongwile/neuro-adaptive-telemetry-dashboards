# NATS — Thesis Progress Presentation (reveal.js)

Self-contained [reveal.js](https://revealjs.com) deck for the **Thesis Progress
Examination** of the Neuro-Adaptive Telemetry System (Black Pearl Racing /
KMUTT Student Formula EV).

> ✅ **Works fully offline** — reveal.js, plugins, theme and assets are vendored
> under `vendor/` and `assets/`. No internet needed during the exam.

## Present

Just open `index.html` in a browser, **or** serve it (recommended, so speaker
notes + PDF export work):

```bash
cd presentation
python3 -m http.server 8000
# open http://localhost:8000
```

### Keyboard
| Key | Action |
|----|--------|
| `→ / Space` | next · `←` previous |
| `Esc` | slide overview (grid) |
| `S` | **speaker view** (current + next slide, notes, timer) |
| `F` | fullscreen · `B` blackout |
| `Alt+Click` | zoom into a region |

## Export to PDF (for submission / handout)

reveal.js prints via a special URL flag — use **Chrome/Chromium**:

```
http://localhost:8000/?print-pdf
```

then **Print → Save as PDF** (Layout: Landscape, Margins: None,
Background graphics: **on**). Or headless:

```bash
# requires: npm i -g decktape
decktape reveal "http://localhost:8000/?print-pdf" NATS-progress.pdf
```

## Structure

```
presentation/
├── index.html         # the deck (18 slides; firmware is a vertical stack)
├── css/custom.css     # Black Pearl Racing theme (overrides reveal "black")
├── assets/            # logo.png, dashboard.png
└── vendor/            # reveal.js 5.1.0 + notes + highlight plugins (offline)
```

## Before you present — edit these

- **Title slide**: replace `[Your Name]` and `[Advisor Name]`, confirm the date.
- **References slide**: switch to your department's citation style.
- **Timeline (Gantt)**: nudge month bars to your actual schedule.
- Speaker notes live in `<aside class="notes">` blocks — tweak per slide.

## Content map

1. Title (NSTDA · KMUTT · TAIST-Tokyo Tech logos) · 2. Agenda · 3. Background ·
4. Problem · 5. Objectives · 6. Scope · 7. Related work ·
8. Architecture (4 layers) · 9. Hardware ·
10. **Firmware** (dual-core/PSRAM → CAN → BLE → protocol → verification) ·
11. **RPi-5 pipeline** vertical stack (parse → align → features+model → serve;
backed by `firmware/tools/nat_pipeline.py`) ·
12. Progress status · 13. Results · 14. Timeline ·
15. Challenges · 16. Contributions · 17. References · 18. Thank you.
