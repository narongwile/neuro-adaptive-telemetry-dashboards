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

Structured for the **TAIST Research Progress** examination (logos: NSTDA · KMUTT ·
TAIST-Tokyo Tech on title + closing):

- **Title** (1)
- **Background & Literature review** (5): landscape → driver state → physiological
  sensing → fusion & multimodal DL → research gap/positioning
- **Thesis title & objectives** (1)
- **Methodology & experimental setup** (4): research design → DAQ gateway (firmware)
  → pipeline & model → experimental & evaluation
- **Expected results & current progress** (4): status → preliminary results →
  expected results → contributions & impact
- **Research & publication schedule** (1): Gantt + publication milestone
- **Thank you** (1) + **References** appendix

> Literature citations and the schedule quarters are built from standard
> domain sources / reasonable assumptions — **reconcile them with your
> `literature_review_v2_with_methodology.tex`, `NATS_Literature_Review_Requirements.tex`
> and `TAIST_Research_Progress_Report_2025.tex`** (marked inline on the slides).
