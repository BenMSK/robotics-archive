# Robotics Archive

A phone-first reading list of robotics papers for robust SLAM, AI-applied motion planning and autonomous parking,
explained as short blog posts in English and Korean, each with a practical lens for teams building autonomous parking and SLAM on a real car.

| What | Where |
|---|---|
| Live site | https://benmsk.github.io/robotics-archive/ (GitHub Pages, branch `main`, root) |
| Repository | https://github.com/BenMSK/robotics-archive |
| The app | `index.html` (one file; loads `papers.json`, then `papers/<id>/<lang>.md` on demand; Markdown via marked 12.0.2 from jsDelivr) |
| Entries | `papers/<id>/meta.json`, `en.md`, `ko.md`, `fig*.jpg` |
| Index the app reads (generated) | `papers.json`, built by `tools/build.py` |
| How to write an entry | `CONTRACT.md` (format, headings, Korean term rules, practical lens). `papers/seg-parking/` is the reference entry. |
| Not published (git-ignored) | `pdf/` (downloaded papers), `_raw/` (scraped programs, candidate pool, batches), `_shots/` |

Language, read marks and nothing else are kept in the browser (`localStorage`, keys `archive.*`).

## Tabs

- **2026**: ICRA, IROS, RSS, CoRL and RA-L 2026 papers. `Write-up` entries have a full EN/KR post; `Abstract only`
  entries have no open full text (no arXiv), so they show the abstract, its Korean translation and an official link.
- **2025**: ICRA, IROS, RSS, CoRL and RA-L 2025 papers found on arXiv, all with a full write-up.
- **Bible**: classics in SLAM, planning and AI + robotics, with a "why it is a classic" line.
- **Venues**: the conferences and journals worth following, with typical months and deadlines.
- **Log**: dated notes on each update (`log.en.md`, `log.ko.md`: what was scanned, added and left out) followed by
  every paper grouped by its `added` date.

## Add a paper

1. Make `papers/<id>/` following `CONTRACT.md` (download the PDF into `pdf/`, read it with `python -P tools/fig.py textall`,
   crop figures with `python -P tools/fig.py auto|clip`, write `meta.json`, `en.md`, `ko.md`).
2. `python -P tools/build.py` (checks every entry, writes `papers.json`; must print 0 errors).
3. Preview: `python -m http.server` in this folder, open http://localhost:8000.
4. Add a dated section to `log.en.md` and `log.ko.md` (what was added, anything left out).
5. Commit and push; Pages redeploys in about a minute.

## Post format (v1.2, 2026-11-28)

Every write-up has an "at a glance" table and eleven fixed sections (see `CONTRACT.md`), including a "Before you
read" primer, a "How it works" section split into `### Step N` subsections with every key equation in plain text, a
"Worked example" and "Questions you might have". It has 4–10 figures cropped from the paper and at least one `flow`
block: a fenced code block with the language `flow`, one `Title | detail` step per line, which the app draws as boxes
joined by arrows. `python -P tools/build.py <id>` checks single entries without rewriting `papers.json`.
`_raw/brief-v12.md` (not published) is the brief given to writer agents.

## What is inside (2026-11-28)

115 entries, 100 of them full write-ups:

- 2026 tab: 45 write-ups (ICRA 24, IROS 8, RA-L 6, RSS 5, CoRL 2) and 15 ICRA 2026 abstract-only entries (including
  the owner's T-ASE 2025 paper presented at ICRA 2026, marked "Mine").
- 2025 tab: 38 write-ups (ICRA 17, IROS 9, RSS 4 plus 1 RSS workshop paper, RA-L 4, CoRL 3).
- Bible: 17 papers (SLAM 9, planning and AI + robotics 8).

## How the 2025 list was made (2026-11-23)

arXiv papers whose comments name ICRA 2025 (571), IROS 2025 (423), CoRL 2025 (129), RSS 2025 (103) or RA-L 2025–2026
(123), fetched with `tools/arxiv_search.py`. `tools/shortlist.py` scores them by keyword for the three themes; 44 were
picked from that shortlist by reading titles and abstracts (`_raw/y2025/selected.txt`). Only papers with an arXiv
version were scanned, so this is a selection, not the full programs. An RA-L paper also presented at a conference is
filed under RA-L with its acceptance year, which is why six of the 44 are in the 2026 tab.

## How the 2026 list was made (2026-11-17)

| Venue | Source | Papers scanned |
|---|---|---|
| ICRA 2026 | PaperCept program pages (titles, authors, keywords, abstracts): `tools/papercept.py` | 2,761 |
| RSS 2026 | roboticsconference.org paper pages; open PDFs on roboticsproceedings.org | 210 |
| CoRL 2026 | 2026.corl.org accepted-papers list (titles + OpenReview ids); abstracts from arXiv | 687 |
| IROS 2026 | The official program is behind a Cloudflare bot check, so: arXiv papers whose comments say "IROS 2026" and are not marked as submitted/under review (`tools/arxiv_search.py`) | 533 |

`tools/pool.py` merges these and tags candidates by keyword; the final selection was made by reading titles and
abstracts. `tools/resolve_arxiv.py` finds arXiv versions by title. OpenReview blocks automated access, so CoRL
papers without an arXiv version could not be read and were left out.

## License

[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/) (`LICENSE`): free to view, share and adapt for non-commercial purposes with attribution; adaptations must use the same license. Commercial use is not permitted. Third-party material (papers, figures, quoted text) keeps its original copyright and license.
