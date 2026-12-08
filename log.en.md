## 2026-11-28 · v1.2, deeper write-ups and 44 more papers

**Added 44 papers, all with full write-ups.** 38 are from 2025 and sit under the new **2025** tab; the six RA-L 2026 papers are under 2026. The archive now has 115 entries: 100 full write-ups and 15 abstract-only.

| Venue | Papers added |
|---|---|
| ICRA 2025 | 17 |
| IROS 2025 | 9 |
| RSS 2025 | 4, plus 1 RSS 2025 workshop paper |
| CoRL 2025 | 3 |
| RA-L 2025 | 4 |
| RA-L 2026 | 6 |

**What was scanned.** arXiv papers whose comments name ICRA 2025 (571), IROS 2025 (423), CoRL 2025 (129), RSS 2025 (103) or RA-L 2025–2026 (123). Only papers with an open arXiv version were scanned, so this is a selection, not the full programs. A keyword shortlist of about 180 was cut to 44 by reading titles and abstracts, for the same three themes as before: robust SLAM, AI-applied motion planning, and parking.

**All 56 older write-ups were upgraded to the same format (v1.2).** The aim: after reading a post you can explain the method at a whiteboard without opening the paper.

| What changed | Before (v1.1) | Now |
|---|---|---|
| Sections | 10 | 11: added "Questions you might have" (4–7 questions a careful reader would ask, answered) |
| Summary table | none | "At a glance" under the TL;DR: task, input → output, core idea, tested on, headline result, code |
| How it works | prose | "Step N" subsections that match the diagram; every key equation in plain text, its symbols named, with a small numeric example |
| Figures from the papers | 299 in 56 posts (3–6 each) | 500 in those 56 posts, 838 across all 100 (4–10 each); dense figures are split into panels |
| Results | main numbers | the paper's result tables and ablations retyped in full |
| Length | about 3,100–3,650 words | about 4,700–9,100 words (numbers in tables count) |

**In the app.** A 2025 tab, a "Contents" list at the top of each post for jumping to a section, and the worked example set apart in its own box.

**Venues, and how sure they are**

- An RA-L paper that was also presented at a conference is filed under RA-L with its acceptance year. Visibility-Aware RRT\* and G3T\* (grafting) are RA-L 2025, both shown at IROS 2025. PRIX, SOCC-ICP, the OSM drift-correction paper, GRACE, ASPIRE-VINS and ScaRF-SLAM are RA-L 2026.
- "Kinodynamic Motion Planning across Inconsistent World Models" was presented at an RSS 2025 **workshop** (Resilient Off-road Autonomous Robotics), not the main conference. It is labelled "RSS 2025 Workshop".
- Many PDFs print no venue. For those the venue is the one named in the arXiv comment and was not confirmed from the paper itself. This includes ROMAN, DRO and Safe Beyond the Horizon (RSS 2025); SG-SLAM and CM-LIUW-Odometry (IROS 2025); GARAD-SLAM, CAFE-AD, MAD, the adaptive world models paper, and the two uncertainty papers (ICRA 2025).
- SLAM-Adversarial-Lab (added in v1.0 as IROS 2026): its PDF says only "submitted to the IEEE".
- SG-SLAM: the arXiv listing names six authors, the PDF prints five. The entry follows the PDF.

**Read with care**

- Posts say where a paper's text disagrees with its own tables. Examples: ROMAN's "45% better than MASt3R" matches ROMAN-L in the table, not ROMAN-XL; DRO's headline 0.18% is the gyro-only variant; MPNet's speed-up sentence does not match its Table I; the radar loop-closure paper says "up to 82%" where its table gives 92% on one sequence.
- Several equations look misprinted (a sign, a swapped index, a missing normalization). The posts explain the version that makes sense and mark it "our reading": Visibility-Aware RRT\* Eq. 15, Safe Beyond the Horizon Eq. C.1, Selecting Spots Eq. 11, DRO Eq. 15, Eq-LIO Eq. 11, MAD Eq. 5, SLAMSpoof's point-wise score.
- A formula the paper relies on but does not print (the IDM car-following model, the point-to-plane residual) is given in its standard form and marked as background.
- Numbers marked "read off the plot" come from figures, and worked examples labelled "toy numbers" are ours.
- The MAD post has one figure because the paper has one.
- Korean for three posts (CM-LIUW-Odometry, Eq-LIO, the uncertainty-in-visual-localization paper) was checked number by number against the English, but did not get a second full read.

**Left out.** 2025 papers that are not on arXiv were never scanned. None of the 44 selected papers was dropped.

## 2026-11-23 · v1.1, every write-up rewritten

**Renamed to Robotics Archive.** The repository is now `BenMSK/robotics-archive` and the site is at benmsk.github.io/robotics-archive. The old address no longer works. Read marks and the language choice reset once, because the browser keys were renamed too.

**All 56 write-ups were rewritten** against the paper PDFs, in English and Korean. No papers were added or removed.

| What changed | Before | Now |
|---|---|---|
| Sections | 8 | 10: added "Before you read" (background in plain words) and "Worked example" (one case traced from input to output) |
| Figures from the papers | 145 | 299 (3 to 6 per post), captions use the paper's own figure numbers |
| Pipeline diagram | none | one step-by-step diagram at the top of "How it works" |
| Length | about 1,300 to 1,900 words | about 3,100 to 3,650 words (tables count) |
| Korean | translated from the English | rewritten as Korean, with fixed section labels and a list of phrasings to avoid |

**Facts corrected.** Every number in the old posts was checked against the paper. Most were right. Some of the ones that were not:

- SEG-Parking: each result is 48 episodes, not 24.
- FAST-LIO2: "best on 18 of 19 sequences" is the paper's sentence, but its tables give 16 of 19. Both are now stated.
- MPNet: "planning in milliseconds" was wrong; the reported times are under a second.
- Learning Sampling Distributions: the gain is about 10x in success rate and cost, not speed.
- Route or Adapt: fine-tuning cuts the offset from 12.4 m to 6.9 m (44%), not "half".
- ConsistencyPlanner: it does not have the lowest off-road rate among learned baselines.
- BIEVR-LIO: the best method on the Park sequence is iG-LIO, not the one the old post implied.
- ORB-SLAM3: the stereo average is not comparable with ORB-SLAM2's, which excludes a failed sequence.
- Selecting Spots: 500 randomized setups of one 40-spot lot, not 500 lots.
- Two lens sections stated unverified details about a test vehicle (a "60 m deck", LiDAR GICP as the main tracker). Removed.
- Figure captions in most posts were numbered by position; they now carry the paper's figure number.

Many posts now also say where a paper's text and its own tables disagree.

**Korean proofreading.** Besides the 56 posts, the Korean abstracts and one-line summaries were proofread. Meaning errors fixed include KISS-ICP ("without 7 parameters" for "with 7 parameters and no IMU"), LIO-SAM ("faster than real time", which the English never said) and Drive in Corridors ("vehicle collisions" for collisions with any agent).

**Read with care**

- Numbers marked "about" or "read off the plot" come from figures, not tables. All of π0's results are like this, because the paper prints only bar charts.
- Appendices that sit after the references were read as page images or skimmed (Route or Adapt, CoPark, UniAD, Diffuser, Diffusion Policy, DROID-SLAM). The RRT\* proofs were skimmed.
- Worked examples labelled "toy numbers" are ours, not the paper's.
- KISS-ICP and PDM have 3 figures because the papers have only two.

## 2026-11-17 · v1.0, first release

**Added 71 papers.** 39 full write-ups from 2026 venues (CoRL 2, IROS 8, RSS 5, ICRA 24), 15 ICRA 2026 papers as abstract only (no arXiv version), and 17 bible papers (SLAM 9, planning and AI + robotics 8). The full list is at the bottom of this page.

**What was scanned**

| Venue | Source | Papers |
|---|---|---|
| ICRA 2026 | Full PaperCept program with abstracts | 2,761 |
| RSS 2026 | Official paper pages; open PDFs on roboticsproceedings.org | 210 |
| CoRL 2026 | Official accepted-papers list (titles); abstracts from arXiv | 687 |
| IROS 2026 | arXiv papers whose comments say "IROS 2026" (the official program is behind a bot check) | 533 |

**How papers were picked.** A keyword shortlist for three themes, then a read of titles and abstracts: robust SLAM (degeneracy, outliers, dynamic scenes, uncertainty, multi-sensor fusion), AI-applied motion planning (learned sampling, diffusion and flow planners, RL and IL, end-to-end driving), and parking / AVP.

**Left out, and why**

- 4 CoRL 2026 papers whose abstracts could not be read (OpenReview blocks automated access, and they are not on arXiv): MaD-PF, PLATO, TRIAD Planner, Uncertainty-Aware Neural Time Fields. Open them on OpenReview if a title looks useful.
- IROS 2026 papers that are not on arXiv: the official program could not be reached.

**Notes**

- iros2026.org was flagged by Windows Defender when fetched, so it was not used.
- The DiffRP abstract is cut off in the ICRA program itself.
- Several posts point out where a paper's own tables disagree with its text, and say which numbers were read off a plot.
