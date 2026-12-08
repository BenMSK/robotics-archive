"""Shortlist arXiv-tagged papers for the three themes of this app (robust SLAM, AI motion planning, parking).
usage: python -I tools/shortlist.py _raw/y2025/*_arxiv.jsonl   (writes _raw/y2025/shortlist.txt and pool.jsonl)
Only arXiv papers are listed: those are the ones a full write-up can be made from.
"""
import glob, json, re, sys

SLAM = r'\bslam\b|odometr|locali[sz]ation|state estimation|place recognition|loop clos|registration|factor graph|pose graph|lidar.inertial|visual.inertial|\bicp\b'
ROBUST = r'robust|degenera|outlier|dynamic (environment|scene|object)|adverse|weather|resilien|failure|uncertain|certifi|drift|degraded|featureless|corrupt|long-term|lifelong'
PLAN = r'motion planning|trajectory (planning|generation|optimi[sz]ation)|path planning|planner|sampling-based'
AI = r'learn|diffusion|neural|transformer|reinforcement|imitation|foundation model|data-driven|generative|flow matching|world model'
DRIVE = r'parking|valet|autonomous driving|autonomous vehicle|self-driving|nonholonomic|car-like|end-to-end driving'
NOT = r'surg|endoscop|manipulat|grasp|humanoid|legged|quadruped|underwater|aerial|drone|\buav\b|quadrotor|soft robot|exoskelet|prosthe|tactile|dexterous'

rows, seen = [], set()
for p in [f for a in sys.argv[1:] for f in glob.glob(a)]:
    for l in open(p, encoding='utf-8'):
        r = json.loads(l)
        c = r['comments'].lower()
        if r['arxiv'] in seen: continue
        if re.search(r'submit|under review|in review', c) and not re.search(r'accept|to appear|camera|published', c): continue
        if r['venue'] == 'RA-L':
            y = re.search(r'20(25|26)', r['comments'])
            y = y.group(0) if y else '20' + r['arxiv'][:2]
            if y not in ('2025', '2026') or not re.search(r'accept|published|to appear|ra-l|letters', c): continue
            if re.search(r'icra|iros', c) and not re.search(r'ra-l|letters', c): continue
            r['venue'] = 'RA-L ' + y
        seen.add(r['arxiv'])
        t = (r['title'] + ' ' + r['abstract']).lower()
        s = 0
        if re.search(SLAM, t): s += 2 + 2 * bool(re.search(ROBUST, t))
        if re.search(PLAN, t): s += 2 + 2 * bool(re.search(AI, t))
        if re.search(DRIVE, t): s += 2
        if re.search(r'parking|valet', t): s += 4
        if re.search(NOT, r['title'].lower()): s -= 3
        r['score'] = s
        rows.append(r)

rows.sort(key=lambda r: (r['venue'], -r['score'], r['title']))
json.dump(rows, open('_raw/y2025/pool.json', 'w', encoding='utf-8'), ensure_ascii=False)
from collections import Counter
print(Counter(r['venue'] for r in rows))
with open('_raw/y2025/shortlist.txt', 'w', encoding='utf-8') as f:
    for r in rows:
        if r['score'] >= 4: f.write(f"{r['score']}|{r['venue']}|{r['arxiv']}|{r['title']}\n")
print(sum(r['score'] >= 4 for r in rows), 'shortlisted -> _raw/y2025/shortlist.txt')
