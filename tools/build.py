"""Check every papers/<id>/ entry against CONTRACT.md and write papers.json (the app's index).
usage: python -P tools/build.py            check everything, write papers.json
       python -P tools/build.py ID [ID…]   check only these entries, write nothing
"""
import glob, json, os, re, sys

TAGS = set('''RobustSLAM LiDAR VisualSLAM VIO Radar Thermal WheelOdometry GNSS Degeneracy Outliers Certifiable
Uncertainty DynamicSLAM PlaceRecognition FactorGraph GaussianSplatting FoundationModel MotionPlanning SamplingBased
LearnedSampling Diffusion FlowMatching ReinforcementLearning ImitationLearning InverseRL EndToEndDriving
AutonomousDriving Parking Prediction POMDP GPU Safety Benchmark Dataset Survey MultiRobot VLA WorldModel Nonholonomic
TrajectoryOptimization Manipulation'''.split())
HEAD = {'en': ['Why this paper', 'Before you read', 'The problem', 'Key idea', 'How it works', 'Worked example', 'Results',
               'Limitations', 'Questions you might have', 'Practical lens', 'Key terms'],
        'ko': ['왜 이 논문인가', '먼저 알아둘 것', '문제', '핵심 아이디어', '작동 방식', '예시로 따라가기', '결과', '한계', '궁금할 만한 질문',
               '실전 관점', '용어 정리']}
TRACKS = ['2026', '2025', 'bible']
VENUES = ['CoRL', 'IROS', 'RSS', 'ICRA', 'RA-L', 'T-RO']   # newest first within a year; journals after conferences
words = lambda s: len(re.findall(r'[A-Za-z0-9][^\s|]*', s))  # English words; table pipes and bare symbols do not count
only = set(sys.argv[1:])

errors, warns, out = [], [], []
for mp in sorted(glob.glob('papers/*/meta.json')):
    d = os.path.dirname(mp)
    pid = os.path.basename(d)
    if only and pid not in only: continue
    err = lambda m: errors.append(f'{pid}: {m}')
    try:
        m = json.load(open(mp, encoding='utf-8'))
    except Exception as e:
        err(f'bad json: {e}'); continue
    if m.get('id') != pid: err('id must equal folder name')
    for k in ['title', 'venue', 'abstract']:
        if not str(m.get(k, '')).strip(): err(f'missing {k}')
    if not m.get('authors'): err('missing authors')
    if not isinstance(m.get('year'), int): err('year must be an int')
    if not re.fullmatch(r'\d{4}-\d{2}-\d{2}', str(m.get('added', ''))): err('added must be YYYY-MM-DD (the day the entry was added)')
    if m.get('track') not in TRACKS: err(f'track must be one of {TRACKS}')
    if m.get('kind') not in ('full', 'abstract'): err('kind must be "full" or "abstract"')
    for lang in ('en', 'ko'):
        if not m.get('tldr', {}).get(lang, '').strip(): err(f'missing tldr.{lang}')
    links = m.get('links', {})
    if not any(links.get(k) for k in ('arxiv', 'pdf', 'official')): err('needs at least one of links.arxiv/pdf/official')
    tags = m.get('tags', [])
    if not 2 <= len(tags) <= 7: err('3-6 tags')
    warns += [f'{pid}: new tag {t}' for t in tags if t not in TAGS]
    if m.get('kind') == 'full':
        imgs = {}
        for lang in ('en', 'ko'):
            p = f'{d}/{lang}.md'
            if not os.path.exists(p):
                err(f'missing {lang}.md'); continue
            s = open(p, encoding='utf-8').read()
            if not s.lstrip().startswith('> **TL;DR**'): err(f'{lang}.md must start with "> **TL;DR**"')
            got = re.findall(r'^## (.+?)\s*$', s, re.M)
            if got != HEAD[lang]: err(f'{lang}.md headings {got} != {HEAD[lang]}')
            imgs[lang] = re.findall(r'!\[[^\]]*\]\(([^)]+)\)', s)
            for img in imgs[lang]:
                if not os.path.exists(f'{d}/{img}'): err(f'{lang}.md uses missing image {img}')
            if '```flow' not in s: err(f'{lang}.md has no ```flow diagram')
            if '$$' in s or '\\(' in s: err(f'{lang}.md contains LaTeX')
            if len(imgs[lang]) < 4: warns.append(f'{pid}: {lang}.md has only {len(imgs[lang])} figures')
            if lang == 'en' and words(s) < 3200: warns.append(f'{pid}: en.md is short ({words(s)} words)')
            if not re.search(r'^\|', s.split('\n## ')[0], re.M): err(f'{lang}.md needs the "at a glance" table between the TL;DR and the first heading')
            if len(re.findall(r'^\*\*Q\d*\.', s.split('\n## ')[9] if s.count('\n## ') >= 10 else '', re.M)) < 4: err(f'{lang}.md needs at least 4 questions written as "**Q. …**"')
            # bold that ends in punctuation does not close before Hangul (CONTRACT.md, "Markdown trap")
            for bad in re.findall(r'\*\*[^*\n]*[)\].,:!?]\*\*[가-힣]|\*\*[^\n]{0,40}?\\\*\*\*[가-힣]', s): err(f'{lang}.md bold will not render: {bad}')
            m.setdefault('words', {})[lang] = words(s) if lang == 'en' else len(s.replace(' ', ''))
        if imgs.get('en') != imgs.get('ko'): err('en.md and ko.md must use the same figures in the same order')
    elif m.get('kind') == 'abstract' and not m.get('abstract_ko', '').strip():
        err('abstract entry needs abstract_ko')
    out.append(m)

# newest first: within 2026, CoRL (Nov) > IROS (Oct) > RSS (Jul) > ICRA (Jun); own papers on top, write-ups before abstracts
rank = lambda v: next((i for i, n in enumerate(VENUES) if str(v).startswith(n)), 9)
out.sort(key=lambda m: (TRACKS.index(m['track']) if m.get('track') in TRACKS else 9, not m.get('mine'), -m.get('year', 0), rank(m.get('venue')),
                        m.get('kind') == 'abstract', m.get('title', '').lower()))
if not only:
    json.dump(out, open('papers.json', 'w', encoding='utf-8'), ensure_ascii=False, separators=(',', ':'))
sys.stdout.reconfigure(encoding='utf-8')
print('\n'.join(['WARN ' + w for w in warns] + ['ERROR ' + e for e in errors]))
print(f'{len(out)} entries ({sum(m.get("kind") == "full" for m in out)} full) {"checked" if only else "-> papers.json"}, {len(errors)} errors')
sys.exit(1 if errors else 0)
