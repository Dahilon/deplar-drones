"""The pages and READMEs are up to date with the results, every link and picture exists, and nothing personal slipped in."""
import os, re, subprocess
from html.parser import HTMLParser
from common import ROOT, run
REPO = 'https://github.com/Dahilon/deplar-drones'
files = lambda: [f for f in subprocess.run(['git', 'ls-files', '--cached', '--others', '--exclude-standard'], cwd=ROOT, capture_output=True, text=True).stdout.splitlines() if os.path.isfile(os.path.join(ROOT, f))]
text = lambda f: open(os.path.join(ROOT, f), encoding='utf-8', errors='replace').read()


def test_generated_pages_are_up_to_date(): run(ROOT, 'tools/make_docs.py', '--check')


def local(ref, base):
    """the file a link points to inside this repository, or None for the rest of the web."""
    if ref.startswith(REPO): m = re.match(re.escape(REPO) + r'/(?:blob|tree)/main/([^#]+)', ref); return os.path.join(ROOT, m[1]) if m else None
    if re.match(r'(https?:|mailto:|#)', ref): return None
    return os.path.normpath(os.path.join(ROOT, base, ref.split('#')[0]))


def test_web_page_links_and_pictures():
    bad, n = [], 0
    class P(HTMLParser):
        def handle_starttag(s, tag, a):
            nonlocal n
            for k, v in a:
                if k in ('href', 'src'):
                    n += 1; p = local(v, 'docs')
                    if p and not os.path.exists(p): bad.append((f, v))
            if tag == 'img': assert dict(a).get('alt') is not None, (f, a)
    for f in [x for x in os.listdir(os.path.join(ROOT, 'docs')) if x.endswith('.html')]: P().feed(text('docs/' + f))
    assert not bad and n > 100


def test_markdown_links():
    bad = [(f, r) for f in files() if f.endswith('.md') for r in re.findall(r'\]\(([^)\s]+)\)', text(f)) if (p := local(r, os.path.dirname(f))) and not os.path.exists(p)]; assert not bad


def test_nothing_personal():
    pat = re.compile(r'/Users/\w|/home/(?!user\b)\w|C:\\Users|[\w.+-]+@(?!users\.noreply\.github\.com)[\w-]+\.(?:com|org|net|et)\b|\+251[\s\d]{6,}|ghp_\w{20}|github_pat_|AKIA[0-9A-Z]{16}|sk-[A-Za-z0-9]{20}|-----BEGIN [A-Z ]*PRIVATE KEY')
    bad = [(f, m.group()) for f in files() if not f.endswith(('.jpg', '.png', '.pdf', '.stl')) and f != 'tests/test_repository.py' for m in [pat.search(text(f))] if m]; assert not bad


def test_github_forms_are_valid():
    import yaml
    for f in files():
        if f.startswith('.github/') and f.endswith('.yml'):
            d = yaml.safe_load(text(f)); assert isinstance(d, dict), f
            for b in d.get('body', []): assert b['type'] == 'markdown' or b['attributes'].get('label'), (f, b)
