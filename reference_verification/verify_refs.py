# -*- coding: utf-8 -*-
"""Verify candidate FYP references against the Crossref REST API.

Reads literature_matrix.csv, queries each title, and writes:
  crossref_candidates.csv  - best Crossref hit + title similarity
  crossref_report.txt      - human-readable summary for manual confirmation

Crossref metadata is authoritative for DOI/volume/issue/pages but the top hit
must still be checked (similarity + authors) before use. No reference is
fabricated: if no good hit is found, the row is marked REVIEW.
"""
import csv
import json
import os
import re
import time
import urllib.parse
import urllib.request
from difflib import SequenceMatcher

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, 'literature_matrix.csv')
OUT_CSV = os.path.join(HERE, 'crossref_candidates.csv')
OUT_TXT = os.path.join(HERE, 'crossref_report.txt')

MAILTO = 'fyp-group32@example.polyu.edu.hk'


def norm(s):
    return re.sub(r'[^a-z0-9 ]+', ' ', (s or '').lower()).split()


def sim(a, b):
    return SequenceMatcher(None, ' '.join(norm(a)), ' '.join(norm(b))).ratio()


def query(title):
    q = urllib.parse.urlencode({'query.bibliographic': title, 'rows': 3})
    url = 'https://api.crossref.org/works?' + q
    req = urllib.request.Request(url, headers={
        'User-Agent': 'FYPRefCheck/1.0 (mailto:%s)' % MAILTO,
        'Accept': 'application/json',
    })
    with urllib.request.urlopen(req, timeout=30) as resp:
        data = json.loads(resp.read().decode('utf-8'))
    return data.get('message', {}).get('items', []) or []


def authors(item):
    out = []
    for a in item.get('author', [])[:6]:
        fam = a.get('family', '')
        giv = a.get('given', '')
        out.append((fam + ' ' + giv).strip())
    return '; '.join(out)


def year(item):
    for key in ('published-print', 'published-online', 'issued', 'created'):
        parts = item.get(key, {}).get('date-parts')
        if parts and parts[0] and parts[0][0]:
            return parts[0][0]
    return ''


def main():
    with open(SRC, newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))

    fields = ['id', 'input_title', 'similarity', 'match_title', 'authors',
              'year', 'container', 'volume', 'issue', 'page', 'article',
              'doi', 'type', 'publisher', 'status']
    results = []
    lines = []

    for r in rows:
        rid = r['id']
        title = r['title']
        rec = {k: '' for k in fields}
        rec['id'] = rid
        rec['input_title'] = title
        try:
            items = query(title)
        except Exception as e:
            rec['status'] = 'QUERY_ERROR: %r' % e
            results.append(rec)
            lines.append('%s ERROR %r' % (rid, e))
            print(rid, 'ERROR', repr(e))
            time.sleep(1.0)
            continue

        if not items:
            rec['status'] = 'NO_HIT'
            lines.append('%s NO_HIT  %s' % (rid, title))
            print(rid, 'NO_HIT')
            continue

        best = None
        best_s = -1
        for it in items:
            t0 = (it.get('title') or [''])[0]
            s = sim(title, t0)
            if s > best_s:
                best_s, best = s, it

        t = (best.get('title') or [''])[0]
        rec.update({
            'similarity': '%.3f' % best_s,
            'match_title': t,
            'authors': authors(best),
            'year': year(best),
            'container': (best.get('container-title') or [''])[0],
            'volume': best.get('volume', ''),
            'issue': best.get('issue', ''),
            'page': best.get('page', ''),
            'article': best.get('article-number', ''),
            'doi': best.get('DOI', ''),
            'type': best.get('type', ''),
            'publisher': best.get('publisher', ''),
        })
        if best_s >= 0.80:
            rec['status'] = 'GOOD'
        elif best_s >= 0.60:
            rec['status'] = 'CHECK_TITLE'
        else:
            rec['status'] = 'LOW_MATCH'
        results.append(rec)
        lines.append(
            '%s [%s sim=%.2f] %s (%s) %s %s(%s):%s DOI=%s\n    IN : %s\n    OUT: %s'
            % (rid, rec['status'], best_s, rec['authors'][:60], rec['year'],
               rec['container'][:40], rec['volume'], rec['issue'],
               rec['page'] or rec['article'], rec['doi'], title, t))
        print(rid, rec['status'], '%.2f' % best_s, rec['doi'])
        time.sleep(0.4)

    with open(OUT_CSV, 'w', newline='', encoding='utf-8-sig') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for rec in results:
            w.writerow(rec)
    with open(OUT_TXT, 'w', encoding='utf-8') as f:
        f.write('\n\n'.join(lines))
    print('WROTE', OUT_CSV)
    print('WROTE', OUT_TXT)


if __name__ == '__main__':
    main()
