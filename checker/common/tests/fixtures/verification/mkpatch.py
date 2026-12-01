"""Turn an audit's edited dump into a small patch fixture against the committed gen-v0 dump of the
same arm, and verify that applying the patch gives the edited dump back exactly."""
import hashlib
import json
import os
import sys

REPO = '/Users/esteban/repos/exo'
sys.path.insert(0, REPO)
from checker.common.testing import apply_patch  # noqa: E402


def diff(a, b, path, out):
    if type(a) != type(b) and not (isinstance(a, (int, float)) and isinstance(b, (int, float))
                                   and not isinstance(a, bool) and not isinstance(b, bool)):
        out['set'].append([path, b])
        return
    if isinstance(a, dict):
        for k in a:
            if k not in b:
                out['delete'].append(path + [k])
        for k in b:
            if k not in a:
                out['set'].append([path + [k], b[k]])
            else:
                diff(a[k], b[k], path + [k], out)
        return
    if isinstance(a, list):
        if len(a) == len(b):
            for i, (x, y) in enumerate(zip(a, b)):
                diff(x, y, path + [i], out)
            return
        if len(b) > len(a) and b[:len(a)] == a:
            for y in b[len(a):]:
                out['append'].append([path, y])
            return
        if len(b) < len(a):
            # deletions of whole elements: find the indices removed
            i = j = 0
            dels = []
            while i < len(a) and j < len(b):
                if a[i] == b[j]:
                    i += 1
                    j += 1
                else:
                    dels.append(i)
                    i += 1
            dels += list(range(i, len(a)))
            if len(a) - len(dels) == len(b) and [x for k, x in enumerate(a) if k not in dels] == b:
                for k in dels:
                    out['delete'].append(path + [k])
                return
        out['set'].append([path, b])
        return
    if a != b:
        out['set'].append([path, b])


def make(edited_path, dest, meta):
    with open(edited_path) as fh:
        ed = json.load(fh)
    base_path = os.path.join(REPO, 'scores', 'gen-v0__criteria-v0', 'dumps', ed['arm'] + '.plan.json')
    with open(base_path) as fh:
        base = json.load(fh)
    out = {'set': [], 'delete': [], 'append': []}
    diff(base, ed, [], out)
    out = dict((k, v) for k, v in out.items() if v)
    with open(base_path) as fh:
        b2 = json.load(fh)
    again = apply_patch(b2, out)
    assert again == ed, edited_path
    with open(base_path, 'rb') as fh:
        sha = hashlib.sha256(fh.read()).hexdigest()
    with open(edited_path, 'rb') as fh:
        sha_e = hashlib.sha256(fh.read()).hexdigest()
    fx = {'what': meta['what'], 'source_issue': meta['issue'], 'expected': meta['expected'],
          'scorer3_test': meta.get('test'), 'reproduction': meta['script'],
          'edited_dump': edited_path, 'edited_dump_sha256': sha_e,
          'base': {'gen': 'gen-v0', 'arm': ed['arm'],
                   'path': os.path.relpath(base_path, REPO), 'sha256': sha},
          'patch': out}
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    with open(dest, 'w') as fh:
        json.dump(fx, fh, indent=1, sort_keys=True)
    return os.path.getsize(dest)


if __name__ == '__main__':
    spec = json.load(open(sys.argv[1]))
    for item in spec:
        n = make(item['edited'], item['dest'], item)
        print('%7d  %s' % (n, item['dest']))
