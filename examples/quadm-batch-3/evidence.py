#!/usr/bin/env python3
"""Offline byte checks. No network calls or edits to the source tree."""
import argparse, hashlib, json, sys
from pathlib import Path
EXPECTED = {
    'Finish.srv':'9b2fc0e1935dd5ff5c42e256ca638b7c7ec74de93787dc5c5a4b39637f52a462',
    'Handshake.srv':'09e101e3138f694247143d3239fa824d70160dd313ef8d3b85f5998d9e1a3371',
    'Step.srv':'08508b528e89187a92c06083d11ac9298a792c4dc2a2c88dc019f3dbd82eeb47',
    'Trajectory.srv':'8d070edf339e40200f4faaca5c8f8ed9e8970cb38161e2cc7fac22356ed39d9b'}
def digest(p):
    if p.is_symlink():raise ValueError(f'provide real files, found symlink {p}')
    return hashlib.sha256(p.read_bytes()).hexdigest()
def sources(root):
    paths=['src/acsl_flight/include','src/acsl_flight/src','src/acsl_flight/params',
           'src/acsl_flight/CMakeLists.txt','src/acsl_flight/package.xml',
           'src/acsl_lockstep_interfaces','src/px4_msgs','utils']
    result={}
    for name in paths:
        p=root/name
        if not p.exists():raise ValueError(f'missing {p}')
        if p.is_symlink():raise ValueError(f'symlink {p}')
        for f in sorted(p.rglob('*')) if p.is_dir() else [p]:
            rel=f.relative_to(root)
            if '.git' in rel.parts or rel.parts[:4]==('src','acsl_flight','include','utils') and len(rel.parts)>4 and rel.parts[4] in ('eigen','json'):continue
            if f.is_symlink():raise ValueError(f'symlink {rel}')
            if f.is_file():result[rel.as_posix()]=digest(f)
    if not result:raise ValueError('empty source set')
    return result
def main():
    parser=argparse.ArgumentParser(description=__doc__)
    subs=parser.add_subparsers(dest='action',required=True)
    for mode in ('services','snapshot','compare'):
        p=subs.add_parser(mode)
        p.add_argument('flight_root',type=Path)
        if mode=='services':p.add_argument('chrono_root',type=Path,nargs='?')
        else:p.add_argument('manifest',type=Path)
    a=parser.parse_args()
    if a.action=='services':
        ok=True
        for name,want in EXPECTED.items():
            rel=Path('src/acsl_lockstep_interfaces/srv')/name
            got=digest(a.flight_root/rel)
            line=[name,got,'reference match' if got==want else 'reference differs']
            ok &= got==want
            if a.chrono_root is not None:
                other=digest(a.chrono_root/'libraries/chrono-ros-messages'/rel)
                ok &= other==got
                line.extend([other,'peer match' if other==got else 'peer differs'])
            print(*line)
        if a.chrono_root is None:print('Local flight sources only. No Chrono checkout supplied.')
        return 0 if ok else 1
    files=sources(a.flight_root)
    if a.action=='snapshot':
        with a.manifest.open('x') as stream:json.dump({'schema':1,'files':files},stream,indent=2,sort_keys=True)
        print(len(files),'files recorded')
        return 0
    prior=json.loads(a.manifest.read_text())
    if prior['schema']!=1 or not isinstance(prior['files'],dict):raise ValueError('unknown manifest')
    ref=prior['files']
    diffs=0
    for k in sorted(set(files)|set(ref)):
        if files.get(k)==ref.get(k):continue
        diffs+=1
        print('added' if k not in ref else 'missing' if k not in files else 'changed',k)
    print(len(files),'files checked,',diffs,'differences')
    return int(diffs>0)
if __name__=='__main__':
    try:sys.exit(main())
    except (OSError,ValueError,KeyError,TypeError) as exc:sys.exit(str(exc))
