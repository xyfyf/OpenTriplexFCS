"""Validate this fixed review snapshot only. Never grant hardware or flight approval."""
from pathlib import Path
from hashlib import sha256
import csv
import re

root = Path(__file__).resolve().parent

def require(value, issue):
    if not value:
        raise ValueError(issue)

def read(file):
    with (root/file).open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))

def keyed(file, expected):
    records = read(file)
    result = {r['id']: r for r in records}
    require(len(records) == len(result) and set(result) == expected, file)
    return result

def run():
    gates = keyed('gates.csv', {f'A{i:02d}' for i in range(1,13)})
    cases = keyed('hil_cases.csv', {f'H{i:02d}' for i in range(1,14)})
    sources = keyed('sources.csv', {'TI', 'NXP'} | {k+str(i) for k,n in
                    [('CN',3), ('US',7), ('EU',6)] for i in range(1,n+1)})
    for code,s in sources.items():
        require(re.fullmatch('[0-9a-f]{64}',s['sha256']) and int(s['bytes'])>0
                and s['url'].startswith('https://'),code)
    basis = (root/'Basis.md').read_text(encoding='utf-8-sig')
    hazards = set(re.findall(r'^\| (F[0-9]{2}) \|', basis, re.M))
    require(hazards == {f'F{i:02d}' for i in range(1,8)},'hazard list')
    for g,row in gates.items():
        require(row['status']=='OPEN' and (root/row['current_reference']).is_file(),g)
        require(set(row['source_ids'].split()) <= set(sources),g)
        require(row['hazards']=='ALL' or set(row['hazards'].split()) <= hazards,g)
    covered = set()
    tested = set()
    for h,row in cases.items():
        require(row['execution']=='NOT_RUN',h)
        refs = set(row['gate_ids'].split())
        risk = set(row['hazards'].split())
        require(refs and refs <= set(gates) and risk and risk <= hazards,h)
        require(all(row.values()),h)
        covered |= refs
        tested |= risk
    require(covered==set(gates)-{'A01'} and tested==hazards,'test coverage map')
    manifest = read('baseline/manifest.csv')
    require(len(manifest)==4,'historical file count')
    for r in manifest:
        p = root/'baseline'/r['file']
        require(sha256(p.read_bytes()).hexdigest()==r['sha256'],str(p))
    fusion = {(r['method'],r['fault']): r for r in read('baseline/fusion_summary.csv')}
    require(fusion['out','noise']['full_5s']=='0' and fusion['nav','noise']['full_5s']=='54',
            'preserve both noise results')
    require(fusion['nav','clock2']['min_frames']==fusion['nav','clock2']['max_frames']=='60',
            'missing no-quorum case')
    group = [r for r in read('baseline/summary.csv')
             if (r['profile'],r['cap_N'],r['delay_ms'])==('810','9000','140')]
    require(len(group)==1 and float(group[0]['peak_down_m'])>5.5,'missing descent case')
    require(sum(int(r['frames']) for r in read('baseline/replay.csv'))==6000,'ISA replay')
    require(any(int(r['split'])>0 for r in read('baseline/ballots.csv')), 'split example')
    print('Snapshot consistent. 18 source entries, 7 hazard hypotheses, 12 OPEN gates,')
    print('13 NOT_RUN test plans, 4 verified historical extracts. No release authority.')

if __name__=='__main__':
    run()

