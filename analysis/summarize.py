from pathlib import Path
import csv, io, statistics as st
ROOT = Path(__file__).resolve().parents[1]
RAW = ROOT / 'data/raw'
OUT = ROOT / 'data/processed'
OUT.mkdir(exist_ok=True)
def write(name, rows):
    with (OUT/name).open('w', newline='', encoding='utf-8') as f:
        w=csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
sets=[]
for i in range(1,4):
    rows=list(csv.DictReader((RAW/f'bo_pendulum_{i:03}.csv').open(encoding='utf-8-sig')))
    sets.append(('MicroPython',441,i,rows))
for grid,filename in [(441,'bo_pendulum_arduino_001-003.csv'),(6561,'bo_pendulum_arduino_6561_001-003.csv')]:
    i=0
    for section in (RAW/filename).read_text(encoding='utf-8-sig').split('◆'):
        lines=section.strip().splitlines()
        if len(lines)<2: continue
        if lines[1].startswith('phase,trial'):
            i+=1; rows=list(csv.DictReader(lines[1:])); sets.append(('Arduino',grid,i,rows)); write(f'arduino_{grid}_{i:03}.csv',rows)
        elif lines[1].startswith('candidate,'):
            write(f'arduino_{grid}_{i:03}_summary.csv',list(csv.DictReader(lines[1:])))
results=[]
for env,grid,i,rows in sets:
    search=[x for x in rows if x['phase'] in ('initial','bayes')]; bo=[x for x in search if x['phase']=='bayes']; assert len(search)==30 and len(bo)==24
    candidates=[]
    for phase in ('check_measured','check_predicted'):
        a=[x for x in rows if x['phase']==phase]
        if len(a)==5 and all(float(x['rms'])>=0 for x in a): candidates.append((st.mean(float(x['rms']) for x in a),phase,a[0]))
    mean,phase,best=min(candidates,key=lambda x:x[0]); times=[float(x['calc_ms']) for x in bo]
    results.append(dict(environment=env,grid=grid,set=i,search_min_rms=min(float(x['rms']) for x in search if float(x['rms'])>=0),selected_mean_rms=mean,selected=phase,kp=best['kp'],kd=best['kd'],bo_total_ms=sum(times),bo_max_ms=max(times)))
write('pendulum_comparison.csv',results)
bench=[]
for line in (RAW/'bo_arduino_grid_test.csv').read_text().splitlines():
    if line.startswith('# summary,'):
        a=line.split(',')[1:]; bench.append(dict(zip(['function','grid_side','best_x','best_y','best_value','grid_min','total_ms','max_ms','free_heap'],a)))
assert len(bench)==8
write('grid_benchmark_summary.csv',bench)
for env,grid in [('MicroPython',441),('Arduino',441),('Arduino',6561)]:
    a=[x for x in results if x['environment']==env and x['grid']==grid]; print(env,grid, {k:st.mean(x[k] for x in a) for k in ['search_min_rms','selected_mean_rms','bo_total_ms','bo_max_ms']})
