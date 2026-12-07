"""Seeded evaluation on the full reference layout. No external dependencies."""
from pathlib import Path
import csv,sys
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'planner'))
from model import Simulation
from scene import GROUPS,MINERALS,BASE
def save(path,headers,rows):
    with path.open('w',newline='') as f:
        w=csv.writer(f);w.writerow(headers);w.writerows(rows)
def main():
    trials=[];events=[];checks=[]
    for layout,seed in ((layout,seed) for layout in ('reference','rectangle','triangle') for seed in (3,7,11,19,23,31,37,43,53,61)):
        sim=Simulation(shape=layout,seed=seed)
        for tick in range(1,12001):
            sim.step()
            if tick%1000==0 or sim.deliveries==15:
                checks.append([layout,seed,tick,len(sim.remaining),len(sim.held),sim.deliveries,sim.server.uploads])
            if sim.deliveries==15:break
        for item,(bot,pick,end) in sim.delivered.items():
            group=next(k for k,v in GROUPS.items() if MINERALS[item] in v)
            events.append([layout,seed,item+1,group,bot+1,pick,end,end-pick])
        trials.append([layout,seed,sim.tick,sim.first,sim.deliveries,sim.deliveries,sim.server.uploads,max(r.peak for r in sim.robots)])
    p=ROOT/'results';p.mkdir(exist_ok=True)
    save(p/'trials.csv',['Layout','Seed','Steps run','First delivery','New deliveries','Depot stock','Uploads','Peak trip memory'],trials)
    save(p/'deliveries.csv',['Layout','Seed','Mineral ID','Region','Robot ID','Pickup step','Deposit step','Steps carrying'],events)
    save(p/'checkpoints.csv',['Layout','Seed','Step','On ground','Carried','Delivered','Uploads'],checks)
if __name__=='__main__':main()
