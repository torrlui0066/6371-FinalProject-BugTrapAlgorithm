"""Check target clearance and local traffic routing, without Webots dynamics."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent/'planner'))
from model import Simulation
from scene import STARTS,xy,MINERALS
from motion import slot,detour,bounds,batches
from math import dist
def run(steps=100):
    s=Simulation('reference',7)
    locations=[xy(p) for p in STARTS]
    executed=0
    for _ in range(steps):
        old=[r.cell for r in s.robots];s.step();new=[r.cell for r in s.robots]
        for group in batches(old,new):
            for i in group:
                goal=slot(new[i],i)
                path=detour(locations[i],goal,bounds(old[i],new[i]),[p for j,p in enumerate(locations) if i!=j])
                assert path[-1]==goal
                locations[i]=goal
                executed+=1
        assert all(dist(a,b)>.085 for i,a in enumerate(locations) for b in locations[i+1:])
        if s.deliveries==len(MINERALS):break
    print(f'{s.tick} grid steps; {executed} wheel-target paths; ideal-position geometry check passed.')
if __name__=='__main__':run(int(sys.argv[1]) if len(sys.argv)>1 else 12000)
