"""Check target clearance and local traffic routing, using the ARGoS service scheduler."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent/'planner'))
from model import Simulation
from scene import STARTS,xy,MINERALS
from motion import slot
from service import schedule
from math import dist
def run(steps=100):
    s=Simulation('reference',7)
    locations=[xy(p) for p in STARTS]
    executed=0
    for _ in range(steps):
        old=[r.cell for r in s.robots];s.step();new=[r.cell for r in s.robots]
        todo = [i for i, pos in enumerate(old) if pos != new[i]]
        while todo:
            routes = schedule(old, new, locations, todo)
            for i, path in routes.items():
                assert path[-1] == slot(new[i], i)
                locations[i] = path[-1]
                executed += 1
            todo = [i for i in todo if i not in routes]
        assert set(s.server.graph) <= set(s.server.home)
        assert all(mask == s._sensors(pos)[1] for bot in s.robots for pos, mask in bot.trail)
        assert all(s._sensors(pos)[0] == exits for pos, exits in s.server.exits.items())
        assert all(dist(a,b)>.085 for i,a in enumerate(locations) for b in locations[i+1:])
        if s.deliveries==len(MINERALS):break
    if steps >= 12000:
        assert s.deliveries == 15 and len(s.delivered) == 15
    print(f'{s.tick} grid steps; {executed} wheel-target paths; ideal-position geometry check passed.')
if __name__=='__main__':run(int(sys.argv[1]) if len(sys.argv)>1 else 12000)
