from pathlib import Path
import sys
import xml.etree.ElementTree as ET
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'planner'))
from scene import STARTS,MINERALS,xy,cell,occupancy,BASE
for xml in sorted((root/'experiments').glob('*.argos')):
    config=ET.parse(xml).getroot()
    layout=config.find('loop_functions').get('layout')
    bots=config.findall('arena/e-puck')
    assert len(bots)==len(STARTS)==20
    for i,bot in enumerate(bots):
        assert bot.get('id')==f'ep{i}'
        pos=list(map(float,bot.find('body').get('position').split(',')))
        assert all(abs(a-b)<1e-7 for a,b in zip(pos,xy(STARTS[i])))
        assert cell(STARTS[i])==BASE
    blocked=set()
    for box in config.findall('arena/box'):
        x,y,z=map(float,box.find('body').get('position').split(','))
        width=int(box.get('size').split(',')[0])
        for i in range(width):blocked.add((int(x+25-width/2)+i,int(y+24.5)))
    assert blocked==occupancy(layout)
    assert len(set(map(cell,MINERALS))-blocked)==15
    print(xml.name,'OK')
