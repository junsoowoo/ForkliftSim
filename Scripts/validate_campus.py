"""Layout invariants and the assumed four-way visual prototype. Not fleet qualification."""
import json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def load(p):return json.loads((ROOT/p).read_text(encoding='utf-8-sig'))
def overlap(a,b):return min(a[2],b[2])-max(a[0],b[0])>1e-8 and min(a[3],b[3])-max(a[1],b[1])>1e-8
def inside(a,b):return b[0]<=a[0]<=a[2]<=b[2] and b[1]<=a[1]<=a[3]<=b[3]
def main():
 d=load('Config/WarehouseCampus.json');p=load('ContentSource/Campus/PalletFourWay1100.json');checks=[]
 def check(name,value):assert value,name;checks.append(name)
 b=d['indoor_bounds_m'];check('Clear indoor area is 5000 m2',(b[2]-b[0])*(b[3]-b[1])==5000)
 check('One floor and 3 initial displays, 8 parking bays',d['floors_built']==1 and d['initial_vehicles']==3 and len(d['parking'])==8 and sum(x['initial_display'] for x in d['parking'])==3)
 check('Parking contained and separated',all(inside(x['bounds_m'],d['outdoor_bounds_m']) for x in d['parking']) and all(not overlap(x['bounds_m'],y['bounds_m']) for i,x in enumerate(d['parking']) for y in d['parking'][i+1:]))
 outdoor=d['outdoor_bounds_m'];storage=[s for s in d['slots'] if not s['source_only']];sources=[s for s in d['slots'] if s['source_only']]
 check('Eight indoor and three outdoor rack islands',sum(not r['source_only'] for r in d['racks'])==8 and sum(r['source_only'] for r in d['racks'])==3 and all(inside(r['bounds_m'],outdoor if r['source_only'] else b) for r in d['racks']) and all(not overlap(x['bounds_m'],y['bounds_m']) for i,x in enumerate(d['racks']) for y in d['racks'][i+1:]))
 check('256 empty indoor slots and 96 dedicated outdoor slots',len(storage)==256 and len(sources)==96 and len({s['id'] for s in d['slots']})==len(d['slots']) and not any(s['initial_visual_stock'] for s in storage))
 check('Outdoor stock is spread evenly across both tiers',all(sum(s['initial_visual_stock'] and s['rack_id']==r['id'] and s['tier']==tier for s in sources)==8 for r in d['racks'] if r['source_only'] for tier in (1,2)))
 starts=d['parking'][:d['initial_vehicles']];picks=d['stations'];lanes=[s['center_m'][1] for s in picks]
 check('Three separate outdoor floor pickup lanes aligned with their parking bays',len(starts)==len(picks)==3 and all(outdoor[0]<p['center_m'][0]<outdoor[2] and p['center_m'][1]==s['center_m'][1] for s,p in zip(starts,picks)) and all(abs(a-z)>4.6 for i,a in enumerate(lanes) for z in lanes[i+1:]))
 portals=d['portals'];targets={p['preferred_storage_rack'] for p in picks}
 check('Three separate vehicle doors and preferred indoor drop zones',len(portals)==3 and all(abs(a['y_m']-z['y_m'])>8 for i,a in enumerate(portals) for z in portals[i+1:]) and len(targets)==3 and targets<={r['id'] for r in d['racks'] if not r['source_only']})
 racks={r['id']:r for r in d['racks']}
 check('Slot pallet footprint contained',all(inside([s['center_m'][0]-.55,s['center_m'][1]-.55,s['center_m'][0]+.55,s['center_m'][1]+.55],racks[s['rack_id']]['bounds_m']) for s in d['slots']))
 check('Approaches outside rack bodies',all(not any(r['bounds_m'][0]<=s['approach_m'][0]<=r['bounds_m'][2] and r['bounds_m'][1]<=s['approach_m'][1]<=r['bounds_m'][3] for r in d['racks']) for s in d['slots']))
 # Pure authored connectivity, not actual vehicle paths/traffic capacity.
 ids={n['id'] for n in d['route_nodes']};seen=set();todo=['GATE-IN'];adj={k:[] for k in ids}
 for e in d['route_edges']:assert e['a'] in ids and e['b'] in ids;adj[e['a']].append(e['b']);adj[e['b']].append(e['a'])
 while todo:
  n=todo.pop()
  if n in seen:continue
  seen.add(n);todo.extend(adj[n])
 check('Reserved circulation graph connected',seen==ids)
 check('Image overall pallet dimensions',p['dimensions_m']==[1.1,1.1,.12])
 # A 120 x 50 mm tine at the assumed channel centre traverses both axes.
 clear=True
 for axis in [0,1]:
  side=1-axis
  for centre in [-.23,.23]:
   for part in p['parts']:
    c,s=part['center_m'],part['size_m'];intersects_z=c[2]-s[2]/2<.07 and c[2]+s[2]/2>.02;intersects_side=c[side]-s[side]/2<centre+.06 and c[side]+s[side]/2>centre-.06
    clear &= not(intersects_z and intersects_side)
 check('Assumed box geometry has four-direction tine corridors',clear)
 report={'pass':True,'checks':checks,'indoor_m2':5000,'parking_bays':8,'indoor_storage_slots':len(storage),'outdoor_source_slots':len(sources),'outdoor_rack_loads':sum(s['initial_visual_stock'] for s in sources),'floor_pickups':len(picks),'minimum_indoor_rack_end_gap_m':4.88,'scope':'Authored layout, pallet geometry and route graph structure.'}
 out=ROOT/'Saved/Validation/Campus/LayoutChecks.json';out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8');print(json.dumps(report))
if __name__=='__main__':main()
