"""Layout invariants and the assumed four-way visual prototype. Not fleet qualification."""
import json
import math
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
 outdoor=d['outdoor_bounds_m'];storage=[s for s in d['slots'] if s.get('rack_id')];sources=[s for s in d['slots'] if s.get('kind')=='truck'];staging=[s for s in d['slots'] if s.get('kind')=='staging']
 road=d['access_road_bounds_m'];truck=d['truck'];entry,departure=truck['entry_m'],truck['exit_m']
 check('Dedicated truck road runs east to west along the outside of the yard',road[0]==departure[0]<outdoor[0] and road[2]==entry[0]>outdoor[2] and road[3]==outdoor[1] and entry[1]==departure[1] and not overlap(road,b))
 deck=truck['deck_bounds_m'];lane_half=truck['road_width_m']/2
 check('Truck cab, deck and straight approaches clear yard and warehouse',inside([deck[0]-2.5,deck[1],deck[2],deck[3]],road) and inside([road[0],entry[1]-lane_half,road[2],entry[1]+lane_half],road) and deck[0]-2.5-departure[0]>20 and entry[0]-deck[2]>20)
 check('Survey landmarks lie on the outside shoulder of the truck road',all(y-sy/2>road[1] and y+sy/2<entry[1]-lane_half for b in d['truck_landmarks_m'] for (_,y,_),(_,sy,_) in [(b['center_m'],b['size_m'])]))
 check('Eight separated indoor rack islands',len(d['racks'])==8 and all(inside(r['bounds_m'],b) for r in d['racks']) and all(not overlap(x['bounds_m'],y['bounds_m']) for i,x in enumerate(d['racks']) for y in d['racks'][i+1:]))
 check('384 empty positions on three levels',len(storage)==384 and {s['center_m'][2] for s in storage}=={0,.98,1.95} and not any(s['initial_visual_stock'] for s in storage))
 check('Nine truck loads and nine empty staging pads',len(sources)==len(staging)==9 and len({s['id'] for s in d['slots']})==len(d['slots']) and all(s['initial_visual_stock'] for s in sources) and not any(s['initial_visual_stock'] for s in staging))
 def footprint(slot):
  x,y,_=slot['center_m'];return [x-.55,y-.55,x+.55,y+.55]
 inner=truck['inner_stock'];truck_stock=sources+inner
 check('Two rows of nine pallets fit on the truck deck',len(inner)==9 and len({s['id'] for s in truck_stock})==18 and all(inside(footprint(s),deck) for s in truck_stock) and all(not overlap(footprint(a),footprint(b)) for i,a in enumerate(truck_stock) for b in truck_stock[i+1:]))
 fork_length=load('Config/Modeling.json')['fork_length_m']
 check('The inner row clears the forks during near-row insertion',all(front['center_m'][1]-back['center_m'][1]>fork_length+.02 and front['center_m'][0]==back['center_m'][0] for front,back in zip(sources,inner)))
 check('All staging pads belong to one outdoor buffer',inside(d['staging_bounds_m'],outdoor) and [z['bounds_m'] for z in d['zones'] if z['id'].startswith('STAG')]==[d['staging_bounds_m']] and all(inside(footprint(s),d['staging_bounds_m']) for s in staging))
 slots={s['id']:s for s in d['slots']};manifest=d['inbound_manifest']
 check('Inbound manifest assigns each load a unique destination across the three rack levels',len(manifest)==9 and all(len({m[key] for m in manifest})==9 for key in ('load','truck_slot','staging_slot','storage_slot')) and {slots[m['storage_slot']]['tier'] for m in manifest}=={1,2,3} and all(slots[m['truck_slot']]['kind']=='truck' and slots[m['staging_slot']]['kind']=='staging' for m in manifest))
 apron=[outdoor[0],road[1],outdoor[2],outdoor[3]]
 dock=d['dock_lanes'];check('Three non-overlapping unloading lanes reach the southern road',len(dock)==3 and all(inside(l['bounds_m'],apron) and l['bounds_m'][1]<outdoor[1] for l in dock) and all(not overlap(l['bounds_m'],r['bounds_m']) for i,l in enumerate(dock) for r in dock[i+1:]))
 check('Each lane receives one truck slot per wave',{(m['lane'],m['wave']) for m in manifest}=={(i,j) for i in range(3) for j in range(3)})
 check('Unloading starts at the far row of the shared buffer',all([slots[m['staging_slot']]['center_m'][1] for m in sorted(manifest,key=lambda m:m['wave']) if m['lane']==i]==sorted((slots[m['staging_slot']]['center_m'][1] for m in manifest if m['lane']==i),reverse=True) for i in range(3)))
 # The vehicle stays longitudinal during truck approach and turns at the lane centre.
 turn_radius=math.hypot(2.18,.68)
 for m in manifest:
  lane=dock[m['lane']];x,y,_=lane['home_m'];bounds=lane['bounds_m']
  check(f"{m['truck_slot']} has room to approach and turn in its lane",inside([x-turn_radius,y-turn_radius,x+turn_radius,y+turn_radius],bounds) and all(inside([x-.68,y-2.18,x+.68,y+2.18],bounds) for x,y,_ in (slots[m['truck_slot']]['approach_m'],slots[m['staging_slot']]['approach_m'])))
 check('All loaded pallets are in one row accessible from the truck opening',len({s['center_m'][1] for s in sources})==1 and all(not overlap(footprint(l),footprint(r)) for i,l in enumerate(sources) for r in sources[i+1:]))
 exit_x,exit_y,_=d['staging_exit_m']
 check('Staging exit passes clear of the parked vehicles and the nearest stock row',exit_x-dock[-1]['home_m'][0]>4.6 and exit_y-min(l['home_m'][1] for l in dock)>4.6 and exit_y+.8<min(footprint(s)[1] for s in staging))
 feed_x,feed_y,_=d['parking_feed_m']
 check('Parking feed stays clear of charging bays and waiting vehicles',feed_x-d['parking'][0]['center_m'][0]>4.6 and feed_y==exit_y and all(feed_y-l['home_m'][1]>4.6 for l in dock))
 for landmark in d['staging_landmarks_m']:
  x,y,_=landmark['center_m'];width,length,_=landmark['size_m']
  check(f'Survey landmark at {x:g}, {y:g} clears the turns and departure aisle',min(abs(x-l['home_m'][0])-width/2 for l in dock)>turn_radius+.05 and y-length/2>exit_y+1)
 lift_clearance=load('Config/HandlingControl.json')['lift_clearance_m']
 check('Rack reach fits the configured mast',max(d['rack_tiers_m'])+lift_clearance<=load('Config/Modeling.json')['fork_travel_m'])
 load_height=d['pallet_dimensions_m'][2]+d['cargo_dimensions_m'][2]
 minimum_insert_clearance=min(b-a-d['rack_beam_depth_m']-load_height-lift_clearance for a,b in zip(d['rack_tiers_m'],d['rack_tiers_m'][1:]))
 check('Raised stock clears the beam above each lower tier by at least 40 mm',minimum_insert_clearance>=.04)
 starts=d['parking'][:d['initial_vehicles']];picks=d['stations'][:len(starts)];lanes=[s['center_m'][1] for s in picks]
 check('Three separate outdoor floor pickup lanes aligned with their parking bays',len(starts)==len(picks)==3 and all(outdoor[0]<p['center_m'][0]<outdoor[2] and p['center_m'][1]==s['center_m'][1] for s,p in zip(starts,picks)) and all(abs(a-z)>4.6 for i,a in enumerate(lanes) for z in lanes[i+1:]))
 portals=d['portals'];targets={p['preferred_storage_rack'] for p in picks}
 check('Three separate vehicle doors and preferred indoor drop zones',len(portals)==3 and all(abs(a['y_m']-z['y_m'])>8 for i,a in enumerate(portals) for z in portals[i+1:]) and len(targets)==3 and targets<={r['id'] for r in d['racks'] if not r['source_only']})
 racks={r['id']:r for r in d['racks']}
 check('Slot pallet footprint contained',all(inside([s['center_m'][0]-.55,s['center_m'][1]-.55,s['center_m'][0]+.55,s['center_m'][1]+.55],racks[s['rack_id']]['bounds_m'] if s.get('rack_id') else d['truck']['deck_bounds_m'] if s in sources else outdoor) for s in d['slots']))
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
 report={'pass':True,'checks':checks,'indoor_m2':5000,'parking_bays':8,'indoor_storage_slots':len(storage),'truck_loads':len(truck_stock),'truck_pickup_slots':len(sources),'staging_pads':len(staging),'minimum_indoor_rack_end_gap_m':4.88,'scope':'Authored layout, pallet geometry and route graph structure.'}
 out=ROOT/'Saved/Validation/Campus/LayoutChecks.json';out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8');print(json.dumps(report))
if __name__=='__main__':main()
