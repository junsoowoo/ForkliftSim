"""Authored metre-space layout, shared by the Unreal builder and geometric review."""
import json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def make():
 road=[-68,-12,22,0]
 d={'schema':1,'map':'/Game/Maps/WarehouseCampus','stage':'authored layout; runtime fleet physics, perception and dispatch are owned by CampusOperations','indoor_bounds_m':[0,0,100,50],'indoor_area_m2':5000,'outdoor_bounds_m':[-40,0,0,50],'outdoor_area_m2':2000,'access_road_bounds_m':road,'access_road_area_m2':(road[2]-road[0])*(road[3]-road[1]),'wall_height_m':6,'minimum_overhead_clearance_m':5.79,'future_floor_pitch_m':7,'floors_built':1,'initial_vehicles':3,'parking_capacity':8,'pallet_dimensions_m':[1.1,1.1,.12],'rack_tiers_m':[.35,1.95],'zones':[], 'parking':[], 'racks':[], 'slots':[], 'stations':[], 'route_nodes':[], 'route_edges':[]}
 def zone(id,name,box,color):d['zones'].append({'id':id,'name':name,'bounds_m':box,'color':color})
 def apron_y(y):return round(y-23,2)
 def apron_box(x0,y0,x1,y1):return [x0,apron_y(y0),x1,apron_y(y1)]
 zone('IN','INBOUND / CHECK',[2,4,12,8],'Blue');zone('OUT','OUTBOUND / DISPATCH',[2,28.5,12,33.5],'Green');zone('HOLD','HOLD / DAMAGED',[24,2.5,36,6.5],'Orange');zone('EMPTY','EMPTY PALLETS',[40,2.5,52,6.5],'Blue')
 zone('SERVICE','SERVICE / RECOVERY',[-39,.25,-28,2.5],'Orange');zone('LIFT','FUTURE GOODS LIFT',[2,42,8,49],'Purple');zone('STAIR','FUTURE STAIR / LOBBY',[9,42,13,49],'Purple');zone('RESERVE','FUTURE FLOOR SERVICES',[16,46,22,49],'Purple')
 d['rack_tiers_m']=[0,.98,1.95]
 d['rack_beam_depth_m']=.20
 d['cargo_dimensions_m']=[.85,.85,.50]
 zone('TRUCK','WINGBODY / UNLOAD',apron_box(-27,15.8,-8.1,21.3),'Dark')
 d['truck']={'deck_m':.90,'deck_bounds_m':apron_box(-23.7,16.8,-8.8,19.35),'docked':True,
   'entry_m':[road[2],apron_y(18.075)],'exit_m':[road[0],apron_y(18.075)],'road_width_m':6.0,'inner_stock':[]}
 d['truck_landmarks_m']=[{'center_m':[x,y,.35],'size_m':[1.45,.88,.7]}
    for x,y in [(-22.4,-9.35),(-18.9,-10.08),(-14.3,-9.42),(-10.4,-10.05)]]
 d['inbound_manifest']=[]
 pickup_lanes=[5,23,41]
 for i,y in enumerate(pickup_lanes+[11,17,29,35,47],1):d['parking'].append({'id':f'P{i:02}','center_m':[-32,y],'bounds_m':[-36,y-2,-28,y+2],'initial_display':i<=3,'charging_reserved':True})
 def add_rack(rid,x,y,source_only=False):
  d['racks'].append({'id':rid,'bounds_m':[x,y-1.4,x+12,y+1.4],'bays':4,'tier_heights_m':d['rack_tiers_m'],'back_to_back':True,'source_only':source_only})
  for bay in range(4):
   for side in [-1,1]:
    for tier,h in enumerate(d['rack_tiers_m'],1):
     for sub,dx in enumerate([.75,2.25],1):
      # Lower tiers need room for the carriage crossbar under the tier above.
      reach=.83 if tier<len(d['rack_tiers_m']) else .73
      sid=f'{rid}-B{bay+1}-{"S" if side<0 else "N"}-L{tier}-{sub}';p=[x+3*bay+dx,y+side*reach,h]
      d['slots'].append({'id':sid,'rack_id':rid,'center_m':p,'approach_m':[p[0],y+side*4.,0],'approach_yaw_deg':90 if side<0 else -90,'tier':tier,'source_only':source_only,'initial_visual_stock':source_only and sub==1})
 for row,y in [('S',12),('N',38)]:
  for col,x in enumerate([26,43,60,77],1):
   add_rack(f'{row}{col:02}',x,y)
 d['staging_bounds_m']=apron_box(-23.5,31.65,-9,40.35)
 d['staging_exit_m']=[-5.6,apron_y(30.7),0]
 d['parking_feed_m']=[-27.25,apron_y(30.7),0]
 zone('STAGING','INBOUND STAGING',d['staging_bounds_m'],'Orange')
 lane_centers=[-21.2,-16.25,-11.3]
 d['dock_lanes']=[{'home_m':[x,apron_y(25.75),0],'bounds_m':apron_box(x-2.45,17.4,x+2.45,40.25)} for x in lane_centers]
 d['staging_landmarks_m']=[{'center_m':[(a+b)/2,apron_y(y),.35],'size_m':[.24,1.45,.7]}
    for a,b in zip(lane_centers,lane_centers[1:]) for y in [33.6,37.4]]
 d['staging_landmarks_m'] += [{'center_m':[x,apron_y(y),.35],'size_m':[.72,1.65,.7]}
    for x,y in [(-24.45,33.3),(-24.5,37.7),(-8.15,34.5),(-7.9,38.3)]]
 rack_faces=['S01-B2-S','S02-B2-N','N01-B2-N']
 for wave,(shift,y) in enumerate(zip([0,-1.65,1.65],[39.2,36.0,32.8])):
  for lane,(x,rack) in enumerate(zip(lane_centers,rack_faces)):
   i=wave*len(lane_centers)+lane+1;truck=f'WING-{i:02}';stage=f'STAGE-{i:02}';pickup_x=x+shift
   d['slots'].append({'id':truck,'kind':'truck','center_m':[pickup_x,apron_y(18.68),d['truck']['deck_m']], 'approach_m':[pickup_x,apron_y(21.65),0],'approach_yaw_deg':-90,'tier':0,'source_only':True,'initial_visual_stock':True})
   d['truck']['inner_stock'].append({'id':f'WING-INNER-{i:02}','center_m':[pickup_x,apron_y(17.43),d['truck']['deck_m']]})
   d['slots'].append({'id':stage,'kind':'staging','center_m':[x,apron_y(y),0], 'approach_m':[x,apron_y(y-3.25),0],'approach_yaw_deg':90,'tier':0,'source_only':False,'initial_visual_stock':False})
   d['inbound_manifest'].append({'load':'LOAD-'+truck,'truck_slot':truck,'staging_slot':stage,'storage_slot':f'{rack}-L{1+(lane+wave)%3}-1','lane':lane,'wave':wave})
 for i,y in enumerate(pickup_lanes+[8,12,16,28,32,36,45],1):
  d['stations'].append({'id':f'PICK-{i:02}','kind':'test_floor_pickup','center_m':[-21,y,0],'preferred_storage_rack':['S01','S02','N01'][i-1] if i<=3 else '', 'entry_directions_deg':[0,90,180,270]})
 d['portals']=[{'node':'GATE-IN','y_m':12,'name':'SOUTH'}, {'node':'GATE-MID','y_m':25,'name':'CENTRAL'}, {'node':'GATE-OUT','y_m':38,'name':'NORTH'}]
 for portal in d['portals']:d['route_nodes'].append({'id':portal['node'],'xy_m':[0,portal['y_m']]})
 for id,p in [('PARK-ROAD',[-20,25]),('PARK-IN',[-20,12]),('PARK-OUT',[-20,38]),('ENTRY',[18,12]),('EXIT',[18,38])]:d['route_nodes'].append({'id':id,'xy_m':p})
 for x in [18,40.5,57.5,74.5,96]:
  for y in [7,17,25,33,43]:d['route_nodes'].append({'id':f'N{x:g}_{y:g}','xy_m':[x,y]})
 yard_rows=[2,6,10,12,16,20,21.65,25,29.5,34.6,38,40.8,44,48]
 for y in yard_rows:d['route_nodes'].append({'id':f'YARD-{y:02}','xy_m':[-18,y]})
 west_rows=[5,12,17,23,25,38,41]
 for y in west_rows:d['route_nodes'].append({'id':f'YARD-WEST-{y:02}','xy_m':[-24,y]})
 def edge(a,b,width):d['route_edges'].append({'a':a,'b':b,'nominal_width_m':width,'source':'authored circulation; usable width checked against the surveyed footprint at runtime'})
 for a,b in zip(yard_rows,yard_rows[1:]):edge(f'YARD-{a:02}',f'YARD-{b:02}',5)
 for a,b in zip(west_rows,west_rows[1:]):edge(f'YARD-WEST-{a:02}',f'YARD-WEST-{b:02}',5)
 for node,y in [('PARK-IN',12),('PARK-ROAD',25),('PARK-OUT',38)]:edge(node,f'YARD-{y:02}',5)
 for node,y in [('PARK-IN',12),('PARK-ROAD',25),('PARK-OUT',38)]:edge(node,f'YARD-WEST-{y:02}',5)
 for x in [18,40.5,57.5,74.5,96]:
  for a,b in zip([7,17,25,33],[17,25,33,43]):edge(f'N{x:g}_{a}',f'N{x:g}_{b}',8 if x in [18,96] else 5)
 for y in [7,17,25,33,43]:
  for a,b in zip([18,40.5,57.5,74.5],[40.5,57.5,74.5,96]):edge(f'N{a:g}_{y}',f'N{b:g}_{y}',6 if y==25 else 4)
 edge('GATE-IN','ENTRY',8);edge('GATE-MID','N18_25',8);edge('GATE-MID','PARK-ROAD',8);edge('GATE-OUT','EXIT',8)
 for a,b in [('PARK-ROAD','PARK-IN'),('PARK-ROAD','PARK-OUT'),('PARK-IN','GATE-IN'),('GATE-OUT','PARK-OUT'),('ENTRY','N18_7'),('ENTRY','N18_17'),('EXIT','N18_33'),('EXIT','N18_43')]:edge(a,b,8)
 return d
if __name__=='__main__':
 d=make();p=ROOT/'Config/WarehouseCampus.json';p.write_text(json.dumps(d,indent=2)+'\n',encoding='utf-8');print(f'CAMPUS_LAYOUT indoor={d["indoor_area_m2"]}m2 outdoor={d["outdoor_area_m2"]}m2 racks={len(d["racks"])} slots={len(d["slots"])} parking={len(d["parking"])}')
