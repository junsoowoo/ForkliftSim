"""Authoring floorplan from the actual map's shared metre-space layout."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
ROOT=Path(__file__).resolve().parents[1];d=json.loads((ROOT/'Config/WarehouseCampus.json').read_text());fig,ax=plt.subplots(figsize=(15,8),constrained_layout=True)
road=d['access_road_bounds_m'];ax.add_patch(Rectangle((road[0],road[1]),road[2]-road[0],-road[1],color='#bdc8cb'));ax.add_patch(Rectangle((-40,0),40,50,color='#d8dfdf'));ax.add_patch(Rectangle((0,0),100,50,facecolor='#f1f2ed',edgecolor='#283d42',lw=2));ax.add_patch(Rectangle((14,22),86,6,color='#dee5cf'));ax.add_patch(Rectangle((14,3),8,44,color='#dee5cf'))
colors={'Blue':'#9dc6d6','Green':'#a9cfb8','Orange':'#e4b487','Purple':'#bdb0d3','Dark':'#aeb8be'}
for z in d['zones']:
 x0,y0,x1,y1=z['bounds_m'];ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,facecolor=colors[z['color']],edgecolor='white'))
 label={'LIFT':'FUTURE\nLIFT','STAIR':'FUTURE\nSTAIR','RESERVE':'SERVICE\nRESERVE','TRUCK':'WINGBODY SIDE UNLOAD'}.get(z['id'],z['name'].replace(' / ','\n'))
 label_y=y1+1.1 if z['id']=='STAGING' else y0-1.0 if z['id']=='TRUCK' else (y0+y1)/2
 ax.text((x0+x1)/2,label_y,label,ha='center',va='center',fontsize=6.5)
for p in d['parking']:
 x0,y0,x1,y1=p['bounds_m'];ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,facecolor='#498b9c' if p['initial_display'] else '#b6c6ca',edgecolor='white'));ax.text((x0+x1)/2,(y0+y1)/2,p['id']+(' / start' if p['initial_display'] else ' / charge'),ha='center',va='center',fontsize=7)
for r in d['racks']:
 x0,y0,x1,y1=r['bounds_m'];ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,color='#b47832' if r['source_only'] else '#4c6b79'));ax.text((x0+x1)/2,y1+1.3,r['id']+' / 48 slots',ha='center',fontsize=8)
 for i in range(1,4):ax.plot([x0+3*i]*2,[y0,y1],color='white',lw=.6)
x0,y0,x1,y1=d['truck']['deck_bounds_m']
ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,facecolor='#485960',edgecolor='white'))
for p in d['truck']['inner_stock']:
 x,y,_=p['center_m'];ax.add_patch(Rectangle((x-.55,y-.55),1.1,1.1,color='#c89555'))
for p in d['slots']:
 if p.get('kind')=='truck':
  x,y,_=p['center_m'];ax.add_patch(Rectangle((x-.55,y-.55),1.1,1.1,color='#e7b16c'))
 if p.get('kind')=='staging':
  x,y,_=p['center_m'];ax.add_patch(Rectangle((x-.55,y-.55),1.1,1.1,facecolor='none',edgecolor='white',lw=1))
for i,lane in enumerate(d['dock_lanes'],1):
 x0,y0,x1,y1=lane['bounds_m'];x,y,_=lane['home_m'];ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,facecolor='none',edgecolor='#498b9c',linestyle='--',lw=.7));ax.add_patch(Rectangle((x-.65,y-1.3),1.3,2.6,facecolor='none',edgecolor='#356b7c'));ax.text(x,y,str(i),ha='center',va='center',fontsize=7,color='#356b7c')
for landmark in d['staging_landmarks_m']:
 x,y,_=landmark['center_m'];w,h,_=landmark['size_m'];ax.add_patch(Rectangle((x-w/2,y-h/2),w,h,facecolor='#80653d',edgecolor='none'))
x0,y0,x1,y1=d['staging_bounds_m']
ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,fill=False,edgecolor='#9e5b27',lw=1.2))
for portal in d['portals']:
 y=portal['y_m'];ax.plot([0,0],[y-4,y+4],color='#edf0e9',lw=5);ax.annotate('',xy=(0,y),xytext=(-6.4,y),arrowprops={'arrowstyle':'<->','color':'#356b7c'});ax.text(-3.2,y+1.0,portal['name'],va='bottom',ha='center',fontsize=7)
truck=d['truck'];y=truck['entry_m'][1]
for a,b,label in [(20,-7,'TRUCK ENTRY'),(-29,-65,'TRUCK EXIT')]:
 ax.annotate('',xy=(b,y),xytext=(a,y),arrowprops={'arrowstyle':'->','color':'#344b52','lw':1.4});ax.text((a+b)/2,y-2.7,label,ha='center',fontsize=7)
feed_x,feed_y,_=d['parking_feed_m'];ax.annotate('',xy=(feed_x,feed_y),xytext=(feed_x,41),arrowprops={'arrowstyle':'->','color':'#498b9c','lw':1,'linestyle':'--'})
ax.text(56,25,'6 m MAIN TRANSFER SPINE',ha='center',va='center',fontsize=11,color='#425b48');ax.text(-20,54,'YARD  2,000 m²',ha='center',fontsize=13,weight='bold',color='#344b52');ax.text(50,54,'F1 INTERIOR  100 × 50 m = 5,000 m²',ha='center',fontsize=15,weight='bold');ax.text(50,-8,'384 indoor storage slots, initially empty',ha='center',fontsize=9)
ax.set(xlim=(road[0]-2,103),ylim=(-14,57),xlabel='Metres / X',ylabel='Metres / Y');ax.set_aspect('equal');ax.grid(alpha=.12);fig.suptitle('ForkliftSim | truck through-road and warehouse',fontsize=13);(ROOT/'Docs').mkdir(exist_ok=True);fig.savefig(ROOT/'Docs/WarehouseCampusPlan.png',dpi=170);plt.close(fig)
