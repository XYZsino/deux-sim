"""World-frame furniture proxies and collision-free planar waypoints."""
from heapq import heappop, heappush
from itertools import combinations
import numpy as np
from shapely.geometry import box, LineString, Point
from shapely.ops import unary_union
import robosimstudio as rss

# Footprints bound the FBX seats, tabletops and vertical faces, in metres.
# Box columns conservatively enclose the feet and the space below seats.
def furniture():
    rows=[
        ("west_bench",.03,-12.20,1.18,-8.50,.64),
        ("south_bench",1.18,-12.14,4.02,-11.60,.64),
        ("window_bar",.63,-5.41,6.03,-4.91,.83),
        ("return_cart",4.18,-8.33,4.60,-8.01,.82),
        ("west_column",.63,-8.50,1.43,-7.55,3.20),
        ("south_wall",.0,-12.25,6.65,-12.20,3.15),
        ("west_wall",-.02,-12.2,.04,-4.91,3.15),
        ("north_wall",.03,-4.92,6.68,-4.86,3.15),
        ("east_wall",6.58,-12.2,6.66,-4.9,2.65),
        ("red_wall",3.29,-11.99,6.80,-11.93,3.09),
        ("red_bench",4.85,-11.98,6.33,-11.53,.57),
        ("service_cabinet",6.03,-8.21,6.58,-7.17,.99),
    ]
    for label, xs, y in [
        ("south_seat",[1.805,2.35,2.905,3.455],-8.70),
        ("north_seat",[1.815,2.36,2.915,3.46],-7.34),
        ("window_seat",[1.365,1.915,2.465,3.015,3.565,4.115,4.665,5.215],-5.57),
    ]:
        for i,x in enumerate(xs):
            rows.append((f"{label}_{i}",x-.18,y-.18,x+.18,y+.18,.51))
    return rows

def configure(scene, origin, goal):
    rows=furniture()
    for name,x0,y0,x1,y1,top in rows:
        scene.add(rss.slab(name=name,at=((x0+x1)/2,(y0+y1)/2,(top+.09)/2),
                           half=((x1-x0)/2,(y1-y0)/2,(top-.09)/2),visible=False))
    # Existing physical table and pickup counter, including its front lip.
    bounds=[box(x0,y0,x1,y1) for _,x0,y0,x1,y1,_ in rows]
    bounds += [box(1.4281,-8.5002,3.9281,-7.5502),
               box(origin[0]+.41,origin[1]-1.47,origin[0]+1.79,origin[1]+1.47)]
    start=np.asarray(origin[:2])
    retreat=start+[-.26,0]
    assert all(not LineString([start,retreat]).intersects(box(*(
        np.asarray(g.bounds)+[-.326-.032,-.264-.032,.321+.032,.264+.032]))) for g in bounds)
    # Circumscribed chassis radius covers all yaw angles during the turn.
    radius=.455
    forbidden=unary_union([g.buffer(radius,quad_segs=8) for g in bounds])
    # Use a slightly larger hull for candidate corners so edges clear forbidden.
    guides=unary_union([g.buffer(radius+.012,join_style="mitre") for g in bounds])
    candidates=[tuple(retreat),tuple(goal)]
    for poly in getattr(guides,"geoms",[guides]):
        for ring in [poly.exterior,*poly.interiors]:
            candidates.extend(p for p in list(ring.coords)[:-1]
                              if .25<p[0]<6.35 and -11.85<p[1]<-5.25)
    edges=[[] for _ in candidates]
    for i,j in combinations(range(len(candidates)),2):
        segment=LineString([candidates[i],candidates[j]])
        if segment.disjoint(forbidden):
            edges[i].append((segment.length,j));edges[j].append((segment.length,i))
    pending=[(0.,0,[])];visited=set()
    while pending:
        distance,i,prev=heappop(pending)
        if i in visited:continue
        visited.add(i)
        path=prev+[i]
        if i==1:
            return [start,*[np.array(candidates[k]) for k in path]],bounds
        for cost,j in edges[i]:
            if j not in visited:heappush(pending,(distance+cost,j,path))
    raise ValueError("No collision-free route to the café table")
