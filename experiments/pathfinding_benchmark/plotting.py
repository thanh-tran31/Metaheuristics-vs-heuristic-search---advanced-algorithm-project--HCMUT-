"""Self-contained SVGs. Coordinates and measurements come from stored attempts."""
import math
import xml.etree.ElementTree as ET

COLORS={"astar":"#205eaf","theta_star":"#10796c","aco":"#ad500b"}
LABEL={"astar":"A*","theta_star":"Theta*","aco":"ACO"}


def child(root,tag,**attrs):
    return ET.SubElement(root,tag,{k.replace("_","-"):str(v) for k,v in attrs.items()})


def label(root,x,y,value,**attrs):
    child(root,"text",x=x,y=y,**attrs).text=str(value)


def canvas(w,h,title):
    root=ET.Element("svg",xmlns="http://www.w3.org/2000/svg",viewBox=f"0 0 {w} {h}",
                    attrib={"font-family":"system-ui,sans-serif","font-size":"13"})
    child(root,"title").text=title
    child(root,"rect",width=w,height=h,fill="white")
    label(root,12,23,title,font_weight="bold")
    return root


def route_figure(file,case,grid,samples,zoom=False):
    x0=y0=0
    x1,y1=case["width"],case["height"]
    if zoom:
        x0,x1,y0,y1=19,27,6,20
    w=300
    scale=min(248/(x1-x0),248/(y1-y0))
    columns=min(3,len(samples))
    height=365*math.ceil(len(samples)/columns)+27
    root=canvas(w*columns,height,case["case_id"]+(" · chi tiết LOS" if zoom else ""))
    for i,r in enumerate(samples):
        offset=(i//columns)*365
        left,top=(i%columns)*w+18,62+offset
        def coord(p):
            return left+(p[0]-x0+.5)*scale,top+(p[1]-y0+.5)*scale
        label(root,left,46+offset,f"{LABEL[r['algorithm']]} · {r['config']} · "+(
            f"seed {r['seed']}" if r['seed'] is not None else f"lần {r['rep']}"))
        child(root,"rect",x=left,y=top,width=(x1-x0)*scale,height=(y1-y0)*scale,fill="#edf2f4")
        for y in range(y0,y1):
            for x in range(x0,x1):
                if grid[y][x]:
                    child(root,"rect",x=left+(x-x0)*scale,y=top+(y-y0)*scale,
                          width=scale,height=scale,fill="#465563")
        for route,col,dash in ((r["path"],COLORS[r["algorithm"]],"none"),
                               (case["oracle_route"],"#85359d","4 3")):
            if route:
                pts=" ".join(f"{x:.2f},{y:.2f}" for x,y in map(coord,route))
                child(root,"polyline",points=pts,fill="none",stroke=col,stroke_width=2,stroke_dasharray=dash)
        for p,col in ((case["start"],"#175722"),(case["goal"],"#b52947")):
            x,y=coord(p)
            child(root,"circle",cx=x,cy=y,r=3.3,fill=col,stroke="white")
        if zoom and r["algorithm"]=="theta_star" and r["path"]:
            for obstacle in ((23,14),(22,16)):
                x,y=coord(obstacle)
                label(root,x-10,y+4,tuple(obstacle),text_anchor="end",fill="#465563")
            for p in r["path"][1:-1]:
                x,y=coord(p)
                label(root,x+4,y,tuple(p),fill=COLORS["theta_star"])
        length="—" if r["length"] is None else f"{r['length']:.3f}"
        label(root,left,330+offset,f"{r['outcome']} · L={length} ô · {r['ms']:.3f} ms")
        label(root,left,350+offset,f"S {tuple(case['start'])}    G {tuple(case['goal'])}")
    if case["oracle_route"]:
        label(root,18,height-7,"Nét đứt tím: đường tham chiếu V")
    ET.ElementTree(root).write(file,encoding="utf-8",xml_declaration=True)


def chart(file,title,panels):
    """One independently scaled column per metric; explicit units and missing markers."""
    height=85+24*max(len(items) for _,items in panels)
    width=430
    columns=min(2,len(panels))
    root=canvas(width*columns,30+height*math.ceil(len(panels)/columns),title)
    for i,(unit,items) in enumerate(panels):
        left=(i%columns)*width+12
        top=(i//columns)*height+30
        vals=[v for _,_,v in items if v is not None]
        low=min([0,*vals])
        high=max([0,*vals])
        use_log="ms" in unit and vals and min(vals)>0 and max(vals)>30*min(vals)
        if use_log:
            low,high=math.floor(math.log10(min(vals))),math.ceil(math.log10(max(vals)))
        if low==high:
            high=low+1
        label(root,left,top+23,unit+(" · log10" if use_log else " · tuyến tính"))
        for j,(name,a,v) in enumerate(items):
            y=top+48+24*j
            label(root,left,y,name,font_size=12)
            x=left+163
            child(root,"line",x1=x,x2=x+167,y1=y-4,y2=y-4,stroke="#a8b5c1")
            if v is not None:
                pos=(math.log10(v) if use_log else v)-low
                child(root,"circle",cx=x+167*pos/(high-low),cy=y-4,r=4,fill=COLORS[a])
            label(root,x+184,y,"N/A" if v is None else f"{v:.3f}")
        for frac in (0,.5,1):
            tick=low+frac*(high-low)
            label(root,left+163+167*frac,top+height-13,f"{(10**tick if use_log else tick):.2g}",text_anchor="middle")
    ET.ElementTree(root).write(file,encoding="utf-8",xml_declaration=True)
