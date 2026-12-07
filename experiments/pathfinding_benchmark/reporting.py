"""Build the Vietnamese presentation from complete, read-only measurement ledgers."""
import csv
import json
import sqlite3
from collections import Counter
from contextlib import closing

from src.common.parser import MovingAIParser
from src.aco import ACOSolver
from .benchmark import ALGORITHMS, schedule
from .dataset import records
from .metrics import comparison, group_cases, mean
from .plotting import LABEL, chart, route_figure

TITLES = [
    "Đường thẳng trên bản đồ mở", "Theta* bỏ lỡ đường nhìn trực tiếp", "Khoảng cách đến tối ưu any-angle",
    "Hành lang hẹp", "Thời gian tìm đường giữa các vách chắn", "Giới hạn ngân sách của kiến",
    "Khôi phục lời giải bằng ngân sách lớn hơn", "Tăng số vòng lặp trên Clutter",
    "Nhánh rẽ và đường vòng", "Chọn nghiệm tốt nhất trong 30 seed",
    "Ảnh hưởng của số kiến", "Kích thước và mật độ vật cản"]
PURPOSE = [
    "So đường qua tâm ô nhìn thấy nhau với đường tối ưu 8 hướng.",
    "Kiểm tra liệu Theta* có chọn đoạn thẳng ngắn nhất khi đích nhìn thấy được.",
    "Đo sai khác với đường tối ưu trên đồ thị các tâm ô nhìn thấy nhau.",
    "Kiểm tra liệu nối các waypoint có làm ngắn đường trong hành lang.",
    "So thời gian của hai heuristic khi đường đi phải tránh nhiều vách chắn.",
    "Đối chiếu số bước tối thiểu với ngân sách 512 thao tác của mỗi kiến.",
    "Giữ nguyên seed, số kiến và số vòng; tăng budget từ 512 lên 1.024.",
    "Giữ nguyên 30 seed, so sánh 15 và 50 vòng cho mỗi lần solve.",
    "Kiểm tra tác động của nhánh rẽ và budget 2.048 trên cùng hình học.",
    "So nghiệm ACO tốt nhất với trung bình 30 seed và hai heuristic.",
    "Giữ nguyên 15 vòng, budget 512; so 12, 24 và 48 kiến.",
    "So hai cỡ lưới và ba mức mật độ trên hai layout mỗi tổ hợp."]
CONFIGS = {7:["budget1024"], 8:["rounds50"], 9:["budget2048"], 11:["ants24","ants48"]}
METRICS = {"length":"Độ dài TB (ô)", "best":"Tốt nhất (ô)", "success":"Thành công (%)",
           "ms":"Thời gian TB (ms)", "total_s":"Tổng thời gian (s)", "gap":"Gap tới oracle (%)",
           "sd":"SD độ dài (ô)", "relative":"So với A* (%)"}


def load_run(output, dataset):
    cases = {c["case_id"]:c for c in records(dataset)}
    expected = {(c["case_id"],a,cfg,rep,seed):params
                for c,a,cfg,rep,seed,params in schedule(dataset,cases.values())}
    file = (output/dataset/"ledger.sqlite").resolve()
    with closing(sqlite3.connect(f"{file.as_uri()}?mode=ro",uri=True)) as db:
        db.row_factory = sqlite3.Row
        rows = []
        examples = {}
        for row in db.execute("SELECT * FROM attempts ORDER BY case_id,algorithm,config,rep"):
            r = dict(row)
            cid,a,cfg,rep,seed = (r[k] for k in ("case_id","algorithm","config","rep","seed"))
            key = cid,a,cfg,rep,seed
            if key not in expected or r["error"]:
                raise ValueError(f"Unexpected attempt: {key}")
            overrides = expected.pop(key)
            settings = vars(ACOSolver(seed=seed, **overrides)) if a=="aco" else {}
            if json.loads(r["settings"]) != settings:
                raise ValueError(f"Configuration differs from measured run: {key}")
            path = r.pop("route")
            if dataset=="custom" and cases[cid]["representative_for"]:
                if rep==1:
                    examples[cid,a,cfg] = dict(r,path=json.loads(path or "null"))
                if a=="aco" and cfg=="default" and r["outcome"]=="found":
                    old = examples.get((cid,a,"best"))
                    if old is None or r["length"]<old["length"]:
                        examples[cid,a,"best"] = dict(r,path=json.loads(path),config="best-of-30")
            rows.append(r)
    if expected:
        raise ValueError(f"{dataset}: missing {len(expected)} attempts")
    return cases, group_cases(rows,cases), examples, Counter(r["outcome"] for r in rows)


def figure(name, title):
    return f"![{title}](figures/{name}.svg)"


def table(headers, rows):
    def cell(x):
        if x is None: return "N/A"
        return f"{x:.3f}" if isinstance(x,float) else str(x)
    def line(values):
        return "| " + " | ".join(map(cell,values)) + " |"
    return "\n".join([line(headers),line(["---"]*len(headers)),*(line(r) for r in rows)])


def display(folder, name, title, items, fields):
    chart(folder/(name+".svg"),title,[(METRICS[k],[(label,a,s[k]) for label,a,s in items]) for k in fields])
    return figure(name,title)


def case_text(i,c,base,extra):
    a,t,o = base
    g,v = c["G"],c["V"]
    if i==1:
        return f"Theta* đạt {t['length']:.2f} ô, bằng đoạn thẳng V. A* cần {g:.2f} ô vì hướng đi bị giới hạn. Trên bản đồ mở này, LOS giúp giảm độ dài."
    if i==2:
        return (f"Đoạn trực tiếp dài √85 = {v:.3f} ô; nét đứt tím nối hai đầu mút. "
                f"Theta* đi qua (24,13), tránh hai ô cản (23,14) và (22,16), dài {t['length']:.3f} ô. "
                f"Đường trả về hợp lệ nhưng dài hơn đoạn trực tiếp {t['gap']:.2f}%.")
    if i==3:
        return f"Đường tím đứt là nghiệm oracle dài {v:.3f} ô. Theta* dài {t['length']:.3f} ô, chênh {t['gap']:.2f}%. Basic Theta* có thể bỏ lỡ đường tối ưu qua tâm ô."
    if i==4:
        return f"A* và Theta* cùng đi {g:.1f} ô. Các đoạn nối dài nằm dọc hành lang nên tiết kiệm waypoint mà không tiết kiệm quãng đường. Lợi thế độ dài của Theta* phụ thuộc hình học."
    if i==5:
        return f"A* mất {a['ms']:.2f} ms mỗi lượt; Theta* mất {t['ms']:.2f} ms. Theta* đạt đường ngắn hơn trên map này. Phép đo toàn bộ solve cho thấy đánh đổi thời gian và độ dài; chi phí riêng của LOS chưa được đo."
    if i in (6,7):
        s = extra[-1] if i==7 else o
        return (f"BFS độc lập đếm {c['moves']} bước tiến tối thiểu. Budget 512 nhỏ hơn cận này và ACO trả None ở cả {o['n']} lượt. " +
                (f"Với budget 1.024, {s['valid']}/{s['n']} lượt tìm được đường dài {s['length']:.0f} ô." if i==7
                 else "A* và Theta* đều tìm được đường; thất bại của kiến xuất phát từ giới hạn ngân sách."))
    if i==8:
        s=extra[0]
        return f"Khi tăng lên 50 vòng, độ dài trung bình đổi từ {o['length']:.2f} thành {s['length']:.2f} ô. Tổng chi phí tăng từ {o['total_s']:.2f} lên {s['total_s']:.2f} giây. Các lần chạy nhiều vòng cải thiện chất lượng trung bình với chi phí đo được cao hơn."
    if i==9:
        return f"Ở record này, cả ba thuật toán đạt {g:.0f} ô. Tăng budget cho ACO cho trung bình {extra[0]['length']:.0f} ô. Hình học nhiều nhánh không đủ để kết luận ACO sẽ trả đường dài hơn ở mọi cặp đầu cuối."
    if i==10:
        return f"Qua {o['n']} seed, ACO trung bình {o['length']:.3f} ô, tốt nhất {o['best']:.3f} ô. Nghiệm tốt nhất đạt G nhưng vẫn dài hơn Theta* ({t['length']:.3f} ô). Chi phí để chọn nghiệm đó là {o['total_s']:.2f} giây cho toàn bộ 30 seed."
    if i==11:
        return f"Độ dài trung bình giảm từ {o['length']:.2f} xuống {extra[-1]['length']:.2f} ô khi tăng từ 12 lên 48 kiến. Tổng thời gian tăng từ {o['total_s']:.2f} lên {extra[-1]['total_s']:.2f} giây. Best-of-30 ở 24 và 48 kiến lần lượt là {extra[0]['best']:.2f} và {extra[1]['best']:.2f} ô; nhiều kiến hơn không bảo đảm best tốt hơn."
    return f"Ở layout minh họa, ACO giải được {o['valid']}/{o['n']} lượt. Biểu đồ gộp hai layout cho mỗi cỡ và mật độ, với tập vật cản lồng nhau từ 10% lên 30%. Khi mật độ thay đổi, độ dài đường khả thi cũng đổi; hai layout mỗi nhóm chưa đủ để suy ra một quy luật chung."


def targeted(folder, cases, stats, examples):
    doc=[]
    for i,title in enumerate(TITLES,1):
        tc=f"TC{i:02}"
        selected=[c for c in cases.values() if tc in c["representative_for"]]
        if len(selected)!=1:
            raise ValueError(f"{tc} needs one representative")
        c=selected[0]
        cid=c["case_id"]
        grid=MovingAIParser(c["map"],c["scenario"]).get_input(c["index"])[0]
        base=[stats[cid,a,"default"] for a in ALGORITHMS]
        items=[(LABEL[a],a,s) for a,s in zip(ALGORITHMS,base)]
        samples=[examples[cid,a,"default"] for a in ALGORITHMS]
        extra=[stats[cid,"aco",k] for k in CONFIGS.get(i,[])]
        for cfg,s in zip(CONFIGS.get(i,[]),extra):
            items.append(("ACO "+cfg,"aco",s))
            samples.append(examples[cid,"aco",cfg])
        if i==10:
            samples.append(examples[cid,"aco","best"])
        name=tc+"-paths"
        route_figure(folder/(name+".svg"),c,grid,samples)
        doc.extend([f"### {tc} · {title}",PURPOSE[i-1],
                    f"`{cid}` · {c['width']}×{c['height']} · {c['start']} → {c['goal']} · cản {100*c['density']:.1f}%.",
                    figure(name,"Đường thực đo, lần 1 hoặc seed 0; cấu hình ghi trên từng ô hình")])
        if i==2:
            route_figure(folder/"TC02-zoom.svg",c,grid,[examples[cid,"theta_star","default"]],zoom=True)
            doc.append(figure("TC02-zoom","LOS trực tiếp, hai ô cản và waypoint của Theta*"))
        fields={2:["length","gap"],3:["length","gap"],5:["ms","length"],6:["success","ms"],
                7:["success","total_s"],8:["length","sd","total_s"],9:["length","ms"],
                10:["best","length","total_s"],11:["best","length","total_s"]}.get(i,["length","ms"])
        doc.append(table(["Cấu hình","Hợp lệ/lượt",*(METRICS[k] for k in fields)],
                         [(label,f"{s['valid']}/{s['n']}",*(s[k] for k in fields)) for label,a,s in items]))
        chart_items=items
        if i==12:
            chart_items=[]
            for size in (32,64):
                for pct in (10,20,30):
                    ids=[cid for cid,c in cases.items() if c["family"]=="density" and c["width"]==size and round(100*c["density"])==pct]
                    group=comparison(stats,ids,ALGORITHMS)
                    chart_items.extend((f"{size}×{size} · {pct}% · {LABEL[a]}",a,group[a]) for a in ALGORITHMS)
            fields=["length","ms","success"]
        doc.append(display(folder,tc+"-metrics",title,chart_items,fields))
        sentences=case_text(i,c,base,extra).rsplit(". ",1)
        doc.append(". ".join(sentences[:-1])+". **Kết luận.** "+sentences[-1])
    return doc


def generate(output):
    folder=output/"figures"
    folder.mkdir(parents=True,exist_ok=True)
    custom,cs,examples,cc=load_run(output,"custom")
    moving,ms,_,mc=load_run(output,"movingai")
    doc=["# So sánh A*, Basic Theta* và ACO", "## 1. Tổng quan",
         f"Đo trên {len(custom)} ca Custom ({sum(cc.values())} lượt, gồm sweep) và {len(moving)} record MovingAI "
         f"({sum(mc.values())} lượt). Custom có {cc['none']} lần trả None; MovingAI có {mc['found']} đường hợp lệ.",
         "Mỗi ca dùng một start và một goal trên lưới nhị phân, cấm cắt góc. A* (octile, weight 1) và ACO đi 8 hướng. "
         "Basic Theta* nối các tâm ô nhìn thấy nhau. Đo trực tiếp solver gốc, giữ nguyên đường trả về; tổng độ dài Euclid tính sau khi kiểm định.",
         "Custom dùng 5 lượt cho mỗi heuristic và 30 seed ghép cho ACO (12 kiến, 15 vòng, budget 512, α=1, β=2, ρ=0, q=10). "
         "MovingAI dùng một lượt/thuật toán, ACO seed 0. Thời gian trung bình và tỷ lệ thành công tính trên mọi lượt; "
         "độ dài, best và SD mẫu chỉ dùng đường hợp lệ. Gap dùng tối ưu lưới G cho A*/ACO, tối ưu qua tâm ô V cho Theta* khi có oracle.",
         "## 2. Mười hai ca đại diện",*targeted(folder,custom,cs,examples)]
    groups={}
    overview=[]
    for ds,stats,cases,families in (("Custom",cs,custom,["Custom"]),("MovingAI",ms,moving,["random","maze"])):
        items=[]
        for family in families:
            ids=[cid for cid,c in cases.items() if ds=="Custom" or c["family"]==family]
            group=comparison(stats,ids,ALGORITHMS)
            groups[family]=group
            for a,s in group.items():
                overview.append(dict(dataset=ds,family=family,algorithm=a,**s))
                items.append((family+" · "+LABEL[a],a,s))
        doc.extend(["## "+("3. Toàn bộ Custom" if ds=="Custom" else "4. Full MovingAI"),
                    "Chỉ so cấu hình mặc định. Độ dài và phần trăm so A* lấy trung bình theo record trên giao ca cả ba giải được. Thời gian và thành công giữ toàn bộ lượt.",
                    table(["Nhóm / solver","Ca ghép/tổng","Hợp lệ/lượt","TB ô","TB ms","So A* (%)"],
                          [(label,f"{s['matched']}/{s['cases']}",f"{s['valid']}/{s['n']}",s["length"],s["ms"],s["relative"]) for label,a,s in items]),
                    display(folder,"overall_"+ds.lower()+"_algorithms","So sánh "+ds,items,["length","relative","ms","success"])])
        if ds=="Custom":
            s=groups["Custom"]["aco"]
            doc.append(f"ACO có nghiệm trên {s['matched']}/{s['cases']} ca ghép. Tỷ lệ thành công mặc định {s['success']:.2f}% tính cả các lần hết ngân sách.")
        else:
            doc.append("Cả ba giải đủ Random và Maze. A* nhanh nhất trung bình ở cả hai họ; Theta* cho đường ngắn nhất trung bình.")
    items=[(family+" · "+("Meta · " if a=="aco" else "Heur · ")+LABEL[a],a,g[a])
           for family,g in groups.items() for a in ALGORITHMS]
    doc.extend(["## 5. Heuristic và metaheuristic",
                display(folder,"heuristic_vs_metaheuristic","Hai heuristic và một metaheuristic trên cùng các record",items,["relative","ms","success"]),
                table(["Phương pháp","Bằng chứng","Đánh đổi"],[
                ["A* · heuristic","Đạt G; TC04 cùng độ dài với Theta*.","Nhanh trên Random và Maze; chỉ dùng cạnh lưới."],
                ["Basic Theta* · heuristic","TC01 đạt đoạn thẳng; TC02–03 còn gap so với V.","Đường ngắn hơn trung bình trên MovingAI; thời gian trung bình lớn hơn A*."],
                ["ACO · metaheuristic","TC07 tăng budget khôi phục lời giải; TC08 giảm độ dài trung bình khi tăng rounds.","Phụ thuộc seed và ngân sách. TC10 cho thấy chi phí của việc chọn nghiệm tốt nhất."]]),
                "Hai heuristic cho kết quả xác định trên cùng ca. Phân tán độ dài của ACO trong TC08 và chênh lệch giữa best và mean trong TC10 phản ánh biến động giữa seed. Chi phí chọn nghiệm là tổng thời gian của mọi seed.",
                "## 6. Kết luận",
                "Trên các phép đo này, A* phù hợp khi cần tối ưu lưới và thời gian thấp. Theta* tận dụng LOS để giảm quãng đường, với chi phí thời gian và khả năng bỏ lỡ đường tốt hơn. ACO cải thiện được nghiệm hoặc tỷ lệ thành công khi tăng tài nguyên ở một số ca; kết quả không cho thấy lợi thế độ dài so với hai heuristic trên hai bản đồ MovingAI.",
                "## 7. Giới hạn",
                "ACO dùng cùng đồ thị với A* tối ưu nên không thể ngắn hơn G. Basic Theta* không bảo đảm tối ưu any-angle; V chỉ được chứng nhận ở một số ca và chỉ cho waypoint tại tâm ô. Custom được chọn có chủ đích. MovingAI có hai raster 32×32, ACO chỉ một seed/record. Thời gian phụ thuộc máy và thứ tự đo. Bài toán chỉ có một cặp đầu cuối.",
                "[Hướng dẫn và nguồn dữ liệu](../README.md) · [Bảng tổng hợp](comparison.csv)"])
    with (output/"comparison.csv").open("w",newline="",encoding="utf-8") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(overview[0]))
        writer.writeheader()
        writer.writerows(overview)
    (output/"report_benchmark.md").write_text("\n\n".join(doc)+"\n",encoding="utf-8")
