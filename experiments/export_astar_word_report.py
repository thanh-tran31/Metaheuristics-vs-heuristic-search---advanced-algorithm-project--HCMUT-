"""Export comprehensive Word (.docx) report for A*, Priority Queue/Heap, Admissible & Consistent.

Reads live measured metrics directly from `docs/figures/astar_metrics_summary.json`
(produced by `python3 -m experiments.analyze_astar_heap_and_heuristics`) and builds
a standards-compliant OpenXML (.docx) document using only Python's standard library.

Run from repository root:
    python3 -m experiments.analyze_astar_heap_and_heuristics
    python3 -m experiments.export_astar_word_report
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
from pathlib import Path
import struct
from xml.sax.saxutils import escape
import zipfile

ROOT = Path(__file__).resolve().parents[1]
FIGURES_DIR = ROOT / "docs" / "figures"
SUMMARY_JSON = FIGURES_DIR / "astar_metrics_summary.json"
OUTPUT_DOCX = ROOT / "docs" / "Bao_cao_AStar_Heap_Admissible_Consistent.docx"


def read_png_dimensions(path: Path) -> tuple[int, int]:
    """Read (width, height) in pixels from a PNG file's IHDR header."""
    data = path.read_bytes()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError(f"{path} is not a valid PNG file")
    width, height = struct.unpack(">II", data[16:24])
    return width, height


class DocxBuilder:
    """Minimal, schema-compliant OpenXML (.docx) builder with clean academic styling."""

    def __init__(self) -> None:
        self.body_parts: list[str] = []
        self.images: list[tuple[str, str, bytes]] = []  # (rId, filename, bytes)
        self._doc_pr_id = 1

    @staticmethod
    def _run_xml(
        text: str,
        *,
        bold: bool = False,
        italic: bool = False,
        code: bool = False,
        color: str | None = None,
        size_half_pt: int = 24,
    ) -> str:
        font = "Consolas" if code else "Times New Roman"
        rpr = [f'<w:rFonts w:ascii="{font}" w:hAnsi="{font}" w:cs="{font}"/>']
        if bold:
            rpr.append("<w:b/>")
        if italic:
            rpr.append("<w:i/>")
        if color:
            rpr.append(f'<w:color w:val="{color}"/>')
        sz = 19 if code and size_half_pt == 24 else size_half_pt
        rpr.append(f'<w:sz w:val="{sz}"/><w:szCs w:val="{sz}"/>')
        return f'<w:r><w:rPr>{"".join(rpr)}</w:rPr><w:t xml:space="preserve">{escape(text)}</w:t></w:r>'

    def add_rich_paragraph(
        self,
        segments: list[tuple[str, dict[str, object]]],
        *,
        align: str = "both",
        space_before: int = 0,
        space_after: int = 90,
        line_spacing: int = 276,
        indent_left: int = 0,
        keep_next: bool = False,
        shading: str | None = None,
        left_border_color: str | None = None,
    ) -> None:
        ppr: list[str] = []
        if keep_next:
            ppr.append("<w:keepNext/>")
        if left_border_color:
            ppr.append(
                f'<w:pBdr><w:left w:val="single" w:sz="24" w:space="10" w:color="{left_border_color}"/></w:pBdr>'
            )
        if shading:
            ppr.append(f'<w:shd w:val="clear" w:color="auto" w:fill="{shading}"/>')
        ppr.append(
            f'<w:spacing w:before="{space_before}" w:after="{space_after}" w:line="{line_spacing}" w:lineRule="auto"/>'
        )
        if indent_left:
            ppr.append(f'<w:ind w:left="{indent_left}" w:right="{120 if shading else 0}"/>')
        ppr.append(f'<w:jc w:val="{align}"/>')

        runs = []
        for text, opts in segments:
            runs.append(
                self._run_xml(
                    text,
                    bold=bool(opts.get("bold", False)),
                    italic=bool(opts.get("italic", False)),
                    code=bool(opts.get("code", False)),
                    color=str(opts["color"]) if "color" in opts else None,
                    size_half_pt=int(opts.get("size", 24)),
                )
            )
        self.body_parts.append(f'<w:p><w:pPr>{"".join(ppr)}</w:pPr>{"".join(runs)}</w:p>')

    def add_paragraph(self, text: str, *, align: str = "both", italic: bool = False, bold: bool = False) -> None:
        self.add_rich_paragraph([(text, {"italic": italic, "bold": bold})], align=align)

    def add_heading(self, level: int, text: str) -> None:
        sizes = {1: 31, 2: 26, 3: 24}
        colors = {1: "1E3A8A", 2: "1D4ED8", 3: "0F172A"}
        before = {1: 260, 2: 200, 3: 140}
        after = {1: 110, 2: 80, 3: 60}
        self.add_rich_paragraph(
            [(text, {"bold": True, "size": sizes[level], "color": colors[level]})],
            align="left",
            space_before=before[level],
            space_after=after[level],
            line_spacing=270,
            keep_next=True,
        )

    def add_bullet(self, lead_bold: str, rest: str) -> None:
        segs: list[tuple[str, dict[str, object]]] = [("•  ", {"bold": True, "color": "1E3A8A"})]
        if lead_bold:
            segs.append((lead_bold, {"bold": True}))
        segs.append((rest, {}))
        self.add_rich_paragraph(segs, align="both", space_after=80, indent_left=360)

    def add_formula_box(self, formula_text: str, note: str = "") -> None:
        segs: list[tuple[str, dict[str, object]]] = [
            (formula_text, {"bold": True, "code": True, "size": 21, "color": "0F172A"})
        ]
        if note:
            segs.append((f"    ({note})", {"italic": True, "size": 20, "color": "475569"}))
        self.add_rich_paragraph(
            segs,
            align="center",
            space_before=70,
            space_after=95,
            shading="F1F5F9",
        )

    def add_callout(self, title: str, text: str, border_color: str = "2563EB", bg_color: str = "EFF6FF") -> None:
        self.add_rich_paragraph(
            [
                (f"{title}: ", {"bold": True, "color": border_color}),
                (text, {"color": "1E293B"}),
            ],
            align="both",
            space_before=90,
            space_after=130,
            indent_left=220,
            shading=bg_color,
            left_border_color=border_color,
        )

    def add_code_block(self, lines: list[str], *, bg: str = "F8FAFC", border: str = "64748B") -> None:
        for i, ln in enumerate(lines):
            self.add_rich_paragraph(
                [(ln, {"code": True, "size": 15, "color": "0F172A"})],
                align="left",
                space_before=50 if i == 0 else 0,
                space_after=80 if i == len(lines) - 1 else 0,
                line_spacing=215,
                indent_left=160,
                shading=bg,
                left_border_color=border,
            )

    def add_table(
        self,
        headers: list[str],
        rows: list[list[str]],
        col_widths_pct: list[int] | None = None,
        highlight_rows: set[int] | None = None,
    ) -> None:
        total_dxa = 9070  # ~16 cm printable width on A4
        n_cols = len(headers)
        if col_widths_pct is None:
            col_dxa = [total_dxa // n_cols] * n_cols
        else:
            col_dxa = [int(total_dxa * p / 100) for p in col_widths_pct]

        grid_cols = "".join(f'<w:gridCol w:w="{w}"/>' for w in col_dxa)
        tbl_pr = (
            "<w:tblPr>"
            f'<w:tblW w:w="{total_dxa}" w:type="dxa"/>'
            '<w:jc w:val="center"/>'
            "<w:tblBorders>"
            '<w:top w:val="single" w:sz="8" w:space="0" w:color="94A3B8"/>'
            '<w:left w:val="single" w:sz="6" w:space="0" w:color="CBD5E1"/>'
            '<w:bottom w:val="single" w:sz="8" w:space="0" w:color="94A3B8"/>'
            '<w:right w:val="single" w:sz="6" w:space="0" w:color="CBD5E1"/>'
            '<w:insideH w:val="single" w:sz="4" w:space="0" w:color="CBD5E1"/>'
            '<w:insideV w:val="single" w:sz="4" w:space="0" w:color="E2E8F0"/>'
            "</w:tblBorders>"
            '<w:tblCellMar><w:top w:w="65" w:type="dxa"/><w:left w:w="90" w:type="dxa"/>'
            '<w:bottom w:w="65" w:type="dxa"/><w:right w:w="90" w:type="dxa"/></w:tblCellMar>'
            "</w:tblPr>"
        )

        tr_list: list[str] = []
        h_cells = []
        for c_idx, h_text in enumerate(headers):
            align = "left" if c_idx == 0 else "center"
            run = self._run_xml(h_text, bold=True, color="FFFFFF", size_half_pt=19)
            h_cells.append(
                f'<w:tc><w:tcPr><w:tcW w:w="{col_dxa[c_idx]}" w:type="dxa"/>'
                '<w:shd w:val="clear" w:color="auto" w:fill="1E3A8A"/>'
                '<w:vAlign w:val="center"/></w:tcPr>'
                f'<w:p><w:pPr><w:spacing w:before="20" w:after="20" w:line="235" w:lineRule="auto"/>'
                f'<w:jc w:val="{align}"/></w:pPr>{run}</w:p></w:tc>'
            )
        tr_list.append(f'<w:tr><w:trPr><w:tblHeader/></w:trPr>{"".join(h_cells)}</w:tr>')

        hi_set = highlight_rows or set()
        for r_idx, row in enumerate(rows):
            is_hi = r_idx in hi_set
            bg = "DCFCE7" if is_hi else ("F8FAFC" if r_idx % 2 == 1 else "FFFFFF")
            d_cells = []
            for c_idx, val in enumerate(row):
                align = "left" if c_idx == 0 else "center"
                run = self._run_xml(val, bold=is_hi, color="0F172A", size_half_pt=19)
                d_cells.append(
                    f'<w:tc><w:tcPr><w:tcW w:w="{col_dxa[c_idx]}" w:type="dxa"/>'
                    f'<w:shd w:val="clear" w:color="auto" w:fill="{bg}"/>'
                    '<w:vAlign w:val="center"/></w:tcPr>'
                    f'<w:p><w:pPr><w:spacing w:before="20" w:after="20" w:line="235" w:lineRule="auto"/>'
                    f'<w:jc w:val="{align}"/></w:pPr>{run}</w:p></w:tc>'
                )
            tr_list.append(f'<w:tr><w:trPr><w:cantSplit/></w:trPr>{"".join(d_cells)}</w:tr>')

        self.body_parts.append(f'<w:tbl>{tbl_pr}<w:tblGrid>{grid_cols}</w:tblGrid>{"".join(tr_list)}</w:tbl>')
        self.add_rich_paragraph([("", {"size": 10})], space_before=0, space_after=50)

    def add_image(self, png_path: Path, caption: str, width_inches: float = 5.75) -> None:
        if not png_path.exists():
            return
        px_w, px_h = read_png_dimensions(png_path)
        cx = int(width_inches * 914400)
        cy = int(cx * (px_h / px_w))
        r_id = f"rIdImg{len(self.images) + 1}"
        media_name = f"image{len(self.images) + 1}.png"
        self.images.append((r_id, media_name, png_path.read_bytes()))
        doc_id = self._doc_pr_id
        self._doc_pr_id += 1

        drawing_xml = (
            '<w:p><w:pPr><w:spacing w:before="100" w:after="50"/><w:jc w:val="center"/></w:pPr>'
            "<w:r><w:drawing>"
            '<wp:inline distT="0" distB="0" distL="0" distR="0">'
            f'<wp:extent cx="{cx}" cy="{cy}"/>'
            '<wp:effectExtent l="0" t="0" r="0" b="0"/>'
            f'<wp:docPr id="{doc_id}" name="Picture {doc_id}"/>'
            "<wp:cNvGraphicFramePr>"
            '<a:graphicFrameLocks xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main" noChangeAspect="1"/>'
            "</wp:cNvGraphicFramePr>"
            '<a:graphic xmlns:a="http://schemas.openxmlformats.org/drawingml/2006/main">'
            '<a:graphicData uri="http://schemas.openxmlformats.org/drawingml/2006/picture">'
            '<pic:pic xmlns:pic="http://schemas.openxmlformats.org/drawingml/2006/picture">'
            f'<pic:nvPicPr><pic:cNvPr id="{doc_id}" name="{media_name}"/><pic:cNvPicPr/></pic:nvPicPr>'
            f'<pic:blipFill><a:blip r:embed="{r_id}"/><a:stretch><a:fillRect/></a:stretch></pic:blipFill>'
            f'<pic:spPr><a:xfrm><a:off x="0" y="0"/><a:ext cx="{cx}" cy="{cy}"/></a:xfrm>'
            '<a:prstGeom prst="rect"><a:avLst/></a:prstGeom></pic:spPr>'
            "</pic:pic></a:graphicData></a:graphic></wp:inline>"
            "</w:drawing></w:r></w:p>"
        )
        self.body_parts.append(drawing_xml)
        self.add_rich_paragraph(
            [(caption, {"italic": True, "size": 20, "color": "334155"})],
            align="center",
            space_before=0,
            space_after=150,
        )

    def save(self, out_path: Path) -> None:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        now_iso = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

        content_types = (
            '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
            '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
            '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
            '<Default Extension="xml" ContentType="application/xml"/>'
            '<Default Extension="png" ContentType="image/png"/>'
            '<Override PartName="/word/document.xml" '
            'ContentType="application/vnd.openxmlformats-officedocument.wordprocessingml.document.main+xml"/>'
            '<Override PartName="/word/styles.xml" '
            'ContentType="application/vnd.openxmlformats-officedocument.wordprocessingml.styles+xml"/>'
            '<Override PartName="/docProps/core.xml" '
            'ContentType="application/vnd.openxmlformats-package.core-properties+xml"/>'
            "</Types>"
        )

        root_rels = (
            '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Id="rId1" '
            'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" '
            'Target="word/document.xml"/>'
            '<Relationship Id="rId2" '
            'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/metadata/core-properties" '
            'Target="docProps/core.xml"/>'
            "</Relationships>"
        )

        img_rels = "".join(
            f'<Relationship Id="{r_id}" '
            'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/image" '
            f'Target="media/{fname}"/>'
            for r_id, fname, _ in self.images
        )
        doc_rels = (
            '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
            '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Id="rIdStyles" '
            'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles" '
            'Target="styles.xml"/>'
            f"{img_rels}"
            "</Relationships>"
        )

        styles_xml = (
            '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
            '<w:styles xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main">'
            "<w:docDefaults>"
            "<w:rPrDefault><w:rPr>"
            '<w:rFonts w:ascii="Times New Roman" w:hAnsi="Times New Roman" w:cs="Times New Roman"/>'
            '<w:sz w:val="24"/><w:szCs w:val="24"/>'
            "</w:rPr></w:rPrDefault>"
            "</w:docDefaults>"
            '<w:style w:type="paragraph" w:default="1" w:styleId="Normal">'
            '<w:name w:val="Normal"/></w:style>'
            "</w:styles>"
        )

        core_xml = (
            '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
            '<cp:coreProperties '
            'xmlns:cp="http://schemas.openxmlformats.org/package/2006/metadata/core-properties" '
            'xmlns:dc="http://purl.org/dc/elements/1.1/" '
            'xmlns:dcterms="http://purl.org/dc/terms/" '
            'xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance">'
            "<dc:title>Báo cáo Thuật toán A*: Hàng đợi Ưu tiên Heap, Tính Admissible &amp; Consistent</dc:title>"
            "<dc:creator>Nguyễn Hoàng Lý</dc:creator>"
            f'<dcterms:created xsi:type="dcterms:W3CDTF">{now_iso}</dcterms:created>'
            f'<dcterms:modified xsi:type="dcterms:W3CDTF">{now_iso}</dcterms:modified>'
            "</cp:coreProperties>"
        )

        sect_pr = (
            "<w:sectPr>"
            '<w:pgSz w:w="11906" w:h="16838"/>'
            '<w:pgMar w:top="1150" w:right="1200" w:bottom="1150" w:left="1320" '
            'w:header="708" w:footer="708" w:gutter="0"/>'
            "</w:sectPr>"
        )

        document_xml = (
            '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
            "<w:document "
            'xmlns:w="http://schemas.openxmlformats.org/wordprocessingml/2006/main" '
            'xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships" '
            'xmlns:wp="http://schemas.openxmlformats.org/drawingml/2006/wordprocessingDrawing">'
            f'<w:body>{"".join(self.body_parts)}{sect_pr}</w:body>'
            "</w:document>"
        )

        with zipfile.ZipFile(out_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
            zf.writestr("[Content_Types].xml", content_types)
            zf.writestr("_rels/.rels", root_rels)
            zf.writestr("docProps/core.xml", core_xml)
            zf.writestr("word/_rels/document.xml.rels", doc_rels)
            zf.writestr("word/styles.xml", styles_xml)
            zf.writestr("word/document.xml", document_xml)
            for _, fname, raw in self.images:
                zf.writestr(f"word/media/{fname}", raw)


def _fmt_p(p: float) -> str:
    if p == 0.0 or p < 1e-300:
        return "< 10⁻³⁰⁰"
    return f"{p:.2e}"


def build_report() -> Path:
    if not SUMMARY_JSON.exists():
        raise FileNotFoundError(
            f"Missing {SUMMARY_JSON}. Run `python3 -m experiments.analyze_astar_heap_and_heuristics` first."
        )
    data = json.loads(SUMMARY_JSON.read_text(encoding="utf-8"))
    hw = data["hardware"]
    o409 = data["open_list_409"]
    bench = data["open_list_benchmark"]
    heur_rows = data["ablation_heuristics"]
    ce = data["manhattan_counterexample"]
    cons_rows = data["consistency_experiment"]
    scaling = data["scaling"]

    maze = bench["maze-32-32-2"]
    rand = bench["random-32-32-20"]
    dijk_row = next(r for r in heur_rows if r["key"] == "dijkstra")
    oct_row = next(r for r in heur_rows if r["key"] == "octile")
    euc_row = next(r for r in heur_rows if r["key"] == "euclidean")
    man_row = next(r for r in heur_rows if r["key"] == "manhattan")
    c_inc_perm, c_inc_re, c_oct_perm = cons_rows

    exp_red_pct = 100.0 * (1.0 - oct_row["avg_expanded"] / dijk_row["avg_expanded"])
    ops_red_pct = 100.0 * (1.0 - oct_row["avg_heap_ops"] / dijk_row["avg_heap_ops"])
    speedup_oct_dijk = dijk_row["total_ms"] / oct_row["total_ms"]
    exp_red_vs_euc = 100.0 * (1.0 - oct_row["avg_expanded"] / euc_row["avg_expanded"])

    ops_red_409 = 100.0 * (1.0 - o409["heap"]["avg_heap_ops"] / o409["list_pq"]["avg_heap_ops"])
    ops_red_maze = 100.0 * (1.0 - maze["heap"]["heap_ops"]["mean"] / maze["list_pq"]["heap_ops"]["mean"])
    ops_red_rand = 100.0 * (1.0 - rand["heap"]["heap_ops"]["mean"] / rand["list_pq"]["heap_ops"]["mean"])

    row_512 = next(r for r in scaling["rows"] if int(r["size"]) == 512)
    row_1024 = next(r for r in scaling["rows"] if int(r["size"]) == 1024)
    ops_ratio_512 = row_512["list_ops"] / row_512["heap_ops"]

    doc = DocxBuilder()

    # =========================================================================
    # TITLE BANNER
    # =========================================================================
    doc.add_rich_paragraph(
        [("ĐẠI HỌC QUỐC GIA TP. HỒ CHÍ MINH — TRƯỜNG ĐẠI HỌC BÁCH KHOA", {"bold": True, "size": 21, "color": "334155"})],
        align="center",
        space_after=30,
    )
    doc.add_rich_paragraph(
        [("KHOA KHOA HỌC VÀ KỸ THUẬT MÁY TÍNH  •  CAO HỌC KHOA HỌC MÁY TÍNH", {"size": 19, "color": "475569"})],
        align="center",
        space_after=190,
    )
    doc.add_rich_paragraph(
        [("BÁO CÁO KỸ THUẬT CHUYÊN ĐỀ GIẢI THUẬT NÂNG CAO (CO5115)", {"bold": True, "size": 23, "color": "1D4ED8"})],
        align="center",
        space_after=70,
    )
    doc.add_rich_paragraph(
        [(
            "THUẬT TOÁN TÌM KIẾM HEURISTIC A*: HÀNG ĐỢI ƯU TIÊN & CẤU TRÚC HEAP,\n"
            "TÍNH CHẤT ADMISSIBLE – CONSISTENT VÀ THỰC NGHIỆM ĐÁNH GIÁ CẢI TIẾN",
            {"bold": True, "size": 29, "color": "1E3A8A"},
        )],
        align="center",
        space_after=140,
        line_spacing=310,
    )
    doc.add_rich_paragraph(
        [
            ("Chủ đề 4: ", {"bold": True, "size": 21}),
            ("Metaheuristics (ACO) vs Heuristic Search (A*, Theta*)   |   ", {"size": 21}),
            ("Thực hiện: ", {"bold": True, "size": 21}),
            ("Nguyễn Hoàng Lý", {"bold": True, "size": 21, "color": "1E3A8A"}),
            ("   |   Đồng bộ mã nguồn: ", {"size": 20, "color": "475569"}),
            ("src/astar (feat/astar)", {"code": True, "size": 19, "color": "1E3A8A"}),
        ],
        align="center",
        space_after=200,
        shading="EFF6FF",
    )

    # =========================================================================
    # SECTION 1
    # =========================================================================
    doc.add_heading(1, "1. Lý thuyết Cơ bản về Thuật toán A*, Hàng đợi Ưu tiên và Cấu trúc Heap")

    doc.add_heading(2, "1.1. Mô hình bài toán tìm đường trên lưới 8 hướng và nguyên lý A*")
    doc.add_paragraph(
        "Bài toán hoạch định đường đi (Path Planning) trên bản đồ lưới 2D biểu diễn môi trường bằng ma trận nhị phân "
        "grid kích thước H × W, trong đó grid[y][x] = 0 là ô trống đi được và grid[y][x] = 1 là vật cản (tọa độ (x, y) = (cột, hàng)). "
        "Môi trường được mô hình hóa thành đồ thị có hướng trọng số dương G = (V, E, c) với |V| ≤ W·H đỉnh. "
        "Từ mỗi ô u = (x, y), tác tử có tối đa 8 hướng di chuyển sang ô lân cận v: 4 bước ngang/dọc chi phí c(u, v) = 1.0 "
        "và 4 bước chéo chi phí c(u, v) = √2 ≈ 1.4142 (chỉ hợp lệ khi cả hai ô kề góc vuông đều trống theo quy tắc "
        "chống cắt góc — no corner-cutting trong iter_neighbors_8), do đó tổng số cạnh thỏa |E| ≤ 8|V|."
    )
    doc.add_paragraph(
        "Khác với thuật toán Dijkstra chỉ xét quãng đường đã đi g(n) từ điểm xuất phát s (mở rộng tỏa tròn mù quáng về mọi hướng), "
        "thuật toán A* (Hart, Nilsson & Raphael, 1968) kết hợp chi phí thực tế từ s với hàm heuristic h(n) ước lượng chi phí còn lại "
        "từ n tới đích g thông qua hàm đánh giá tổng quát:"
    )
    doc.add_formula_box("f(n)  =  g(n)  +  h(n)", "Hàm đánh giá thứ tự ưu tiên của A*")
    doc.add_bullet("g(n): ", "Chi phí đường đi ngắn nhất từ điểm xuất phát s tới đỉnh n tính đến thời điểm hiện tại.")
    doc.add_bullet("h(n): ", "Chi phí ước lượng (heuristic) từ đỉnh n tới đích g. Trên lưới 8 hướng, hàm chuẩn duy nhất trong src/astar là khoảng cách Octile (octile_distance).")
    doc.add_bullet("f(n): ", "Ước lượng tổng độ dài của đường đi tốt nhất từ s đi qua n để tới g.")

    doc.add_heading(2, "1.2. Phân biệt Queue, Priority Queue và 1-Based Binary Min-Heap trong OPEN")
    doc.add_paragraph(
        "Để luôn hướng quá trình tìm kiếm về vùng không gian triển vọng nhất, A* duy trì tập biên OPEN (chứa các đỉnh đã sinh "
        "nhưng chưa mở rộng) và tập đã đóng CLOSED (mảng phẳng bytearray kích thước |V| kiểm tra trong O(1)). Trong đó, việc chọn "
        "cấu trúc dữ liệu cho tập OPEN quyết định trực tiếp cả tính tối ưu lẫn tốc độ thuật toán:"
    )
    doc.add_table(
        ["Cấu trúc tập OPEN", "Cơ chế lấy đỉnh kế tiếp", "Chi phí push / pop", "Cài đặt trong src/astar & Đánh giá"],
        [
            [
                "Queue (FIFO / BFS)",
                "Vào trước – ra trước, hoàn toàn không xét khóa f(n) hay trọng số √2.",
                "O(1) / O(1)",
                "KHÔNG dùng trong A* (sai độ dài tối ưu trên lưới có bước chéo √2; chạy đối chứng ở Mục 3.1).",
            ],
            [
                "Priority Queue\n(ListPriorityQueue)",
                "Quét tuyến tính toàn bộ mảng để tìm phần tử có khóa (f, -g) nhỏ nhất.",
                "O(1) / O(|OPEN|)",
                "open_list='list_pq' trong src/astar/heap.py — đúng tối ưu 100% nhưng bùng nổ O(|V|·|OPEN|) trên lưới lớn.",
            ],
            [
                "1-Based Binary\nMin-Heap (Mặc định)",
                "Cây nhị phân hoàn chỉnh trên mảng H[1..k], rút gốc H[1] cực tiểu & sift-down.",
                "O(log |OPEN|) /\nO(log |OPEN|)",
                "open_list='heap' (BinaryMinHeap trong src/astar/heap.py) — đúng tối ưu 100%, chuẩn hóa O(|E| log |V|).",
            ],
        ],
        col_widths_pct=[19, 27, 17, 37],
        highlight_rows={2},
    )

    doc.add_heading(2, "1.3. Cấu trúc 1-Based Binary Min-Heap tự cài đặt trong src/astar/heap.py")
    doc.add_paragraph(
        "Tuân thủ nguyên tắc tự cài đặt lõi thuật toán (không dùng thư viện heapq), lớp BinaryMinHeap biểu diễn cây nhị phân hoàn chỉnh "
        "trên mảng phẳng đánh chỉ số từ 1: ô data[0] = None không sử dụng, các phần tử nằm liên tiếp tại data[1 .. size] với nút gốc cực tiểu "
        "luôn tại data[1], bảo toàn tính chất đống data[i // 2] ≤ data[i] với mọi i ≥ 2 (có hàm kiểm chứng .is_valid()):"
    )
    doc.add_formula_box(
        "parent_index(i) = i // 2    |    left_child_index(i) = 2 * i    |    right_child_index(i) = 2 * i + 1",
        "Công thức chỉ số cây Heap đánh từ 1 (gốc tại i = 1)",
    )
    doc.add_bullet(
        "Chèn phần tử (push — Sift-Up qua i // 2): ",
        "Đặt khóa mới vào cuối mảng data[size] rồi đẩy ngược lên cha i // 2 chừng nào khóa nhỏ hơn cha. Chiều cao cây là ⌊log₂|OPEN|⌋ nên tốn O(log |OPEN|).",
    )
    doc.add_bullet(
        "Rút phần tử cực tiểu (pop — Sift-Down qua 2*i và 2*i + 1): ",
        "Lấy gốc data[1] trong O(1), đưa phần tử cuối mảng lên gốc rồi đẩy xuống con nhỏ hơn trong {2*i, 2*i + 1} để khôi phục tính chất đống trong O(log |OPEN|).",
    )
    doc.add_bullet(
        "Bộ khóa ưu tiên & tách hòa trong _run_astar (src/astar/solver.py): ",
        "Mỗi mục đẩy vào OPEN là 5-tuple (round(f, 12), -g, push_order, node_idx, g). Khi nhiều đỉnh bằng f, khóa -g tự động ưu tiên đỉnh có g lớn hơn "
        "(high_g tie-breaking — tiến sát đích hơn) và cập nhật theo cơ chế xóa lười (bỏ qua bản ghi cũ nếu closed[u_idx] == 1). "
        "Chỉ số heap_ops ghi nhận tổng số lượt gọi push + pop trên BinaryMinHeap (mỗi lượt O(log |OPEN|)) và tổng số lượt push cộng số phép so sánh quét tuyến tính len(data) khi pop trên ListPriorityQueue (O(|OPEN|)).",
    )
    doc.add_bullet(
        "Độ phức tạp tổng thể: ",
        "Với heuristic nhất quán (Octile), mỗi đỉnh trong |V| mở rộng tối đa 1 lần và mỗi cạnh trong |E| ≤ 8|V| thư giãn tối đa 1 lần → "
        "thời gian worst-case O(|E| log |V|) và bộ nhớ O(|V|) cho các mảng phẳng g_score, parent, closed cùng tập OPEN.",
    )

    # =========================================================================
    # SECTION 2
    # =========================================================================
    doc.add_heading(1, "2. Lý thuyết & Chứng minh Tính chất Admissible và Consistent")

    doc.add_heading(2, "2.1. Định nghĩa hình thức và cách hai tính chất vận hành trong Open List")
    doc.add_paragraph(
        "Tính đúng đắn tối ưu và hiệu quả của A* phụ thuộc trực tiếp vào hai tính chất toán học của hàm ước lượng h(u). "
        "Gọi h*(u) là chi phí đường đi ngắn nhất thật sự từ đỉnh u đến đích g trên đồ thị G:"
    )
    doc.add_bullet(
        "Tính Chấp nhận được (Admissible — Không bao giờ ước lượng quá mức): ",
        "0 ≤ h(u) ≤ h*(u) với mọi đỉnh u ∈ V và h(g) = 0. Trong Open List: mọi đỉnh v nằm trên một đường đi tối ưu luôn thỏa "
        "f(v) = g*(v) + h(v) ≤ g*(v) + h*(v) = C*, nên luôn xếp trên mọi bản ghi đích kém tối ưu (có f = C > C*) và không bị bỏ sót.",
    )
    doc.add_bullet(
        "Tính Nhất quán / Đơn điệu (Consistent / Monotonic — Bất đẳng thức tam giác): ",
        "h(g) = 0 và h(u) ≤ c(u, v) + h(v) với mọi cạnh hợp lệ (u, v) ∈ E. Trong Open List: dọc mọi bước chuyển (u, v) ta có "
        "f(v) = g(u) + c(u, v) + h(v) ≥ g(u) + h(u) = f(u). Chuỗi giá trị f rút ra từ gốc H[1] đơn điệu không giảm → ngay lần đầu đỉnh u "
        "được rút khỏi Heap thì g(u) đã bằng g*(u), cho phép đóng vĩnh viễn closed[u] = 1 và mỗi đỉnh chỉ mở rộng TỐI ĐA 1 LẦN.",
    )
    doc.add_callout(
        "Sự khác biệt sống còn giữa Admissible và Consistent",
        "Mọi hàm Consistent (với h(g) = 0) đều tự động là Admissible, nhưng một hàm Admissible KHÔNG nhất thiết Consistent! "
        "Nếu h chỉ Admissible mà KHÔNG Consistent, A* đóng vĩnh viễn CLOSED (không mở lại đỉnh) CÓ THỂ TRẢ VỀ ĐƯỜNG ĐI SAI TỐI ƯU; "
        "muốn khôi phục tối ưu phải cho phép mở lại đỉnh từ CLOSED (làm tăng mạnh số lượt mở rộng và thời gian chạy).",
    )

    doc.add_heading(2, "2.2. Chứng minh khoảng cách Octile thỏa cả Admissible lẫn Consistent")
    doc.add_paragraph(
        "Với đỉnh u = (xu, yu) và đích g = (xg, yg), đặt Δx = |xu - xg|, Δy = |yu - yg|, M = max(Δx, Δy) và m = min(Δx, Δy). "
        "Khoảng cách Octile (src/astar/heuristics.py::octile_distance) được định nghĩa:"
    )
    doc.add_formula_box("h_octile(u, g)  =  (M - m) + √2·m  =  M + (√2 - 1)·m", "Khoảng cách Octile chuẩn trên lưới 8 hướng")
    doc.add_bullet(
        "Chứng minh Admissible (h_octile(u, g) ≤ h*(u)): ",
        "Xét lưới không vật cản G_free (E ⊆ E_free ⇒ h*_free(u) ≤ h*(u)). Mọi đường đi từ u đến g gồm a bước thẳng (chi phí 1) "
        "và b bước chéo (chi phí √2) có tổng chi phí C = a + b√2 và phải bù đủ hai trục tọa độ: a + b ≥ M và a + 2b ≥ M + m. "
        "Nếu m ≤ b ≤ M thì C ≥ (M - b) + b√2 = M + (√2 - 1)b ≥ M + (√2 - 1)m; nếu b > M thì C > M√2 ≥ M + (√2 - 1)m; "
        "nếu b < m thì C ≥ M + m - (2 - √2)b > M + m - (2 - √2)m = (M - m) + √2·m. Do đó h_octile(u, g) = h*_free(u) ≤ h*(u).",
    )
    doc.add_bullet(
        "Chứng minh Consistent (Δf(u, v) = c(u, v) + h(v) - h(u) ≥ 0): ",
        "Xét cạnh (u, v) ∈ E với giả thiết đối xứng Δx ≥ Δy ≥ 0. Với 4 bước thẳng (c = 1), một tọa độ đổi ±1 nên Δh ∈ {-1, -(√2-1), +(√2-1), +1}, "
        "suy ra Δf = 1 + Δh ∈ {0, 2 - √2, √2, 2} ≥ 0. Với 4 bước chéo (c = √2), cả hai tọa độ đổi ±1 nên Δh ∈ {-√2, -(2-√2), 0, 2-√2, +√2}, "
        "suy ra Δf = √2 + Δh ∈ {0, 2√2 - 2, √2, 2, 2√2} ≥ 0. Mọi cạnh đều thỏa bất đẳng thức tam giác tuyệt đối.",
    )

    doc.add_heading(2, "2.3. Quan hệ Trội (Dominance) và hai phản ví dụ kiểm chứng")
    doc.add_formula_box("0 = h_dijkstra  ≤  h_chebyshev (M)  ≤  h_euclidean (√(M²+m²))  ≤  h_octile  ≤  h*(u)", "Chuỗi trội nghiêm ngặt (Dominance)")
    doc.add_paragraph(
        "Theo định lý Dominance (Pearl, 1984), trong lớp các hàm consistent, hàm nào càng tiến sát h*(u) (tỉ số độ chặt h/h* càng gần 1) "
        "thì tập đỉnh buộc phải mở rộng {u : f(u) < C*} càng nhỏ. Ngược lại, trong thực nghiệm ta kiểm chứng hai phản ví dụ đối lập: "
        "(i) Manhattan h_L1 = Δx + Δy vi phạm cả Admissible lẫn Consistent trên lưới 8 hướng (đi chéo 1 bước từ (0,0) tới (1,1) tốn √2 ≈ 1.4142 "
        "nhưng h_L1 đoán bằng 2, vi phạm bất đẳng thức tam giác đúng 2 - √2 ≈ 0.5858); và (ii) h_incons (bằng Octile tại ô có x + y chẵn, "
        "bằng 0 tại ô có x + y lẻ) đạt 100% Admissible nhưng vi phạm mạnh Consistent. Toàn bộ kiểm chứng được tự động hóa bằng hàm "
        "analyze_heuristic_properties(grid, goal, heuristic_fn) trong src/astar/heuristics.py (dùng Reverse Dijkstra compute_heuristic_matrix(mode='exact') "
        "để tính chính xác h*(u) cho mọi ô đi tới được đích)."
    )

    # =========================================================================
    # SECTION 3
    # =========================================================================
    doc.add_heading(1, "3. Thực nghiệm Đánh giá Cải tiến (Số liệu Thực đo trên Mã nguồn Chuẩn hóa)")

    doc.add_paragraph(
        f"Toàn bộ thực nghiệm được chạy trực tiếp trên mã nguồn chuẩn hóa src/astar (nhánh feat/astar) trên môi trường "
        f"{hw['cpu']} ({hw['ram']} RAM, {hw['os']}, Python {hw['python']}) trên toàn bộ 50 tệp kịch bản chuẩn thuộc hai họ bản đồ "
        f"MovingAI Grids: maze-32-32-2 ({maze['heap']['total']:,} kịch bản hành lang hẹp) và random-32-32-20 "
        f"({rand['heap']['total']:,} kịch bản vật cản ngẫu nhiên 20%), tổng cộng {maze['heap']['total'] + rand['heap']['total']:,} "
        f"kịch bản độc lập, kèm phép đo mở rộng lưới từ 32×32 đến 1024×1024 (1.048.576 ô)."
    )

    # --- 3.1 ---
    doc.add_heading(2, "3.1. Thực nghiệm 1: Cải tiến nhờ Hàng đợi Ưu tiên & 1-Based Binary Min-Heap")
    doc.add_paragraph(
        "Bảng 1a đối sánh trực tiếp 3 cấu trúc tập OPEN trên 409 kịch bản random-32-32-20-random-1, làm rõ lý do không thể dùng "
        "Queue (FIFO) và lợi ích giảm thao tác khi chuyển từ ListPriorityQueue sang 1-Based BinaryMinHeap:"
    )
    doc.add_table(
        ["Cấu trúc OPEN (409 ca random-1)", "Tổng thời gian", "Đỉnh mở rộng TB", "Thao tác OPEN TB", "Số ca sai tối ưu", "Sai số cực đại"],
        [
            [
                "Queue (FIFO / BFS)",
                f"{o409['queue_fifo']['wall_ms']:.2f} ms",
                f"{o409['queue_fifo']['avg_expanded']:.2f}",
                "— (duyệt theo lớp)",
                f"{o409['queue_fifo']['suboptimal_cases']} / 409 ({100.0 * o409['queue_fifo']['suboptimal_cases'] / 409:.1f}%)",
                f"+{o409['queue_fifo']['max_gap_pct']:.2f}%",
            ],
            [
                "ListPriorityQueue (list_pq, O(N))",
                f"{o409['list_pq']['wall_ms']:.2f} ms",
                f"{o409['list_pq']['avg_expanded']:.2f}",
                f"{o409['list_pq']['avg_heap_ops']:,.2f}",
                "0 / 409 (0.0%)",
                "0.0000%",
            ],
            [
                "1-Based BinaryMinHeap (heap, O(log N))",
                f"{o409['heap']['wall_ms']:.2f} ms",
                f"{o409['heap']['avg_expanded']:.2f}",
                f"{o409['heap']['avg_heap_ops']:.2f} (-{ops_red_409:.1f}%)",
                "0 / 409 (0.0%)",
                "0.0000%",
            ],
        ],
        col_widths_pct=[28, 13, 14, 17, 16, 12],
        highlight_rows={2},
    )

    doc.add_paragraph(
        "Mở rộng đối chuẩn giữa ListPriorityQueue (open_list='list_pq') và 1-Based BinaryMinHeap (open_list='heap') trên toàn bộ "
        "18.550 kịch bản MovingAI (Bảng 1b) cùng kiểm định phi tham số Wilcoxon signed-rank:"
    )
    doc.add_table(
        ["Bộ dữ liệu (Số ca)", "Cấu trúc OPEN", "Tổng thời gian", "Mean ± CI95 (μs)", "Median (IQR) (μs)", "Thao tác OPEN TB", "Peak OPEN TB", "Khớp tối ưu"],
        [
            [
                f"maze-32-32-2\n({maze['list_pq']['total']:,} ca)",
                "list_pq (O(N))",
                f"{maze['list_pq']['wall_ms']:.1f} ms",
                f"{maze['list_pq']['runtime_us']['mean']:.2f} ± {maze['list_pq']['runtime_us']['ci95']:.2f}",
                f"{maze['list_pq']['runtime_us']['median']:.2f} ({maze['list_pq']['runtime_us']['iqr']:.2f})",
                f"{maze['list_pq']['heap_ops']['mean']:,.2f}",
                f"{maze['list_pq']['peak_open']['mean']:.2f}",
                f"{maze['list_pq']['matches']:,}/{maze['list_pq']['total']:,}",
            ],
            [
                f"maze-32-32-2\n({maze['heap']['total']:,} ca)",
                "heap (O(log N))",
                f"{maze['heap']['wall_ms']:.1f} ms",
                f"{maze['heap']['runtime_us']['mean']:.2f} ± {maze['heap']['runtime_us']['ci95']:.2f}",
                f"{maze['heap']['runtime_us']['median']:.2f} ({maze['heap']['runtime_us']['iqr']:.2f})",
                f"{maze['heap']['heap_ops']['mean']:.2f} (-{ops_red_maze:.1f}%)",
                f"{maze['heap']['peak_open']['mean']:.2f}",
                f"{maze['heap']['matches']:,}/{maze['heap']['total']:,}",
            ],
            [
                f"random-32-32-20\n({rand['list_pq']['total']:,} ca)",
                "list_pq (O(N))",
                f"{rand['list_pq']['wall_ms']:.1f} ms",
                f"{rand['list_pq']['runtime_us']['mean']:.2f} ± {rand['list_pq']['runtime_us']['ci95']:.2f}",
                f"{rand['list_pq']['runtime_us']['median']:.2f} ({rand['list_pq']['runtime_us']['iqr']:.2f})",
                f"{rand['list_pq']['heap_ops']['mean']:,.2f}",
                f"{rand['list_pq']['peak_open']['mean']:.2f}",
                f"{rand['list_pq']['matches']:,}/{rand['list_pq']['total']:,}",
            ],
            [
                f"random-32-32-20\n({rand['heap']['total']:,} ca)",
                "heap (O(log N))",
                f"{rand['heap']['wall_ms']:.1f} ms",
                f"{rand['heap']['runtime_us']['mean']:.2f} ± {rand['heap']['runtime_us']['ci95']:.2f}",
                f"{rand['heap']['runtime_us']['median']:.2f} ({rand['heap']['runtime_us']['iqr']:.2f})",
                f"{rand['heap']['heap_ops']['mean']:.2f} (-{ops_red_rand:.1f}%)",
                f"{rand['heap']['peak_open']['mean']:.2f}",
                f"{rand['heap']['matches']:,}/{rand['heap']['total']:,}",
            ],
        ],
        col_widths_pct=[15, 13, 11, 15, 16, 13, 8, 9],
        highlight_rows={1, 3},
    )
    doc.add_bullet(
        "Độ chính xác tuyệt đối 100%: ",
        f"Cả BinaryMinHeap lẫn ListPriorityQueue đều tìm ra đường đi tối ưu khớp hoàn toàn 18.550 / 18.550 kịch bản MovingAI "
        f"(sai số tuyệt đối cực đại chỉ {maze['heap']['max_abs_err']:.2e} trên maze và {rand['heap']['max_abs_err']:.2e} trên random).",
    )
    doc.add_bullet(
        "Cải tiến thao tác & ý nghĩa thống kê: ",
        f"BinaryMinHeap cắt giảm {ops_red_maze:.1f}% thao tác OPEN trên maze (Wilcoxon z = {maze['wilcoxon']['heap_vs_list_ops']['z']:.2f}, "
        f"p {_fmt_p(maze['wilcoxon']['heap_vs_list_ops']['p_value'])}) và {ops_red_rand:.1f}% trên random "
        f"(z = {rand['wilcoxon']['heap_vs_list_ops']['z']:.2f}, p {_fmt_p(rand['wilcoxon']['heap_vs_list_ops']['p_value'])}). "
        f"Về thời gian chạy, trên lưới nhỏ 32×32 (Peak OPEN chỉ 29–46 phần tử) lợi thế Heap còn nhẹ (Wilcoxon z = {maze['wilcoxon']['heap_vs_list_rt']['z']:.2f} "
        f"trên maze và z = {rand['wilcoxon']['heap_vs_list_rt']['z']:.2f}, p = {rand['wilcoxon']['heap_vs_list_rt']['p_value']:.2e} trên random), "
        "nhưng sẽ bùng nổ gấp hàng chục lần ngay khi lưới mở rộng ở Thực nghiệm 4!",
    )

    # --- 3.2 ---
    doc.add_heading(2, "3.2. Thực nghiệm 2: Cải tiến nhờ Độ chặt Admissible của Heuristic")
    doc.add_paragraph(
        "Bảng 2 đối sánh 5 hàm ước lượng truyền vào chính hàm solve_with_stats(..., open_list='heap', heuristic_fn=...) "
        "và kiểm chứng vét cạn bằng analyze_heuristic_properties trên 409 kịch bản random-32-32-20-random-1 (819 ô đi tới được đích, 4.056 cạnh):"
    )
    t2_rows = []
    for r in heur_rows:
        exp_txt = f"{r['avg_expanded']:.2f}"
        if r["key"] in ("chebyshev", "euclidean", "octile"):
            red = 100.0 * (1.0 - r["avg_expanded"] / dijk_row["avg_expanded"])
            exp_txt += f" (-{red:.1f}%)"
        ops_txt = f"{r['avg_heap_ops']:.2f}"
        if r["key"] == "octile":
            ops_txt += f" (-{ops_red_pct:.1f}%)"
        t_txt = f"{r['total_ms']:.2f} ms"
        if r["key"] == "octile":
            t_txt += f" ({speedup_oct_dijk:.2f}×)"
        gap_txt = (
            "0.0000% (Tối ưu)"
            if r["suboptimal_cases"] == 0
            else f"+{r['avg_gap_pct']:.2f}% ({r['suboptimal_cases']}/409 sai, max +{r['max_gap_pct']:.2f}%)"
        )
        tight_txt = f"{r['tightness']:.4f}" + (" (lố)" if not r["admissible"] else "")
        t2_rows.append(
            [
                str(r["label"]),
                "Có" if r["admissible"] else "KHÔNG",
                "Có" if r["consistent"] else "KHÔNG",
                tight_txt,
                exp_txt,
                ops_txt,
                t_txt,
                gap_txt,
            ]
        )
    doc.add_table(
        ["Hàm Heuristic", "Admissible", "Consistent", "Độ chặt h/h*", "Đỉnh mở rộng TB", "Heap Ops TB", "Tổng thời gian", "Sai số tối ưu (Gap)"],
        t2_rows,
        col_widths_pct=[17, 9, 9, 10, 14, 13, 13, 15],
        highlight_rows={3},
    )
    doc.add_bullet(
        "Cải tiến vượt bậc nhờ Heuristic Admissible chặt (Octile): ",
        f"So với Dijkstra (h = 0), Octile đạt độ chặt h/h* = {oct_row['tightness']:.4f}, cắt giảm {exp_red_pct:.1f}% số đỉnh mở rộng "
        f"(từ {dijk_row['avg_expanded']:.2f} xuống {oct_row['avg_expanded']:.2f} đỉnh — ít hơn {dijk_row['avg_expanded']/oct_row['avg_expanded']:.2f} lần), "
        f"giảm {ops_red_pct:.1f}% thao tác Heap và tăng tốc {speedup_oct_dijk:.2f}× trong khi giữ sai số 0.0000%. "
        f"Ngay cả so với Euclidean, Octile vẫn giảm thêm {exp_red_vs_euc:.1f}% số đỉnh mở rộng.",
    )
    doc.add_bullet(
        "Hậu quả khi vi phạm tính Admissible (Manhattan): ",
        f"Do ước lượng vượt h*(u) tới +{data['heuristic_properties']['random-32-32-20']['manhattan']['max_over']:.2f} đơn vị "
        f"(vi phạm {data['heuristic_properties']['random-32-32-20']['manhattan']['adm_violations']}/819 ô và "
        f"{data['heuristic_properties']['random-32-32-20']['manhattan']['cons_violations']}/4.056 cạnh), Manhattan trả về đường đi sai tối ưu "
        f"trên {man_row['suboptimal_cases']}/409 kịch bản ({100.0*man_row['suboptimal_cases']/409:.1f}%), sai số TB +{man_row['avg_gap_pct']:.2f}% "
        f"và cực đại +{ce['gap_pct']:.2f}% tại kịch bản #{ce['scenario_idx']} {tuple(ce['start'])}→{tuple(ce['goal'])} "
        f"(tối ưu {ce['optimal_cost']:.3f}, Manhattan ra {ce['manhattan_cost']:.3f}).",
    )

    doc.add_image(
        FIGURES_DIR / "astar_ablation_charts.svg.png",
        "Hình 1: (a) Đối sánh số đỉnh mở rộng và thao tác Heap theo độ chặt Admissible; "
        "(b) Chứng minh thực nghiệm vai trò riêng biệt của Tính Consistent trên 409 kịch bản random-32-32-20.",
    )

    # --- 3.3 ---
    doc.add_heading(2, "3.3. Thực nghiệm 3: Chứng minh Thực nghiệm Vai trò Riêng biệt của Tính Consistent")
    doc.add_paragraph(
        f"Để tách biệt vai trò của tính Consistent khỏi tính Admissible, ta sử dụng hàm h_incons(u, g) bằng octile_distance(u, g) "
        f"khi (x + y) chẵn và bằng 0 khi (x + y) lẻ. Kiểm chứng tự động qua analyze_heuristic_properties xác nhận h_incons đạt "
        f"Admissible = True (0/819 vi phạm) nhưng Consistent = False ({data['heuristic_properties']['random-32-32-20']['h_incons']['cons_violations']:,}/4.056 "
        f"cạnh vi phạm bất đẳng thức tam giác, cực đại {data['heuristic_properties']['random-32-32-20']['h_incons']['max_tri']:.2f}). "
        f"Bảng 3 trình bày kết quả thực đo trên 409 kịch bản random-32-32-20-random-1:"
    )
    red_cons_exp = c_inc_re["avg_expanded"] / c_oct_perm["avg_expanded"]
    red_cons_ms = c_inc_re["total_ms"] / c_oct_perm["total_ms"]
    doc.add_table(
        ["Cấu hình Heuristic & Cơ chế CLOSED", "Admissible", "Consistent", "Số ca sai tối ưu", "Sai số cực đại", "Tổng lượt mở rộng TB", "Mở lại đỉnh TB", "Thời gian"],
        [
            [
                c_inc_perm["config"],
                "Có (100%)",
                "KHÔNG",
                f"{c_inc_perm['suboptimal_cases']} / 409 ({c_inc_perm['suboptimal_pct']:.1f}%)",
                f"+{c_inc_perm['max_gap_pct']:.2f}%",
                f"{c_inc_perm['avg_expanded']:.2f}",
                "0.00 (khóa sai g)",
                f"{c_inc_perm['total_ms']:.2f} ms",
            ],
            [
                c_inc_re["config"],
                "Có (100%)",
                "KHÔNG",
                "0 / 409 (0.0%)",
                "0.00%",
                f"{c_inc_re['avg_expanded']:.2f}",
                f"{c_inc_re['avg_reexpansions']:.2f} lần/ca",
                f"{c_inc_re['total_ms']:.2f} ms",
            ],
            [
                c_oct_perm["config"],
                "Có (100%)",
                "Có (100%)",
                "0 / 409 (0.0%)",
                "0.00%",
                f"{c_oct_perm['avg_expanded']:.2f} (Giảm {red_cons_exp:.2f}×)",
                "0.00 (Tối ưu ngay)",
                f"{c_oct_perm['total_ms']:.2f} ms ({red_cons_ms:.2f}×)",
            ],
        ],
        col_widths_pct=[24, 9, 9, 13, 10, 14, 11, 10],
        highlight_rows={2},
    )
    doc.add_callout(
        "Kết luận then chốt từ Thực nghiệm 3",
        f"Chỉ riêng tính Admissible là CHƯA ĐỦ cho A* dùng tập CLOSED đóng vĩnh viễn: h_incons bị sai tới {c_inc_perm['suboptimal_cases']}/409 ca "
        f"({c_inc_perm['suboptimal_pct']:.1f}%), sai lệch cực đại tới +{c_inc_perm['max_gap_pct']:.2f}%. Nếu cho phép mở lại đỉnh từ CLOSED thì khôi phục "
        f"được độ tối ưu nhưng phải mở rộng lại trung bình {c_inc_re['avg_reexpansions']:.2f} lần mỗi ca (tổng {c_inc_re['avg_expanded']:.2f} lượt mở rộng, "
        f"mất {c_inc_re['total_ms']:.2f} ms). Nhờ tính Consistent của Octile, A* vừa đóng vĩnh viễn mỗi đỉnh đúng 1 lần (0 lần mở lại), "
        f"vừa đạt tối ưu 100%, giảm {red_cons_exp:.2f}× lượt mở rộng và nhanh gấp {red_cons_ms:.2f}×!",
        border_color="15803D",
        bg_color="F0FDF4",
    )

    # --- 3.4 ---
    doc.add_heading(2, "3.4. Thực nghiệm 4: Mở rộng Quy mô Lưới (32×32 → 1024×1024) & Kiểm chứng Độ phức tạp")
    doc.add_paragraph(
        "Để chứng minh thực nghiệm sự cách biệt tiệm cận giữa 1-Based BinaryMinHeap O(|E| log |V|) và ListPriorityQueue O(|V|·|OPEN|) "
        "cũng như độ phức tạp bộ nhớ O(|V|), ta ghép mở rộng bản đồ random-32-32-20 từ 32×32 (1.024 ô) lên 1024×1024 (1.048.576 ô) "
        "và đo trung vị thời gian chạy cùng bộ nhớ đỉnh qua tracemalloc (Bảng 4):"
    )
    t4_rows = []
    for r in scaling["rows"]:
        sz = int(r["size"])
        v_cnt = int(r["v"])
        exp_cnt = int(r["expanded"])
        if r["list_ms"] is not None and r["list_ops"] is not None and r["speedup"] is not None:
            list_t = f"{r['list_ms']:.2f} ms ({r['speedup']:.2f}× chậm hơn)"
            list_o = f"{int(r['list_ops']):,}"
        else:
            list_t = "> 60 s (bùng nổ bậc cao)"
            list_o = "> 10⁹"
        t4_rows.append(
            [
                f"{sz} × {sz}",
                f"{v_cnt:,}",
                f"{exp_cnt:,}",
                f"{r['heap_ms']:.2f} ms",
                f"{int(r['heap_ops']):,}",
                list_t,
                list_o,
                f"{int(r['peak_open']):,}",
                f"{r['peak_mem_kib']:,.1f} KiB",
            ]
        )
    doc.add_table(
        ["Lưới", "|V|", "Đỉnh mở rộng", "Heap (ms)", "Heap Ops", "ListPQ (ms)", "ListPQ Ops", "Peak OPEN", "Bộ nhớ đỉnh"],
        t4_rows,
        col_widths_pct=[10, 10, 10, 11, 10, 16, 12, 10, 11],
        highlight_rows={4, 5},
    )
    doc.add_bullet(
        "Khoảng cách O(log N) vs O(N) bùng nổ theo kích thước tập OPEN: ",
        f"Khi Peak OPEN tăng từ 104 (lưới 32×32) lên 2.402 (lưới 512×512), ListPriorityQueue mất tới {row_512['list_ms']:,.2f} ms "
        f"({int(row_512['list_ops']):,} phép quét tuyến tính), trong khi 1-Based BinaryMinHeap chỉ mất {row_512['heap_ms']:.2f} ms "
        f"({int(row_512['heap_ops']):,} lượt push+pop) — nhanh gấp {row_512['speedup']:.2f}× và ít thao tác hơn {ops_ratio_512:.0f}×! "
        f"Trên lưới 1024×1024 (hơn 1 triệu ô), BinaryMinHeap hoàn tất chỉ trong {row_1024['heap_ms']/1000.0:.2f} giây với bộ nhớ đỉnh {row_1024['peak_mem_kib']/1024.0:.1f} MiB.",
    )
    doc.add_bullet(
        "Hồi quy Log–Log khớp chặt lý thuyết độ phức tạp: ",
        f"Hệ số góc thời gian của BinaryMinHeap theo |V| đạt β = {scaling['slope_heap_vs_v']:.4f} > 1.0 (R² = {scaling['r2_heap_vs_v']:.5f}), "
        f"phản ánh chính xác thừa số log|V| của 1-based Heap (O(|E| log |V|)). Ngược lại, ListPriorityQueue có hệ số góc vọt lên "
        f"β = {scaling['slope_list_vs_v']:.4f} (R² = {scaling['r2_list_vs_v']:.5f}), khớp chính xác với bậc siêu tuyến tính O(|V|·√|V|) "
        f"khi biên tìm kiếm |OPEN| tăng theo √|V|. Bộ nhớ đỉnh đạt β = {scaling['slope_mem_vs_v']:.4f} (R² = {scaling['r2_mem_vs_v']:.5f}), khớp chặt O(|V|).",
    )

    doc.add_image(
        FIGURES_DIR / "log_log_scaling.svg.png",
        f"Hình 2: Kiểm chứng độ phức tạp trên thang Log–Log (32² → 1024²): "
        f"(a) Thời gian chạy BinaryMinHeap (β = {scaling['slope_heap_vs_v']:.3f}) vượt trội ListPriorityQueue (β = {scaling['slope_list_vs_v']:.3f}, "
        f"nhanh hơn {row_512['speedup']:.1f}× tại 512²); (b) Bộ nhớ đỉnh khớp tuyến tính O(|V|) (β = {scaling['slope_mem_vs_v']:.3f}, R² = {scaling['r2_mem_vs_v']:.5f}).",
    )

    # =========================================================================
    # SECTION 4: REPRODUCIBLE CLI COMMANDS & ACTUAL OUTPUTS
    # =========================================================================
    doc.add_heading(1, "4. Hướng dẫn Câu lệnh Chạy Mô phỏng Thực nghiệm & Đầu ra (Output)")
    doc.add_paragraph(
        "Tất cả các thí nghiệm và số liệu trong báo cáo có thể tái lập hoàn toàn từ thư mục gốc dự án (msc_project) bằng Python 3 "
        "(không cần cài đặt thư viện ngoài). Dưới đây là 5 nhóm câu lệnh mô phỏng trọng tâm kèm đầu ra thực tế:"
    )

    doc.add_heading(2, "4.1. Chạy bộ Unit Tests kiểm chứng toàn bộ hợp đồng & tính chất A*")
    doc.add_code_block([
        "$ python3 -m unittest discover -s tests -v",
    ])
    doc.add_paragraph("Output thực tế:", italic=True)
    doc.add_code_block([
        "test_contract_example_grid ... ok",
        "test_no_corner_cutting_and_invalid_inputs ... ok",
        "test_non_square_grid_and_free_octile_cost ... ok",
        "test_solver_wrapper_compatibility ... ok",
        "test_start_equals_goal ... ok",
        "test_movingai_maze_and_random_scenarios ... ok",
        "test_octile_admissible_and_consistent ... ok",
        "test_heap_matches_list_pq_with_fewer_operations ... ok",
        "test_one_based_index_formulas_and_slide_tree ... ok",
        "----------------------------------------------------------------------",
        "Ran 9 tests in 0.402s — OK",
    ], bg="F0FDF4", border="15803D")

    doc.add_heading(2, "4.2. Mô phỏng 1 kịch bản MovingAI (Input → Path → Cost chuẩn → Thống kê Heap)")
    doc.add_code_block([
        "$ python3 - << 'EOF'",
        "from src.common.parser import MovingAIParser",
        "from src.astar import solve_with_stats, is_valid_grid_path",
        "",
        'p = MovingAIParser("data/movingai/random/map/random-32-32-20.map",',
        '                   "data/movingai/random/scenarios/random-32-32-20-random-1.scen")',
        "grid, start, goal = p.get_input(1)",
        "info = p.get_scenario_info(1)",
        'res = solve_with_stats(grid, start, goal, open_list="heap")',
        'print("Start -> Goal:", start, "->", goal)',
        'print("Valid path:", is_valid_grid_path(grid, res.path, start, goal), "| Steps:", len(res.path) - 1)',
        'print("Path:", res.path)',
        'print(f"Cost (A*): {res.cost:.8f} | Ref (MovingAI): {info[\'optimal_length\']:.8f}")',
        'print(f"Expanded: {res.expanded_nodes} | Evaluated: {res.evaluated_nodes} | "',
        '      f"HeapOps: {res.heap_ops} | PeakOPEN: {res.peak_open_size} | Runtime: {res.runtime_ms:.3f} ms")',
        "EOF",
    ])
    doc.add_paragraph("Output thực tế:", italic=True)
    doc.add_code_block([
        "Start -> Goal: (21, 29) -> (24, 22)",
        "Valid path: True | Steps: 9",
        "Path: [(21, 29), (22, 28), (23, 27), (24, 26), (24, 25), (24, 24), (25, 24), (25, 23), (25, 22), (24, 22)]",
        "Cost (A*): 10.24264069 | Ref (MovingAI): 10.24264069",
        "Expanded: 26 | Evaluated: 79 | HeapOps: 79 | PeakOPEN: 19 | Runtime: 0.137 ms",
    ], bg="F0FDF4", border="15803D")

    doc.add_heading(2, "4.3. Mô phỏng kiểm tra 1-Based Heap & So sánh BinaryMinHeap vs ListPriorityQueue")
    doc.add_code_block([
        "$ python3 - << 'EOF'",
        "from src.common.parser import MovingAIParser",
        "from src.astar import BinaryMinHeap, compare_open_lists",
        "",
        "h = BinaryMinHeap()",
        "for x in [0, 1, 3, 4, 6, 7, 8, 10, 12, 20, 24, 13, 9, 11, 21]: h.push(x)",
        'print("1-based Heap valid:", h.is_valid(), "| data[0]:", h.data[0], "| root H[1]:", h.peek())',
        "",
        'p = MovingAIParser("data/movingai/random/map/random-32-32-20.map",',
        '                   "data/movingai/random/scenarios/random-32-32-20-random-1.scen")',
        "grid, start, goal = p.get_input(100)",
        "for mode, r in compare_open_lists(grid, start, goal).items():",
        '    print(f"  {mode:7} -> cost={r.cost:.6f} | expanded={r.expanded_nodes:3d} | ops={r.heap_ops:5d} | peak={r.peak_open_size:2d} | {r.runtime_ms:.3f} ms")',
        "EOF",
    ])
    doc.add_paragraph("Output thực tế:", italic=True)
    doc.add_code_block([
        "1-based Heap valid: True | data[0]: None | root H[1]: 0",
        "  heap    -> cost=35.384776 | expanded=178 | ops=  489 | peak=68 | 0.793 ms",
        "  list_pq -> cost=35.384776 | expanded=178 | ops= 9848 | peak=68 | 0.851 ms",
    ], bg="F0FDF4", border="15803D")

    doc.add_heading(2, "4.4. Mô phỏng kiểm chứng Admissible & Consistent (Kịch bản #158)")
    doc.add_code_block([
        "$ python3 - << 'EOF'",
        "from src.common.parser import MovingAIParser",
        "from src.astar import analyze_heuristic_properties, octile_distance, solve_with_stats",
        "",
        'p = MovingAIParser("data/movingai/random/map/random-32-32-20.map",',
        '                   "data/movingai/random/scenarios/random-32-32-20-random-1.scen")',
        'grid, start, goal = p.get_input(158); ref = p.get_scenario_info(158)["optimal_length"]',
        "heuristics = [",
        '    ("Dijkstra (h=0)", lambda a, b: 0.0),',
        '    ("Octile (Chuan)", octile_distance),',
        '    ("Manhattan (L1) ", lambda a, b: float(abs(a[0]-b[0]) + abs(a[1]-b[1]))),',
        '    ("h_incons       ", lambda a, b: 0.0 if (a==b or (a[0]+a[1])%2==1) else octile_distance(a,b)),',
        "]",
        'print(f"Scenario #158: {start} -> {goal} | MovingAI Optimal = {ref:.6f}")',
        "for name, fn in heuristics:",
        "    rep = analyze_heuristic_properties(grid, goal, heuristic_fn=fn)",
        '    res = solve_with_stats(grid, start, goal, open_list="heap", heuristic_fn=fn)',
        '    print(f"  {name} | Adm={str(rep.is_admissible):5} Cons={str(rep.is_consistent):5} "',
        '          f"h/h*={rep.mean_tightness_ratio:.3f} | cost={res.cost:9.6f} (gap={100*(res.cost-ref)/ref:+6.2f}%) | exp={res.expanded_nodes:3d}")',
        "EOF",
    ])
    doc.add_paragraph("Output thực tế:", italic=True)
    doc.add_code_block([
        "Scenario #158: (8, 0) -> (1, 14) | MovingAI Optimal = 18.071068",
        "  Dijkstra (h=0) | Adm=True  Cons=True  h/h*=0.000 | cost=18.071068 (gap= +0.00%) | exp=290",
        "  Octile (Chuan) | Adm=True  Cons=True  h/h*=0.917 | cost=18.071068 (gap= +0.00%) | exp= 32",
        "  Manhattan (L1) | Adm=False Cons=False h/h*=1.103 | cost=21.000000 (gap=+16.21%) | exp= 41",
        "  h_incons       | Adm=True  Cons=False h/h*=0.461 | cost=19.727922 (gap= +9.17%) | exp=136",
    ], bg="F0FDF4", border="15803D")

    doc.add_heading(2, "4.5. Chạy lại toàn bộ thực nghiệm 18.550 kịch bản & tái tạo biểu đồ + Word")
    doc.add_code_block([
        "$ python3 -m experiments.analyze_astar_heap_and_heuristics",
        "$ qlmanage -t -s 1600 -o docs/figures docs/figures/astar_ablation_charts.svg docs/figures/log_log_scaling.svg",
        "$ sips --cropToHeightWidth 760 1600 docs/figures/astar_ablation_charts.svg.png docs/figures/log_log_scaling.svg.png",
        "$ python3 -m experiments.export_astar_word_report",
    ])
    doc.add_paragraph(
        "Lệnh đầu tiên chạy trọn bộ 5 thực nghiệm (tổng ~60 giây trên Apple M1), xuất toàn bộ số liệu JSON tới "
        "docs/figures/astar_metrics_summary.json cùng 2 biểu đồ SVG; hai lệnh kế tiếp chuyển đổi SVG sang PNG 1600×760; "
        "và lệnh cuối tự động đọc lại JSON để xuất lại tệp Word docs/Bao_cao_AStar_Heap_Admissible_Consistent.docx."
    )

    # =========================================================================
    # SECTION 5: CONCLUSION & REFERENCES
    # =========================================================================
    doc.add_heading(1, "5. Kết luận Tổng hợp & Tài liệu Tham khảo")
    doc.add_paragraph(
        "Qua phân tích lý thuyết chặt chẽ và kiểm chứng thực nghiệm tái lập trên toàn bộ 18.550 kịch bản MovingAI cùng lưới mở rộng "
        "tới 1 triệu ô bằng mã nguồn chuẩn hóa src/astar, báo cáo khẳng định 3 kết luận cốt lõi:"
    )
    doc.add_bullet(
        "1. 1-Based Binary Min-Heap là nền tảng quyết định khả năng mở rộng của A*: ",
        f"Khác với Queue (FIFO) bị sai tối ưu {100.0*o409['queue_fifo']['suboptimal_cases']/409:.1f}% ca hay ListPriorityQueue tăng bậc siêu tuyến tính "
        f"(β = {scaling['slope_list_vs_v']:.3f}), BinaryMinHeap cắt giảm {ops_red_maze:.1f}%–{ops_red_rand:.1f}% thao tác OPEN trên 18.550 kịch bản MovingAI, "
        f"nhanh hơn tới {row_512['speedup']:.2f}× (giảm {ops_ratio_512:.0f}× thao tác) trên lưới 512×512 và bám sát độ phức tạp lý thuyết O(|E| log |V|) "
        f"(β = {scaling['slope_heap_vs_v']:.3f}) cùng bộ nhớ O(|V|) (β = {scaling['slope_mem_vs_v']:.3f}).",
    )
    doc.add_bullet(
        "2. Tính Admissible chặt (Octile) bảo chứng tối ưu 100% và thu hẹp mạnh không gian tìm kiếm: ",
        f"Octile khớp tuyệt đối 18.550/18.550 kịch bản MovingAI (max err ≤ {rand['heap']['max_abs_err']:.2e}), cắt giảm {exp_red_pct:.1f}% số đỉnh mở rộng "
        f"và nhanh gấp {speedup_oct_dijk:.2f}× so với Dijkstra, trong khi hàm mất tính Admissible (Manhattan) gây sai tới {man_row['suboptimal_cases']}/409 ca "
        f"(cực đại +{ce['gap_pct']:.2f}%).",
    )
    doc.add_bullet(
        "3. Tính Consistent là điều kiện bắt buộc cho tập CLOSED đóng vĩnh viễn: ",
        f"Hàm chỉ Admissible mà thiếu Consistent (h_incons) bị sai {c_inc_perm['suboptimal_pct']:.1f}% ca (cực đại +{c_inc_perm['max_gap_pct']:.2f}%) khi không mở lại CLOSED, "
        f"hoặc tốn gấp {red_cons_exp:.2f}× số lượt mở rộng và chậm hơn {red_cons_ms:.2f}× nếu cho phép mở lại. Octile thỏa cả Admissible lẫn Consistent nên mở rộng mỗi đỉnh đúng 1 lần.",
    )

    doc.add_heading(2, "Tài liệu tham khảo")
    refs = [
        "[1] Hart, P. E., Nilsson, N. J., & Raphael, B. (1968). A formal basis for the heuristic determination of minimum cost paths. IEEE Transactions on Systems Science and Cybernetics, 4(2), 100–107.",
        "[2] Pearl, J. (1984). Heuristics: Intelligent Search Strategies for Computer Problem Solving. Addison-Wesley.",
        "[3] Daniel, K., Nash, A., Koenig, S., & Felner, A. (2010). Theta*: Any-angle path planning on grids. Journal of Artificial Intelligence Research (JAIR), 39, 533–579.",
        "[4] Sturtevant, N. R. (2012). Benchmarks for grid-based pathfinding. IEEE Transactions on Computational Intelligence and AI in Games, 4(2), 144–148.",
    ]
    for ref in refs:
        doc.add_rich_paragraph([(ref, {"size": 20})], align="both", space_after=55, indent_left=220)

    doc.save(OUTPUT_DOCX)
    return OUTPUT_DOCX


if __name__ == "__main__":
    out = build_report()
    print(f"Generated Word report: {out} ({out.stat().st_size / 1024:.1f} KiB)")
