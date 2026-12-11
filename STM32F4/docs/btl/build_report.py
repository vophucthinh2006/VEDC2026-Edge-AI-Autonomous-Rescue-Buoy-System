"""Dựng báo cáo BTL .docx từ file Word mẫu của nhóm (giữ bìa, style, section, đánh số trang).

    python build_report.py [đường_dẫn_mẫu.docx]
Sau đó chạy update_fields.ps1 để Word cập nhật mục lục, số bảng/hình và xuất PDF.
Chỗ còn phải điền nằm trong [...] và được tô vàng.
"""
import copy
import os
import re
import sys
from pathlib import Path

import docx
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_BREAK, WD_COLOR_INDEX
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt
from PIL import Image

HERE = Path(__file__).resolve().parent
TEMPLATE = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(
    r"D:/MyBK/HK261/SCT/BTL/Tuần 7/Claude/09_nop_bai/MSSV_Lớp L05_Nhóm 04_Đề tài 01/1_Bao_cao/BaoCao_L05_Nhom04.docx")
OUT = Path(os.environ.get("BTL_OUT", HERE / "Nhom4_PhaoCuuHo_FreeRTOS_STM32F407.docx"))  # BTL_OUT khi file đang mở trong Word
PNG = HERE / "so_do" / "png"
PROTEUS = HERE / "proteus"   # ảnh chụp mô phỏng Proteus (chương 8)

TITLE = "Firmware FreeRTOS cho bộ điều khiển phao cứu hộ tự hành trên STM32F407"

d = docx.Document(str(TEMPLATE))
body = d.element.body
PH = re.compile(r"(\[[^\]0-9][^\]]*\])")   # [chỗ cần điền]; [1/2] là chữ thật trên màn hình


# ------------------------------------------------------------------ tiện ích
def set_text(p, text):
    """Thay chữ của đoạn, giữ định dạng run đầu tiên."""
    runs = p.runs
    if not runs:
        p.add_run(text)
        return
    runs[0].text = text
    for r in runs[1:]:
        r._r.getparent().remove(r._r)


def add_runs(p, text, bold=False):
    for part in PH.split(text):
        if not part:
            continue
        r = p.add_run(part)
        r.bold = bold or None
        if PH.fullmatch(part):
            r.font.highlight_color = WD_COLOR_INDEX.YELLOW


def para(text, style=None, align=None, bold=False):
    p = d.add_paragraph(style=style)
    add_runs(p, text, bold)
    if align is not None:
        p.alignment = align
    return p


def bullet(text):
    return para(text, style="List Bullet")


def page_break():
    p = d.add_paragraph()
    p.add_run().add_break(WD_BREAK.PAGE)


def heading(text, level):
    if level == 1 and heading.count:
        page_break()
    heading.count += 1
    return d.add_paragraph(text, style=f"Heading {level}")


heading.count = 0


def field(p, instr, cached):
    def r(tag, **attr):
        run = OxmlElement("w:r")
        el = OxmlElement(tag)
        for k, v in attr.items():
            el.set(qn(k), v)
        run.append(el)
        return run, el
    p._p.append(r("w:fldChar", **{"w:fldCharType": "begin"})[0])
    run, el = r("w:instrText")
    el.set(qn("xml:space"), "preserve")
    el.text = f" {instr} "
    p._p.append(run)
    p._p.append(r("w:fldChar", **{"w:fldCharType": "separate"})[0])
    run, el = r("w:t")
    el.text = cached
    p._p.append(run)
    p._p.append(r("w:fldChar", **{"w:fldCharType": "end"})[0])


SEQ = {"Bang": 0, "Hinh": 0}


def caption(kind, text):
    SEQ[kind] += 1
    p = d.add_paragraph(style="Caption")
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.keep_with_next = kind == "Bang"
    p.add_run("Bảng " if kind == "Bang" else "Hình ")
    field(p, f"SEQ {kind} \\* ARABIC", str(SEQ[kind]))
    add_runs(p, ". " + text)
    return SEQ[kind]


def cell_text(cell, text, bold=False, center=False):
    p = cell.paragraphs[0]
    pf = p.paragraph_format
    pf.space_after = Pt(1)
    pf.line_spacing = 1.0
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER if center else WD_ALIGN_PARAGRAPH.LEFT
    for i, line in enumerate(text.split("\n")):
        if i:
            p = cell.add_paragraph()
            p.paragraph_format.space_after = Pt(1)
            p.paragraph_format.line_spacing = 1.0
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER if center else WD_ALIGN_PARAGRAPH.LEFT
        for part in PH.split(line):
            if not part:
                continue
            r = p.add_run(part)
            r.font.size = Pt(13)
            r.bold = bold or None
            if PH.fullmatch(part):
                r.font.highlight_color = WD_COLOR_INDEX.YELLOW


def table(title, headers, rows, widths_cm, center_cols=()):
    caption("Bang", title)
    t = d.add_table(rows=1 + len(rows), cols=len(headers))
    t.style = d.styles["Table Grid"]
    tblPr = t._tbl.tblPr
    jc = OxmlElement("w:jc")
    jc.set(qn("w:val"), "center")
    tblPr.append(jc)
    layout = OxmlElement("w:tblLayout")
    layout.set(qn("w:type"), "fixed")
    tblPr.append(layout)
    for gc, w in zip(t._tbl.tblGrid.findall(qn("w:gridCol")), widths_cm):   # bảng fixed lấy độ rộng từ lưới
        gc.set(qn("w:w"), str(round(w / 2.54 * 1440)))
    for ri, row in enumerate([headers] + rows):
        tr = t.rows[ri]
        trPr = tr._tr.get_or_add_trPr()
        for tag in ("w:cantSplit", "w:tblHeader") if ri == 0 else ("w:cantSplit",):
            trPr.append(OxmlElement(tag))
        for ci, val in enumerate(row):
            c = tr.cells[ci]
            c.width = Cm(widths_cm[ci])
            cell_text(c, str(val), bold=ri == 0, center=ci in center_cols)
            for p in c.paragraphs:                  # giữ cả bảng trên một trang
                p.paragraph_format.keep_with_next = ri < len(rows)
    d.add_paragraph()   # khoảng trống sau bảng như file mẫu
    return t


def figure(name, title, width_cm=15.0, max_h_cm=19.0, folder=PNG):
    img = folder / f"{name}.png"
    w, h = Image.open(img).size
    width = min(width_cm, max_h_cm * w / h)
    p = d.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.keep_with_next = True
    p.add_run().add_picture(str(img), width=Cm(width))
    return caption("Hinh", title)


# ------------------------------------------------------------------ bìa
P = d.paragraphs
set_text(P[5], "LẬP TRÌNH HỆ THỐNG NHÚNG")
set_text(P[7], "Đề tài: " + TITLE)
set_text(P[8], "Giảng viên hướng dẫn: TS. Trần Phương Thảo")
set_text(P[9], "Lớp L01, Nhóm 4, HK261")

# (họ tên, MSSV, công việc ở chương 10, bản ngắn trên bìa)
TASKS = [
    ("Trần Nguyên Khánh", "2311536",
     "Cấu hình CubeMX và FreeRTOS; thiết kế 5 task, mutex, hàng đợi; tích hợp và biên dịch",
     "FreeRTOS, các task"),
    ("Trần Đức Huy", "2311245",
     "Driver màn hình ST7735, nội dung hai trang, nút PA0; test trên máy tính", "Màn hình, nút, test"),
    ("Võ Quang Vinh", "2313936",
     "Giao thức UART và công cụ máy tính; mô phỏng Proteus; sơ đồ và báo cáo", "UART, Proteus, báo cáo"),
]
members = d.tables[0]
for row in list(members.rows)[1 + len(TASKS):]:   # mẫu có 6 dòng thành viên
    members._tbl.remove(row._tr)
for vm in members._tbl.xpath(".//w:vMerge"):      # mẫu gộp dọc cột Phân công; mỗi người một ô
    vm.getparent().remove(vm)
for k, row in enumerate(members.rows[1:], start=1):
    name, mssv, _, short = TASKS[k - 1]
    for c, v in zip(row.cells, [str(k), name, mssv, short, "100%"]):
        set_text(c.paragraphs[0], v)
ref = members.rows[1].cells[3].paragraphs[0].runs[0]._r.rPr   # ô gộp cũ mất định dạng chữ: chép từ dòng 1
for row in members.rows[2:]:
    run = row.cells[3].paragraphs[0].runs[0]._r
    if run.rPr is not None:
        run.remove(run.rPr)
    if ref is not None:
        run.insert(0, copy.deepcopy(ref))


def table_font(t, size=13):
    for row in t.rows:
        for c in row.cells:
            for p in c.paragraphs:
                for r in p.runs:
                    r.font.size = Pt(size)
                    r.font.highlight_color = None


table_font(members)
# cỡ 13 làm tên và MSSV xuống dòng: chia lại cột, giữ tổng bề rộng của mẫu
grid = members._tbl.tblGrid.findall(qn("w:gridCol"))
total = sum(int(g.get(qn("w:w"))) for g in grid)
for ci, (g, share) in enumerate(zip(grid, (0.10, 0.28, 0.15, 0.32, 0.15))):
    g.set(qn("w:w"), str(round(total * share)))
    for row in members.rows:
        row.cells[ci].width = round(total * share) * 635   # twip -> EMU


# ------------------------------------------------------------------ mục lục, danh mục: field trống, Word cập nhật
def reset_list(title_text, instr):
    paras = d.paragraphs
    idx = next(i for i, p in enumerate(paras) if p.text.strip() == title_text)
    title = paras[idx]
    nxt = title._p.getnext()
    while nxt is not None and nxt.tag == qn("w:p") and nxt.xpath(".//w:pStyle[starts-with(@w:val,'TOC') or @w:val='TableofFigures']"):
        after = nxt.getnext()
        body.remove(nxt)
        nxt = after
    # đoạn trống chỉ chứa fldChar end của field cũ
    if nxt is not None and nxt.xpath(".//w:fldChar[@w:fldCharType='end']") and not "".join(nxt.itertext()).strip():
        body.remove(nxt)
    p = OxmlElement("w:p")
    title._p.addnext(p)
    from docx.text.paragraph import Paragraph
    para_ = Paragraph(p, title._parent)
    field(para_, instr, "Nhấn chuột phải, chọn Update Field để cập nhật.")


reset_list("MỤC LỤC", 'TOC \\o "1-2" \\h \\z \\u')
reset_list("DANH MỤC BẢNG BIỂU", 'TOC \\h \\z \\c "Bang"')
reset_list("DANH MỤC HÌNH ẢNH", 'TOC \\h \\z \\c "Hinh"')

ABBR = [
    ("DMA", "Direct Memory Access", "Truy cập bộ nhớ trực tiếp"),
    ("ESC", "Electronic Speed Controller", "Bộ điều tốc động cơ"),
    ("GPIO", "General Purpose Input/Output", "Chân vào/ra đa dụng"),
    ("HAL", "Hardware Abstraction Layer", "Thư viện phần cứng của ST"),
    ("I2C", "Inter-Integrated Circuit", "Bus nối tiếp hai dây"),
    ("IMU", "Inertial Measurement Unit", "Cảm biến quán tính"),
    ("LoRa", "Long Range", "Truyền vô tuyến tầm xa"),
    ("PWM", "Pulse Width Modulation", "Điều chế độ rộng xung"),
    ("RTOS", "Real-Time Operating System", "Hệ điều hành thời gian thực"),
    ("SPI", "Serial Peripheral Interface", "Bus nối tiếp đồng bộ"),
    ("TFT", "Thin-Film Transistor", "Màn hình tinh thể lỏng ma trận tích cực"),
    ("UART", "Universal Asynchronous Receiver-Transmitter", "Giao tiếp nối tiếp không đồng bộ"),
]
abbr = d.tables[1]
proto = copy.deepcopy(abbr.rows[1]._tr)
for r in list(abbr.rows)[1:]:
    abbr._tbl.remove(r._tr)
for a in ABBR:
    tr = copy.deepcopy(proto)
    abbr._tbl.append(tr)
    from docx.table import _Row
    row = _Row(tr, abbr)
    for c, v in zip(row.cells, a):
        set_text(c.paragraphs[0], v)
table_font(abbr)

# ------------------------------------------------------------------ xoá thân cũ (sau section break cuối phần đầu)
sect_paras = [p for p in d.paragraphs if p._p.pPr is not None and p._p.pPr.find(qn("w:sectPr")) is not None]
last_front = sect_paras[-1]._p
el = last_front.getnext()
while el is not None and el.tag != qn("w:sectPr"):
    nxt = el.getnext()
    body.remove(el)
    el = nxt

# ================================================================== NỘI DUNG
heading("CHƯƠNG 1. TỔNG QUAN ĐỀ TÀI", 1)
heading("1.1. Giới thiệu đề tài", 2)
para("Đề tài của nhóm là phần điều khiển cho chiếc phao cứu hộ tự hành mà nhóm đang phát triển. Phao có hai bộ xử "
     "lý cùng làm việc. Raspberry Pi 5 xem hình ảnh từ camera, tìm người gặp nạn và chọn đường đi. Kit STM32F407 "
     "đảm nhận phần còn lại: đọc cảm biến, điều khiển động cơ và giữ liên lạc với trạm trên bờ.")
para("Trong bài tập lớn này, nhóm xây dựng chương trình cho STM32F407 trên nền FreeRTOS. Mỗi công việc của bộ "
     "điều khiển được tách thành một task riêng với mức ưu tiên phù hợp. Hệ thống có màn hình và nút bấm để xem "
     "trạng thái ngay trên phao, đồng thời gửi dữ liệu lên máy tính qua cổng nối tiếp để tiện theo dõi khi thử "
     "nghiệm trên bàn.")

heading("1.2. Mục tiêu và yêu cầu", 2)
table("Yêu cầu đề bài và phương án đáp ứng.",
      ["Yêu cầu đề bài", "Phương án đáp ứng", "Chương"],
      [["Màn hình", "Màn hình TFT 1.8 inch, hiển thị hai trang: thông tin IMU, pin và hệ thống", "2, 7"],
       ["Nút nhấn", "Một nút để đổi trang, một nút để người được cứu báo đã nhận phao", "2, 6"],
       ["Cảm biến, module ngoài", "Cảm biến hướng BNO055, cảm biến pin INA226, GPS và module LoRa", "2"],
       ["Giao tiếp thiết bị ngoài", "Gửi dữ liệu lên máy tính qua cổng nối tiếp; liên lạc trạm bờ bằng LoRa", "7"],
       ["Phân lớp, tái sử dụng", "Phần mềm chia bốn tầng; các module dùng lại được trên board khác", "3, 4"],
       ["FreeRTOS", "Năm task chạy song song, trao đổi dữ liệu qua mutex và hàng đợi", "5"],
       ["Mô phỏng", "Mô phỏng trên Proteus với màn hình, nút và biến trở", "8"]],
      [4.0, 9.0, 2.0], center_cols=(2,))

heading("1.3. Phạm vi thực hiện và công cụ", 2)
para("Báo cáo tập trung vào chương trình chạy trên STM32F407. Phần mềm trên Raspberry Pi và trạm bờ chỉ được "
     "nhắc tới ở phần giao tiếp. Chương trình được kiểm tra bằng cách biên dịch, chạy thử phần logic trên máy tính "
     "và mô phỏng trên Proteus.")
table("Danh sách công cụ và phần mềm sử dụng.",
      ["Công cụ / Phần mềm", "Phiên bản", "Mục đích sử dụng"],
      [["STM32CubeMX", "6.16", "Cấu hình chân, ngoại vi và FreeRTOS"],
       ["arm-none-eabi-gcc, CMake", "14.2", "Biên dịch chương trình cho STM32"],
       ["gcc trên máy tính (MinGW)", "13.2", "Chạy thử phần logic trên máy tính"],
       ["Proteus 8 Professional", "8.17", "Mô phỏng mạch"],
       ["draw.io, matplotlib", "", "Vẽ sơ đồ khối, lưu đồ và sơ đồ thời gian"]],
      [5.0, 2.5, 7.5])

# ------------------------------------------------------------------
heading("CHƯƠNG 2. THIẾT KẾ PHẦN CỨNG", 1)
heading("2.1. Kiến trúc tổng thể hệ thống", 2)
figure("HeThong", "Sơ đồ tổng quan phao và trạm bờ.")
para("Raspberry Pi và STM32 trao đổi với nhau qua cổng UART. STM32 lo những việc cần đúng thời điểm, chẳng hạn đọc "
     "cảm biến hướng sau mỗi 10 ms, điều khiển động cơ, và tự dừng phao khi lâu không nhận được lệnh từ Pi. Tin "
     "LoRa từ phao được trạm bờ (ESP32-S3) nhận và đưa lên trang web để người trên bờ theo dõi.")
heading("2.2. Sơ đồ khối bộ điều khiển STM32F407", 2)
figure("SoDoKhoi", "Sơ đồ khối STM32F407 và ánh xạ các task FreeRTOS.")
heading("2.3. Bố trí chân kết nối", 2)
table("Phân chân ngoại vi trên STM32F407VG.",
      ["Thiết bị", "Giao tiếp", "Chân kết nối"],
      [["Màn hình TFT", "SPI1", "PB3 (SCK), PB5 (SDA); CS PD0, DC PD1, RST PD2"],
       ["Nút USER", "GPIO", "PA0 (nhấn = 1)"],
       ["Nút xác nhận", "GPIO", "PE4 (nhấn = 0)"],
       ["Máy tính / Pi", "UART4, 115200 baud", "PC10 (TX), PC11 (RX)"],
       ["IMU BNO055", "I2C3", "PA8, PC9"],
       ["INA226", "I2C1", "PB8, PB9"],
       ["GPS M10", "USART3", "PB10, PB11"],
       ["LoRa RA-02", "SPI2", "PB13, PB14, PB15; NSS PB12"],
       ["Động cơ, servo, còi", "PWM", "TIM2, TIM3, TIM4, TIM8"]],
      [3.5, 3.5, 8.0])
para("Chân mặc định của SPI1 (PA5, PA7) đã được dùng cho động cơ, nên màn hình được nối vào chân thay thế PB3 và PB5. Hai nút "
     "được tách riêng để việc bấm đổi trang không bị hiểu nhầm là xác nhận cứu hộ.")

# ------------------------------------------------------------------
heading("CHƯƠNG 3. KIẾN TRÚC PHẦN MỀM PHÂN LỚP", 1)
heading("3.1. Các tầng phần mềm", 2)
figure("PhanLop", "Các tầng phần mềm của firmware.", width_cm=13)
table("Chức năng của từng tầng phần mềm.",
      ["Tầng", "Thư mục nguồn", "Nhiệm vụ chính"],
      [["Ứng dụng", "Core/Src/main.c, freertos.c", "Tạo các task và gọi tầng dịch vụ theo chu kỳ"],
       ["Dịch vụ", "App/", "Phần xử lý chính: điều khiển, đọc nút, chuẩn bị nội dung màn hình"],
       ["Driver", "Modules/", "Làm việc trực tiếp với từng linh kiện: cảm biến, LoRa, màn hình"],
       ["Nền", "Core/, Drivers/, Middlewares/", "Mã do CubeMX sinh ra, gồm thư viện HAL và FreeRTOS"]],
      [2.5, 4.5, 8.0])
heading("3.2. Nguyên tắc tổ chức giữa các tầng", 2)
bullet("Mỗi tầng chỉ gọi xuống tầng ngay bên dưới, nhờ vậy khi sửa một tầng thì các tầng khác ít bị ảnh hưởng.")
bullet("Phần mã do CubeMX sinh ra chỉ được sửa trong các vùng dành cho người dùng (USER CODE). Khi cần đổi chân hay "
       "cấu hình, nhóm sửa trong CubeMX rồi sinh lại mã.")
bullet("Driver nhận cổng giao tiếp (SPI, I2C, UART) qua tham số thay vì dùng biến toàn cục, nên dễ dàng chuyển sang "
       "cổng khác.")
bullet("Tầng dịch vụ không phụ thuộc vào FreeRTOS, nên có thể chạy thử ngay trên máy tính.")

# ------------------------------------------------------------------
heading("CHƯƠNG 4. THIẾT KẾ HƯỚNG TÁI SỬ DỤNG", 1)
heading("4.1. Dùng chung module giữa hai nền tảng", 2)
n = figure("TaiSuDung", "Bản phao thật và bản mô phỏng dùng chung một bộ module.")
para(f"Bản F407 dùng trên phao và bản F401 dùng trong Proteus cùng biên dịch chung năm module ở Hình {n}, không cần "
     "chép file hay viết thêm điều kiện riêng cho từng board. Hai bản chỉ khác nhau ở phần khởi tạo phần cứng.")
heading("4.2. Các kỹ thuật giúp module dễ tái sử dụng", 2)
bullet("Driver màn hình không cố định chân nối. Thông tin về cổng SPI và các chân điều khiển được gom vào một biến "
       "cấu hình, nên khi đổi sang board khác chỉ cần khai báo lại biến này.")
bullet("Phần nội dung màn hình được tách khỏi phần vẽ. Module ui_pages chỉ chuẩn bị các dòng chữ, còn driver lo việc "
       "vẽ. Nếu sau này đổi sang màn hình OLED, nhóm chỉ cần thay driver.")
bullet("Các hàm xử lý nhận thời gian hiện tại từ bên ngoài thay vì tự đọc đồng hồ, nên khi chạy thử trên máy tính "
       "có thể đưa vào thời gian giả để kiểm tra.")
bullet("Nút đổi trang dùng lại module chống dội vốn viết cho nút xác nhận. Máy tính cũng dùng lại được giao thức và "
       "công cụ Python vốn viết cho Raspberry Pi.")
table("Danh sách các module có tính tái sử dụng.",
      ["Module", "Khả năng tái sử dụng"],
      [["ST7735", "Các dự án STM32 khác có dùng màn hình ST7735"],
       ["ui_pages", "Thêm trang hiển thị mới hoặc đổi loại màn hình"],
       ["confirm_button", "Những nút bấm khác cần chống dội và đếm số lần bấm"],
       ["uart_protocol", "Kết nối nối tiếp giữa vi điều khiển và máy tính"],
       ["sx127x, lora_slot", "Các thiết bị LoRa khác trong dự án như phao thứ hai, trạm bờ"],
       ["heading_controller", "Điều khiển hướng cho xe hoặc thuyền khác"]],
      [4.5, 10.5])

# ------------------------------------------------------------------
heading("CHƯƠNG 5. THIẾT KẾ HỆ THỐNG TRÊN FREERTOS", 1)
heading("5.1. Lý do lựa chọn FreeRTOS", 2)
para("Bộ điều khiển phải làm nhiều việc với nhịp khác nhau: điều khiển động cơ mỗi 10 ms, liên lạc LoRa, gửi dữ "
     "liệu và vẽ màn hình. Nếu xếp tất cả vào một vòng lặp, mỗi lần vẽ màn hình sẽ mất vài mili giây và làm phần "
     "điều khiển động cơ bị chậm theo. Với FreeRTOS, mỗi việc trở thành một task riêng. Việc vẽ màn hình được đặt ở "
     "mức ưu tiên thấp nhất, nên khi đến lúc điều khiển động cơ, FreeRTOS sẽ tạm dừng việc vẽ để nhường cho phần "
     "quan trọng hơn.")
heading("5.2. Phân chia task và mức ưu tiên", 2)
table("Các task FreeRTOS.",
      ["Tên task", "Mức ưu tiên", "Chu kỳ thực thi", "Chức năng chính"],
      [["controlTask", "Cao", "10 ms", "Đọc cảm biến và nút xác nhận; điều khiển động cơ, servo, đèn, còi"],
       ["loraTask", "Khá cao", "1 ms", "Gửi và nhận tin LoRa với trạm bờ"],
       ["telemetryTask", "Vừa", "100 ms", "Gửi số liệu lên máy tính hoặc Pi"],
       ["buttonTask", "Thấp", "10 ms", "Đọc nút đổi trang"],
       ["uiTask", "Thấp nhất", "250 ms, hoặc ngay khi bấm nút", "Vẽ màn hình"]],
      [3.0, 2.3, 3.2, 6.5], center_cols=(1, 2))
para("Mức ưu tiên được chọn theo mức độ quan trọng của từng việc. controlTask được ưu tiên cao nhất vì động cơ phải "
     "dừng kịp thời khi Pi không còn gửi lệnh (quá 300 ms). Màn hình không ảnh hưởng đến an toàn nên được xếp cuối "
     "cùng.")
heading("5.3. Lịch thực thi các task", 2)
figure("ThoiGianTask", "Giản đồ thời gian của các task quanh mốc 100 ms (thời lượng minh họa, chưa đo trên kit).",
       width_cm=16)
para("Tại mốc 100 ms, ba task cùng đến lượt chạy, nhưng vi điều khiển chỉ chạy được một task tại một thời điểm, nên "
     "chúng lần lượt chạy theo thứ tự ưu tiên. Lần bấm nút vì vậy được xử lý chậm hơn vài mili giây, một khoảng "
     "thời gian người dùng gần như không nhận ra.")
heading("5.4. Đồng bộ và trao đổi dữ liệu giữa các task", 2)
n = figure("GiaoTiepTask", "Các task, ngắt và dữ liệu dùng chung.")
para("Các task dùng chung một số dữ liệu như thông tin IMU, GPS, lệnh từ Pi và trạng thái pin. Để tránh trường hợp "
     "một task đọc đúng lúc task khác đang ghi dở, dữ liệu chung được bảo vệ bằng một khoá (mutex): task nào cần "
     f"dùng thì khoá lại, dùng xong mới mở ra cho task khác (Hình {n}). FreeRTOS còn hỗ trợ kế thừa ưu tiên: nếu "
     "uiTask đang giữ khoá mà controlTask cần dùng, uiTask sẽ được nâng ưu tiên tạm thời để làm xong và trả khoá "
     "sớm.")
para("Riêng việc đổi trang đi theo một đường khác: buttonTask gửi một thông báo vào hàng đợi uiQueue, và uiTask nhận "
     "thông báo đó để chuyển trang. uiTask chỉ giữ khoá trong lúc chép số liệu; phần vẽ lên màn hình diễn ra sau khi "
     "đã trả khoá, nên các task khác không phải chờ.")
heading("5.5. Các lưu ý khi lập trình đa nhiệm", 2)
bullet("Hàm chờ HAL_Delay được viết lại để khi một task phải chờ, chỉ riêng task đó tạm nghỉ. Chẳng hạn việc khởi "
       "động lại cảm biến IMU mất khoảng 2 giây, nhưng trong lúc đó các task khác vẫn chạy bình thường.")
bullet("Nếu một task dùng vượt quá vùng nhớ ngăn xếp (stack) được cấp, chương trình sẽ đưa động cơ về trạng thái dừng "
       "rồi dừng hẳn để đảm bảo an toàn.")
bullet("Khi chạy mô phỏng lâu, hàm in chuỗi của thư viện C đôi khi tính sai và làm treo chương trình. Nhóm đổi số "
       "thực sang số nguyên có số chữ số thập phân cố định rồi mới in, và bản Proteus dùng hàm in chuỗi riêng, "
       "gọn, không cấp phát bộ nhớ.")

# ------------------------------------------------------------------
heading("CHƯƠNG 6. LƯU ĐỒ GIẢI THUẬT", 1)
heading("6.1. Quá trình khởi động hệ thống", 2)
figure("KhoiDong", "Lưu đồ khởi động.", width_cm=9)
heading("6.2. Task điều khiển (controlTask)", 2)
figure("ControlTask", "Lưu đồ controlTask.", width_cm=11)
para("Khi cảm biến IMU mất kết nối hoặc tự khởi động lại, task sẽ dừng động cơ trước rồi mới khởi động lại IMU, vì "
     "quá trình này có thể mất đến 2 giây.")
heading("6.3. Task gửi dữ liệu (telemetryTask)", 2)
figure("TelemetryTask", "Lưu đồ telemetryTask.", width_cm=9)
heading("6.4. Task liên lạc LoRa (loraTask)", 2)
figure("LoraTask", "Lưu đồ loraTask.", width_cm=7)
figure("LoraFSM", "Máy trạng thái LoRa.")
para("Phao gửi tin định kỳ mỗi 5 giây, tin chẩn đoán mỗi 10 giây, và gửi ngay khi có sự kiện quan trọng như phát "
     "hiện người.")
heading("6.5. Task nút nhấn và hiển thị (buttonTask, uiTask)", 2)
figure("ButtonTask", "Lưu đồ buttonTask.", width_cm=8)
figure("UiTask", "Lưu đồ uiTask.", width_cm=8)
heading("6.6. Xử lý khung dữ liệu UART", 2)
figure("Parser", "Lưu đồ nhận một khung UART.", width_cm=10)

# ------------------------------------------------------------------
heading("CHƯƠNG 7. GIAO TIẾP VỚI MÁY TÍNH VÀ HIỂN THỊ", 1)
heading("7.1. Cấu trúc khung dữ liệu", 2)
_ex = "IMU,15,1.20,-0.50,87.30,1,0,3"
_cs = 0
for _c in _ex:
    _cs ^= ord(_c)
para("Dữ liệu giữa STM32 và máy tính được gửi thành từng dòng chữ, có dạng $LỆNH,trường,...*CS. Hai ký tự CS ở cuối "
     "là mã kiểm tra (checksum), tính bằng phép XOR các ký tự nằm giữa '$' và '*'. Nếu đường truyền bị nhiễu, mã "
     f"này sẽ không khớp và dòng đó bị bỏ qua. Ví dụ: ${_ex}*{_cs:02X}.")
table("Các lệnh chính trên UART.",
      ["Chiều truyền", "Mã lệnh", "Ý nghĩa"],
      [["Máy tính → STM32", "NAV", "Chế độ chạy, tốc độ và hướng đi"],
       ["", "HBT", "Tín hiệu báo Pi vẫn hoạt động; mất quá 500 ms thì động cơ dừng"],
       ["", "TXD", "Báo có người cần cứu"],
       ["", "CAM", "Góc quay camera"],
       ["STM32 → máy tính", "IMU", "Hướng, góc nghiêng và mức hiệu chuẩn cảm biến"],
       ["", "GPS", "Vị trí và tốc độ"],
       ["", "SYS", "Điện áp pin, trạng thái và số lần bấm nút xác nhận"],
       ["", "ACK", "Xác nhận đã nhận tin báo có người"]],
      [3.8, 2.0, 9.2])
heading("7.2. Kết nối và kiểm tra với máy tính", 2)
para("Để kết nối với máy tính, nhóm dùng một mạch chuyển USB sang UART (USB-TTL): chân TX của mạch nối vào PC11, "
     "chân RX nối vào PC10 và nối chung GND. Công cụ stm32_lines.py đếm số dòng nhận được trong 10 giây; nếu mọi "
     "thứ hoạt động đúng, máy tính sẽ nhận khoảng 10 dòng $IMU, $GPS, $SYS mỗi giây.")
para("cd Rasp_Pi", align=WD_ALIGN_PARAGRAPH.LEFT)       # công cụ đọc config/ theo đường dẫn tương đối
para("python tools/stm32_lines.py COMx 10", align=WD_ALIGN_PARAGRAPH.LEFT)
heading("7.3. Giao diện màn hình TFT", 2)
n = figure("TftPages", "Hai trang hiển thị màn hình TFT, dựng từ dữ liệu mẫu của bài kiểm thử ui_pages_test.", width_cm=14)
para(f"Trang thứ nhất (Hình {n}, bên trái) hiển thị hướng, góc nghiêng và mức hiệu chuẩn của IMU. Trang thứ hai cho "
     "biết điện áp và dòng điện của pin, chế độ đang chạy, thời gian hoạt động, bộ nhớ còn trống và số lần bấm nút "
     "xác nhận. Khi mất tín hiệu từ IMU hoặc cảm biến pin, màn hình sẽ hiện NO DATA ở dòng tương ứng.")

# ------------------------------------------------------------------
heading("CHƯƠNG 8. MÔ PHỎNG TRÊN PROTEUS", 1)
heading("8.1. Xây dựng mạch mô phỏng", 2)
para("Proteus 8.17 chưa có mô hình STM32F407, nên nhóm dùng STM32F401VE, một vi điều khiển cùng lõi Cortex-M4 và "
     "cùng kiểu chân. Proteus cũng không có mô hình cho cảm biến IMU và cảm biến pin, nên nhóm thay chúng bằng hai "
     "biến trở; các phần LoRa, GPS và động cơ không đưa vào mô phỏng.")
figure("a_so_do_nguyen_ly", "Sơ đồ nguyên lý trong Proteus.", width_cm=16, folder=PROTEUS)
para("Biến trở RV1 dùng để chỉnh hướng từ 0 đến 360°, còn RV2 chỉnh điện áp pin từ 9,0 đến 12,6 V. Màn hình và hai "
     "nút được nối đúng chân như trên bản F407, còn Virtual Terminal đóng vai trò máy tính nhận dữ liệu.")
table("So sánh cấu hình giữa bản mô phỏng Proteus và bản chạy trên phao.",
      ["Hạng mục", "Bản STM32F407 (trên phao)", "Bản STM32F401 (mô phỏng Proteus)"],
      [["UART tới máy tính", "UART4", "USART2, nối Virtual Terminal"],
       ["IMU, pin", "BNO055, INA226", "Biến trở RV1, RV2"],
       ["Số task", "5", "4 (không có loraTask)"],
       ["Màn hình, nút", "SPI1 PB3/PB5, PA0, PE4", "Giống bản F407"]],
      [3.8, 5.0, 6.2])
heading("8.2. Kết quả mô phỏng", 2)
figure("b_tft_imu", "Trang IMU: RV1 ở 34% cho hướng 122,4°.", width_cm=8, folder=PROTEUS)
figure("c_tft_system", "Trang pin sau ba lần bấm PE4 và một lần bấm PA0: RV2 ở 50% cho 10,80 V.", width_cm=8,
       folder=PROTEUS)
figure("d_virtual_terminal", "Virtual Terminal nhận định kỳ cặp bản tin $IMU và $SYS mỗi 500 ms với checksum hợp lệ.", width_cm=10,
       folder=PROTEUS)
figure("e_heading_rv1", "Xoay RV1 từ 34% lên 85%: hướng đổi từ 122,4° sang 306,0° trên màn hình và trong $IMU.",
       width_cm=15, folder=PROTEUS)
heading("8.3. Hạn chế của mô phỏng", 2)
para("Mô hình chip trong Proteus có vài điểm khác với chip thật, nên nhóm phải điều chỉnh nhỏ một số cấu hình riêng "
     "cho bản mô phỏng. Những điều chỉnh này chỉ nằm trong thư mục Proteus/ và không ảnh hưởng đến bản F407. Ngoài "
     "ra, mô phỏng chạy chậm hơn thời gian thực.")

# ------------------------------------------------------------------
heading("CHƯƠNG 9. KIỂM THỬ VÀ ĐÁNH GIÁ", 1)
heading("9.1. Kiểm thử phần logic trên máy tính", 2)
para("Phần logic ở tầng dịch vụ được kiểm tra bằng 14 chương trình test viết bằng C và chạy trực tiếp trên máy tính. "
     "Các test xem xét những phần như chống dội nút, điều khiển hướng, phát hiện IMU bị lỗi, giao thức UART, các "
     "hàng đợi, lịch gửi LoRa và nội dung màn hình. Cùng với 2 test của trạm bờ, cả 16 test đều đạt.")
heading("9.2. Kết quả biên dịch và tài nguyên bộ nhớ", 2)
table("Tài nguyên bộ nhớ sau khi biên dịch.",
      ["Bản biên dịch", "Flash (byte)", "RAM (byte)"],
      [["F407 (trên phao)", "108 708 / 1 048 576 (10,4%)", "46 408 / 131 072 (35,4%)"],
       ["F401 (Proteus)", "50 216 / 524 288 (9,6%)", "24 720 / 98 304 (25,1%)"]],
      [4.5, 5.25, 5.25], center_cols=(1, 2))
para("Cả hai bản đều biên dịch không có cảnh báo. Phần RAM trong bảng đã bao gồm 32 KB bộ nhớ dành cho FreeRTOS, nơi "
     "chứa vùng nhớ của các task.")
heading("9.3. Quy trình kiểm tra trên phần cứng", 2)
para("Khi nạp chương trình lên kit STM32F407, hệ thống được xem là hoạt động đúng nếu còi kêu một tiếng lúc khởi "
     "động, màn hình hiện trang IMU, bấm nút PA0 thì màn hình đổi trang, và máy tính nhận được khoảng 10 dòng $IMU "
     "mỗi giây.")
heading("9.4. Đánh giá mức độ đáp ứng yêu cầu", 2)
table("Đối chiếu kết quả đạt được với yêu cầu đề bài.",
      ["Yêu cầu đề bài", "Kết quả đạt được"],
      [["Màn hình", "Màn hình TFT hai trang; nội dung trang đã được kiểm tra bằng test"],
       ["Nút nhấn", "Nút PA0 đổi trang, nút PE4 xác nhận cứu hộ"],
       ["Cảm biến, module ngoài", "BNO055, INA226, GPS M10 và LoRa RA-02, giao tiếp qua I2C, UART và SPI"],
       ["Giao tiếp máy tính", "Gửi dữ liệu qua UART, mỗi dòng có mã kiểm tra"],
       ["Phân lớp, tái sử dụng", "Bốn tầng; năm module dùng chung cho hai board"],
       ["FreeRTOS", "Năm task, mutex và hàng đợi; dùng 35,4% RAM"],
       ["Mô phỏng", "Proteus: màn hình, hai nút, biến trở và Virtual Terminal"]],
      [4.5, 10.5])

# ------------------------------------------------------------------
heading("CHƯƠNG 10. PHÂN CÔNG CÔNG VIỆC", 1)
table("Phân công và mức đóng góp.",
      ["STT", "Họ và tên", "MSSV", "Nhiệm vụ đảm nhận", "Đóng góp"],
      [[str(k + 1), name, mssv, job, "100%"] for k, (name, mssv, job, _) in enumerate(TASKS)],
      [1.4, 4.4, 2.3, 5.3, 1.6], center_cols=(0, 4))

heading("CHƯƠNG 11. KẾT LUẬN VÀ HƯỚNG PHÁT TRIỂN", 1)
heading("11.1. Kết quả đạt được", 2)
para("Nhóm đã xây dựng chương trình cho STM32F407 trên FreeRTOS với năm task chạy song song. Hệ thống có màn hình "
     "hai trang, nút đổi trang và có thể gửi dữ liệu lên máy tính qua UART. Các test trên máy tính đều đạt, và bản "
     "chạy trên phao chỉ dùng khoảng 10% bộ nhớ Flash và 35% RAM. Bản mô phỏng trên Proteus dùng lại nguyên năm "
     "module và hoạt động đúng với màn hình, nút và UART.")
heading("11.2. Hướng phát triển", 2)
bullet("Chia khoá dữ liệu chung thành nhiều khoá nhỏ hơn để các task ít phải chờ nhau.")
bullet("Nhận dữ liệu UART bằng DMA và xử lý trong một task riêng, giúp phần ngắt gọn nhẹ hơn.")
bullet("Bổ sung thẻ nhớ SD để lưu lại nhật ký hành trình.")
bullet("Chạy thử toàn bộ hệ thống trên phao trong môi trường nước thực tế.")

heading("TÀI LIỆU THAM KHẢO", 1)
for i, ref in enumerate([
    "Đề bài Bài tập lớn môn Lập trình hệ thống nhúng, HK261.",
    "R. Barry, Mastering the FreeRTOS Real Time Kernel: A Hands-On Tutorial Guide, 2016.",
    "Arm, CMSIS-RTOS2 API Documentation.",
    "STMicroelectronics, RM0090: STM32F405/415, STM32F407/417 Reference Manual.",
    "STMicroelectronics, UM1725: Description of STM32F4 HAL and low-layer drivers.",
    "STMicroelectronics, UM1472: Discovery kit with STM32F407VG MCU.",
    "Sitronix, ST7735S datasheet.",
    "Bosch Sensortec, BNO055 datasheet.",
    "Semtech, SX1276/77/78/79 datasheet.",
    "Texas Instruments, INA226 datasheet.",
], start=1):
    p = para(f"[{i}]\t{ref}", align=WD_ALIGN_PARAGRAPH.LEFT)
    pf = p.paragraph_format                 # thụt treo: số ở lề, các dòng sau thẳng hàng với chữ
    pf.left_indent, pf.first_line_indent = Cm(1.0), Cm(-1.0)
    pf.tab_stops.add_tab_stop(Cm(1.0))

# Word hỏi cập nhật field khi mở
settings = d.settings.element
uf = settings.find(qn("w:updateFields"))
if uf is None:
    uf = OxmlElement("w:updateFields")
    settings.append(uf)
uf.set(qn("w:val"), "true")

d.save(str(OUT))
print(OUT, "bảng:", SEQ["Bang"], "hình:", SEQ["Hinh"])
