"""Dựng slide báo cáo BTL (PowerPoint, 16:9, font Times New Roman) cho 7 phút, 3 người nói.

    python build_slides.py        # ra Nhom4_Slide_BTL.pptx cạnh file này
Đoạn trong **...** được in đậm và tô màu nhấn. Lời nói mẫu và mốc thời gian nằm trong Notes.
"""
import re
from pathlib import Path

from PIL import Image
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.util import Inches, Pt

HERE = Path(__file__).resolve().parent
PNG, PROTEUS = HERE / "so_do" / "png", HERE / "proteus"
OUT = HERE / "Nhom4_Slide_BTL.pptx"

FONT = "Times New Roman"
INK = RGBColor(0x13, 0x23, 0x3F)       # tiêu đề, chữ đậm
BODY = RGBColor(0x33, 0x3F, 0x55)      # chữ thường
MUTED = RGBColor(0x5F, 0x6B, 0x7D)
ACCENT = RGBColor(0x0B, 0x6E, 0x6B)    # nhấn: xanh ngọc đậm, đủ tương phản trên nền sáng
ACCENT_FILL = RGBColor(0x2A, 0xA8, 0x9F)
PAPER = RGBColor(0xF7, 0xF6, 0xF2)
CARD = RGBColor(0xFF, 0xFF, 0xFF)
LINE = RGBColor(0xD5, 0xDB, 0xE3)
ON_INK = RGBColor(0xDC, 0xE5, 0xF0)
HL_FILL = RGBColor(0xDC, 0xF1, 0xEE)   # nền ô được nhấn trong bảng

KHANH, HUY, VINH = "Trần Nguyên Khánh", "Trần Đức Huy", "Võ Quang Vinh"

prs = Presentation()
prs.slide_width, prs.slide_height = Inches(13.333), Inches(7.5)
BLANK = prs.slide_layouts[6]
TOTAL = 13


def bg(slide, color):
    f = slide.background.fill
    f.solid()
    f.fore_color.rgb = color


def runs(p, text, size, color, bold=False, accent=ACCENT):
    """Thêm chữ vào đoạn p; phần trong **...** in đậm, màu nhấn."""
    for i, part in enumerate(re.split(r"\*\*(.+?)\*\*", text)):
        if not part:
            continue
        r = p.add_run()
        r.text = part
        f = r.font
        f.name, f.size = FONT, Pt(size)
        hot = i % 2 == 1
        f.bold = bold or hot
        f.color.rgb = accent if hot else color


def text(slide, x, y, w, h, paras, size=20, color=BODY, bold=False, align=PP_ALIGN.LEFT,
         anchor=MSO_ANCHOR.TOP, space=6, bullet=False, accent=ACCENT):
    box = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = box.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = anchor
    tf.margin_left = tf.margin_right = Inches(0.05)
    tf.margin_top = tf.margin_bottom = Inches(0.02)
    for i, para in enumerate([paras] if isinstance(paras, str) else paras):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.alignment = align
        p.space_after = Pt(space)
        if bullet:
            r = p.add_run()
            r.text = "■  "
            r.font.name, r.font.size, r.font.color.rgb = FONT, Pt(size * 0.6), ACCENT_FILL
        runs(p, para, size, color, bold, accent)
    return box


def rect(slide, x, y, w, h, fill, line=None, shape=MSO_SHAPE.RECTANGLE):
    s = slide.shapes.add_shape(shape, Inches(x), Inches(y), Inches(w), Inches(h))
    s.fill.solid()
    s.fill.fore_color.rgb = fill
    if line is None:
        s.line.fill.background()
    else:
        s.line.color.rgb = line
        s.line.width = Pt(1)
    s.shadow.inherit = False
    return s


def image(slide, path, x, y, w, h, frame=True):
    """Ảnh giữ tỉ lệ, căn giữa trong hộp (x, y, w, h)."""
    if frame:
        rect(slide, x, y, w, h, CARD, LINE)
        x, y, w, h = x + 0.1, y + 0.1, w - 0.2, h - 0.2
    iw, ih = Image.open(path).size
    s = min(w / iw, h / ih)
    pw, ph = iw * s, ih * s
    slide.shapes.add_picture(str(path), Inches(x + (w - pw) / 2), Inches(y + (h - ph) / 2), Inches(pw), Inches(ph))


def caption(slide, x, y, w, t):
    text(slide, x, y, w, 0.35, t, size=14, color=MUTED, align=PP_ALIGN.CENTER)


def table(slide, x, y, w, rows, widths, size=18, hot_rows=(), row_h=0.45):
    shape = slide.shapes.add_table(len(rows), len(rows[0]), Inches(x), Inches(y), Inches(w), Inches(row_h * len(rows)))
    t = shape.table
    for ci, cw in enumerate(widths):
        t.columns[ci].width = Inches(cw)
    for ri, row in enumerate(rows):
        t.rows[ri].height = Inches(row_h)
        for ci, val in enumerate(row):
            c = t.cell(ri, ci)
            c.margin_left = c.margin_right = Inches(0.1)
            c.margin_top = c.margin_bottom = Inches(0.04)
            c.vertical_anchor = MSO_ANCHOR.MIDDLE
            c.fill.solid()
            c.fill.fore_color.rgb = INK if ri == 0 else (HL_FILL if ri in hot_rows else (CARD if ri % 2 else PAPER))
            tf = c.text_frame
            tf.word_wrap = True
            p = tf.paragraphs[0]
            if ri == 0:
                runs(p, val, size, PAPER, bold=True)
            else:
                runs(p, val, size, INK if ci == 0 else BODY, bold=ci == 0)
    return t


def header(slide, tag, title):
    """Đề mục: nhãn phần (nhỏ, chữ hoa) + tiêu đề có số mục + vạch nhấn."""
    bg(slide, PAPER)
    rect(slide, 0, 0, 0.18, 7.5, INK)
    text(slide, 0.6, 0.35, 10, 0.4, tag.upper(), size=14, color=ACCENT, bold=True)
    text(slide, 0.6, 0.68, 12.1, 0.7, title, size=32, color=INK, bold=True)
    rect(slide, 0.62, 1.38, 1.2, 0.06, ACCENT_FILL)


def footer(slide, presenter, n):
    rect(slide, 0.6, 6.95, 12.13, 0.012, LINE)
    text(slide, 0.6, 7.0, 7, 0.35, f"Nhóm 4 · Lớp L01 · Trình bày: {presenter}", size=13, color=MUTED)
    text(slide, 11.2, 7.0, 1.53, 0.35, f"{n} / {TOTAL}", size=13, color=MUTED, align=PP_ALIGN.RIGHT)


def notes(slide, t):
    slide.notes_slide.notes_text_frame.text = t


def card(slide, x, y, w, h, title, body, size=18):
    rect(slide, x, y, w, h, CARD, LINE)
    rect(slide, x, y, w, 0.07, ACCENT_FILL)
    text(slide, x + 0.2, y + 0.18, w - 0.4, 0.45, title, size=20, color=INK, bold=True)
    text(slide, x + 0.2, y + 0.62, w - 0.4, h - 0.7, body, size=size)


# ------------------------------------------------------------------ 1. bìa
s = prs.slides.add_slide(BLANK)
bg(s, INK)
rect(s, 0, 0, 0.18, 7.5, ACCENT_FILL)
text(s, 0.9, 0.8, 11.5, 0.4, "BÀI TẬP LỚN · LẬP TRÌNH HỆ THỐNG NHÚNG · HK261", size=16, color=ACCENT_FILL, bold=True)
text(s, 0.9, 1.35, 11.5, 2.2, "Firmware FreeRTOS cho bộ điều khiển phao cứu hộ tự hành trên STM32F407",
     size=44, color=PAPER, bold=True)
rect(s, 0.92, 3.55, 1.6, 0.08, ACCENT_FILL)
text(s, 0.9, 3.8, 11.5, 0.4, "Giảng viên hướng dẫn: TS. Trần Phương Thảo   ·   Lớp L01   ·   Nhóm 4", size=20, color=ON_INK)
for i, (name, info) in enumerate([(KHANH, "2311536 · FreeRTOS, các task"), (HUY, "2311245 · Màn hình, nút, kiểm thử"),
                                  (VINH, "2313936 · UART, Proteus, báo cáo")]):
    x = 0.9 + i * 3.9
    rect(s, x, 5.0, 3.6, 1.25, RGBColor(0x1E, 0x33, 0x58))
    text(s, x + 0.2, 5.12, 3.3, 0.45, name, size=22, color=PAPER, bold=True)
    text(s, x + 0.2, 5.6, 3.3, 0.5, info, size=16, color=ON_INK)
notes(s, "[Khánh · 0:00–0:10] Em chào cô và các bạn. Nhóm 4 xin trình bày đề tài firmware FreeRTOS cho bộ điều khiển "
         "phao cứu hộ tự hành trên STM32F407.")

# ------------------------------------------------------------------ 2. nội dung trình bày
s = prs.slides.add_slide(BLANK)
header(s, "Nội dung", "Nội dung trình bày")
agenda = [
    (KHANH, "Phần 1", ["1. Tổng quan đề tài", "2. Kiến trúc hệ thống", "3. Thiết kế FreeRTOS"]),
    (HUY, "Phần 2", ["4. Phân lớp và tái sử dụng", "5. Màn hình và nút nhấn", "6. Kiểm thử và tài nguyên"]),
    (VINH, "Phần 3", ["7. Giao tiếp UART", "8. Mô phỏng Proteus", "9. Kết luận"]),
]
for i, (who, part, items) in enumerate(agenda):
    x = 0.6 + i * 4.1
    rect(s, x, 2.3, 3.85, 3.6, CARD, LINE)
    rect(s, x, 2.3, 3.85, 0.95, INK)
    text(s, x + 0.25, 2.37, 3.4, 0.4, part.upper(), size=14, color=ACCENT_FILL, bold=True)
    text(s, x + 0.25, 2.7, 3.4, 0.45, who, size=22, color=PAPER, bold=True)
    text(s, x + 0.3, 3.6, 3.3, 2.2, items, size=22, color=INK, space=18)
footer(s, KHANH, 2)
notes(s, "[Khánh · 0:10–0:20] Bài trình bày gồm ba phần: em trình bày tổng quan, kiến trúc và thiết kế FreeRTOS; "
         "bạn Huy trình bày phân lớp, màn hình và kiểm thử; bạn Vinh trình bày giao tiếp UART, mô phỏng Proteus và kết luận.")

# ------------------------------------------------------------------ 3. tổng quan đề tài
s = prs.slides.add_slide(BLANK)
header(s, "Phần 1 · Tổng quan đề tài", "1. Đề tài và yêu cầu")
text(s, 0.6, 1.8, 4.6, 4.8, [
    "Phao cứu hộ tự hành có **hai bộ xử lý**:",
    "**Raspberry Pi 5**: tìm người gặp nạn, chọn đường đi.",
    "**STM32F407**: đọc cảm biến, điều khiển động cơ, liên lạc trạm bờ.",
    "Nhóm xây dựng **firmware cho STM32F407 trên FreeRTOS**.",
], size=22, space=14)
table(s, 5.5, 1.8, 7.23, [
    ["Yêu cầu đề bài", "Phương án đáp ứng"],
    ["Màn hình", "TFT 1,8 inch, **hai trang** thông tin"],
    ["Nút nhấn", "**PA0** đổi trang, **PE4** xác nhận cứu hộ"],
    ["Cảm biến, module", "BNO055, INA226, GPS M10, LoRa RA-02"],
    ["Giao tiếp ngoài", "**UART** tới máy tính, LoRa tới trạm bờ"],
    ["Phân lớp, tái sử dụng", "**Bốn tầng**, module dùng chung hai board"],
    ["FreeRTOS", "**5 task**, mutex và hàng đợi"],
    ["Mô phỏng", "**Proteus** với STM32F401VE"],
], [2.6, 4.63], size=17, row_h=0.56)
footer(s, KHANH, 3)
notes(s, "[Khánh · 0:20–0:50] Phao có hai bộ xử lý. Raspberry Pi 5 tìm người gặp nạn và chọn đường đi; STM32F407 lo phần "
         "thời gian thực: đọc cảm biến, điều khiển động cơ và liên lạc LoRa với trạm bờ. Nhóm xây dựng firmware cho "
         "STM32F407 trên FreeRTOS. Bảng bên phải là các yêu cầu của đề bài và cách nhóm đáp ứng, có thêm phần mô phỏng Proteus.")

# ------------------------------------------------------------------ 4. kiến trúc hệ thống
s = prs.slides.add_slide(BLANK)
header(s, "Phần 1 · Kiến trúc phần cứng", "2. Kiến trúc hệ thống")
image(s, PNG / "HeThong.png", 0.6, 1.7, 8.6, 4.95)
caption(s, 0.6, 6.6, 8.6, "Ô nhỏ trên mép khối là giao thức nối hai khối")
text(s, 9.5, 1.8, 3.25, 4.8, [
    "Pi ↔ STM32 qua **UART**.",
    "STM32 lo việc **cần đúng giờ**: đọc IMU mỗi **10 ms**, điều khiển động cơ.",
    "Mất lệnh từ Pi thì **tự dừng động cơ**.",
    "Trạm bờ **ESP32-S3** nhận tin LoRa, đưa lên web.",
], size=19, space=14, bullet=True)
footer(s, KHANH, 4)
notes(s, "[Khánh · 0:50–1:20] Raspberry Pi và STM32 nói chuyện qua UART. Các ô nhỏ trên mép khối là giao thức: cảm biến "
         "qua I2C, GPS qua UART, màn hình và LoRa qua SPI, động cơ qua PWM. STM32 giữ những việc cần đúng giờ: đọc IMU mỗi "
         "10 ms, điều khiển động cơ, và tự dừng khi lâu không nhận lệnh từ Pi. Trạm bờ ESP32-S3 nhận tin LoRa và đưa lên web.")

# ------------------------------------------------------------------ 5. năm task
s = prs.slides.add_slide(BLANK)
header(s, "Phần 1 · Thiết kế FreeRTOS", "3.1. Năm task, xếp theo mức quan trọng")
table(s, 0.6, 1.8, 12.13, [
    ["Task", "Ưu tiên", "Chu kỳ", "Chức năng chính"],
    ["controlTask", "**Cao**", "10 ms", "Đọc cảm biến, điều khiển động cơ, servo, đèn, còi"],
    ["loraTask", "Khá cao", "1 ms", "Thu phát tin LoRa với trạm bờ"],
    ["telemetryTask", "Vừa", "100 ms", "Gửi số liệu lên máy tính hoặc Pi"],
    ["buttonTask", "Thấp", "10 ms", "Đọc và chống dội nút đổi trang"],
    ["uiTask", "Thấp nhất", "250 ms / khi bấm", "Vẽ màn hình TFT"],
], [2.6, 1.8, 2.2, 5.53], size=19, hot_rows=(1,), row_h=0.58)
rect(s, 0.6, 5.65, 12.13, 0.95, CARD, LINE)
rect(s, 0.6, 5.65, 0.08, 0.95, ACCENT_FILL)
text(s, 0.85, 5.72, 11.7, 0.8, "Ưu tiên theo **mức nguy hiểm khi bị trễ**: động cơ phải dừng khi Pi mất lệnh quá "
     "**300 ms**, nên controlTask đứng đầu; màn hình không ảnh hưởng an toàn nên đứng cuối.", size=20,
     anchor=MSO_ANCHOR.MIDDLE)
footer(s, KHANH, 5)
notes(s, "[Khánh · 1:20–1:50] Nếu viết mọi việc trong một vòng lặp, mỗi lần vẽ màn hình mất vài mili giây sẽ làm chậm "
         "phần điều khiển động cơ. Vì vậy nhóm tách thành năm task. controlTask ưu tiên cao nhất vì động cơ phải dừng khi "
         "Pi mất lệnh quá 300 ms; loraTask chạy mỗi 1 ms; telemetryTask gửi số liệu mỗi 100 ms; buttonTask và uiTask lo "
         "nút và màn hình ở mức thấp nhất.")

# ------------------------------------------------------------------ 6. lịch chạy, đồng bộ
s = prs.slides.add_slide(BLANK)
header(s, "Phần 1 · Thiết kế FreeRTOS", "3.2. Lịch chạy và đồng bộ giữa các task")
image(s, PNG / "ThoiGianTask.png", 0.6, 1.7, 8.3, 4.6)
caption(s, 0.6, 6.32, 8.3, "Giản đồ quanh mốc 100 ms (thời lượng minh họa, chưa đo trên kit)")
card(s, 9.2, 1.7, 3.53, 1.45, "Một CPU", "Task cùng đến hạn chạy **lần lượt theo ưu tiên**.")
card(s, 9.2, 3.28, 3.53, 1.45, "Mutex", "**Kế thừa ưu tiên**: task giữ khoá chạy nốt rồi trả.")
card(s, 9.2, 4.86, 3.53, 1.45, "Hàng đợi uiQueue", "buttonTask gửi sự kiện, **uiTask đổi trang**.")
footer(s, KHANH, 6)
notes(s, "[Khánh · 1:50–2:20] Vì chỉ có một CPU, các task cùng đến hạn ở mốc 100 ms chạy lần lượt theo ưu tiên. Dữ liệu "
         "chung được bảo vệ bằng mutex. Ở mili giây 102, loraTask cần khoá mà telemetryTask đang giữ, nên telemetryTask được "
         "nâng ưu tiên để chạy nốt rồi trả khoá, là đoạn gạch chéo. Nút nhấn đi qua hàng đợi uiQueue tới uiTask. "
         "Phần tiếp theo bạn Huy sẽ trình bày.")

# ------------------------------------------------------------------ 7. phân lớp, tái sử dụng
s = prs.slides.add_slide(BLANK)
header(s, "Phần 2 · Phần mềm", "4. Phân lớp và tái sử dụng")
image(s, PNG / "PhanLop.png", 0.6, 1.7, 4.0, 4.95)
image(s, PNG / "TaiSuDung.png", 4.9, 1.7, 7.83, 3.0)
text(s, 4.9, 4.95, 7.83, 1.8, [
    "Mỗi tầng **chỉ gọi xuống tầng ngay dưới**; tầng dịch vụ không phụ thuộc FreeRTOS.",
    "Bản trên phao (F407) và bản Proteus (F401) dùng chung **5 module, không sửa dòng nào**.",
], size=20, space=12, bullet=True)
footer(s, HUY, 7)
notes(s, "[Huy · 2:20–3:05] Firmware chia bốn tầng: ứng dụng là các task, dịch vụ chứa logic, driver làm việc với linh kiện, "
         "nền là mã CubeMX sinh ra. Mỗi tầng chỉ gọi xuống tầng ngay dưới, và tầng dịch vụ không phụ thuộc FreeRTOS nên chạy "
         "thử được trên máy tính. Nhờ vậy bản chạy trên phao và bản mô phỏng Proteus biên dịch chung năm module mà không sửa "
         "dòng nào; driver màn hình nhận chân nối qua một biến cấu hình, đổi board chỉ cần khai báo lại.")

# ------------------------------------------------------------------ 8. màn hình, nút
s = prs.slides.add_slide(BLANK)
header(s, "Phần 2 · Giao diện", "5. Màn hình TFT và nút nhấn")
image(s, PNG / "TftPages.png", 0.6, 1.8, 7.4, 3.2)
caption(s, 0.6, 5.05, 7.4, "Hai trang hiển thị, dựng từ dữ liệu mẫu của bài kiểm thử ui_pages_test")
text(s, 0.6, 5.5, 7.4, 1.2, "Trang 1: **hướng, góc nghiêng**. Trang 2: **pin, chế độ, số lần bấm**.", size=20)
card(s, 8.3, 1.8, 4.43, 1.5, "Nút PA0 · đổi trang", "Ổn định **50 ms** mới tính một lần bấm.")
card(s, 8.3, 3.45, 4.43, 1.5, "Nút PE4 · xác nhận", "Người được cứu bấm báo **đã nhận phao**.")
card(s, 8.3, 5.1, 4.43, 1.5, "uiTask", "Giữ khoá **chỉ lúc chép số liệu**, vẽ sau.")
footer(s, HUY, 8)
notes(s, "[Huy · 3:05–3:50] Màn hình TFT 1,8 inch có hai trang: trang IMU với hướng và góc nghiêng, trang hai với điện áp, "
         "chế độ chạy, bộ nhớ còn trống và số lần bấm. Nút PA0 phải ổn định 50 ms mới tính một lần bấm, rồi buttonTask gửi "
         "sự kiện qua hàng đợi. Nút PE4 tách riêng để đổi trang không bị hiểu nhầm là xác nhận cứu hộ. uiTask chỉ giữ khoá "
         "lúc chép số liệu nên không làm task khác phải chờ.")

# ------------------------------------------------------------------ 9. kiểm thử
s = prs.slides.add_slide(BLANK)
header(s, "Phần 2 · Kiểm thử", "6. Kiểm thử và tài nguyên")
for i, (num, lbl) in enumerate([("16/16", "bài kiểm thử đạt"), ("10,4%", "Flash STM32F407"),
                                ("35,4%", "RAM, gồm 32 KB heap"), ("0", "cảnh báo khi biên dịch")]):
    x = 0.6 + i * 3.08
    rect(s, x, 1.9, 2.85, 2.3, CARD, LINE)
    rect(s, x, 1.9, 2.85, 0.07, ACCENT_FILL)
    text(s, x, 2.15, 2.85, 1.1, num, size=54, color=ACCENT, bold=True, align=PP_ALIGN.CENTER)
    text(s, x + 0.15, 3.3, 2.55, 0.8, lbl, size=18, align=PP_ALIGN.CENTER)
text(s, 0.6, 4.6, 12.13, 2.0, [
    "Kiểm thử viết bằng C, **chạy ngay trên máy tính** với thời gian giả đưa từ ngoài vào.",
    "Gồm: chống dội nút, điều khiển hướng, phát hiện IMU lỗi, **giao thức UART**, hàng đợi, lịch LoRa, nội dung màn hình.",
], size=21, space=14, bullet=True)
footer(s, HUY, 9)
notes(s, "[Huy · 3:50–4:40] Vì tầng dịch vụ không phụ thuộc FreeRTOS, nhóm viết kiểm thử bằng C và chạy ngay trên máy tính, "
         "với thời gian giả đưa từ ngoài vào. Các bài kiểm thử gồm chống dội nút, điều khiển hướng, phát hiện IMU lỗi, giao thức "
         "UART, hàng đợi, lịch gửi LoRa và nội dung màn hình; cả 16 bài đều đạt. Firmware biên dịch không có cảnh báo, dùng "
         "10,4 phần trăm Flash và 35,4 phần trăm RAM. Phần cuối bạn Vinh sẽ trình bày.")

# ------------------------------------------------------------------ 10. UART
s = prs.slides.add_slide(BLANK)
header(s, "Phần 3 · Giao tiếp máy tính", "7. Khung dữ liệu UART có mã kiểm tra")
rect(s, 0.6, 1.8, 12.13, 0.95, INK)
box = text(s, 0.9, 1.85, 11.6, 0.85, "$IMU,15,1.20,-0.50,87.30,1,0,3**​*42**", size=30, color=PAPER,
           anchor=MSO_ANCHOR.MIDDLE, accent=ACCENT_FILL)
text(s, 0.6, 2.95, 12.13, 0.9, "Mỗi dòng: **$LỆNH,trường,…*CS**. CS = **XOR** các ký tự giữa '$' và '*'; "
     "sai mã thì **bỏ dòng**.", size=21)
card(s, 0.6, 4.0, 5.95, 2.6, "Máy tính / Pi → STM32", [
    "**NAV**: chế độ, tốc độ, hướng", "**HBT**: nhịp tim, mất 500 ms thì dừng động cơ",
    "**TXD**: báo có người · **CAM**: góc camera"], size=18)
card(s, 6.78, 4.0, 5.95, 2.6, "STM32 → Máy tính / Pi", [
    "**IMU**: hướng, góc nghiêng", "**GPS**: vị trí, tốc độ",
    "**SYS**: pin, trạng thái · **ACK**: xác nhận"], size=18)
footer(s, VINH, 10)
notes(s, "[Vinh · 4:40–5:15] STM32 trao đổi với Pi, hoặc máy tính qua mạch USB sang UART, bằng từng dòng chữ: đô la, tên "
         "lệnh, các trường, dấu sao và hai ký tự mã kiểm tra. Mã kiểm tra là XOR các ký tự giữa đô la và dấu sao; nhiễu làm "
         "sai mã thì dòng bị bỏ. Chiều xuống có NAV và nhịp tim HBT, mất quá 500 ms thì động cơ dừng. Chiều lên STM32 gửi "
         "IMU, GPS, SYS mỗi 100 ms.")

# ------------------------------------------------------------------ 11. mạch Proteus
s = prs.slides.add_slide(BLANK)
header(s, "Phần 3 · Mô phỏng", "8.1. Mạch mô phỏng trên Proteus")
image(s, PROTEUS / "a_so_do_nguyen_ly.png", 0.6, 1.7, 6.3, 4.95)
table(s, 7.2, 1.8, 5.53, [
    ["", "Trên phao", "Proteus"],
    ["Vi điều khiển", "STM32F407VG", "**STM32F401VE**"],
    ["IMU, pin", "BNO055, INA226", "**Biến trở** RV1, RV2"],
    ["Máy tính", "UART4", "**Virtual Terminal**"],
    ["Màn hình, nút", "TFT, PA0, PE4", "Giữ nguyên"],
], [1.6, 1.95, 1.98], size=16, row_h=0.62)
rect(s, 7.2, 5.15, 5.53, 1.5, CARD, LINE)
rect(s, 7.2, 5.15, 0.08, 1.5, ACCENT_FILL)
text(s, 7.45, 5.25, 5.15, 1.3, "Dùng chung **5 module, không sửa**: chỉ khác phần khởi tạo phần cứng.", size=19,
     anchor=MSO_ANCHOR.MIDDLE)
footer(s, VINH, 11)
notes(s, "[Vinh · 5:15–5:45] Proteus chưa có mô hình STM32F407 nên nhóm dùng STM32F401VE, cùng lõi Cortex-M4 và cùng kiểu "
         "chân. Cảm biến hướng và cảm biến pin được thay bằng hai biến trở: RV1 chỉnh hướng, RV2 chỉnh điện áp pin. Virtual "
         "Terminal đóng vai máy tính. Màn hình và hai nút nối đúng chân như bản thật, năm module dùng chung giữ nguyên.")

# ------------------------------------------------------------------ 12. kết quả mô phỏng
s = prs.slides.add_slide(BLANK)
header(s, "Phần 3 · Mô phỏng", "8.2. Kết quả mô phỏng")
for x, w, img, cap in [(0.6, 3.7, "c_tft_system.png", "Bấm PA0 đổi trang; **PE4 đếm 3 lần bấm**"),
                       (4.5, 4.4, "d_virtual_terminal.png", "**$IMU, $SYS** mỗi 500 ms, checksum đúng"),
                       (9.1, 3.63, "e_heading_rv1.png", "Xoay RV1: **122,4° → 306,0°**")]:
    image(s, PROTEUS / img, x, 1.75, w, 4.25)
    text(s, x, 6.1, w, 0.7, cap, size=17, align=PP_ALIGN.CENTER)
footer(s, VINH, 12)
notes(s, "[Vinh · 5:45–6:30] Khi chạy mô phỏng, màn hình hiện trang IMU. Bấm PE4 ba lần rồi bấm PA0, màn hình sang trang pin "
         "với điện áp 10,80 vôn và số lần bấm bằng 3. Virtual Terminal nhận một cặp dòng IMU và SYS mỗi 500 ms, checksum "
         "đúng. Xoay RV1 từ 34 lên 85 phần trăm thì hướng đổi từ 122,4 lên 306 độ. (Nếu được thêm thời gian: mở Proteus chạy "
         "trực tiếp thay slide này, khoảng 45 giây.)")

# ------------------------------------------------------------------ 13. kết luận
s = prs.slides.add_slide(BLANK)
bg(s, INK)
rect(s, 0, 0, 0.18, 7.5, ACCENT_FILL)
text(s, 0.6, 0.35, 10, 0.4, "PHẦN 3 · KẾT LUẬN", size=14, color=ACCENT_FILL, bold=True)
text(s, 0.6, 0.68, 12, 0.7, "9. Kết luận và hướng phát triển", size=32, color=PAPER, bold=True)
rect(s, 0.62, 1.38, 1.2, 0.06, ACCENT_FILL)
for x, title, items in [
    (0.6, "Đã làm được", ["Firmware STM32F407 trên **FreeRTOS, 5 task**", "Màn hình **hai trang**, nút đổi trang, **UART**",
                          "**16/16** kiểm thử đạt; **mô phỏng Proteus** chạy đúng"]),
    (6.78, "Hướng phát triển", ["Tách mutex chung thành **nhiều khoá nhỏ**", "Nhận UART bằng **DMA**",
                                "Ghi nhật ký vào **thẻ SD**", "Chạy thử **trên mặt nước**"])]:
    rect(s, x, 1.8, 5.95, 3.9, RGBColor(0x1E, 0x33, 0x58))
    text(s, x + 0.3, 1.95, 5.4, 0.5, title, size=24, color=PAPER, bold=True)
    text(s, x + 0.3, 2.6, 5.4, 3.0, items, size=20, color=ON_INK, space=14, bullet=True, accent=ACCENT_FILL)
text(s, 0.6, 6.0, 12.13, 0.6, "Cảm ơn cô và các bạn đã lắng nghe!", size=28, color=PAPER, bold=True, align=PP_ALIGN.CENTER)
text(s, 11.2, 7.0, 1.53, 0.35, f"13 / {TOTAL}", size=13, color=ON_INK, align=PP_ALIGN.RIGHT)
text(s, 0.6, 7.0, 7, 0.35, f"Nhóm 4 · Lớp L01 · Trình bày: {VINH}", size=13, color=ON_INK)
notes(s, "[Vinh · 6:30–7:00] Tóm lại, nhóm đã xây dựng firmware STM32F407 trên FreeRTOS với năm task, có màn hình hai trang, "
         "nút đổi trang và gửi dữ liệu qua UART; 16 bài kiểm thử đều đạt và mô phỏng Proteus chạy đúng. Hướng phát triển là "
         "tách khoá dữ liệu, nhận UART bằng DMA, ghi nhật ký vào thẻ SD và chạy thử trên mặt nước. Nhóm em xin cảm ơn cô và "
         "các bạn đã lắng nghe.")

assert len(prs.slides) == TOTAL
prs.save(str(OUT))
print(OUT, len(prs.slides), "slide")
