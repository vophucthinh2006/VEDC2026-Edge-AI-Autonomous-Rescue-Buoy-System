"""Sinh so_do_btl.drawio (mỗi sơ đồ một trang) theo style của bài tập FreeRTOS cũ.

    python gen_so_do.py            # ghi so_do_btl.drawio cạnh file này
Xuất PNG: bash export_png.sh
"""
from pathlib import Path
from xml.sax.saxutils import escape

BASE = "whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#000000;fontSize=13;"
BOX = "rounded=0;" + BASE
ELL = "ellipse;" + BASE
DIA = "rhombus;" + BASE
CYL = "shape=cylinder3;size=10;rounded=0;" + BASE
STATE = "rounded=1;arcSize=30;" + BASE
GROUP = BOX + "verticalAlign=top;fillColor=#F5F5F5;"
EDGE = "edgeStyle=orthogonalEdgeStyle;html=1;endArrow=classic;strokeColor=#000000;fontSize=12;labelBackgroundColor=#FFFFFF;"
BIDIR = EDGE + "startArrow=classic;"

# Màu cho sơ đồ hệ thống (theo hình tổng quan của nhóm)
C_REGION_BOAT = "fillColor=#FFFDE7;strokeColor=#FBC02D;"
C_REGION_SHORE = "fillColor=#F1F8E9;strokeColor=#82B366;"
C_CPU = "fillColor=#FFCC99;strokeColor=#D79B00;"
C_SENSOR = "fillColor=#DAE8FC;strokeColor=#6C8EBF;"
C_ACT = "fillColor=#E1D5E7;strokeColor=#9673A6;"
C_POWER = "fillColor=#F8CECC;strokeColor=#B85450;"
C_WEB = "fillColor=#D0CEE2;strokeColor=#56517E;"


PORT = "rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#000000;fontSize=12;spacing=1;"
# Dây trên sơ đồ hệ thống: xanh nhạt; Pi <-> STM32: cam; nguồn: đỏ
WIRE = "edgeStyle=orthogonalEdgeStyle;html=1;endArrow=classic;strokeColor=#6FA8DC;strokeWidth=3;fontSize=12;labelBackgroundColor=#FFFFFF;"
WIRE2 = WIRE + "startArrow=classic;"
WIRE_PI = WIRE2.replace("#6FA8DC", "#F0A030")
WIRE_PWR = WIRE.replace("#6FA8DC", "#B85450")
SIDE = {"r": (1, 0.5), "l": (0, 0.5), "t": (0.5, 0), "b": (0.5, 1)}


def lbl(text):
    """'**Tên**\nmô tả' -> tên in đậm ở dòng đầu."""
    name = ""
    if text.startswith("**"):
        name, _, text = text[2:].partition("**")
    esc = lambda t: escape(t, {'"': "&quot;"}).replace("\n", "&lt;br&gt;")
    return (f"&lt;b&gt;{esc(name)}&lt;/b&gt;" if name else "") + esc(text)


class Page:
    def __init__(self, name, w, h, font=13):
        """font: cỡ chữ của nút; sơ đồ rộng bị co nhiều khi chèn vào báo cáo nên cần chữ lớn hơn."""
        self.name, self.w, self.h, self.cells = name, w, h, []
        self.n = 0
        self.font = font
        self.geo = {}

    def node(self, id_, text, style, x, y, w, h):
        self.geo[id_] = (x, y, w, h)
        self.cells.append(
            f'<mxCell id="{id_}" value="{lbl(text)}" style="{style}" vertex="1" parent="1">'
            f'<mxGeometry x="{x}" y="{y}" width="{w}" height="{h}" as="geometry"/></mxCell>')
        return id_

    def port(self, box, text, side, frac=0.5):
        """Ô giao thức nhỏ nằm sát mép trong của ô box. side: l, r, t, b; frac: vị trí dọc theo mép."""
        x, y, w, h = self.geo[box]
        fs = self.font - 1
        pw, ph = round(12 + 0.6 * fs * len(text)), fs + 10
        if side in "lr":
            px, py = (x if side == "l" else x + w - pw), y + frac * h - ph / 2
        else:
            px, py = x + frac * w - pw / 2, (y if side == "t" else y + h - ph)
        self.n += 1
        return self.node(f"{box}_p{self.n}", text, PORT, round(px), round(py), pw, ph)

    def wire(self, a, sa, b, sb, proto, style=None, fa=0.5, fb=0.5, proto_b=None, points=(), ends="ab"):
        """Nối ô a (mép sa) tới ô b (mép sb); ô giao thức ở các đầu có trong ends (task hình elip thì không)."""
        pa = self.port(a, proto, sa, fa) if "a" in ends else a
        pb = self.port(b, proto_b or proto, sb, fb) if "b" in ends else b
        (ex, ey), (nx, ny) = SIDE[sa], SIDE[sb]
        self.edge(pa, pb, style=style or WIRE, ports=f"exitX={ex};exitY={ey};entryX={nx};entryY={ny};",
                  points=points)

    def edge(self, src, tgt, text="", style=EDGE, ports="", points=(), at=None):
        """at: vị trí nhãn dọc theo cạnh, -1 (đầu) .. 1 (cuối); None = giữa."""
        self.n += 1
        pts = ""
        if points:
            pts = "<Array as=\"points\">" + "".join(f'<mxPoint x="{x}" y="{y}"/>' for x, y in points) + "</Array>"
        gx = "" if at is None else f' x="{at}"'
        self.cells.append(
            f'<mxCell id="e{self.n}" value="{lbl(text)}" style="{style}{ports}" edge="1" parent="1" '
            f'source="{src}" target="{tgt}"><mxGeometry{gx} relative="1" as="geometry">{pts}</mxGeometry></mxCell>')

    def xml(self):
        f = self.font
        cells = [c.replace("fontSize=15;", f"fontSize={f + 2};").replace("fontSize=13;", f"fontSize={f};")
                 .replace("fontSize=12;", f"fontSize={f - 1};") for c in self.cells]
        return (f'<diagram name="{self.name}" id="{self.name}"><mxGraphModel grid="1" page="1" '
                f'pageWidth="{self.w}" pageHeight="{self.h}"><root><mxCell id="0"/><mxCell id="1" parent="0"/>'
                + "".join(cells) + "</root></mxGraphModel></diagram>")


R2L = "exitX=1;exitY=0.5;entryX=0;entryY=0.5;"     # ra phải, vào trái
BOT_R = "exitX=0.5;exitY=1;entryX=1;entryY=0.5;"   # ra đáy, vào phải
LEFT_LOOP = "exitX=0;exitY=0.5;entryX=0;entryY=0.5;"
RIGHT_SKIP = "exitX=1;exitY=0.5;entryX=1;entryY=0.5;"
DOWN = "exitX=0.5;exitY=1;entryX=0.5;entryY=0;"


def column(p, items, x=0, w=260, y=0, gap=35):
    """Xếp các nút theo cột dọc. items: (id, text, style, h). Trả về {id: (y, h)}."""
    pos = {}
    for id_, text, style, h in items:
        p.node(id_, text, style, x, y, w, h)
        pos[id_] = (y, h)
        y += h + gap
    return pos


def mid(pos, id_):
    y, h = pos[id_]
    return y + h / 2


def frac(p, box, y):
    """Vị trí tương đối của toạ độ y trên mép trái/phải của box."""
    _, by, _, bh = p.geo[box]
    return (y - by) / bh


# ---------------------------------------------------------------- sơ đồ hệ thống (có màu)
def he_thong():
    p = Page("HeThong", 1460, 800, font=18)
    MW, MH = 280, 70                    # ô module
    IN, OUT = "spacingRight=62;", "spacingLeft=62;"      # chừa chỗ cho ô giao thức
    CPU = BOX + C_CPU + "spacingLeft=62;spacingRight=62;"
    p.node("rb", "PHAO TỰ HÀNH", GROUP + C_REGION_BOAT + "fontStyle=1;fontSize=15;", 0, 0, 1090, 800)
    p.node("rs", "TRẠM BỜ", GROUP + C_REGION_SHORE + "fontStyle=1;fontSize=15;", 1140, 0, 320, 670)
    p.node("pi", "**U1: Raspberry Pi 5**\nNhận dạng người,\nquyết định hành trình", CPU, 395, 50, 340, 160)
    p.node("mcu", "**U2: STM32F407VG**\nFreeRTOS\nđiều khiển thời gian thực", CPU, 395, 290, 340, 390)
    p.node("cam", "**Camera**\nGóc rộng 85 độ", BOX + C_SENSOR + IN, 30, 50, MW, MH)
    p.node("lidar", "**LiDAR LDS-14**\nTầm quét 8–10 m", BOX + C_SENSOR + IN, 30, 140, MW, MH)
    p.wire("cam", "r", "pi", "l", "USB", fb=frac(p, "pi", 85))
    p.wire("lidar", "r", "pi", "l", "UART", style=WIRE2, fb=frac(p, "pi", 175))
    p.wire("pi", "b", "mcu", "t", "UART", style=WIRE_PI)
    ins = [("gps", "**GPS M10**\nĐịnh vị", "UART"), ("imu", "**BNO055**\nHướng, góc nghiêng", "I2C"),
           ("ina", "**INA226**\nĐiện áp, dòng điện", "I2C"), ("btn", "**Nút nhấn**\nĐổi trang, xác nhận", "GPIO")]
    outs = [("tft", "**TFT ST7735**\nHiển thị trạng thái", "SPI", C_ACT, WIRE),
            ("lora", "**LoRa RA-02**\nLiên lạc trạm bờ", "SPI", C_SENSOR, WIRE2),
            ("servo", "**Servo**\nCamera, bánh lái", "PWM", C_ACT, WIRE),
            ("esc", "**3 ESC + động cơ**\nĐẩy phao", "PWM", C_ACT, WIRE)]
    for k, (id_, t, proto) in enumerate(ins):
        y = 310 + k * 90
        p.node(id_, t, BOX + C_SENSOR + IN, 30, y, MW, MH)
        p.wire(id_, "r", "mcu", "l", proto, fb=frac(p, "mcu", y + MH / 2))
    for k, (id_, t, proto, c, st) in enumerate(outs):
        y = 310 + k * 90
        p.node(id_, t, BOX + c + OUT, 785, y, MW, MH)
        p.wire("mcu", "r", id_, "l", proto, style=st, fa=frac(p, "mcu", y + MH / 2))
    p.node("p5", "**Nguồn 5 V**", BOX + C_POWER, 435, 720, 260, 50)
    p.node("p12", "**Nguồn 12 V**", BOX + C_POWER, 795, 720, 260, 50)
    p.edge("p5", "mcu", style=WIRE_PWR, ports="exitX=0.5;exitY=0;entryX=0.5;entryY=1;")
    p.edge("p12", "esc", style=WIRE_PWR, ports="exitX=0.5;exitY=0;entryX=0.5;entryY=1;")
    # LoRa trạm bờ ngang hàng LoRa trên phao (tâm y = 435) để dây sóng LoRa nằm ngang
    p.node("slora", "**LoRa RA-02**\n433 MHz", BOX + C_SENSOR + "spacingBottom=30;", 1170, 400, 260, 110)
    p.node("esp", "**U3: ESP32-S3**\nGateway LoRa", BOX + C_CPU + "spacingTop=30;spacingBottom=30;",
           1170, 545, 260, 110)
    p.node("web", "**Dashboard web**\nBản đồ, cảnh báo", BOX + C_WEB + "spacingTop=30;", 1140, 700, 320, 100)
    p.edge("lora", "slora", "sóng LoRa", style=WIRE2 + "dashed=1;", ports="exitX=1;exitY=0.5;entryX=0;entryY=0.318;")
    p.wire("slora", "b", "esp", "t", "SPI", style=WIRE2)
    p.wire("esp", "b", "web", "t", "Wi-Fi", style=WIRE2, proto_b="HTTPS")
    return p


# ---------------------------------------------------------------- sơ đồ khối F407 (đen trắng)
def so_do_khoi():
    p = Page("SoDoKhoi", 1300, 660, font=18)
    TASK = BOX + "spacingLeft=70;spacingRight=70;"
    p.node("chip", "STM32F407VG (FreeRTOS)", GROUP + "fontSize=15;", 320, 0, 660, 650)
    p.node("ctl", "**controlTask** (10 ms)\nĐọc cảm biến,\nđiều khiển động cơ", TASK, 380, 50, 540, 260)
    p.node("tel", "**telemetryTask** (100 ms)\nGửi số liệu cho Pi", TASK, 380, 340, 540, 70)
    p.node("lor", "**loraTask** (1 ms)\nLiên lạc trạm bờ", TASK, 380, 440, 540, 70)
    p.node("ui", "**buttonTask + uiTask**\nĐọc nút, vẽ màn hình", TASK, 380, 540, 540, 70)
    ins = [("imu", "**BNO055**\nHướng, góc nghiêng", 60, "ctl", "I2C"),
           ("ina", "**INA226**\nĐiện áp, dòng", 150, "ctl", "I2C"),
           ("pe4", "**Nút PE4**\nXác nhận cứu hộ", 240, "ctl", "GPIO"),
           ("gps", "**GPS M10**\nĐịnh vị", 340, "tel", "UART"),
           ("pa0", "**Nút PA0**\nĐổi trang", 540, "ui", "GPIO")]
    for id_, t, y, task, proto in ins:
        p.node(id_, t, BOX + "spacingRight=62;", 0, y, 260, 70)
        p.wire(id_, "r", task, "l", proto, style=EDGE, fb=frac(p, task, y + 35))
    outs = [("esc", "**ESC, servo**\nĐộng cơ, bánh lái", 95, "ctl", "PWM", EDGE),
            ("buz", "**Còi, đèn**\nBáo hiệu", 185, "ctl", "GPIO", EDGE),
            ("uart", "**Máy tính / Pi**\nQua USB-TTL", 340, "tel", "UART", BIDIR),
            ("rf", "**LoRa RA-02**\n433 MHz", 440, "lor", "SPI", BIDIR),
            ("tft", "**TFT ST7735**\n160 × 128", 540, "ui", "SPI", EDGE)]
    for id_, t, y, task, proto, st in outs:
        p.node(id_, t, BOX + "spacingLeft=62;", 1040, y, 260, 70)
        p.wire(task, "r", id_, "l", proto, style=st, fa=frac(p, task, y + 35))
    return p


# ---------------------------------------------------------------- phân lớp phần mềm
def phan_lop():
    p = Page("PhanLop", 900, 1000, font=17)
    layers = [
        ("L4", "Tầng ứng dụng: các task FreeRTOS",
         [["controlTask", "telemetryTask", "loraTask"], ["buttonTask", "uiTask"]]),
        ("L3", "Tầng dịch vụ (App/): logic, chạy thử được trên máy tính",
         [["control\nheading_controller", "imu_watchdog\ni2c_bus", "battery, lights\ncamera_pan", "lora_beacon\nlora_slot"],
          ["shore_link\nroute_link", "event_queue\ntxd_queue", "confirm_button\nui_pages"]]),
        ("L2", "Tầng driver (Modules/): nói chuyện với từng IC",
         [["BNO055", "INA226", "GPS", "LoRa SX127x"], ["uart_protocol", "Actuators", "Buzzer", "ST7735"]]),
        ("L1", "Tầng nền: CubeMX sinh ra",
         [["HAL GPIO, I2C,\nSPI, UART", "HAL TIM, DMA", "CMSIS-RTOS v2", "FreeRTOS"]]),
        ("L0", "Phần cứng: STM32F407VG và ngoại vi", []),
    ]
    W, bh, gap = 900, 70, 15
    y = 0
    for i, (id_, title, rows) in enumerate(layers):
        h = 50 + len(rows) * (bh + gap) + 10 if rows else 60
        p.node(id_, title, GROUP + "fontStyle=1;", 0, y, W, h)
        for r, mods in enumerate(rows):
            n = len(mods)
            w = (W - 40 - (n - 1) * gap) / n
            for k, m in enumerate(mods):
                p.node(f"{id_}m{r}{k}", m, BOX, round(20 + k * (w + gap)), y + 45 + r * (bh + gap), round(w), bh)
        if i:
            p.edge(layers[i - 1][0], id_, "gọi xuống", ports=DOWN)
        y += h + 60
    return p


# ---------------------------------------------------------------- giao tiếp giữa các task
def giao_tiep_task():
    p = Page("GiaoTiepTask", 1060, 780, font=16)
    p.node("isr", "**Ngắt nhận UART**\nlệnh từ Pi, câu GPS", BOX, 0, 0, 270, 70)
    p.node("tel", "telemetryTask\nưu tiên vừa, 100 ms", ELL, 430, 0, 220, 100)
    p.node("uart", "**Máy tính / Pi**", BOX + "spacingLeft=60;", 820, 15, 240, 70)
    p.node("sen", "**BNO055, INA226**\nnút PE4", BOX + "spacingBottom=28;", 0, 110, 220, 80)
    p.node("ctl", "controlTask\nưu tiên cao, 10 ms", ELL, 0, 240, 220, 100)
    p.node("mtx", "dataMutex\n+ dữ liệu chung", CYL, 420, 235, 240, 110)
    p.node("lor", "loraTask\nưu tiên khá, 1 ms", ELL, 840, 240, 220, 100)
    p.node("pwm", "**ESC, servo**", BOX + "spacingTop=28;", 0, 420, 220, 70)
    p.node("rf", "**LoRa RA-02**", BOX + "spacingTop=28;", 840, 420, 220, 70)
    p.node("btn", "buttonTask\n10 ms", ELL, 0, 560, 190, 100)
    p.node("q", "uiQueue", CYL, 250, 565, 130, 90)
    p.node("ui", "uiTask\nưu tiên thấp, 250 ms", ELL, 430, 560, 220, 100)
    p.node("tft", "**TFT ST7735**", BOX + "spacingLeft=50;", 820, 575, 240, 70)
    p.node("pa0", "**Nút PA0**", BOX + "spacingTop=28;", 25, 715, 140, 60)
    acq = BIDIR + "dashed=1;"
    p.edge("tel", "mtx", "khoá / mở", style=acq, ports=DOWN)
    p.edge("ctl", "mtx", "", style=acq, ports=R2L)
    p.edge("lor", "mtx", "", style=acq, ports="exitX=0;exitY=0.5;entryX=1;entryY=0.5;")
    p.edge("ui", "mtx", "chép số liệu", style=acq, ports="exitX=0.5;exitY=0;entryX=0.5;entryY=1;")
    p.edge("isr", "mtx", "ghi lệnh, GPS", ports="exitX=1;exitY=0.5;entryX=0;entryY=0.25;",
           points=[(340, 35), (340, 262)])
    p.wire("tel", "r", "uart", "l", "UART", style=BIDIR, ends="b")
    p.wire("sen", "b", "ctl", "t", "I2C, GPIO", style=EDGE, ends="a")
    p.wire("ctl", "b", "pwm", "t", "PWM", style=EDGE, ends="b")
    p.wire("lor", "b", "rf", "t", "SPI", style=BIDIR, ends="b")
    p.wire("pa0", "t", "btn", "b", "GPIO", style=EDGE, ends="a")
    p.edge("btn", "q", "gửi", ports=R2L)
    p.edge("q", "ui", "nhận", ports=R2L)
    p.wire("ui", "r", "tft", "l", "SPI", style=EDGE, ends="b")
    return p


# ---------------------------------------------------------------- tái sử dụng: hai bản firmware dùng chung module
def tai_su_dung():
    p = Page("TaiSuDung", 1000, 560, font=17)
    p.node("f407", "**Bản STM32F407 (phao thật)**\nCore riêng: UART4, cảm biến I2C,\nLoRa, động cơ; 5 task",
           BOX + C_CPU, 0, 0, 420, 110)
    p.node("f401", "**Bản STM32F401 (Proteus)**\nCore riêng: USART2, biến trở ADC;\n4 task",
           BOX + C_CPU, 580, 0, 420, 110)
    p.node("sh", "Module dùng chung, biên dịch thẳng từ một thư mục, không sửa",
           GROUP + C_REGION_SHORE + "fontStyle=1;", 0, 220, 1000, 200)
    mods = [("ST7735", "driver màn hình"), ("ui_pages", "nội dung trang"),
            ("confirm_button", "chống dội nút"), ("uart_protocol", "khung $...*CS"), ("txd_queue", "hàng đợi TXD")]
    w, gap = 176, 15
    for k, (name, desc) in enumerate(mods):
        p.node(f"m{k}", f"**{name}**\n{desc}", BOX + C_SENSOR, 20 + k * (w + gap), 290, w, 100)
    p.edge("f407", "sh", "dùng", ports="exitX=0.5;exitY=1;entryX=0.21;entryY=0;")
    p.edge("f401", "sh", "dùng", ports="exitX=0.5;exitY=1;entryX=0.79;entryY=0;")
    p.node("note", "Đổi board chỉ cần khai báo lại chân màn hình (st7735_t) và UART cần gửi.",
           BOX + "dashed=1;", 150, 470, 700, 60)
    return p


# ---------------------------------------------------------------- lưu đồ
def khoi_dong():
    p = Page("KhoiDong", 420, 760)
    pos = column(p, [
        ("n0", "Bắt đầu", ELL, 40),
        ("n1", "Khởi tạo clock 168 MHz", BOX, 45),
        ("n2", "Khởi tạo ngoại vi\n(GPIO, I2C, SPI, UART, timer)", BOX, 55),
        ("n3", "Khởi tạo module: IMU, pin, GPS, LoRa;\nESC về mức dừng, còi kêu 1 tiếng", BOX, 60),
        ("n4", "Bật ngắt nhận UART", BOX, 45),
        ("n5", "Tạo mutex, hàng đợi và 5 task", BOX, 45),
        ("n6", "Khởi động FreeRTOS", BOX, 45),
        ("n7", "Các task bắt đầu chạy", ELL, 50),
    ], x=40, w=340)
    ids = list(pos)
    for a, b in zip(ids[:-1], ids[1:]):
        p.edge(a, b)
    return p


def loop_left(p, pos, last, first, x=-50):
    """Mũi tên quay lại từ nút cuối về nút đầu vòng lặp, đi vòng bên trái."""
    p.edge(last, first, ports=LEFT_LOOP, points=[(x, mid(pos, last)), (x, mid(pos, first))])


def chain(p, links):
    for a, b, t in links:
        p.edge(a, b, t)


def control_task():
    p = Page("ControlTask", 640, 960)
    pos = column(p, [
        ("n0", "controlTask", ELL, 40),
        ("n1", "Lấy mốc thời gian", BOX, 45),
        ("n2", "Khoá dữ liệu chung", BOX, 45),
        ("n3", "Đọc IMU và pin", BOX, 45),
        ("n4", "IMU bị lỗi?", DIA, 80),
        ("n5", "Điều khiển động cơ, servo,\nđèn, còi; ghi sự kiện", BOX, 55),
        ("n6", "Có báo phát hiện\nngười mới?", DIA, 90),
        ("n7", "Trả lời Pi, báo\ntrạm bờ qua LoRa", BOX, 55),
        ("n8", "Mở khoá dữ liệu", BOX, 45),
        ("n9", "Ngủ tới chu kỳ sau (10 ms)", BOX, 45),
    ], x=0, w=280)
    chain(p, [("n0", "n1", ""), ("n1", "n2", ""), ("n2", "n3", ""), ("n3", "n4", ""), ("n4", "n5", "Không"),
              ("n5", "n6", ""), ("n6", "n7", "Có"), ("n8", "n9", "")])
    p.node("s1", "Dừng động cơ,\nkhởi động lại IMU", BOX, 380, mid(pos, "n4") - 27, 200, 55)
    p.edge("n4", "s1", "Có", ports=R2L)
    p.edge("s1", "n5", ports=BOT_R)
    loop_left(p, pos, "n7", "n6", x=-30)
    p.edge("n6", "n8", "Không", ports=RIGHT_SKIP, points=[(340, mid(pos, "n6")), (340, mid(pos, "n8"))])
    loop_left(p, pos, "n9", "n2", x=-70)
    return p


def telemetry_task():
    p = Page("TelemetryTask", 600, 1060)
    pos = column(p, [
        ("n0", "telemetryTask", ELL, 40),
        ("n1", "Lấy mốc thời gian,\nsố thứ tự = 0", BOX, 50),
        ("w", "Ngủ tới chu kỳ sau (100 ms)", BOX, 45),
        ("n2", "Khoá dữ liệu chung", BOX, 45),
        ("n3", "Tăng số thứ tự,\ngửi $IMU, $GPS, $SYS", BOX, 55),
        ("n4", "Cập nhật số liệu\nchẩn đoán cho LoRa", BOX, 55),
        ("n5", "Có tuyến đường\nmới cho Pi?", DIA, 90),
        ("s1", "Gửi $RTE", BOX, 45),
        ("n6", "Đủ 1 giây?", DIA, 80),
        ("s2", "Gửi $LNK", BOX, 45),
        ("n7", "Gửi $SKP nếu người đã\ndo phao khác nhận", BOX, 55),
        ("n8", "Mở khoá dữ liệu", BOX, 45),
    ], x=0, w=280)
    chain(p, [("n0", "n1", ""), ("n1", "w", ""), ("w", "n2", ""), ("n2", "n3", ""), ("n3", "n4", ""), ("n4", "n5", ""),
              ("n5", "s1", "Có"), ("s1", "n6", ""), ("n6", "s2", "Có"), ("s2", "n7", ""), ("n7", "n8", "")])
    p.edge("n5", "n6", "Không", ports=RIGHT_SKIP, points=[(340, mid(pos, "n5")), (340, mid(pos, "n6"))])
    p.edge("n6", "n7", "Không", ports=LEFT_LOOP, points=[(-25, mid(pos, "n6")), (-25, mid(pos, "n7"))])
    loop_left(p, pos, "n8", "w", x=-70)
    return p


def lora_task():
    p = Page("LoraTask", 420, 460)
    pos = column(p, [
        ("n0", "loraTask", ELL, 40),
        ("n1", "Khoá dữ liệu chung", BOX, 45),
        ("n2", "Chạy một bước của\nmáy trạng thái LoRa\n(không chờ)", BOX, 70),
        ("n3", "Mở khoá dữ liệu", BOX, 45),
        ("n4", "Ngủ 1 ms", BOX, 45),
    ], x=60, w=300)
    chain(p, [("n0", "n1", ""), ("n1", "n2", ""), ("n2", "n3", ""), ("n3", "n4", "")])
    loop_left(p, pos, "n4", "n1", x=10)
    return p


def lora_fsm():
    p = Page("LoraFSM", 1000, 520, font=16)
    p.node("st", "", "ellipse;fillColor=#000000;strokeColor=#000000;", 40, 215, 30, 30)
    p.node("idle", "IDLE\nchờ đến lượt gửi", STATE, 160, 190, 200, 80)
    p.node("tx", "TX\nđang phát", STATE, 600, 20, 200, 120)
    p.node("rx", "RX\nnghe trạm bờ trả lời", STATE, 600, 340, 200, 80)
    p.edge("st", "idle", ports=R2L)
    p.edge("idle", "tx", "có sự kiện, beacon 5 s\nhoặc chẩn đoán 10 s",
           ports="exitX=0.3;exitY=0;entryX=0;entryY=0.2;", points=[(220, 44)])
    p.edge("tx", "rx", "phát xong, cần nghe", ports=DOWN)
    p.edge("tx", "idle", "phát xong khung chẩn đoán,\nhoặc quá 1,5 s",
           ports="exitX=0;exitY=0.85;entryX=0.7;entryY=0;", points=[(300, 122)])
    p.edge("rx", "idle", "nhận trả lời,\nhoặc hết 1,5 s",
           ports="exitX=0;exitY=0.5;entryX=0.5;entryY=1;", points=[(260, 380)])
    return p


def button_task():
    p = Page("ButtonTask", 500, 620)
    pos = column(p, [
        ("n0", "buttonTask", ELL, 40),
        ("n1", "Đọc nút PA0", BOX, 45),
        ("n2", "Chống dội\n(giữ ổn định 50 ms)", BOX, 55),
        ("n3", "Có lần nhấn\nmới?", DIA, 90),
        ("n4", "Gửi sự kiện \"sang trang\"\nvào hàng đợi", BOX, 55),
        ("n5", "Ngủ 10 ms", BOX, 45),
    ], x=0, w=260)
    chain(p, [("n0", "n1", ""), ("n1", "n2", ""), ("n2", "n3", ""), ("n3", "n4", "Có"), ("n4", "n5", "")])
    p.edge("n3", "n5", "Không", ports=RIGHT_SKIP, points=[(330, mid(pos, "n3")), (330, mid(pos, "n5"))])
    loop_left(p, pos, "n5", "n1")
    return p


def ui_task():
    p = Page("UiTask", 560, 760)
    pos = column(p, [
        ("n0", "uiTask", ELL, 40),
        ("i", "Khởi tạo màn hình,\ntrang = IMU", BOX, 50),
        ("n1", "Chờ sự kiện,\ntối đa 250 ms", BOX, 50),
        ("n2", "Có sự kiện\nsang trang?", DIA, 90),
        ("n3", "Sang trang kế,\nxoá màn hình", BOX, 50),
        ("n4", "Khoá dữ liệu, chép số liệu,\ntạo các dòng chữ, mở khoá", BOX, 60),
        ("n5", "Vẽ các dòng lên màn hình", BOX, 45),
    ], x=0, w=300)
    chain(p, [("n0", "i", ""), ("i", "n1", ""), ("n1", "n2", ""), ("n2", "n3", "Có"), ("n3", "n4", ""),
              ("n4", "n5", "")])
    p.edge("n2", "n4", "Không", ports=RIGHT_SKIP, points=[(370, mid(pos, "n2")), (370, mid(pos, "n4"))])
    loop_left(p, pos, "n5", "n1")
    return p


def parser():
    p = Page("Parser", 640, 860)
    pos = column(p, [
        ("n0", "Nhận 1 byte (trong ngắt)", ELL, 40),
        ("n1", "Là ký tự\nxuống dòng?", DIA, 90),
        ("n2", "Đã có đủ một dòng", BOX, 45),
        ("n3", "Đúng dạng\n$...*XX?", DIA, 90),
        ("n4", "Checksum\nđúng?", DIA, 90),
        ("n5", "Xử lý lệnh\nNAV, HBT, SOS, TXD, CAM", BOX, 55),
        ("n6", "Kết thúc", ELL, 40),
    ], x=0, w=280)
    chain(p, [("n0", "n1", ""), ("n1", "n2", "Có"), ("n2", "n3", ""), ("n3", "n4", "Có"), ("n4", "n5", "Có"),
              ("n5", "n6", "")])
    bus = 470
    p.node("s1", "Thêm byte vào bộ đệm", BOX, 360, mid(pos, "n1") - 25, 220, 50)
    p.edge("n1", "s1", "Không", ports=R2L)
    end_y = mid(pos, "n6")
    p.edge("s1", "n6", ports="exitX=0.5;exitY=1;entryX=1;entryY=0.5;", points=[(bus, end_y)])
    for d in ("n3", "n4"):
        p.edge(d, "n6", "Không (bỏ dòng)", ports=RIGHT_SKIP, points=[(bus, mid(pos, d)), (bus, end_y)], at=-0.75)
    return p


PAGES = [he_thong, so_do_khoi, phan_lop, giao_tiep_task, khoi_dong, control_task, telemetry_task, lora_task,
         lora_fsm, button_task, ui_task, parser, tai_su_dung]

if __name__ == "__main__":
    out = Path(__file__).with_name("so_do_btl.drawio")
    body = "".join(f().xml() for f in PAGES)
    out.write_text(f'<mxfile host="drawio">{body}</mxfile>', encoding="utf-8")
    print(out, len(PAGES), "trang")
