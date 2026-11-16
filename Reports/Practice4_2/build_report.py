"""Generate the Practice 4.2 report from reviewed measurements and figures."""

import argparse
import json
from pathlib import Path
from xml.sax.saxutils import escape

from reportlab.lib import colors
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.enums import TA_CENTER
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen import canvas
from reportlab.platypus import Paragraph, Table, TableStyle
from reportlab.lib.utils import ImageReader


ROOT = Path(__file__).resolve().parent
WIDTH, HEIGHT = 595.28, 841.89
MARGIN = 43
CONTENT = WIDTH - 2 * MARGIN
INK = colors.HexColor("#172A3A")
ACCENT = colors.HexColor("#006B70")
MUTED = colors.HexColor("#526272")
PALE = colors.HexColor("#EFF5F6")
GRID = colors.HexColor("#D8E1E7")


def fonts():
    windows = Path("C:/Windows/Fonts")
    candidates = [("Body", "segoeui.ttf"), ("Bold", "segoeuib.ttf"),
                  ("Italic", "segoeuii.ttf"), ("Mono", "consola.ttf")]
    for name, file in candidates:
        pdfmetrics.registerFont(TTFont(name, str(windows / file)))
    pdfmetrics.registerFontFamily("Body", normal="Body", bold="Bold", italic="Italic")


class Report:
    def __init__(self, path):
        self.c = canvas.Canvas(str(path), pagesize=(WIDTH, HEIGHT))
        self.c.setTitle("Practice 4.2 - Initial Wheel-Speed PID Control")
        self.c.setAuthor("A-CAR Team")
        self.page = 0
        self.y = 0
        self.styles = {
            "body": ParagraphStyle("body", fontName="Body", fontSize=9.4, leading=13.3,
                                   textColor=INK, spaceAfter=7),
            "small": ParagraphStyle("small", fontName="Body", fontSize=8, leading=10.8,
                                    textColor=MUTED),
            "table": ParagraphStyle("table", fontName="Body", fontSize=8.7, leading=11.6,
                                    textColor=INK),
            "cellbold": ParagraphStyle("cellbold", fontName="Bold", fontSize=8.5,
                                       leading=11.4, textColor=INK),
            "box": ParagraphStyle("box", fontName="Body", fontSize=9, leading=12,
                                  textColor=INK, alignment=TA_CENTER),
        }

    def start(self, kicker, title):
        if self.page:
            self.c.showPage()
        self.page += 1
        self.c.setStrokeColor(GRID)
        self.c.line(MARGIN, HEIGHT - 38, WIDTH - MARGIN, HEIGHT - 38)
        self.c.setFillColor(ACCENT)
        self.c.setFont("Bold", 8)
        self.c.drawString(MARGIN, HEIGHT - 27, "A-CAR  /  PRACTICE 4.2")
        self.c.setFillColor(MUTED)
        self.c.setFont("Body", 8)
        self.c.drawRightString(WIDTH - MARGIN, HEIGHT - 27, "15 November 2026")
        self.c.setFont("Bold", 8)
        self.c.setFillColor(ACCENT)
        self.c.drawString(MARGIN, HEIGHT - 61, kicker.upper())
        self.c.setFont("Bold", 21)
        self.c.setFillColor(INK)
        self.c.drawString(MARGIN, HEIGHT - 88, title)
        self.y = HEIGHT - 109
        self.c.setFont("Body", 7.6)
        self.c.setFillColor(MUTED)
        self.c.drawString(MARGIN, 25, "Initial implementation; all controller gains are provisional.")
        self.c.drawRightString(WIDTH - MARGIN, 25, str(self.page))

    def para(self, text, style="body", gap=7, width=None, x=None):
        p = Paragraph(text, self.styles[style])
        _, h = p.wrap(width or CONTENT, 1000)
        p.drawOn(self.c, x or MARGIN, self.y - h)
        self.y -= h + gap
        if self.y < 41:
            raise ValueError(f"Page {self.page} overflow at {text[:80]}")
        return h

    def heading(self, text):
        self.y -= 5
        self.c.setFont("Bold", 11.5)
        self.c.setFillColor(ACCENT)
        self.c.drawString(MARGIN, self.y, text)
        self.y -= 18

    def table(self, rows, widths, header=True, first_bold=False):
        formatted = []
        for i, row in enumerate(rows):
            formatted.append([Paragraph(str(value), self.styles[
                "cellbold" if (header and i == 0) or (first_bold and j == 0) else "table"])
                for j, value in enumerate(row)])
        table = Table(formatted, colWidths=widths, hAlign="LEFT")
        commands = [("VALIGN", (0, 0), (-1, -1), "TOP"),
                    ("LEFTPADDING", (0, 0), (-1, -1), 8),
                    ("RIGHTPADDING", (0, 0), (-1, -1), 8),
                    ("TOPPADDING", (0, 0), (-1, -1), 6),
                    ("BOTTOMPADDING", (0, 0), (-1, -1), 6),
                    ("LINEBELOW", (0, 0), (-1, -1), .4, GRID)]
        if header:
            commands.append(("BACKGROUND", (0, 0), (-1, 0), PALE))
        table.setStyle(TableStyle(commands))
        _, h = table.wrap(CONTENT, 1000)
        if self.y - h < 43:
            raise ValueError(f"Page {self.page} table overflow ({h:.1f})")
        table.drawOn(self.c, MARGIN, self.y - h)
        self.y -= h + 11

    def image(self, path, height):
        image = ImageReader(str(path))
        iw, ih = image.getSize()
        w = min(CONTENT, height * iw / ih)
        h = w * ih / iw
        self.c.drawImage(image, MARGIN + (CONTENT - w) / 2, self.y - h,
                         width=w, height=h, mask="auto")
        self.y -= h + 8

    def diagram(self):
        c = self.c
        top = self.y
        box_h = 45
        # Two spacious forward rows with a separate feedback path.
        positions = {
            "ref": (MARGIN, top - box_h, 118, box_h),
            "pid": (MARGIN + 154, top - box_h, 160, box_h),
            "limit": (MARGIN + 350, top - box_h, 159, box_h),
            "motor": (MARGIN + 350, top - 127, 159, box_h),
            "encoder": (MARGIN + 154, top - 127, 160, box_h),
        }
        labels = {
            "ref": "Serial reference<br/>and speed ramp",
            "pid": "Proportional-integral-<br/>derivative controller",
            "limit": "Output limit<br/>and antiwindup",
            "motor": "Pulse-width modulation<br/>DRV8871 + left-front motor",
            "encoder": "Quadrature encoder<br/>counts converted to speed",
        }
        c.setStrokeColor(GRID)
        for key, (x, y, w, h) in positions.items():
            c.setFillColor(PALE if key == "pid" else colors.white)
            c.roundRect(x, y, w, h, 5, stroke=1, fill=1)
            p = Paragraph(labels[key], self.styles["box"])
            _, ph = p.wrap(w - 12, h)
            p.drawOn(c, x + 6, y + (h - ph) / 2)

        def arrow(points):
            c.setStrokeColor(ACCENT)
            c.setLineWidth(1.2)
            path = c.beginPath()
            path.moveTo(*points[0])
            for point in points[1:]:
                path.lineTo(*point)
            c.drawPath(path)
            (x0, y0), (x1, y1) = points[-2:]
            import math
            a = math.atan2(y1 - y0, x1 - x0)
            c.setFillColor(ACCENT)
            tip = c.beginPath(); tip.moveTo(x1, y1)
            tip.lineTo(x1 - 5 * math.cos(a - .5), y1 - 5 * math.sin(a - .5))
            tip.lineTo(x1 - 5 * math.cos(a + .5), y1 - 5 * math.sin(a + .5))
            tip.close(); c.drawPath(tip, stroke=0, fill=1)

        y1 = top - 22.5
        arrow([(MARGIN + 118, y1), (MARGIN + 130, y1)])
        c.setStrokeColor(ACCENT)
        c.setFillColor(colors.white)
        c.circle(MARGIN + 136, y1, 6, stroke=1, fill=1)
        arrow([(MARGIN + 142, y1), (MARGIN + 154, y1)])
        arrow([(MARGIN + 314, y1), (MARGIN + 350, y1)])
        arrow([(MARGIN + 429.5, top - 45), (MARGIN + 429.5, top - 82)])
        arrow([(MARGIN + 350, top - 104.5), (MARGIN + 314, top - 104.5)])
        arrow([(MARGIN + 154, top - 104.5), (MARGIN + 136, top - 104.5),
               (MARGIN + 136, y1 - 6)])
        c.setFont("Body", 7.5)
        c.setFillColor(MUTED)
        c.drawString(MARGIN + 122, top - 12, "+")
        c.drawString(MARGIN + 140, top - 37, "-")
        c.drawString(MARGIN + 147, top - 9, "error")
        c.drawString(MARGIN + 318, top - 12, "duty")
        c.drawString(MARGIN + 359, top - 65, "20 kHz")
        c.drawString(MARGIN + 170, top - 148, "Feedback and reference use revolutions per minute.")
        self.y = top - 164


def load_json(path, default=None):
    return json.loads(path.read_text(encoding="utf-8-sig")) if path.exists() else default


def generate(data, out):
    fonts()
    r = Report(out)
    r.start("Control-loop definition", "Initial Wheel-Speed PID Control")
    r.heading("Executive Summary")
    r.para(data["summary"])
    r.para("Scope: one independent feedback loop for the vehicle's left-front motor. "
           "The aim is a compilable implementation with a verified signal path; optimal tuning is not required.", "small")
    r.table([
        ["Element", "Team definition"],
        ["Controlled variable and units", "Left-front output-shaft speed, in revolutions per minute."],
        ["Reference and user input", "Serial SET command through the Universal Serial Bus (USB); requested range 0 to 330 revolutions per minute."],
        ["Measured output", "Signed output-shaft speed from the left-front encoder, in revolutions per minute."],
        ["Sensor and conversion", "Quadrature encoder on Timer 8. Speed = signed count difference x 60 / (1132.1 x measured sample time in seconds)."],
        ["Actuator and motor driver", "GM25-370 geared direct-current motor with wheel; one DRV8871 motor-driver module."],
        ["STM32 board/model", "NUCLEO-H753ZI development board; STM32H753ZIT6 microcontroller."],
        ["Controller output and range", data["output_range"]],
        ["Proposed sampling period", "0.01 seconds nominal (100 calculations per second). Telemetry is transmitted approximately every 0.2 seconds."],
    ], [157, CONTENT - 157])
    r.heading("Labeled feedback diagram")
    r.diagram()
    r.para("Figure 1. The error is the active ramped reference minus measured speed. Extending the approach to the right side requires its own encoder, driver, controller state and verified direction sign.", "small")

    r.start("Hardware and implementation", "Connections and Control Calculation")
    r.para("The motor is powered from the external source set to 12 volts by a team member. "
           "The microcontroller is powered through the ST-LINK USB connector. The wheel is raised and free during testing.")
    r.table([
        ["Connection", "Physical pin or terminal"],
        ["Driver input 1", "PE9 - CN10 pin 4 (D6); 20-kilohertz pulse-width modulation."],
        ["Driver input 2", "PG14 - CN10 pin 12 (D2); held low for this forward-only test."],
        ["Encoder channel A / channel B", "PC6 - CN7 pin 1 / PC7 - CN7 pin 11."],
        ["Encoder supply / ground", "3.3 volts - CN8 pin 7 / ground - CN8 pin 11 or 13."],
        ["Driver and power wiring", "Common ground between driver, source negative and board. Motor leads go to MOTOR; source leads go to POWER + and -."],
        ["Driver VM header", "Left unconnected when the POWER terminal is used. VM is never connected to a microcontroller signal or 3.3-volt pin."],
    ], [145, CONTENT - 145])
    r.heading("Measurement and calibration")
    r.para("The timer decodes both encoder channels. A signed 16-bit counter difference handles normal counter wraparound. "
           "The conversion reuses 1132.1 counts per output-shaft revolution from an earlier manual test reported by a team member: "
           "11,321 counts in ten shaft turns. The current powered rotation test confirmed a positive measurement with encoder sign +1.")
    r.heading("Discrete controller")
    r.para("At each sample, e = active reference - measured speed. The proportional term responds to the present error. "
           "The integral adds K<sub>i</sub> x e x dt, so it accumulates persistent error. "
           "The derivative uses the change in measured speed divided by dt and a first-order filter; "
           "using measurement avoids an artificial derivative spike when the reference changes.")
    r.para("The command is u = limit(K<sub>ff</sub> x reference + K<sub>p</sub> x e + integral - K<sub>d</sub> x filtered speed derivative). "
           "The feedforward gain is zero in the PID trials unless stated otherwise. The measured elapsed time from the processor cycle counter is used in the integral and derivative calculations.")
    r.para("Integral accumulation is skipped when it would drive the output farther into saturation. "
           "The reference is ramped at 200 revolutions per minute per second. Gains are adjustable with CFG and are provisional.")
    r.para("The derivative filter time constant is 0.03 seconds. With normalized duty as the output, "
           "K<sub>p</sub> is duty per speed unit, K<sub>i</sub> is duty per speed unit per second, and K<sub>d</sub> "
           "is duty times seconds per speed unit. Here one speed unit is one revolution per minute.")
    r.heading("Stop and communication behavior")
    r.para("Startup is disarmed. CFG, SET and ARM are required before motion. STOP forces both driver inputs low and clears accumulated controller state. "
           "A zero reference also resets the controller state. If commands stop for 500 milliseconds, the output is disabled. "
           "The universal asynchronous receiver-transmitter communicates at 230,400 bits per second; telemetry reports time, requested reference, active reference, measurement, error and duty.", gap=0)

    for index, section in enumerate(data["results"]):
        r.start("Measured results", section["title"])
        r.para(section["finding"])
        r.table(section["table"], [172, CONTENT - 172])
        for figure in section.get("figures", []):
            image_path = ROOT / figure["path"]
            r.image(image_path, figure.get("height", 300))
            r.para(figure["caption"], "small", gap=8)
        if section.get("interpretation"):
            r.para(section["interpretation"])

    r.start("Verification and completion", "What Was Verified and What Remains")
    r.table(data["verification_rows"], [161, CONTENT - 161])
    r.heading("Pending integration")
    for item in data["pending"]:
        r.para("<b>" + escape(item["label"]) + ".</b> " + escape(item["text"]))
    r.heading("Demonstration video")
    r.para("Record one screen-sharing video named <b>TeamName_Practice4_2_Video</b>. "
           "Every team member must keep their camera on, have their face visible and participate actively. "
           "Show the source code, a successful build, the running board, serial reference changes, telemetry and the measured plots. "
           "The report and logs support this demonstration; they do not replace the required team video.")
    r.heading("Sources and reproducibility")
    for source in data["sources"]:
        r.para(escape(source), "small", gap=5)
    r.c.save()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--content", type=Path, default=ROOT / "report_content.json")
    parser.add_argument("--output", type=Path, default=ROOT / "Practice4_2_PID_Report.pdf")
    args = parser.parse_args()
    data = load_json(args.content)
    if not data:
        raise SystemExit(f"Reviewed report content is required: {args.content}")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    generate(data, args.output)
    print(args.output)


if __name__ == "__main__":
    main()
