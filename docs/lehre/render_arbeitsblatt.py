"""Generate Arbeitsblatt-Kinematik.pdf with ReportLab on Ubuntu."""
from pathlib import Path
from xml.sax.saxutils import escape

from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (
    Flowable, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle,
)

HERE = Path(__file__).parent
FONT = Path("/usr/share/fonts/truetype/dejavu")
for name, path in (("Sans", "DejaVuSans"), ("Bold", "DejaVuSans-Bold"), ("Mono", "DejaVuSansMono")):
    pdfmetrics.registerFont(TTFont(name, str(FONT / f"{path}.ttf")))
pdfmetrics.registerFontFamily("Sans", normal="Sans", bold="Bold")
NAVY = colors.HexColor("#153048")
TEAL = colors.HexColor("#146763")
SLATE = colors.HexColor("#465d71")
LINE = colors.HexColor("#c1d3da")
PALE = colors.HexColor("#edf5f5")
WIDTH = A4[0] - 88
styles = {
    "title": ParagraphStyle("title", fontName="Bold", fontSize=26, leading=31, textColor=NAVY, spaceAfter=8),
    "sub": ParagraphStyle("sub", fontName="Sans", fontSize=11, leading=16, textColor=SLATE, spaceAfter=15),
    "tag": ParagraphStyle("tag", fontName="Bold", fontSize=9, leading=13, textColor=TEAL, spaceAfter=5),
    "head": ParagraphStyle("head", fontName="Bold", fontSize=14, leading=19, textColor=NAVY, spaceBefore=9, spaceAfter=6),
    "body": ParagraphStyle("body", fontName="Sans", fontSize=10.4, leading=15.4, textColor=NAVY, spaceAfter=7),
    "small": ParagraphStyle("small", fontName="Sans", fontSize=9, leading=13, textColor=SLATE),
    "eq": ParagraphStyle("eq", fontName="Mono", fontSize=10.2, leading=16, textColor=NAVY),
}
story = []


def add(text, style="body"):
    story.append(Paragraph(text, styles[style]))


def callout(title, text, formula=None):
    rows = [Paragraph(title, styles["tag"]), Paragraph(text, styles["body"])]
    if formula:
        rows.append(Paragraph(escape(formula), styles["eq"]))
    panel = Table([[rows]], colWidths=[WIDTH], style=TableStyle([
        ("BACKGROUND", (0, 0), (-1, -1), PALE),
        ("LINEBEFORE", (0, 0), (0, 0), 2.5, TEAL),
        ("LEFTPADDING", (0, 0), (-1, -1), 13),
        ("TOPPADDING", (0, 0), (-1, -1), 9),
        ("BOTTOMPADDING", (0, 0), (-1, -1), 8),
    ]))
    story.extend((panel, Spacer(1, 8)))


class AnswerLines(Flowable):
    def __init__(self, count):
        super().__init__()
        self.width = WIDTH
        self.height = 20 * count

    def draw(self):
        self.canv.setStrokeColor(LINE)
        self.canv.setLineWidth(.55)
        for y in range(5, int(self.height), 20):
            self.canv.line(0, y, self.width, y)


def write_lines(count=3):
    story.append(AnswerLines(count))


def page(number, title, lead):
    if number > 1:
        story.append(PageBreak())
    add(f"ÜBUNG {number:02d} / 04", "tag")
    add(title, "title")
    add(lead, "sub")


def task(num, name, filename):
    add(f"{num}  {name}", "head")
    add(escape(filename), "tag")


class ChainSketch(Flowable):
    def __init__(self):
        super().__init__()
        self.width = WIDTH
        self.height = 82

    def draw(self):
        c = self.canv
        c.setStrokeColor(LINE)
        c.setLineWidth(4)
        c.line(68, 42, 405, 42)
        for x, label, tip in ((70, "A", "Drehachse"), (242, "B", "Drehachse"), (405, "C", "Hubachse")):
            c.setFillColor(TEAL)
            c.circle(x, 42, 12, stroke=0, fill=1)
            c.setFont("Bold", 10)
            c.setFillColor(colors.white)
            c.drawCentredString(x, 38.5, label)
            c.setFillColor(SLATE)
            c.setFont("Sans", 9)
            c.drawCentredString(x, 18, tip)
        c.setFillColor(SLATE)
        c.setFont("Sans", 9)
        c.drawString(0, 68, "Draufsicht in CAD-Nullstellung · Anordnung schematisch")


page(1, "Kinematik aus STEP herleiten",
     "Hochschulübung · ca. 90 Minuten · Einzelarbeit mit anschließendem Vergleich im Team")
add("Name _________________________________   Datum _______________   Gruppe __________")
callout("LERNZIEL", "Du leitest Gelenke aus Geometrie ab, sagst Bewegungen voraus und prüfst "
        "deine Rechnung anhand der Transformationen und der Jacobi-Matrix im Importer.")
add("So arbeitest du mit dem Verständnis-Modus", "head")
add("1. Starte den Roboter-Import und öffne das jeweilige Modell aus <b>docs/lehre/modelle</b>. "
    "Falls das Modell schon eingerichtet ist, nutze <b>Einrichtung zurücksetzen …</b>.")
add("2. Aktiviere links unter dem Baugruppenbaum <b>Verständnis-Modus</b>. Wähle "
    "<b>Sockel festlegen</b>, markiere den Sockel im Baum und bestätige. Lege dann das Gelenk "
    "über <b>Gelenk hinzufügen</b> an und bestätige den bewegten Körper.")
add("3. Lies die türkis markierte Lagerstelle und ihre X/Y/Z-Maße ab. Setze bei Bedarf "
    "<b>Alle CAD-Maße</b>. Vergleiche die Messwerte mit deiner Rechnung. Trage den Punkt ein, "
    "wähle die Bewegungsart und die Richtung, etwa <b>Senkrecht nach oben (+Z)</b>. "
    "Klicke <b>Eingaben prüfen</b>, teste die Vorschau und übernimm das Gelenk mit den Übungsgrenzen.")
task("01", "Eine Drehachse", "01-Drehachse.stp")
add("Sockelplatte → Arm A. Die Sockelplatte ist 70 mm in X und 66 mm in Y breit. "
    "Ihre linke vordere Unterkante liegt bei X = −35, Y = −33, Z = 0. Die Bohrung liegt "
    "in der Plattenmitte. Der eingesteckte Zapfen beginnt 2 mm über der Unterkante.")
add("<b>Aufgabe.</b> Berechne den Punkt P an der unteren Zapfenmitte. Von oben gesehen "
    "soll die positive Drehung gegen den Uhrzeigersinn laufen. Leite u mit der Rechte-Hand-Regel ab. "
    "Sage voraus, wohin sich ein Punkt von Arm A auf der positiven X-Seite bei +30° bewegt. "
    "Teste mit ±30° und 5°/s.")
write_lines(3)

page(2, "Drehung, Hub und Verkettung", "Vergleiche, wie die Gelenkart die Matrix und die Bewegung bestimmt.")
task("02", "Ein Schubgelenk", "02-Linearschlitten.stp")
add("Fuehrungsblock → Schubwelle mit Fahne. Die Führung verläuft waagerecht parallel zu X. "
    "Die Achse liegt in der mittleren Y-Ebene bei Y = 0, 16 mm über dem Boden. "
    "Das linke Wellenende liegt 10 mm links der X = 0-Ebene.")
add("<b>Aufgabe.</b> Leite P und +u her. Nutze ±8 mm und 5 mm/s. Sage voraus, welche Einträge der "
    "4×4-Matrix sich zwischen q = 0 und q = +8 mm ändern. Prüfe mit <b>Kinematik live</b>.")
write_lines(3)
task("03", "Zwei Achsen in Reihe", "03-Zweigelenkarm.stp")
add("Sockelplatte → Arm A → Arm B. Die erste Achse entspricht Übung 01. Der zweite Zapfen "
    "beginnt 24 mm oberhalb des ersten und liegt in der Nullstellung 80 mm weiter in +X. "
    "Beide Achsen sind parallel. Verwende jeweils ±30° und 5°/s.")
add("<b>Aufgabe.</b> Leite P₂ und u₂ her. Berechne zuerst den Versatz P₂ − P₁. Für "
    "q₁ = +30° und q₂ = 0° berechne die Lage des Ursprungs von Arm B im XYZ-System der Baugruppe. "
    "Prüfe sie anhand des Produkts der beiden lokalen 4×4-Matrizen. "
    "Welche Teile bewegen sich, wenn du anschließend in einem eigenen Versuch nur q₂ änderst?")
callout("RECHENHINWEIS", "Bei q₂ = 0 bleibt der Versatz im Rahmen von Arm A konstant. "
        "Überführe ihn mit der Drehmatrix in die Sockelkoordinaten.",
        "p_B = p_A + R_z(q₁) · (P₂ − P₁)")
write_lines(5)

page(3, "Vom SCARA zur Jacobi-Matrix", "Leite die Wirkung jeder beweglichen Achse am Endkörper ab.")
task("04", "Drehung, Hub und starres Werkzeug", "04-SCARA-mit-Werkzeug.stp")
story.append(ChainSketch())
add("Sockelplatte → Arm A → Arm B → Hubwelle → Werkzeug. A und B entsprechen Übung 03. "
    "Die Hubachse C liegt in CAD-Nullstellung 52 mm weiter in +X als B. Sie verläuft "
    "parallel zur ersten Achse. Das untere Ende der Hubwelle liegt 9 mm höher als "
    "das untere Ende des zweiten Zapfens.")
add("<b>Aufgabe.</b> Leite P₃ und u₃ her und wähle die Gelenkart. Nutze ±8 mm und 5 mm/s "
    "für den Hub. Ordne das Werkzeug als <b>Starr</b> zu. Begründe die Entscheidung, "
    "bevor du <b>Eingaben prüfen</b> wählst. Prüfe, welche Teile beim Hub mitfahren.")
callout("GEOMETRISCHE JACOBI-MATRIX", "Wähle im Live-Fenster den Endkörper von Gelenk 3. "
        "Nutze die CAD-Nullstellung und +Z für alle Achsen. Sei p der Ursprung des Endkörpers, "
        "P der jeweilige Achspunkt und u die Einheitsrichtung. Die ersten drei Komponenten "
        "beschreiben die lineare und die letzten drei die Winkelgeschwindigkeit.",
        "Drehung: [u × (p − P); u]     Schub: [u; 0]")
add("<b>Rechnung.</b> Leite in der Nullstellung die Spalten für Gelenk 2 und 3 her. "
    "Die Eingabegeschwindigkeit beträgt für Drehung rad/s und für Schub mm/s. "
    "Vergleiche mit der Anzeige. Warum hat das starre Werkzeug keine zusätzliche Spalte?")
write_lines(6)

page(4, "Verzweigung und Modellkritik", "Beurteile, welche Gelenke den gewählten Endkörper überhaupt beeinflussen.")
task("05", "Zwei Arme auf einem Sockel", "05-Verzweigter-Doppelarm.stp")
add("Richte zuerst Sockelplatte → Arm A wie in Übung 01 ein. Wähle beim nächsten Gelenk "
    "über <b>Ausgangspunkt anklicken</b> erneut die Sockelplatte. Markiere im Baum die ganze "
    "<b>Arm B - Unterbaugruppe</b>. Die zweite Bohrung liegt 108 mm weiter in +X. Beide "
    "Zapfen beginnen auf gleicher Höhe und beide Achsen sind parallel.")
add("<b>Aufgabe.</b> Begründe den Gelenkbaum, leite die zweite Achse her und teste mit ±30° "
    "und 5°/s. Skizziere für beide Endkörper, welche Gelenknummer in der Jacobi-Matrix erscheint. "
    "Was passiert mit dem Markierklotz beim Drehen von Arm B?")
write_lines(4)
task("06", "Vertiefung · zwei plausible Achslinien", "06-Mehrdeutige-Achsauswahl.stp")
add("Die Prüfbrücke hat zwei parallele Zapfen in den Bohrungen von Übung 05. Die Geometrie "
    "liefert zwei Linien für den Vergleich. Die eingesteckten Zapfen blockieren gemeinsam "
    "eine Drehung um einen einzelnen Zapfen. Probiere nacheinander beide Linien als Entwurf.")
add("<b>Aufgabe.</b> Erkläre, weshalb ein geometrischer Treffer allein keine freie Drehung "
    "nachweist. Nenne eine zusätzliche mechanische Information, die du zur Entscheidung brauchst. "
    "Brich den Gelenkentwurf anschließend ab.")
write_lines(3)
callout("ABGABE", "Gib Achspunkte, Einheitsrichtungen, Gelenkarten und Vorhersagen für 01–05 ab. "
        "Lege die Rechnung zu Übung 04 und einen Screenshot von <b>Kinematik live</b> bei. "
        "Beschreibe eine Stelle, an der die Prüfung deine erste Annahme korrigiert hat. "
        "Übung 06 ist eine Vertiefung.")


def decorate(canvas, doc):
    w, h = A4
    canvas.setTitle("Arbeitsblatt Kinematik aus STEP")
    canvas.setAuthor("Roboter-Import · Lehrmaterial")
    canvas.setFillColor(NAVY)
    canvas.rect(0, h-33, w, 33, stroke=0, fill=1)
    canvas.setFillColor(colors.white)
    canvas.setFont("Bold", 8.5)
    canvas.drawString(44, h-21, "ROBOTER-IMPORT")
    canvas.setFont("Sans", 8.5)
    canvas.drawRightString(w-44, h-21, "KINEMATIK  /  HOCHSCHULLEHRE")
    canvas.setStrokeColor(LINE)
    canvas.line(44, 36, w-44, 36)
    canvas.setFillColor(SLATE)
    canvas.setFont("Sans", 8)
    canvas.drawString(44, 22, "Arbeitsblatt · Variante B")
    canvas.drawRightString(w-44, 22, f"{doc.page:02d} / 04")


if __name__ == "__main__":
    document = SimpleDocTemplate(str(HERE / "Arbeitsblatt-Kinematik.pdf"), pagesize=A4,
                                 leftMargin=44, rightMargin=44, topMargin=53, bottomMargin=48)
    document.build(story, onFirstPage=decorate, onLaterPages=decorate)
