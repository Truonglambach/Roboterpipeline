"""Generate the printable student worksheet for the Stäubli SCARA."""

from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import PageBreak, Paragraph, SimpleDocTemplate, Table, TableStyle


HERE = Path(__file__).resolve().parent
FONT_DIR = Path("/usr/share/fonts/truetype/dejavu")
MARGIN = 45
CONTENT_WIDTH = A4[0] - 2 * MARGIN - 12
INK = colors.HexColor("#183047")
ACCENT = colors.HexColor("#16645d")
MUTED = colors.HexColor("#415669")
RULE = colors.HexColor("#aabdc8")
TINT = colors.HexColor("#eaf3f2")


def build():
    for name in ("DejaVuSans", "DejaVuSans-Bold"):
        pdfmetrics.registerFont(TTFont(name, str(FONT_DIR / f"{name}.ttf")))
    pdfmetrics.registerFontFamily("DejaVuSans", normal="DejaVuSans", bold="DejaVuSans-Bold")
    styles = {}
    for name, font, size, leading, color, before, after in (
        ("label", "DejaVuSans-Bold", 9, 13, ACCENT, 0, 5),
        ("title", "DejaVuSans-Bold", 27, 31, INK, 0, 7),
        ("section", "DejaVuSans-Bold", 14, 19, INK, 13, 5),
        ("body", "DejaVuSans", 10.1, 15, INK, 0, 6),
        ("note", "DejaVuSans", 9, 13, MUTED, 7, 0),
        ("cell", "DejaVuSans", 9, 13, INK, 0, 0),
    ):
        styles[name] = ParagraphStyle(
            name, fontName=font, fontSize=size, leading=leading, textColor=color,
            spaceBefore=before, spaceAfter=after, keepWithNext=name in {"label", "section"},
        )

    story = []

    def add(text, style="body"):
        story.append(Paragraph(text, styles[style]))

    def table(headers, rows, widths):
        data = [[Paragraph(f"<b>{header}</b>", styles["cell"]) for header in headers]]
        data.extend([Paragraph(value, styles["cell"]) for value in row] for row in rows)
        story.append(Table(data, colWidths=widths, rowHeights=[25] + [28] * len(rows),
                           hAlign="LEFT", style=TableStyle([
                               ("BACKGROUND", (0, 0), (-1, 0), TINT),
                               ("GRID", (0, 0), (-1, -1), .45, RULE),
                               ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
                               ("LEFTPADDING", (0, 0), (-1, -1), 8),
                           ])))

    add("HOCHSCHULÜBUNG · ROBOTER-IMPORT", "label")
    add("SCARA einrichten", "title")
    add("Importiere das STEP-Modell und baue eine Kette aus festem Sockel und zwei beweglichen Gelenken auf. "
        "Lies die Achsdaten im 3D-Viewer ab und prüfe am Ende beide Bewegungen einzeln.")
    add("Name ___________________________________   Datum ____________________", "note")

    add("1   STEP öffnen und Sockel festlegen", "section")
    add("Starte den <b>Roboter-Import</b> und lade über <b>STEP öffnen …</b> die bereitgestellte "
        "Datei <b>Staeubli_Scara.stp</b>. Aktiviere links unten den <b>Verständnis-Modus</b>.")
    add("Klicke <b>Sockel festlegen</b>. Wähle im Modell das Teil, das bei jeder Armbewegung "
        "stehen bleiben soll. Bei verdeckten Teilen kannst du die Hauptbaugruppe im Baum aufklappen. "
        "Bestätige mit <b>Fertig</b>.")

    add("2   Erstes Gelenk am Sockel anlegen", "section")
    add("Klicke <b>Gelenk hinzufügen</b>. Prüfe, dass der Assistent <b>Sockel</b> als Ausgangskörper "
        "anzeigt. Wähle den ersten Arm an der Verbindungsstelle zum Sockel und klicke "
        "<b>Fertig</b>. Rechts öffnet sich <b>Gelenk bearbeiten</b>.")
    add("Suche die runde Lagerfläche, um deren Mitte sich der Arm drehen soll. Die türkise Linie "
        "zeigt die Achse. Bei mehreren Vorschlägen wähle über der Zeichnung die <b>Lagerstelle</b>, "
        "die zur Verbindung zwischen Sockel und Arm passt.")
    add("Setze <b>Alle CAD-Maße</b>. Lies X, Y und Z unter <b>Punkt auf der Achse</b> ab und "
        "notiere sie. Klicke bei Bedarf auf eine Maßlinie oder ihren Text. Die Ansicht zoomt "
        "auf die Bezugspunkte. Mit <b>Esc</b> kommst du zurück.")

    table(("Messwerte", "X (mm)", "Y (mm)", "Z (mm)"),
          [("Achspunkt Gelenk 1", "", "", "")], [180] + [(CONTENT_WIDTH - 180) / 3] * 3)

    add("3   Eingaben prüfen und Gelenk übernehmen", "section")
    add("Wähle rechts unter <b>Verbindung</b> die passende Gelenkart. Trage unter <b>Achsdaten</b> "
        "den abgelesenen Punkt ein und wähle die Richtung anhand der sichtbaren Achse. "
        "Klappe bei Bedarf <b>Achsdaten bearbeiten …</b> auf.")
    add("Ein positiver Winkel soll den Arm von oben gesehen gegen den Uhrzeigersinn drehen. "
        "Wähle den Drehsinn für beide Gelenke nach dieser Vorgabe. Klicke <b>Eingaben prüfen</b>.")
    add("Lege für diese Simulation einen <b>Gesamtdrehweg von 180°</b> fest. Die CAD-Nullstellung soll "
        "genau in der Mitte liegen. Leite Minimum und Maximum daraus ab, wähle ein positives "
        "Tempo in °/s und bestätige mit <b>Gelenk übernehmen</b>.")
    add("Gelenk 1 · Richtung _____________    Minimum ______ °    Maximum ______ °    Tempo ______ °/s",
        "note")

    story.append(PageBreak())
    add("SCARA EINRICHTEN", "label")
    add("Zweites Gelenk und Vorschau", "title")

    add("4   Zweites Gelenk am ersten Arm anlegen", "section")
    add("Klicke <b>Zur CAD-Nullstellung</b> und dann <b>Gelenk hinzufügen</b>. Prüfe im Assistenten, "
        "dass <b>Körper 1</b> der Ausgangskörper ist. Wähle den zweiten Arm an der Verbindung "
        "zum ersten und klicke <b>Fertig</b>.")
    add("Wähle die Lagerstelle, deren Markierung an dieser Verbindung liegt. Lies den neuen "
        "<b>Punkt auf der Achse</b> ab. Nutze <b>Alle CAD-Maße</b>, um auch kleine Werte für Y zu "
        "sehen. Übertrage den angezeigten Y-Wert einschließlich Nachkommastellen.")
    add("Klicke auf <b>Versatz Z</b>. Schau dir die beiden gelben Bezugspunkte an und notiere die "
        "angezeigte Höhendifferenz. Kontrolliere sie, indem du den Z-Wert von Gelenk 1 vom "
        "Z-Wert von Gelenk 2 abziehst.")
    table(("Messwerte", "X (mm)", "Y (mm)", "Z (mm)"),
          [("Achspunkt Gelenk 2", "", "", "")], [180] + [(CONTENT_WIDTH - 180) / 3] * 3)
    add("Versatz Z aus der Zeichnung _________ mm    Differenz meiner Z-Werte _________ mm", "note")

    add("5   Zweites Gelenk übernehmen", "section")
    add("Verlasse den Maßfokus mit <b>Esc</b>. Trage Achspunkt und Richtung ein und wähle die "
        "Gelenkart. Klicke <b>Eingaben prüfen</b>. Lege denselben Gesamtdrehweg wie für Gelenk 1 "
        "fest und wähle ein Tempo. "
        "Klicke <b>Gelenk übernehmen</b>.")
    add("Gelenk 2 · Richtung _____________    Minimum ______ °    Maximum ______ °    Tempo ______ °/s",
        "note")

    add("6   Beide Bewegungen einzeln testen", "section")
    add("Klicke in der Grafik zuerst auf das Schild <b>Gelenk 1</b>, danach auf <b>Gelenk 2</b>. "
        "Sage jeweils voraus, was sich bewegt. Ziehe dann den Regler unter <b>Gelenkvorschau</b> "
        "ein Stück nach links und rechts. Klicke vor dem Wechsel auf <b>Zur CAD-Nullstellung</b>.")
    table(("Test", "Meine Vorhersage", "Beobachtung"), [
        ("Nur Gelenk 1", "", ""), ("Nur Gelenk 2", "", ""),
    ], [113, (CONTENT_WIDTH - 113) / 2, (CONTENT_WIDTH - 113) / 2])
    add("Prüfe zum Schluss, ob der Sockel bei beiden Tests stehen bleibt und der Assistent "
        "zwei bestätigte Verbindungen anzeigt. Lass das Modell in der CAD-Nullstellung.", "note")

    def footer(canvas, doc):
        canvas.setStrokeColor(RULE)
        canvas.line(MARGIN, 43, A4[0] - MARGIN, 43)
        canvas.setFillColor(MUTED)
        canvas.setFont("DejaVuSans", 9)
        canvas.drawString(MARGIN, 28, "Stäubli SCARA · Arbeitsblatt")
        canvas.drawRightString(A4[0] - MARGIN, 28, str(doc.page))

    doc = SimpleDocTemplate(str(HERE / "Arbeitsblatt-SCARA.pdf"), pagesize=A4,
                            leftMargin=MARGIN, rightMargin=MARGIN, topMargin=46,
                            bottomMargin=57, title="SCARA einrichten – Arbeitsblatt",
                            author="Roboter-Import")
    doc.build(story, onFirstPage=footer, onLaterPages=footer)


if __name__ == "__main__":
    build()
