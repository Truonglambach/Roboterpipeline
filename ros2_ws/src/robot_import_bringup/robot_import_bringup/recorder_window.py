"""Reusable recorder timeline and file controls from the KR16 simulator."""
import json
import math
from pathlib import Path
import time
import tkinter as tk
from tkinter import filedialog, ttk

from .experiment_recording import Recording


class RecorderWindow:
    """Plot recorded positions and browse snapshots without executing them."""

    COLORS = ('#1674b8', '#db6a15', '#248348', '#a0449b', '#b63442', '#60656f')
    GRAPH_LABEL = ('A1–A6: durchgezogen = gemeldet, gestrichelt = nominale Sollbahn '
                   '(linear zwischen Planpunkten), Winkel in Grad.')
    ALLOW_AUTO = True

    def __init__(self, recorder):
        self.recorder = recorder
        self.window = tk.Toplevel(recorder.root)
        self.window.title('Versuchsrekorder · Verlauf ansehen')
        self.window.geometry('1080x780')
        self.window.minsize(850, 650)
        body = ttk.Frame(self.window, padding=12)
        body.pack(fill='both', expand=True)
        ttk.Label(body, text='Versuchsrekorder', font=('DejaVu Sans', 18, 'bold')).pack(anchor='w')
        ttk.Label(body, text='Zeitleiste und Wiedergabe zeigen gespeicherte Daten. '
                  'Die separate 3D-Ansicht folgt dem Zeitschieber; '
                  'Live-Roboter bleibt unverändert.',
                  wraplength=1000).pack(anchor='w')
        buttons = ttk.Frame(body)
        buttons.pack(fill='x', pady=8)
        for label, command in [('Aufnahme starten', self.start),
                               ('Aufnahme stoppen', recorder.stop),
                               ('Laden …', self.load), ('Speichern …', self.save),
                               ('CSV …', self.csv), ('Wiedergabe / Pause', self.play)]:
            ttk.Button(buttons, text=label, command=command).pack(side='left', padx=(0, 5))
        ttk.Button(body, text='3D-Wiedergabe in separatem RViz öffnen',
                   command=recorder.show_replay).pack(anchor='w', pady=(0, 4))
        self.automatic = tk.BooleanVar(value=recorder.auto)
        if self.ALLOW_AUTO:
            ttk.Checkbutton(body, text='Automatisch bei Ausführung aufnehmen',
                            variable=self.automatic, command=self.set_auto).pack(anchor='w')
        self.follow = tk.BooleanVar(value=True)
        ttk.Checkbutton(body, text='Letztem Messwert folgen',
                        variable=self.follow).pack(anchor='w')
        self.message = tk.StringVar()
        ttk.Label(body, textvariable=self.message, wraplength=1000).pack(anchor='w', pady=5)
        ttk.Label(body, text=self.GRAPH_LABEL).pack(anchor='w')
        self.canvas = tk.Canvas(body, height=245, background='#f4f7fa', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True, pady=7)
        self.scale = ttk.Scale(body, from_=0, to=1, command=self.seek)
        self.scale.pack(fill='x')
        self.details = tk.StringVar(value='Noch keine Aufzeichnung.')
        ttk.Label(body, textvariable=self.details, wraplength=1000).pack(anchor='w', pady=8)
        event_frame = ttk.Frame(body)
        event_frame.pack(fill='both', expand=True)
        self.events = ttk.Treeview(event_frame, columns=('time', 'kind', 'text'),
                                   show='headings', height=6)
        for column, title, width in [
            ('time', 'Zeit (s)', 80), ('kind', 'Ereignis', 110), ('text', 'Inhalt', 750),
        ]:
            self.events.heading(column, text=title)
            self.events.column(column, width=width, stretch=column == 'text')
        scroll = ttk.Scrollbar(event_frame, orient='vertical', command=self.events.yview)
        self.events.configure(yscrollcommand=scroll.set)
        self.events.pack(side='left', fill='both', expand=True)
        scroll.pack(side='right', fill='y')
        self.events.bind('<<TreeviewSelect>>', self.select_event)
        self.event_details = tk.Text(body, height=4, wrap='word', state='disabled',
                                     font=('DejaVu Sans Mono', 9))
        self.event_details.pack(fill='x', pady=(5, 0))
        self.playing = False
        self.last_tick = time.monotonic()
        self.last_draw = -math.inf
        self.updating = False
        self._event_key = None

    def set_auto(self):
        self.recorder.auto = self.automatic.get()

    def start(self):
        self.playing = False
        self.recorder.start()

    def seek(self, value):
        if not self.updating:
            self.follow.set(False)
            self.draw(float(value))

    def select_event(self, _event):
        selection = self.events.selection()
        if selection:
            event = self.recorder.recording.events[int(selection[0])]
            elapsed = event['t']
            self.scale.set(elapsed)
            self.seek(elapsed)
            content = json.dumps(event, ensure_ascii=False, indent=2)
            self.event_details.configure(state='normal')
            self.event_details.delete('1.0', 'end')
            self.event_details.insert('1.0', content[:32000]
                                      + ('\n… Weitere Daten in der JSON-Datei.'
                                         if len(content) > 32000 else ''))
            self.event_details.configure(state='disabled')

    def play(self):
        if self.recorder.recording.active:
            self.recorder.notice = 'Wiedergabe nach Ende der Aufnahme starten.'
            return
        self.recorder.show_replay()
        self.follow.set(False)
        if self.scale.get() >= self.recorder.recording.duration:
            self.scale.set(0)
        self.playing = not self.playing

    def file_operation(self, operation):
        if self.recorder.recording.active:
            self.recorder.notice = 'Aufnahme zuerst stoppen.'
            return
        try:
            operation()
        except (OSError, ValueError, TypeError) as error:
            self.recorder.notice = 'Dateifehler: '+str(error)

    def load(self):
        def operation():
            path = filedialog.askopenfilename(parent=self.window,
                                              filetypes=[('Versuch', '*.json')])
            if path:
                recording = Recording.load(path)
                if self.recorder.recording.frames and self.recorder.saved_path is None:
                    self.recorder.persist()
                    if self.recorder.saved_path is None:
                        return
                self.recorder.recording = recording
                self.recorder.saved_path = Path(path)
                self.recorder.automatic_run = False
                self.playing = False
                self.follow.set(False)
                self.scale.set(0)
                self.recorder.notice = 'Geladen: '+path
                self.draw(0)
        self.file_operation(operation)

    def save(self):
        def operation():
            path = filedialog.asksaveasfilename(
                parent=self.window, defaultextension='.json', filetypes=[('Versuch', '*.json')])
            if path:
                self.recorder.recording.save(path)
                self.recorder.saved_path = Path(path)
                self.recorder.notice = 'Gespeichert: '+path
        self.file_operation(operation)

    def csv(self):
        def operation():
            path = filedialog.asksaveasfilename(
                parent=self.window, defaultextension='.csv', filetypes=[('Achsdaten', '*.csv')])
            if path:
                self.recorder.recording.export_csv(path)
                self.recorder.notice = 'CSV exportiert: '+path
        self.file_operation(operation)

    def tick(self, now):
        record = self.recorder.recording
        self.message.set(('● Aufnahme · ' if record.active else '') + self.recorder.notice
                         + f' · {len(record.frames)} Messwerte / {len(record.events)} Ereignisse'
                         + (' · Unvollständige Aufnahme' if record.frames
                            and not record.active and not record.complete else '')
                         + (f' · Begrenzung: {record.dropped_frames} Messwerte / '
                            f'{record.dropped_events} Ereignisse ausgelassen'
                            if record.dropped_frames or record.dropped_events else ''))
        self.updating = True
        self.scale.configure(to=max(0.001, record.duration))
        if self.follow.get():
            self.scale.set(record.duration)
        elif self.playing:
            self.scale.set(min(record.duration, self.scale.get()+now-self.last_tick))
            if self.scale.get() >= record.duration:
                self.playing = False
        self.updating = False
        self.last_tick = now
        if now-self.last_draw >= 0.2:
            self.draw(self.scale.get())
            self.last_draw = now
        key = (id(record), len(record.events))
        if key != self._event_key:
            children = self.events.get_children()
            if children:
                self.events.delete(*children)
            for i, event in enumerate(record.events):
                content = json.dumps(event['payload'], ensure_ascii=False)
                self.events.insert('', 'end', iid=str(i), values=(
                    f"{event['t']:.3f}", event['kind'], content[:400]))
            self._event_key = key

    def draw(self, elapsed):
        raise NotImplementedError
