"""Operate imported robots with the same plan, review and execute flow as KR16."""
import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import signal
import time
import tkinter as tk
from tkinter import ttk

from .operator_style import configure_operator_style
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (Constraints, DisplayRobotState, JointConstraint, MoveItErrorCodes,
                             ObjectColor, RobotState)
from moveit_msgs.srv import GetStateValidity
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, String

from .recorder import ImportedRecorder
from .runtime import load_configuration, ServiceProbe


@dataclass
class Axis:
    name: str
    label: str
    unit: str
    factor: float
    lower: float
    upper: float
    entry: tk.StringVar
    slider: tk.DoubleVar


def seconds(point):
    return point.time_from_start.sec + point.time_from_start.nanosec / 1e9


def closest_equivalent_angle(target, current, lower, upper):
    """Choose the closest full-turn equivalent inside the actual joint limits."""
    low_turn = math.ceil((lower - target - 1e-10) / math.tau)
    high_turn = math.floor((upper - target + 1e-10) / math.tau)
    nearest_turn = round((current - target) / math.tau)
    turns = min(high_turn, max(low_turn, nearest_turn))
    return max(lower, min(upper, target + turns * math.tau))


class Axes:

    def __init__(self, root, node, config, model_name, recorder):
        self.root, self.node, self.recorder = root, node, recorder
        self.axes = {}
        self.actual = {}
        self.actual_received = -math.inf
        self.goal = self.trajectory = None
        self.operation = None
        self.validity_checks = None
        self.fallback_used = False
        self.cancel_requested = self.closing = False
        self.operation_deadline = math.inf
        self.highlight = None
        self.table_order = []
        self.feedback_seen = False
        self.preview_at = math.inf
        self.preview_links = [ObjectColor(id=link.get('name'),
                                          color=ColorRGBA(r=1., g=.54, b=.16, a=.45))
                              for link in config['robot'].findall('link')]
        self.preview = node.create_publisher(DisplayRobotState, '/kurs/goal_preview', 2)
        self.stop_execution = node.create_publisher(String, '/trajectory_execution_event', 10)
        self.validity = node.create_client(GetStateValidity, '/check_state_validity')
        self.planner = ActionClient(node, MoveGroup, '/move_action')
        self.executor = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
        self.subscription = node.create_subscription(
            JointState, '/joint_states', self.on_state, qos_profile_sensor_data)
        root.title(f'{model_name} · Zielplanung und Wegpunkte')
        root.geometry('1180x850')
        root.minsize(910, 630)
        configure_operator_style(root)
        body = ttk.Frame(root, padding=12)
        body.pack(fill='both', expand=True)
        ttk.Label(body, text=f'{model_name} · Gelenkziel planen',
                  font=('DejaVu Sans', 18, 'bold')).pack(anchor='w')
        ttk.Label(body, text='Offline-Demo · Ausführung am virtuellen Regler').pack(
            anchor='w', pady=(3, 6))
        header = ttk.Frame(body)
        header.pack(fill='x', pady=(0, 4))
        ttk.Label(header, text='Zielplanung und Wegpunkte').pack(side='left')
        ttk.Button(header, text='Versuchsrekorder …', command=recorder.show).pack(side='right')

        target = ttk.LabelFrame(body, text='Gelenkziel relativ zur CAD-Nullstellung', padding=8)
        target.pack(fill='x')
        moving = [joint for joint in config['robot'].findall(
            'joint') if joint.get('type') != 'fixed']
        manifest = Path(config['model_dir']) / 'model.json'
        metadata = json.loads(manifest.read_text(encoding='utf-8'))
        self.body_labels = metadata['bodies']
        self.parents = {joint.find('child').get('link'): joint.find('parent').get('link')
                        for joint in config['robot'].findall('joint')}
        for index, joint in enumerate(moving, 1):
            self.add_axis(target, joint, index, self.body_labels)
        unit_help = 'Drehung in Grad · Hub in Millimetern · Dezimalkomma oder Dezimalpunkt'
        ttk.Label(target, text=unit_help).grid(
            row=4 * ((len(moving) + 5) // 6), column=0, columnspan=6, sticky='w', padx=5)
        sync = ttk.Frame(body)
        sync.pack(fill='x', pady=(6, 0))
        self.current_button = ttk.Button(
            sync,
            text='Aktuelle Achsen übernehmen',
            command=self.copy_actual)
        self.current_button.pack(side='left')
        self.live = tk.StringVar(root, 'Warte auf virtuelle Achsdaten …')
        ttk.Label(sync, textvariable=self.live, wraplength=950).pack(side='left', padx=8)

        scaling = ttk.LabelFrame(body, text='Geschwindigkeit und Beschleunigung', padding=8)
        scaling.pack(fill='x', pady=(8, 0))
        self.scaling = []
        for i, label in enumerate(('Velocity scaling', 'Acceleration scaling')):
            value = tk.DoubleVar(root, 20)
            display = tk.StringVar(root, '20 % · Min 1 / Max 100 %')
            self.scaling.append(value)
            ttk.Label(scaling, text=label).grid(row=0, column=2 * i, sticky='w')
            ttk.Label(scaling, textvariable=display).grid(row=0, column=2 * i + 1, sticky='e')
            ttk.Scale(scaling, from_=1, to=100, variable=value,
                      command=lambda n, d=display: self.change_scale(d, n)).grid(
                          row=1, column=2 * i, columnspan=2, sticky='ew', padx=(0, 12))
            scaling.columnconfigure(2 * i, weight=1)

        buttons = ttk.Frame(body)
        buttons.pack(fill='x', pady=6)
        self.plan_button = ttk.Button(buttons, text='1  Planen', command=self.plan)
        self.execute_button = ttk.Button(
            buttons, text='2  Virtuell ausführen', command=self.execute)
        self.cancel_button = ttk.Button(buttons, text='Abbrechen', command=self.cancel)
        self.reset_button = ttk.Button(
            buttons,
            text='Simulation zurücksetzen',
            command=self.reset_zero)
        for button in (self.plan_button, self.execute_button,
                       self.cancel_button, self.reset_button):
            button.pack(side='left', padx=(0, 8))
        self.allow_equivalent = tk.BooleanVar(root, True)
        if any(axis.unit == '°' and axis.upper - axis.lower >= 360
               for axis in self.axes.values()):
            ttk.Checkbutton(body, text='Anderen Drehweg zur gleichen Endpose zulassen',
                            variable=self.allow_equivalent, command=self.invalidate
                            ).pack(anchor='w')
        self.path_note = tk.StringVar(root)
        ttk.Label(body, textvariable=self.path_note, wraplength=980).pack(anchor='w')
        self.status = tk.StringVar(root, 'Warte auf aktuelle Rückmeldung und MoveIt …')
        ttk.Label(body, textvariable=self.status, wraplength=980).pack(anchor='w', pady=(0, 8))
        self.summary = tk.StringVar(root, 'Noch kein Bewegungsweg berechnet.')
        ttk.Label(
            body,
            textvariable=self.summary,
            font=(
                'DejaVu Sans',
                11,
                'bold')).pack(
            anchor='w')
        footer = ttk.Frame(body)
        footer.pack(side='bottom', fill='x', pady=(4, 0))
        table_frame = ttk.Frame(body)
        table_frame.pack(fill='both', expand=True)
        columns = ['n', 'time', *self.axes]
        self.table = ttk.Treeview(table_frame, columns=columns, show='headings', height=10)
        labels = ['Punkt', 'Zeit (s)'] + [
            f'{axis.label} ({axis.unit})' for axis in self.axes.values()]
        for column, label in zip(columns, labels):
            self.table.heading(column, text=label)
            self.table.column(column, width=65 if column == 'n' else 100, anchor='e')
        self.table.tag_configure('current', background='#bcebd5')
        scroll_y = ttk.Scrollbar(table_frame, orient='vertical', command=self.table.yview)
        scroll_x = ttk.Scrollbar(table_frame, orient='horizontal', command=self.table.xview)
        self.table.configure(yscrollcommand=scroll_y.set, xscrollcommand=scroll_x.set)
        self.table.grid(row=0, column=0, sticky='nsew')
        scroll_y.grid(row=0, column=1, sticky='ns')
        scroll_x.grid(row=1, column=0, sticky='ew')
        table_frame.columnconfigure(0, weight=1)
        table_frame.rowconfigure(0, weight=1)
        self.table.bind('<<TreeviewSelect>>', self.show_waypoint)
        self.detail = tk.StringVar(
            root, 'Wegpunkt anklicken, um Tempo und Beschleunigung zu sehen.')
        ttk.Label(footer, textvariable=self.detail, wraplength=980).pack(anchor='w')
        self.progress = tk.StringVar(
            root, 'Grün markiert den nächstgelegenen Wegpunkt während der Ausführung.')
        ttk.Label(footer, textvariable=self.progress, wraplength=980).pack(anchor='w')
        self.pause_edits = False
        self.show_target = tk.BooleanVar(root, True)
        ttk.Checkbutton(sync, text='Ziel in RViz zeigen', variable=self.show_target,
                        command=self.schedule_preview).pack(side='right')
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.refresh_buttons()

    def add_axis(self, target, joint, index, body_labels):
        name = joint.get('name')
        limit = joint.find('limit')
        factor, unit = (1000, 'mm') if joint.get('type') == 'prismatic' else (180 / math.pi, '°')
        axis = Axis(name, f'A{index}', unit, factor, float(limit.get('lower')) * factor,
                    float(limit.get('upper')) * factor, tk.StringVar(self.root, '0'),
                    tk.DoubleVar(self.root, 0))
        self.axes[name] = axis
        row, column = divmod(index - 1, 6)
        row *= 4
        child = joint.find('child').get('link')
        label = body_labels.get(child, child)
        ttk.Label(target, text=f'{axis.label} · {label[:24]} ({unit})').grid(
            row=row, column=column, sticky='w', padx=5)
        ttk.Scale(target, variable=axis.slider, from_=axis.lower, to=axis.upper,
                  command=lambda value: axis.entry.set(f'{float(value):.8g}')).grid(
                      row=row + 1, column=column, sticky='ew', padx=5, pady=(5, 0))
        ttk.Label(target, text=f'Min {axis.lower:.3g} / Max {axis.upper:.3g} {unit}',
                  font=('DejaVu Sans', 8)).grid(row=row + 2, column=column, sticky='w', padx=5)
        ttk.Entry(target, textvariable=axis.entry, width=12).grid(
            row=row + 3, column=column, sticky='ew', padx=5, pady=5)
        axis.entry.trace_add('write', self.invalidate)
        axis.entry.trace_add('write', lambda *_: self.schedule_preview())
        target.columnconfigure(column, weight=1)

    def change_scale(self, display, value):
        display.set(f'{round(float(value))} % · Min 1 / Max 100 %')
        self.invalidate()

    def on_state(self, message):
        sample = {name: value for name, value in zip(message.name, message.position)
                  if name in self.axes and math.isfinite(value)}
        if set(sample) == set(self.axes):
            self.actual = sample
            self.actual_received = time.monotonic()

    def fresh(self):
        return time.monotonic() - self.actual_received <= 1

    def copy_actual(self):
        if self.fresh():
            self.set_target(self.actual)

    def set_target(self, positions):
        self.pause_edits = True
        try:
            for name, position in positions.items():
                axis = self.axes[name]
                value = position * axis.factor
                axis.entry.set(f'{value:.8g}')
                axis.slider.set(value)
        finally:
            self.pause_edits = False
        self.invalidate()
        self.schedule_preview()

    def schedule_preview(self):
        self.preview_at = time.monotonic() + .10

    def publish_preview(self):
        try:
            target = self.target()
        except ValueError:
            target = {}
        if self.show_target.get() and self.fresh() and target and any(
                abs(self.actual[name] - value) > 1e-5 for name, value in target.items()):
            state = RobotState(
                joint_state=JointState(
                    name=list(target),
                    position=list(
                        target.values())))
            self.preview.publish(
                DisplayRobotState(
                    state=state,
                    highlight_links=self.preview_links))
        elif self.fresh():
            state = RobotState(joint_state=JointState(name=list(self.actual),
                                                      position=list(self.actual.values())))
            self.preview.publish(DisplayRobotState(state=state, hide=True))

    def invalidate(self, *_):
        if getattr(self, 'pause_edits', True):
            return
        if not self.operation:
            had_plan = self.trajectory is not None
            self.clear_plan()
            if had_plan:
                self.status.set('Ziel oder Skalierung geändert. Bitte neu planen.')
            self.refresh_buttons()
        elif self.operation in ('plan', 'reset-plan'):
            self.changed_while_planning = True

    def clear_plan(self):
        self.trajectory = None
        self.highlight = None
        self.path_note.set('')
        self.table.delete(*self.table.get_children())
        self.summary.set('Noch kein Bewegungsweg berechnet.')
        self.detail.set('Wegpunkt anklicken, um Tempo und Beschleunigung zu sehen.')
        self.progress.set('Grün markiert den nächstgelegenen Wegpunkt während der Ausführung.')

    def target(self):
        result = {}
        for axis in self.axes.values():
            try:
                value = float(axis.entry.get().replace(',', '.'))
                if not math.isfinite(value) or not axis.lower - 1e-8 <= value <= axis.upper + 1e-8:
                    raise ValueError
            except ValueError:
                raise ValueError(f'{axis.label}: Wert zwischen {axis.lower:.4g} und '
                                 f'{axis.upper:.4g} {axis.unit} eingeben.') from None
            result[axis.name] = min(axis.upper, max(axis.lower, value)) / axis.factor
        return result

    def plan(self, reset=False):
        if self.operation or not (self.fresh() and self.planner.server_is_ready()):
            self.status.set('MoveIt oder die Gelenkrückmeldung ist noch nicht bereit.')
            return
        self.clear_plan()
        try:
            target = self.target()
        except ValueError as error:
            self.status.set(str(error))
            return
        self.changed_while_planning = False
        self.operation = 'reset-plan' if reset else 'plan'
        self.fallback_used = False
        self.check_plan_target(target)

    def check_plan_target(self, target):
        self.operation_deadline = time.monotonic() + 8
        self.planned_target = target
        self.validity_checks = iter((
            ('Ausgangsstellung', dict(self.actual)),
            ('Zielstellung', target),
        ))
        self.next_validity_check()
        self.refresh_buttons()

    def next_validity_check(self):
        check = next(self.validity_checks, None)
        if check is None:
            self.validity_checks = self.validity_probe = None
            self.send_plan()
            return
        self.validity_label, positions = check
        joints = JointState(name=list(positions), position=list(positions.values()))
        state = RobotState(joint_state=joints, is_diff=True)
        request = GetStateValidity.Request(robot_state=state, group_name='robot')
        self.validity_probe = ServiceProbe(self.validity, request)
        self.status.set(f'MoveIt prüft die {self.validity_label} …')

    def poll_validity(self):
        if self.changed_while_planning:
            self.finish_operation('Ziel oder Skalierung geändert. Bitte neu planen.')
            return
        if time.monotonic() >= self.operation_deadline:
            self.finish_operation(
                'MoveIt hat die Kollisionsprüfung nicht rechtzeitig beantwortet. '
                'Bitte neu planen.')
            return
        result = self.validity_probe.poll()
        if result is None:
            return
        if result.valid:
            self.next_validity_check()
            return
        pairs = sorted({tuple(sorted((contact.contact_body_1, contact.contact_body_2)))
                        for contact in result.contacts})
        labels = [
            f'{self.body_labels.get(a, a)} ↔ {self.body_labels.get(b, b)}' for a, b in pairs[:4]]
        message = f'{self.validity_label} kollidiert'
        if labels:
            message += ' · ' + ', '.join(labels)
            if len(pairs) > 4:
                message += f' und {len(pairs) - 4} weitere'
            if any(a == 'base' and self.parents.get(b) not in (None, 'base') for a, b in pairs):
                message += '. Teilezuordnung von Sockel, Flansch und Werkzeug im Importer prüfen.'
        self.finish_operation(message + ('' if message.endswith('.') else '.'))

    def send_plan(self):
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = 'robot'
        request.start_state.is_diff = True
        request.allowed_planning_time = 3.
        request.num_planning_attempts = 2
        request.max_velocity_scaling_factor, request.max_acceleration_scaling_factor = (
            max(1, min(100, round(value.get()))) / 100 for value in self.scaling)
        joints = [JointConstraint(joint_name=name, position=value, tolerance_above=1e-5,
                                  tolerance_below=1e-5, weight=1.)
                  for name, value in self.planned_target.items()]
        request.goal_constraints = [Constraints(joint_constraints=joints)]
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        if self.fallback_used:
            self.status.set('MoveIt prüft einen alternativen Drehweg zur gleichen Endpose …')
        else:
            self.status.set('MoveIt berechnet einen kollisionsgeprüften Bewegungsweg …')
        self.send_goal(self.planner, goal, self.operation, 15)

    def try_equivalent_plan(self):
        if (self.operation != 'plan' or self.fallback_used or self.changed_while_planning
                or not self.allow_equivalent.get() or not self.fresh()):
            return False
        equivalent = dict(self.planned_target)
        changes = []
        for name, value in self.planned_target.items():
            axis = self.axes[name]
            if axis.unit != '°':
                continue
            candidate = closest_equivalent_angle(
                value, self.actual[name], axis.lower / axis.factor, axis.upper / axis.factor)
            if not math.isclose(candidate, value, abs_tol=1e-8):
                equivalent[name] = candidate
                changes.append(f'{axis.label}: {value * axis.factor:.3g}° → '
                               f'{candidate * axis.factor:.3g}°')
        if not changes:
            return False
        self.fallback_used = True
        self.goal = None
        self.path_note.set('Alternative für dieselbe Endpose · ' + ' | '.join(changes))
        self.check_plan_target(equivalent)
        return True

    def start_matches(self):
        if not self.trajectory or not self.fresh():
            return False
        series = self.trajectory.joint_trajectory
        for name, position in zip(series.joint_names, series.points[0].positions):
            axis = self.axes[name]
            tolerance = .0002 if axis.unit == 'mm' else .005
            if abs(self.actual[name] - position) > tolerance:
                return False
        return True

    def execute(self):
        if self.operation or not self.executor.server_is_ready():
            self.status.set('Die virtuelle Ausführung ist noch nicht bereit.')
            return
        if not self.start_matches():
            self.clear_plan()
            self.status.set(
                'Die aktuellen Achsen weichen von der geplanten Startstellung ab. '
                'Bitte neu planen.')
            return
        points = self.trajectory.joint_trajectory.points
        self.status.set('Der virtuelle Regler führt den geprüften Plan aus …')
        if self.recorder.auto:
            self.recorder.start(automatic=True)
        self.send_goal(self.executor, ExecuteTrajectory.Goal(trajectory=self.trajectory),
                       'execute', max(15, 2 * seconds(points[-1]) + 8))

    def reset_zero(self):
        if self.operation:
            return
        self.set_target(dict.fromkeys(self.axes, 0.))
        if self.fresh() and all(abs(value) < 1e-5 for value in self.actual.values()):
            self.status.set('Die Achsen stehen bereits in der CAD-Nullstellung.')
            return
        self.plan(reset=True)

    def send_goal(self, client, goal, operation, limit):
        self.operation = operation
        self.operation_deadline = time.monotonic() + limit
        self.cancel_requested = False
        try:
            client.send_goal_async(goal).add_done_callback(self.accepted)
        except Exception as error:
            self.finish_operation(f'MoveIt-Aufruf fehlgeschlagen: {error}')
        self.refresh_buttons()

    def accepted(self, future):
        try:
            self.goal = future.result()
            if not self.goal.accepted:
                self.finish_operation('MoveIt hat den Auftrag abgelehnt.')
                return
            if self.cancel_requested:
                self.goal.cancel_goal_async()
            self.goal.get_result_async().add_done_callback(self.finished)
        except Exception as error:
            self.finish_operation(f'MoveIt-Aufruf fehlgeschlagen: {error}')

    def finished(self, future):
        try:
            result = future.result().result
            code = result.error_code.val
            operation = self.operation
            cancelled = self.cancel_requested
            retry_codes = (MoveItErrorCodes.FAILURE, MoveItErrorCodes.PLANNING_FAILED,
                           MoveItErrorCodes.TIMED_OUT)
            if not cancelled and code in retry_codes and self.try_equivalent_plan():
                return
            if cancelled or code != MoveItErrorCodes.SUCCESS:
                self.clear_plan()
                labels = {
                    MoveItErrorCodes.START_STATE_IN_COLLISION: 'Die Ausgangsstellung kollidiert.',
                    MoveItErrorCodes.GOAL_IN_COLLISION: 'Die Zielstellung kollidiert.',
                    MoveItErrorCodes.PREEMPTED: 'Auftrag abgebrochen.',
                }
                detail = result.error_code.message.strip()
                if operation in ('plan', 'reset-plan') and code in retry_codes:
                    fallback = ('MoveIt fand in der Suchzeit keinen kollisionsfreien Weg. '
                                'Ausgangs- und Zielstellung wurden geprüft.')
                else:
                    fallback = f'MoveIt konnte den Auftrag nicht abschließen (Code {code}).'
                if detail:
                    fallback += ' ' + detail
                self.finish_operation(
                    'Auftrag beendet.' if cancelled else labels.get(
                        code, fallback))
            elif operation == 'execute':
                self.finish_operation('Virtuelle Ausführung abgeschlossen.')
            elif self.changed_while_planning:
                self.finish_operation('Ziel oder Skalierung geändert. Bitte neu planen.')
            else:
                self.show_plan(result.planned_trajectory)
                message = 'Plan bereit. Wegpunkte prüfen und virtuell ausführen.'
                if self.fallback_used:
                    message = 'Alternativer Plan bereit. Wegpunkte prüfen und virtuell ausführen.'
                self.finish_operation(message)
                if operation == 'reset-plan':
                    self.execute()
        except Exception as error:
            self.clear_plan()
            self.finish_operation(f'MoveIt-Ergebnis konnte nicht verarbeitet werden: {error}')

    def finish_operation(self, message):
        if self.operation == 'execute':
            self.recorder.finish_automatic()
            self.schedule_preview()
        if self.validity_checks is not None:
            pending = self.validity_probe.pending
            if pending is not None and not pending.done():
                self.validity.remove_pending_request(pending)
                pending.cancel()
            self.validity_checks = self.validity_probe = None
        self.operation = self.goal = None
        self.cancel_requested = False
        self.operation_deadline = math.inf
        self.status.set(message)
        self.refresh_buttons()

    def cancel(self):
        if self.validity_checks is not None:
            self.finish_operation('Auftrag beendet.')
        elif self.operation and not self.cancel_requested:
            self.cancel_requested = True
            if self.goal:
                self.goal.cancel_goal_async()
            if self.operation == 'execute':
                self.stop_execution.publish(String(data='stop'))
                self.next_stop = time.monotonic() + .4
            self.status.set('Abbruch angefordert · warte auf Bestätigung …')
            self.refresh_buttons()

    def show_plan(self, trajectory):
        series = trajectory.joint_trajectory
        if not series.points or set(series.joint_names) != set(self.axes):
            raise ValueError('MoveIt hat keinen vollständigen Gelenkplan geliefert.')
        self.trajectory = trajectory
        self.table_order = [series.joint_names.index(name) for name in self.axes]
        for row, point in enumerate(series.points):
            values = [f'{point.positions[i] * axis.factor:.2f}'
                      for axis, i in zip(self.axes.values(), self.table_order)]
            self.table.insert('', 'end', iid=str(row), values=(
                row + 1, f'{seconds(point):.3f}', *values))
        self.summary.set(
            f'{len(series.points)} Wegpunkte · geplante Dauer {seconds(series.points[-1]):.2f} s')
        self.table.selection_set('0')
        self.show_waypoint()

    def show_waypoint(self, _event=None):
        selection = self.table.selection()
        if not self.trajectory or not selection:
            return
        i = int(selection[0])
        point = self.trajectory.joint_trajectory.points[i]
        description = []
        for axis, column in zip(self.axes.values(), self.table_order):
            velocity = (f'{point.velocities[column] * axis.factor:.2f} {axis.unit}/s'
                        if column < len(point.velocities) else '—')
            acceleration = (f'{point.accelerations[column] * axis.factor:.2f} {axis.unit}/s²'
                            if column < len(point.accelerations) else '—')
            description.append(f'{axis.label}: {velocity}, {acceleration}')
        self.detail.set(
            f'Punkt {
                i +
                1} · Tempo und Beschleunigung · ' +
            '   |   '.join(description))

    def follow(self):
        if not self.trajectory or self.operation != 'execute' or not self.fresh():
            return
        points = self.trajectory.joint_trajectory.points
        index = min(range(len(points)), key=lambda row: sum(
            ((points[row].positions[i] * axis.factor - self.actual[name] * axis.factor) /
             (axis.upper - axis.lower))**2
            for (name, axis), i in zip(self.axes.items(), self.table_order)))
        if index != self.highlight:
            if self.highlight is not None:
                self.table.item(str(self.highlight), tags=())
            self.highlight = index
            self.table.item(str(index), tags=('current',))
            self.table.see(str(index))
            self.progress.set(
                f'Nächstgelegener Wegpunkt anhand der Istwerte: {index + 1} / {len(points)}')

    def refresh_buttons(self):
        idle = not self.operation and not self.closing
        can_plan = (idle and self.fresh() and self.planner.server_is_ready()
                    and self.validity.service_is_ready())
        self.plan_button.configure(state='normal' if can_plan else 'disabled')
        self.reset_button.configure(
            state='normal' if can_plan and self.executor.server_is_ready() else 'disabled')
        self.execute_button.configure(state='normal' if idle and self.executor.server_is_ready()
                                      and self.start_matches() else 'disabled')
        self.current_button.configure(state='normal' if idle and self.fresh() else 'disabled')
        self.cancel_button.configure(
            state='normal' if self.operation and not self.cancel_requested else 'disabled')

    def update(self):
        for _ in range(12):
            rclpy.spin_once(self.node, timeout_sec=0)
        if self.validity_checks is not None:
            try:
                self.poll_validity()
            except Exception as error:
                self.finish_operation(f'Kollisionsprüfung fehlgeschlagen: {error}')
        elif self.operation and time.monotonic() >= self.operation_deadline:
            self.cancel()
        if (self.operation == 'execute' and self.cancel_requested
                and time.monotonic() >= self.next_stop):
            self.stop_execution.publish(String(data='stop'))
            self.next_stop = time.monotonic() + .4
        if time.monotonic() >= self.preview_at:
            self.publish_preview()
            self.preview_at = math.inf
        if self.closing and not self.operation:
            self.root.quit()
            return
        if self.fresh():
            self.live.set('Aktuelle virtuelle Achsen:  ' + '   '.join(
                f'{axis.label}: {self.actual[name] * axis.factor:.2f} {axis.unit}'
                for name, axis in self.axes.items()))
            if not self.feedback_seen and self.planner.server_is_ready():
                self.feedback_seen = True
                self.set_target(self.actual)
                self.status.set('Bereit. Gelenkziel eingeben und Planen wählen.')
        else:
            self.live.set('Keine aktuellen virtuellen Achsdaten.')
        self.recorder.tick()
        self.follow()
        self.refresh_buttons()
        self.root.after(70, self.update)

    def close(self):
        self.closing = True
        if self.operation:
            self.cancel()
        else:
            self.root.quit()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('revision', type=Path)
    parser.add_argument('--model-name', required=True)
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    root = tk.Tk()
    signal.signal(signal.SIGINT, lambda sig, frame: root.after_idle(root.quit))
    signal.signal(signal.SIGTERM, lambda sig, frame: root.after_idle(root.quit))
    node = Node('kurs_gelenkbedienung')
    recorder = ImportedRecorder(node, root, args.revision, standalone=False)
    panel = Axes(root, node, load_configuration(args.revision, True), args.model_name, recorder)
    root.after(70, panel.update)
    try:
        root.mainloop()
    finally:
        panel.cancel()
        recorder.close()
        node.destroy_node()
        rclpy.try_shutdown()
        root.destroy()


if __name__ == '__main__':
    main()
