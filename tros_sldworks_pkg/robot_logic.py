"""The rover's state machine for all four URC 2027 missions: decisions only, no ROS.

Unit-tested in test/test_robot_logic.py. Rule and Q&A numbers refer to the URC 2027
Requirements and Guidelines and its Q&A (last updated 2026-11-12).

Two layers run side by side:

1. Mission (what the team is doing today), self.mission / self.phase:

       none -> setup -> running -> finished
       setup:    the 15 minutes to get ready in the C2 station (rule 1.a.ii)
       running:  the mission clock is going (autonomy 40 min, equipment servicing 30,
                 astrobiology 20-30, delivery 30-60; rules 1.b-1.e)
       finished: time up or ended; the rover stops (10 minutes to pack up, 1.a.ii)

   Each mission allows certain autonomous tasks and has a checklist of its scored
   sub-tasks (MISSIONS below), which the operators tick off.

2. Control (who is driving), self.state, a dotted path:

       stopped                 operator control, not moving                 LED blue
       teleop                  operator control, driving                    LED blue
       auto.<task>.<step>      the rover is in control                      LED red
                               (arrival steps flash green)

   The LED is required in the Autonomy Mission (1.e.ii), where it shows the field judge
   whether the operators have taken over (Q&A Autonomy Q9); it is shown in every mission.

Autonomous tasks (allowed per mission in MISSIONS):

    route      Route-Finding: two ArUco posts, stop within 1 m                    1.e.xii-xviii
    astro      Astronaut Assistance: drive to astronaut, Follow/Stay/Fetch/Come/Give 1.e.iv-xi
    typing     Autonomous Typing of the launch key                              1.d.ii
    goto       drive to a GNSS point                                            1.c.iv, 1.e.v
    search     search an area for an object (e.g. delivery, poor radio)         1.c.iii
    pick       pick up an object with the arm                                   1.c.iii, 1.d.ii
    place      put an object down / deliver it                                  1.c.iii
    arm        move the arm to a named pose (MoveIt)                            -
    panorama   wide panorama with cardinal directions and scale                 1.b.iii
    site       record a site: GNSS with elevation and accuracy, close-up photo  1.b.iii
    sample     collect a sub-surface sample, >= 10 cm deep, >= 5 g             1.b.vi
    analyse    run the on-board life detection (incl. a bioassay)              1.b.v
    cache      store and seal the sample in the cache                          1.b.vii
    return     drive back: retrace the path, or to the start / C2 station      1.b.vii, 1.e.xviii

Inputs are events (EVENTS); outputs are Action tuples for the ROS node:

    ('led', colour)              off | blue | red | green_flash
    ('mode', name)               stop | teleop | auto, for rover_link's velocity switch
    ('start', id, name, args)    run a behaviour; its result comes back with id
    ('cancel',)                  stop the running behaviour (its late result is ignored)
    ('timer', name, seconds)     post TIMEOUT(name) after a delay
    ('say', text)                status for the operators
    ('mission', summary)         mission, phase, time limit and checklist changed

Penalty logic (Autonomy, 1.e.xi, 1.e.xviii, Q&A Autonomy Q30, Q32; interventions 3.e):
- The rover recovering, stopping or returning on its own costs nothing, so it tries that
  first and then stops itself (auto.<task>.self_stopped, still LED red).
- An operator STOP or RETURN costs 20% of that task, TELEOP back 50%; only on command.
- After any stop the operators may reprogram and START again (1.e.iii); a restarted task
  continues where it left off.
- Losing the radio stops teleop (nobody is driving) but not autonomy: parts of the
  Autonomy and Delivery courses are deliberately out of radio line of sight (1.c.ii,
  1.e.xvi, 3.d.ii).
- Touching the rover in the field is an intervention (-20% of the mission, 3.e.viii):
  the operators record it with "intervention" so the penalty is visible.
"""
from dataclasses import dataclass, field

EVENTS = {
    # operator, from the C2 station
    'MISSION': 'choose the mission: name=autonomy|equipment|delivery|astrobiology|none',
    'MISSION_START': 'mission clock starts: minutes= (optional, else the default)',
    'MISSION_END': 'mission over (time up or the team ends it)',
    'CHECK': 'tick a checklist item: item=, status=done|attempted|todo|skipped',
    'INTERVENTION': 'a team member touched the rover in the field (3.e): note=',
    'STOP': 'stop now (operator control)',
    'TELEOP': 'hand driving to the operator',
    'START': 'start or resume a task: task=<task> (+ task arguments)',
    'RETURN': 'autonomous return: kind=retrace|start|astronaut',
    'CONTINUE': 'skip the rest of an arrival hold',
    # astronaut (Astronaut Assistance commands must come from the astronaut, Q&A Q7)
    'ASTRO_CMD': 'cmd=follow|stay|fetch|come|give, source=card|voice|gesture|device',
    # behaviours and perception
    'DONE': 'behaviour finished: id=, result=',
    'FAILED': 'behaviour could not finish: id=, reason=',
    'LOST': 'the astronaut is out of sight: id=',
    'FOUND': 'the searched-for object was seen: id=, result=',
    'TIMEOUT': 'timer ran out: name=',
    # health
    'FAULT': 'something is wrong (drive, localisation, tipping): reason=',
    'LINK_LOST': 'no radio link to the C2 station',
    'LINK_UP': 'radio link back',
}

ASTRO_COMMANDS = ('follow', 'stay', 'fetch', 'come', 'give')     # rules order (Q&A Q13)

# Mission definitions from the rules. tasks: autonomous tasks allowed in the mission.
# checklist: the scored sub-tasks, in rule order, with points where the rules give them.
MISSIONS = {
    'autonomy': dict(
        rule='1.e', minutes=40, drone=True, mini_rover=True, led_required=True,
        tasks=('route', 'astro', 'goto', 'return', 'arm', 'pick', 'place'),
        checklist=[
            ('eva_suit', 'EVA suit with camera and microphone monitored in C2', 5),
            ('drive_to_astronaut', 'drive to the astronaut GNSS point, stop within 3 m', 5),
            ('follow', 'Follow! (device/sign 5, voice 10, gesture 15)', 15),
            ('stay', 'Stay! while the astronaut walks > 20 m away', 5),
            ('fetch', 'Fetch! lift the rock pick hammer autonomously', 10),
            ('come', 'Come! drive to the astronaut, stop within 3 m', 5),
            ('give', 'Give! put down or drop the hammer', 5),
            ('post_1', 'target on the hill: stop within 1 m, LED flashing green', 25),
            ('post_2', 'target behind the hill (no radio): within 1 m, LED', 25),
        ]),
    'equipment': dict(
        rule='1.d', minutes=30, drone=False, mini_rover=True, led_required=False,
        tasks=('typing', 'goto', 'arm', 'pick', 'place', 'return'),
        checklist=[
            ('drive_to_lander', 'travel up to 100 m over flat ground to the lander', None),
            ('tube_in_cache', 'sample tube into the cache container, close lid, turn lock', None),
            ('cache_to_lander', 'carry the cache (handle >= 10 cm, < 5 kg) to the lander', None),
            ('drawer', 'open the drawer, insert the cache, close the drawer', None),
            ('latch_panel', 'undo the latch on the hinged panel and open it', None),
            ('typing', 'autonomously type the 3-6 letter launch key', None),
            ('key_lock', 'move the key from one tubular lock to another and turn it', None),
            ('hose', 'push the 1.5 in cam-lock hose onto the lander', None),
            ('valve', 'turn the 1/4-turn lever valve', None),
            ('controls', 'push buttons, flip switches, turn knobs', None),
        ]),
    'delivery': dict(
        rule='1.c', minutes=60, drone=True, mini_rover=False, led_required=False,
        tasks=('goto', 'search', 'pick', 'place', 'arm', 'return'),
        checklist=[
            ('stage_1', 'stage 1 tasks, reach the minimum score to go on', None),
            ('open_box', 'open a box with a hinged lid', None),
            ('pick_deliver', 'pick up, carry and deliver objects (<= 5 kg, grip <= 7.5 cm)', None),
            ('read_sign', 'read a sign carried by an astronaut or placed in the field', None),
            ('find_equipment', 'find a piece of equipment in a large search area', None),
            ('poor_radio_find', 'find objects in an area with poor radio reception', None),
            ('stage_2', 'stage 2 tasks', None),
        ]),
    'astrobiology': dict(
        rule='1.b', minutes=30, drone=False, mini_rover=True, led_required=False,
        tasks=('goto', 'panorama', 'site', 'sample', 'analyse', 'cache', 'arm', 'return'),
        checklist=[
            ('site_1_panorama', 'site 1: panorama with cardinal directions and scale', None),
            ('site_1_closeup', 'site 1: focused close-up with scale', None),
            ('site_1_gnss', 'site 1: GNSS with elevation and accuracy', None),
            ('site_2_panorama', 'site 2: panorama with cardinal directions and scale', None),
            ('site_2_closeup', 'site 2: focused close-up with scale', None),
            ('site_2_gnss', 'site 2: GNSS with elevation and accuracy', None),
            ('sample', 'sub-surface sample from >= 10 cm, >= 5 g, depth known', None),
            ('life_detection', 'two life detection methods on board, one a bioassay', None),
            ('cache_sealed', 'sample stored and sealed in the cache, spill-proof', None),
            ('cache_returned', 'sealed cache back at the C2 station', None),
            ('cache_removed', 'cache removed and handed to the judges within 5 min', None),
            ('debrief', 'debrief with the judges', None),
        ]),
}
ALL_TASKS = ('route', 'astro', 'typing', 'goto', 'search', 'pick', 'place', 'arm',
             'panorama', 'site', 'sample', 'analyse', 'cache', 'return')


@dataclass
class Settings:
    arrived_hold_s: float = 10.0       # route: flash green at a post before moving on
    astro_arrived_hold_s: float = 3.0  # astronaut: flash green on reaching the astronaut
    stop_on_link_loss: bool = False    # True only for campus testing
    route_targets: int = 2
    route_retries: int = 1             # extra attempts at a target before stopping itself
    astronaut_gnss: tuple = None       # (lat, lon) given by the judges
    astronaut_radius_m: float = 3.0
    c2_gnss: tuple = None              # C2 station / mission start, for "return start"
    warn_before_end_s: float = 300.0   # mission clock warning
    has_drone: bool = False            # the team fields no drone (rules 2.b): nothing drone-related


@dataclass
class Memory:
    """What the machine remembers across stops, so a restart continues the task."""
    route_target: int = 0
    route_attempts: int = 0
    route_reached: list = field(default_factory=list)
    astro_last_step: str = 'drive_to'
    astro_resume: str = 'follow'
    holding: str = ''                  # object in the gripper ('rock_hammer', 'cache', ...)
    typing_text: str = ''
    goto_point: tuple = None
    task_args: dict = field(default_factory=dict)   # last arguments per task, for restarts
    site_count: int = 0
    attempts: dict = field(default_factory=dict)    # self-retries per driving task
    interventions: list = field(default_factory=list)


class RobotLogic:

    def __init__(self, settings=None):
        self.s = settings or Settings()
        self.m = Memory()
        self.state = 'stopped'
        self.mission = 'none'
        self.phase = 'none'
        self.minutes = None
        self.checklist = {}
        self.behaviour_id = 0
        self.running = None            # (id, name) of the running behaviour
        self.link_up = True
        self.history = []              # (event, from, to)

    # ------------------------------------------------------------------ queries
    @property
    def task(self):
        parts = self.state.split('.')
        return parts[1] if parts[0] == 'auto' else None

    @property
    def autonomous(self):
        return self.state.startswith('auto.')

    def led(self):
        if not self.autonomous:
            return 'blue'
        if self.state.endswith('.arrived') or self.state in ('auto.route.done', 'auto.goto.done'):
            return 'green_flash'
        return 'red'

    def mode(self):
        return {'stopped': 'stop', 'teleop': 'teleop'}.get(self.state, 'auto')

    def allowed_tasks(self):
        return MISSIONS[self.mission]['tasks'] if self.mission in MISSIONS else ALL_TASKS

    def summary(self):
        return dict(mission=self.mission, phase=self.phase, minutes=self.minutes,
                    checklist=dict(self.checklist), interventions=len(self.m.interventions))

    # ------------------------------------------------------------------ helpers
    def _go(self, state, actions, cancel=True):
        old, old_led, old_mode = self.state, self.led(), self.mode()
        if cancel and self.running:
            actions.append(('cancel',))
            self.running = None
        self.state = state
        if self.led() != old_led:
            actions.append(('led', self.led()))
        if self.mode() != old_mode:
            actions.append(('mode', self.mode()))
        actions.append(('say', f'{old} -> {state}'))
        return actions

    def _start(self, behaviour, actions, /, **args):
        self.behaviour_id += 1
        self.running = (self.behaviour_id, behaviour)
        actions.append(('start', self.behaviour_id, behaviour, args))
        return actions

    def _tick(self, item, actions, status='done'):
        if item in self.checklist and self.checklist[item] != 'done':
            self.checklist[item] = status
            actions.append(('mission', self.summary()))

    def _enter(self, state, actions):
        """Go to a state and start what it does."""
        self._go(state, actions)
        task, step = (state.split('.') + ['', ''])[1:3]
        s, m, args = self.s, self.m, self.m.task_args.get(task, {})
        if step in ('self_stopped', 'done', 'waiting', 'stay'):
            if task == 'astro' and step in ('waiting', 'stay'):
                # Keep the astronaut in the chassis camera so gestures are seen: while waiting,
                # also ease back to the viewing distance (with the camera ~0.8 m up, raised
                # arms leave the frame closer than ~2.5-2.9 m); during Stay only turn on the spot.
                self._start('watch_astronaut', actions, move=(step == 'waiting'))
            else:
                self._start('hold', actions)
            if task == 'astro':
                m.astro_last_step = step if step != 'self_stopped' else m.astro_last_step
            return actions
        if step == 'arrived':
            hold = s.astro_arrived_hold_s if task == 'astro' else s.arrived_hold_s
            actions.append(('timer', f'{task}_arrived', hold))
            return actions
        if task == 'route':
            if step == 'prepare':
                self._start('route_prepare', actions)
            elif step == 'goto':
                self._start('route_target', actions, index=m.route_target)
        elif task == 'astro':
            if step not in ('searching', 'facing'):
                m.astro_last_step = step
            if step == 'drive_to':
                self._start('goto_gnss', actions, point=s.astronaut_gnss, radius=s.astronaut_radius_m,
                            stop_short_m=s.astronaut_radius_m - 1.0)
            elif step in ('follow', 'come'):
                self._start(step, actions)
            elif step == 'returning':
                self._start('come', actions)
            elif step in ('searching', 'facing'):
                self._start('search_astronaut', actions)
            elif step == 'fetch':
                self._start('pick', actions, object='rock_hammer')
            elif step == 'give':
                self._start('place', actions, object='rock_hammer', how='drop')
        elif task == 'typing':
            if step == 'locate':
                self._start('typing_locate', actions)
            elif step == 'type':
                self._start('type_text', actions, text=m.typing_text)
        elif task == 'goto' and step == 'drive':
            self._start('goto_gnss', actions, point=m.goto_point, radius=args.get('radius', 1.0))
        elif task == 'search' and step == 'searching':
            self._start('search_area', actions, **args)
        elif task == 'pick' and step == 'picking':
            self._start('pick', actions, **args)
        elif task == 'place' and step == 'placing':
            self._start('place', actions, **args)
        elif task == 'arm' and step == 'moving':
            self._start('arm_pose', actions, **args)
        elif task == 'panorama' and step == 'capturing':
            self._start('panorama', actions, **args)
        elif task == 'site' and step == 'recording':
            self._start('site_record', actions, **args)
        elif task == 'sample' and step == 'digging':
            self._start('sample', actions, **args)
        elif task == 'analyse' and step == 'testing':
            self._start('analyse', actions, **args)
        elif task == 'cache' and step == 'sealing':
            self._start('cache_seal', actions, **args)
        elif task == 'return' and step == 'driving':
            self._start('route_return' if args.get('kind') == 'retrace' else 'goto_gnss', actions,
                        **({'kind': 'retrace'} if args.get('kind') == 'retrace'
                           else {'point': s.c2_gnss, 'radius': 3.0}))
        return actions

    def _self_stop(self, reason, actions):
        actions.append(('say', f'stopping by itself: {reason}'))
        return self._enter(f'auto.{self.task}.self_stopped', actions)

    # ------------------------------------------------------------------ the machine
    def handle(self, event, **d):
        """Process one event. Returns the actions to carry out."""
        if event not in EVENTS:
            raise ValueError(f'unknown event {event}')
        before = self.state
        actions = self._handle(event, d)
        self.history.append((event, before, self.state))
        return actions

    def _handle(self, event, d):
        a = []
        if event in ('DONE', 'FAILED', 'LOST', 'FOUND'):
            if not self.running or d.get('id') != self.running[0]:
                return a                # result of an earlier, cancelled behaviour
            self.running = None

        # ---- mission layer
        if event == 'MISSION':
            return self._choose_mission(d.get('name', 'none'), a)
        if event == 'MISSION_START':
            if self.mission not in MISSIONS:
                a.append(('say', 'choose a mission first'))
                return a
            self.minutes = float(d.get('minutes') or MISSIONS[self.mission]['minutes'])
            self.phase = 'running'
            a.append(('timer', 'mission_end', self.minutes * 60))
            if self.minutes * 60 > self.s.warn_before_end_s:
                a.append(('timer', 'mission_warn', self.minutes * 60 - self.s.warn_before_end_s))
            a.append(('say', f'{self.mission} mission started: {self.minutes:.0f} minutes'))
            a.append(('mission', self.summary()))
            return a
        if event == 'MISSION_END' or (event == 'TIMEOUT' and d.get('name') == 'mission_end'):
            if self.phase != 'running':
                return a
            self.phase = 'finished'
            a.append(('say', f'{self.mission} mission over; 10 minutes to pack up, radios off'))
            a.append(('mission', self.summary()))
            return self._go('stopped', a) if self.state != 'stopped' else a
        if event == 'TIMEOUT' and d.get('name') == 'mission_warn':
            a.append(('say', f'{self.s.warn_before_end_s / 60:.0f} minutes of mission time left'))
            return a
        if event == 'CHECK':
            item, status = d.get('item'), d.get('status', 'done')
            if item not in self.checklist:
                a.append(('say', f'no checklist item "{item}" in {self.mission}'))
                return a
            self.checklist[item] = status
            a.append(('mission', self.summary()))
            return a
        if event == 'INTERVENTION':
            self.m.interventions.append(d.get('note', ''))
            n = len(self.m.interventions)
            a.append(('say', f'intervention {n} recorded: -{20 * n}% of this mission (rule 3.e.viii)'))
            a.append(('mission', self.summary()))
            return a

        # ---- operator commands, valid in any state
        if event == 'STOP':
            return self._go('stopped', a)
        if event == 'TELEOP':
            return self._go('teleop', a)
        if event == 'START':
            return self._start_task(d, a)
        if event == 'RETURN':
            return self._return(d, a)
        if event == 'LINK_LOST':
            self.link_up = False
            if self.state == 'teleop' or (self.autonomous and self.s.stop_on_link_loss):
                a.append(('say', 'radio link lost'))
                return self._go('stopped', a)
            a.append(('say', 'radio link lost; carrying on' if self.autonomous else 'radio link lost'))
            return a
        if event == 'LINK_UP':
            self.link_up = True
            a.append(('say', 'radio link back'))
            return a
        if event == 'FAULT':
            if self.autonomous:
                return self._self_stop(d.get('reason', 'fault'), a)
            if self.state == 'teleop':
                a.append(('say', f'fault: {d.get("reason", "")}'))
                return self._go('stopped', a)
            return a
        if not self.autonomous:
            return a

        task, step = self.task, self.state.split('.')[2]
        handler = self._return_task if task == 'return' else getattr(self, f'_{task}')
        return handler(step, event, d, a)

    def _choose_mission(self, name, a):
        if name != 'none' and name not in MISSIONS:
            a.append(('say', f'unknown mission {name}; one of {", ".join(MISSIONS)} or none'))
            return a
        if self.autonomous:
            self._go('stopped', a)
        self.mission = name
        self.phase = 'setup' if name in MISSIONS else 'none'
        self.minutes = None
        self.checklist = {k: 'todo' for k, _, _ in MISSIONS[name]['checklist']} if name in MISSIONS else {}
        self.m = Memory()
        if name in MISSIONS:
            info = MISSIONS[name]
            note = (f'; drone {"allowed" if info["drone"] else "not allowed"}'
                    if self.s.has_drone else '')
            a.append(('say', f'{name} mission (rule {info["rule"]}): set up within 15 minutes{note}'))
        a.append(('mission', self.summary()))
        return a

    def _start_task(self, d, a):
        task = d.get('task')
        m = self.m
        if task not in ALL_TASKS:
            a.append(('say', f'unknown task {task}'))
            return a
        if task not in self.allowed_tasks():
            a.append(('say', f'"{task}" is not part of the {self.mission} mission'))
            return a
        args = {k: v for k, v in d.items() if k not in ('task', 'reset')}
        if task == 'route':
            if d.get('reset'):
                m.route_target, m.route_reached = 0, []
            m.route_attempts = 0
            if m.route_target >= self.s.route_targets:
                a.append(('say', 'all route targets already reached'))
                return self._enter('auto.route.done', a)
            return self._enter('auto.route.prepare', a)
        if task == 'astro':
            if d.get('reset'):
                m.astro_last_step, m.holding = 'drive_to', ''
            if d.get('point'):
                self.s.astronaut_gnss = tuple(d['point'])
            if m.astro_last_step == 'drive_to':
                if self.s.astronaut_gnss is None:
                    a.append(('say', 'astronaut GNSS point not set'))
                    return a
                return self._enter('auto.astro.drive_to', a)
            return self._enter('auto.astro.waiting', a)     # astronaut re-gives the command
        if task == 'typing':
            text = d.get('text', m.typing_text)
            if not text:
                a.append(('say', 'no launch key given'))
                return a
            m.typing_text = text
            return self._enter('auto.typing.locate', a)
        if task == 'goto':
            if not d.get('point'):
                a.append(('say', 'goto needs a point'))
                return a
            m.goto_point = tuple(d['point'])
            m.task_args['goto'] = args
            return self._enter('auto.goto.drive', a)
        if task == 'return':
            return self._return(args or {'kind': 'start'}, a)
        first_step = {'search': 'searching', 'pick': 'picking', 'place': 'placing', 'arm': 'moving',
                      'panorama': 'capturing', 'site': 'recording', 'sample': 'digging',
                      'analyse': 'testing', 'cache': 'sealing'}[task]
        needs = {'search': 'point', 'pick': 'object', 'place': 'object', 'arm': 'pose'}
        if task in needs and not (args.get(needs[task]) or m.task_args.get(task, {}).get(needs[task])):
            a.append(('say', f'{task} needs {needs[task]}'))
            return a
        if args:
            m.task_args[task] = args
        if task == 'site' and 'name' not in m.task_args.get('site', {}):
            m.site_count += 1
            m.task_args['site'] = dict(m.task_args.get('site', {}), name=f'site_{m.site_count}')
        return self._enter(f'auto.{task}.{first_step}', a)

    def _return(self, d, a):
        kind = d.get('kind', 'start')
        if kind == 'astronaut' or (self.task == 'astro' and kind not in ('retrace', 'start')):
            if 'astro' not in self.allowed_tasks():
                a.append(('say', 'return astronaut is only for Astronaut Assistance'))
                return a
            return self._enter('auto.astro.returning', a)
        if self.task == 'route' or (kind in ('retrace', 'start') and self.mission == 'autonomy'
                                    and self.task in (None, 'route')):
            self._go('auto.route.returning', a)
            return self._start('route_return', a, kind=kind)
        if kind == 'start' and self.s.c2_gnss is None:
            a.append(('say', 'C2 station position not set (c2_lat/c2_lon)'))
            return a
        self.m.task_args['return'] = {'kind': kind}
        return self._enter('auto.return.driving', a)

    # ---- Route-Finding (Autonomy)
    def _route(self, step, event, d, a):
        m, s = self.m, self.s
        if step == 'prepare':
            if event == 'DONE':
                if d.get('result') is not None:
                    s.route_targets = int(d['result'])
                return self._enter('auto.route.goto', a)
            if event == 'FAILED':
                return self._self_stop(d.get('reason', 'could not prepare'), a)
        elif step == 'goto':
            if event == 'DONE':
                m.route_reached.append(m.route_target)
                self._tick(f'post_{m.route_target + 1}', a)
                a.append(('say', f'arrived at target {m.route_target + 1}: {d.get("result")}'))
                return self._enter('auto.route.arrived', a)
            if event == 'FAILED':
                if m.route_attempts < s.route_retries:
                    m.route_attempts += 1
                    a.append(('say', f'target {m.route_target + 1} failed ({d.get("reason")}); '
                                     f'retrying ({m.route_attempts}/{s.route_retries})'))
                    return self._enter('auto.route.goto', a)
                return self._self_stop(d.get('reason', 'target not reached'), a)
        elif step == 'arrived':
            if (event == 'TIMEOUT' and d.get('name') == 'route_arrived') or event == 'CONTINUE':
                m.route_target += 1
                m.route_attempts = 0
                if m.route_target >= s.route_targets:
                    return self._enter('auto.route.done', a)
                return self._enter('auto.route.goto', a)
        elif step == 'returning':
            if event == 'DONE':
                a.append(('say', 'return finished; waiting to be restarted'))
                return self._enter('auto.route.self_stopped', a)
            if event == 'FAILED':
                return self._self_stop(d.get('reason', 'return failed'), a)
        return a

    # ---- Astronaut Assistance (Autonomy)
    def _astro(self, step, event, d, a):
        m = self.m
        if event == 'ASTRO_CMD':
            cmd = d.get('cmd')
            if cmd not in ASTRO_COMMANDS:
                a.append(('say', f'unknown astronaut command {cmd}'))
                return a
            if step in ('drive_to', 'facing'):
                a.append(('say', f'ignoring "{cmd}": still driving to the astronaut'))
                return a
            if cmd == 'give' and not m.holding:
                a.append(('say', 'GIVE without the hammer; doing it anyway'))
            a.append(('say', f'astronaut: {cmd} (by {d.get("source", "?")})'))
            if cmd in ('follow', 'come'):
                m.astro_resume = cmd
            if cmd == 'stay':
                self._tick('follow', a, 'attempted')
            return self._enter(f'auto.astro.{cmd}', a)
        if step == 'drive_to':
            if event == 'DONE':
                self._tick('drive_to_astronaut', a)
                return self._enter('auto.astro.facing', a)      # turn to find and face them
            if event == 'FAILED':
                return self._self_stop(d.get('reason', 'did not reach the astronaut'), a)
        elif step == 'facing':
            if event == 'DONE':
                return self._enter('auto.astro.arrived', a)
            if event == 'FAILED':
                a.append(('say', 'at the GNSS point but the astronaut is not in sight; waiting'))
                return self._enter('auto.astro.arrived', a)
        elif step == 'arrived':
            if (event == 'TIMEOUT' and d.get('name') == 'astro_arrived') or event == 'CONTINUE':
                return self._enter('auto.astro.waiting', a)
        elif step in ('follow', 'come', 'returning'):
            if event == 'LOST':
                m.astro_resume = 'come' if step == 'returning' else step
                return self._enter('auto.astro.searching', a)
            if event == 'DONE' and step in ('come', 'returning'):
                if step == 'come':
                    self._tick('come', a)
                return self._enter('auto.astro.arrived', a)
            if event == 'FAILED':
                return self._self_stop(d.get('reason', f'{step} failed'), a)
        elif step == 'searching':
            if event == 'DONE':
                return self._enter(f'auto.astro.{m.astro_resume}', a)
            if event == 'FAILED':
                return self._self_stop('astronaut not found', a)
        elif step == 'fetch':
            if event == 'DONE':
                m.holding = 'rock_hammer'
                self._tick('fetch', a)
                a.append(('say', 'hammer picked up'))
                return self._enter('auto.astro.waiting', a)
            if event == 'FAILED':
                return self._self_stop(d.get('reason', 'could not pick up the hammer'), a)
        elif step == 'give':
            if event == 'DONE':
                m.holding = ''
                self._tick('give', a)
                return self._enter('auto.astro.done', a)
            if event == 'FAILED':
                return self._self_stop(d.get('reason', 'could not put the hammer down'), a)
        return a

    # ---- Autonomous Typing (Equipment Servicing)
    def _typing(self, step, event, d, a):
        if step == 'locate':
            if event == 'DONE':
                return self._enter('auto.typing.type', a)
            if event == 'FAILED':
                return self._self_stop(d.get('reason', 'keyboard not found'), a)
        elif step == 'type':
            if event == 'DONE':
                self._tick('typing', a, 'attempted')    # the judges score the display
                a.append(('say', f'typed "{self.m.typing_text}"; tell the judge we are leaving autonomy'))
                return self._enter('auto.typing.done', a)
            if event == 'FAILED':
                return self._self_stop(d.get('reason', 'typing failed'), a)
        return a

    # ---- single-step tasks: one behaviour, then done (or stopped by itself)
    def _simple(self, step, event, d, a, done_note=None, on_done=None):
        if event == 'FAILED' and self.task in ('goto', 'return', 'search') \
                and self.m.attempts.get(self.task, 0) < self.s.route_retries:
            # Driving tasks retry once by themselves (no penalty for the rover's own actions)
            self.m.attempts[self.task] = self.m.attempts.get(self.task, 0) + 1
            a.append(('say', f'{self.task} failed ({d.get("reason")}); retrying'))
            return self._enter(self.state, a)
        if event in ('DONE', 'FAILED'):
            self.m.attempts.pop(self.task, None)
        if event == 'DONE':
            if on_done:
                on_done(d)
            a.append(('say', f'{self.task}: {d.get("result") or done_note or "done"}'))
            return self._enter(f'auto.{self.task}.done', a)
        if event == 'FAILED':
            return self._self_stop(d.get('reason', f'{self.task} failed'), a)
        return a

    def _goto(self, step, event, d, a):
        if step == 'drive' and event == 'DONE':
            self.m.attempts.pop('goto', None)
            a.append(('say', f'goto: {d.get("result")}'))
            return self._enter('auto.goto.done', a)
        return self._simple(step, event, d, a) if step == 'drive' else a

    def _search(self, step, event, d, a):
        if step == 'searching' and event == 'FOUND':
            a.append(('say', f'found: {d.get("result")}'))
            return self._enter('auto.search.arrived', a)
        if step == 'searching' and event == 'DONE':
            return self._self_stop('search pattern finished without finding it', a)
        if step == 'arrived' and ((event == 'TIMEOUT' and d.get('name') == 'search_arrived')
                                  or event == 'CONTINUE'):
            return self._enter('auto.search.done', a)
        return self._simple(step, event, d, a) if step == 'searching' else a

    def _pick(self, step, event, d, a):
        obj = self.m.task_args.get('pick', {}).get('object', '')
        return self._simple(step, event, d, a, on_done=lambda _: setattr(self.m, 'holding', obj)) \
            if step == 'picking' else a

    def _place(self, step, event, d, a):
        return self._simple(step, event, d, a, on_done=lambda _: setattr(self.m, 'holding', '')) \
            if step == 'placing' else a

    def _arm(self, step, event, d, a):
        return self._simple(step, event, d, a) if step == 'moving' else a

    def _panorama(self, step, event, d, a):
        site = self.m.task_args.get('panorama', {}).get('site', f'site_{max(1, self.m.site_count)}')
        return self._simple(step, event, d, a,
                            on_done=lambda _: self._tick(f'{site}_panorama', a)) \
            if step == 'capturing' else a

    def _site(self, step, event, d, a):
        site = self.m.task_args.get('site', {}).get('name', 'site_1')
        return self._simple(step, event, d, a,
                            on_done=lambda _: self._tick(f'{site}_gnss', a)) \
            if step == 'recording' else a

    def _sample(self, step, event, d, a):
        return self._simple(step, event, d, a, on_done=lambda _: self._tick('sample', a)) \
            if step == 'digging' else a

    def _analyse(self, step, event, d, a):
        return self._simple(step, event, d, a) if step == 'testing' else a

    def _cache(self, step, event, d, a):
        return self._simple(step, event, d, a, on_done=lambda _: self._tick('cache_sealed', a)) \
            if step == 'sealing' else a

    def _return_task(self, step, event, d, a):
        def done(_):
            if self.mission == 'astrobiology' and self.m.task_args.get('return', {}).get('kind') == 'start':
                self._tick('cache_returned', a)
        return self._simple(step, event, d, a, on_done=done) if step == 'driving' else a
