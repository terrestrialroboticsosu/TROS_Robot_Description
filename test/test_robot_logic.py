"""Rule scenarios for the robot state machine (tros_sldworks_pkg/robot_logic.py)."""
from tros_sldworks_pkg.robot_logic import MISSIONS, RobotLogic, Settings


def started(actions):
    """(id, name, args) of the behaviour started by these actions, or None."""
    for a in actions:
        if a[0] == 'start':
            return a[1], a[2], a[3]
    return None


def led(actions):
    return [a[1] for a in actions if a[0] == 'led']


def finish(r, actions, event='DONE', **d):
    bid = started(actions)[0]
    return r.handle(event, id=bid, **d)


def test_boots_stopped_under_operator_control():
    r = RobotLogic()
    assert r.state == 'stopped' and r.led() == 'blue' and r.mode() == 'stop'


def test_route_finding_both_posts():
    r = RobotLogic()
    a = r.handle('START', task='route')
    assert r.state == 'auto.route.prepare' and 'red' in led(a) and ('mode', 'auto') in a
    assert started(a)[1] == 'route_prepare'
    a = finish(r, a, result=2)
    assert r.state == 'auto.route.goto' and started(a)[2] == {'index': 0}
    a = finish(r, a, result='0.62 m')
    assert r.state == 'auto.route.arrived' and led(a) == ['green_flash']   # rule 1.e.ii
    assert ('timer', 'route_arrived', 10.0) in a
    a = r.handle('TIMEOUT', name='route_arrived')
    assert r.state == 'auto.route.goto' and started(a)[2] == {'index': 1} and led(a) == ['red']
    a = finish(r, a)
    a = r.handle('TIMEOUT', name='route_arrived')
    assert r.state == 'auto.route.done' and r.led() == 'green_flash'
    assert r.m.route_reached == [0, 1]


def test_route_keeps_going_out_of_radio_range():
    """Target 2 is out of line of sight (1.e.xvi): losing the link must not stop autonomy."""
    r = RobotLogic()
    a = r.handle('START', task='route')
    a = finish(r, a)
    r.handle('LINK_LOST')
    assert r.state == 'auto.route.goto' and r.running is not None


def test_teleop_stops_when_the_link_is_lost():
    r = RobotLogic()
    r.handle('TELEOP')
    a = r.handle('LINK_LOST')
    assert r.state == 'stopped' and ('mode', 'stop') in a


def test_route_retries_then_stops_itself_without_penalty():
    r = RobotLogic(Settings(route_retries=1))
    a = finish(r, r.handle('START', task='route'))
    a = finish(r, a, 'FAILED', reason='tag not found')
    assert r.state == 'auto.route.goto'                     # retried on its own
    a = finish(r, a, 'FAILED', reason='tag not found')
    assert r.state == 'auto.route.self_stopped' and r.led() == 'red' and r.mode() == 'auto'
    # Operators reprogram while stopped (1.e.iii, Q32), then restart from the same target.
    a = finish(r, r.handle('START', task='route'))
    assert started(a)[2] == {'index': 0}


def test_operator_return_retraces_the_path():
    r = RobotLogic()
    a = finish(r, r.handle('START', task='route'))
    a = r.handle('RETURN', kind='retrace')
    assert ('cancel',) in a and r.state == 'auto.route.returning'
    assert started(a)[1:] == ('route_return', {'kind': 'retrace'})
    a = finish(r, a)
    assert r.state == 'auto.route.self_stopped'


def test_late_result_of_a_cancelled_behaviour_is_ignored():
    r = RobotLogic()
    a1 = finish(r, r.handle('START', task='route'))          # goto target 0 running
    r.handle('RETURN', kind='start')
    r.handle('DONE', id=started(a1)[0])                       # old goto finishing late
    assert r.state == 'auto.route.returning'


def test_stop_and_teleop_from_anywhere():
    r = RobotLogic()
    r.handle('START', task='route')
    a = r.handle('STOP')
    assert r.state == 'stopped' and ('cancel',) in a and led(a) == ['blue']
    r.handle('START', task='route')
    a = r.handle('TELEOP')
    assert r.state == 'teleop' and ('mode', 'teleop') in a


def test_fault_while_autonomous_stops_itself():
    r = RobotLogic()
    r.handle('START', task='route')
    r.handle('FAULT', reason='tipping')
    assert r.state == 'auto.route.self_stopped'


def astro_ready():
    r = RobotLogic(Settings(astronaut_gnss=(38.41655, -110.77607)))
    a = r.handle('START', task='astro')
    assert r.state == 'auto.astro.drive_to' and started(a)[1] == 'goto_gnss'
    a = finish(r, a)
    assert r.state == 'auto.astro.facing' and started(a)[1] == 'search_astronaut'
    a = finish(r, a)
    assert r.state == 'auto.astro.arrived' and r.led() == 'green_flash'
    a = r.handle('TIMEOUT', name='astro_arrived')
    assert r.state == 'auto.astro.waiting'
    assert started(a)[1:] == ('watch_astronaut', {'move': True})      # backs off to see gestures
    return r


def test_astronaut_assistance_full_sequence():
    r = astro_ready()
    a = r.handle('ASTRO_CMD', cmd='follow', source='gesture')
    assert r.state == 'auto.astro.follow' and started(a)[1] == 'follow'
    a = r.handle('ASTRO_CMD', cmd='stay', source='voice')
    assert r.state == 'auto.astro.stay' and ('cancel',) in a
    assert started(a)[1:] == ('watch_astronaut', {'move': False})     # Stay: only turns on the spot
    a = r.handle('ASTRO_CMD', cmd='fetch', source='voice')
    a = finish(r, a)
    assert r.state == 'auto.astro.waiting' and r.m.holding == 'rock_hammer'
    a = r.handle('ASTRO_CMD', cmd='come', source='voice')
    a = finish(r, a)
    assert r.state == 'auto.astro.arrived'
    r.handle('TIMEOUT', name='astro_arrived')
    a = r.handle('ASTRO_CMD', cmd='give', source='voice')
    a = finish(r, a)
    assert r.state == 'auto.astro.done' and not r.m.holding


def test_lost_astronaut_is_searched_for_then_followed_again():
    r = astro_ready()
    a = r.handle('ASTRO_CMD', cmd='follow')
    a = finish(r, a, 'LOST')
    assert r.state == 'auto.astro.searching' and started(a)[1] == 'search_astronaut'
    a = finish(r, a)
    assert r.state == 'auto.astro.follow'


def test_commands_ignored_until_the_rover_reaches_the_astronaut():
    r = RobotLogic(Settings(astronaut_gnss=(1.0, 2.0)))
    r.handle('START', task='astro')
    r.handle('ASTRO_CMD', cmd='follow')
    assert r.state == 'auto.astro.drive_to'


def test_astro_restart_waits_for_the_next_command():
    r = astro_ready()
    r.handle('ASTRO_CMD', cmd='follow')
    r.handle('STOP')                               # operator stop (20% on Follow)
    r.handle('START', task='astro')
    assert r.state == 'auto.astro.waiting'         # astronaut re-gives the command (1.e.xi)


def test_operator_return_to_astronaut():
    r = astro_ready()
    r.handle('ASTRO_CMD', cmd='follow')
    a = r.handle('RETURN', kind='astronaut')
    assert r.state == 'auto.astro.returning' and started(a)[1] == 'come'


def test_typing_needs_a_launch_key_and_runs_locate_then_type():
    r = RobotLogic()
    r.handle('START', task='typing')
    assert r.state == 'stopped'
    a = r.handle('START', task='typing', text='MARS')
    assert r.state == 'auto.typing.locate'
    a = finish(r, a)
    assert started(a)[1:] == ('type_text', {'text': 'MARS'})
    finish(r, a)
    assert r.state == 'auto.typing.done'


def test_goto_point():
    r = RobotLogic()
    a = r.handle('START', task='goto', point=(38.4, -110.7))
    assert started(a)[1:] == ('goto_gnss', {'point': (38.4, -110.7), 'radius': 1.0})
    finish(r, a)
    assert r.state == 'auto.goto.done' and r.led() == 'green_flash'


# ---------------------------------------------------------------- mission layer

def test_mission_setup_clock_and_end():
    r = RobotLogic()
    a = r.handle('MISSION', name='autonomy')
    assert r.mission == 'autonomy' and r.phase == 'setup'
    assert set(r.checklist) == {k for k, _, _ in MISSIONS['autonomy']['checklist']}
    a = r.handle('MISSION_START')
    assert r.phase == 'running' and ('timer', 'mission_end', 40 * 60) in a      # rule 1.e.i
    assert ('timer', 'mission_warn', 35 * 60) in a
    r.handle('START', task='route')
    a = r.handle('TIMEOUT', name='mission_end')
    assert r.phase == 'finished' and r.state == 'stopped' and ('cancel',) in a


def test_mission_lengths_from_the_rules():
    assert {k: v['minutes'] for k, v in MISSIONS.items()} == \
        {'autonomy': 40, 'equipment': 30, 'delivery': 60, 'astrobiology': 30}
    r = RobotLogic()
    r.handle('MISSION', name='astrobiology')
    a = r.handle('MISSION_START', minutes=20)            # the judges give 20-30 min (1.b.ii)
    assert ('timer', 'mission_end', 20 * 60) in a


def test_tasks_are_limited_to_their_mission():
    r = RobotLogic()
    r.handle('MISSION', name='equipment')
    r.handle('START', task='route')
    assert r.state == 'stopped'                           # no Route-Finding in this mission
    r.handle('START', task='typing', text='MARS')
    assert r.state == 'auto.typing.locate'
    r.handle('MISSION', name='astrobiology')
    assert r.state == 'stopped'                           # changing mission stops autonomy
    r.handle('START', task='astro')
    assert r.state == 'stopped'


def test_route_ticks_the_checklist():
    r = RobotLogic()
    r.handle('MISSION', name='autonomy')
    a = finish(r, r.handle('START', task='route'))
    finish(r, a)
    assert r.checklist['post_1'] == 'done' and r.checklist['post_2'] == 'todo'


def test_operator_ticks_and_interventions():
    r = RobotLogic()
    r.handle('MISSION', name='equipment')
    r.handle('CHECK', item='drawer', status='done')
    assert r.checklist['drawer'] == 'done'
    a = r.handle('INTERVENTION', note='wheel caught')
    assert any('-20%' in x[1] for x in a if x[0] == 'say') and r.summary()['interventions'] == 1


def test_astrobiology_site_sample_cache_and_return():
    r = RobotLogic(Settings(c2_gnss=(38.41, -110.79)))
    r.handle('MISSION', name='astrobiology')
    a = r.handle('START', task='panorama', site='site_1')
    assert started(a)[1] == 'panorama' and r.state == 'auto.panorama.capturing'
    finish(r, a)
    assert r.state == 'auto.panorama.done' and r.checklist['site_1_panorama'] == 'done'
    a = r.handle('START', task='site')
    assert started(a)[1:] == ('site_record', {'name': 'site_1'})
    finish(r, a)
    assert r.checklist['site_1_gnss'] == 'done'
    finish(r, r.handle('START', task='sample', depth_cm=12))
    assert r.checklist['sample'] == 'done'
    finish(r, r.handle('START', task='cache'))
    assert r.checklist['cache_sealed'] == 'done'
    a = r.handle('START', task='return', kind='start')    # back to the C2 station (1.b.vii)
    assert started(a)[1:] == ('goto_gnss', {'point': (38.41, -110.79), 'radius': 3.0})
    finish(r, a)
    assert r.checklist['cache_returned'] == 'done'


def test_delivery_search_finds_then_picks_and_places():
    r = RobotLogic()
    r.handle('MISSION', name='delivery')
    a = r.handle('START', task='search', point=(38.42, -110.77), radius=15)
    assert started(a)[1:] == ('search_area', {'point': (38.42, -110.77), 'radius': 15})
    a = finish(r, a, 'FOUND', result='toolbox')
    assert r.state == 'auto.search.arrived' and r.led() == 'green_flash'
    r.handle('TIMEOUT', name='search_arrived')
    assert r.state == 'auto.search.done'
    a = r.handle('START', task='pick', object='toolbox')
    finish(r, a)
    assert r.m.holding == 'toolbox'
    finish(r, r.handle('START', task='place', object='toolbox'))
    assert r.m.holding == ''


def test_search_that_finds_nothing_stops_itself():
    r = RobotLogic()
    r.handle('MISSION', name='delivery')
    finish(r, r.handle('START', task='search', point=(1, 2), radius=10))
    assert r.state == 'auto.search.self_stopped'


def test_arm_pose_task_and_missing_arguments():
    r = RobotLogic()
    r.handle('MISSION', name='equipment')
    r.handle('START', task='arm')
    assert r.state == 'stopped'                           # needs a pose
    a = r.handle('START', task='arm', pose='ready')
    assert started(a)[1:] == ('arm_pose', {'pose': 'ready'})
    finish(r, a)
    assert r.state == 'auto.arm.done'


def test_delivery_link_loss_keeps_autonomy_but_stops_teleop():
    """Later delivery tasks are deliberately out of radio line of sight (1.c.ii)."""
    r = RobotLogic()
    r.handle('MISSION', name='delivery')
    r.handle('START', task='goto', point=(1, 2))
    r.handle('LINK_LOST')
    assert r.state == 'auto.goto.drive'
    r.handle('TELEOP')
    r.handle('LINK_LOST')
    assert r.state == 'stopped'


def test_driving_tasks_retry_once_by_themselves():
    r = RobotLogic(Settings(c2_gnss=(1.0, 2.0)))
    r.handle('MISSION', name='astrobiology')
    a = r.handle('START', task='return', kind='start')
    a = finish(r, a, 'FAILED', reason='Nav2 aborted')
    assert r.state == 'auto.return.driving' and started(a)[1] == 'goto_gnss'
    finish(r, a, 'FAILED', reason='Nav2 aborted')
    assert r.state == 'auto.return.self_stopped'


def test_no_drone_by_default():
    says = lambda acts: ' '.join(x[1] for x in acts if x[0] == 'say')      # noqa: E731
    assert 'drone' not in says(RobotLogic().handle('MISSION', name='delivery'))
    assert 'drone allowed' in says(RobotLogic(Settings(has_drone=True)).handle('MISSION', name='delivery'))
