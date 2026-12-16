from r2_operator_gui import stack


def test_parse_registry_env():
    out = ("ACTIVE_MAP_ID=20261217_081500\n"
           "ACTIVE_MAP_NAME='사무실 1층'\n"
           "ACTIVE_MAP_PBSTREAM=/home/jetson/maps/cartographer/20261217_081500.pbstream\n"
           "ACTIVE_MAP_YAML=''\n"
           "noise line\n")
    env = stack.parse_registry_env(out)
    assert env['ACTIVE_MAP_ID'] == '20261217_081500'
    assert env['ACTIVE_MAP_NAME'] == '사무실 1층'
    assert env['ACTIVE_MAP_PBSTREAM'].endswith('.pbstream')
    assert env['ACTIVE_MAP_YAML'] == ''


def test_nav_phase():
    assert stack.nav_phase('') == ''
    wait = '[2/4] Nav2...\n[대기] RViz에서 2D Pose Estimate로 로봇 위치/방향을 찍으세요\n'
    assert stack.nav_phase(wait) == 'wait_pose'
    assert stack.nav_phase(wait + '  준비됨. 맵: /x.yaml\n') == 'ready'
    # a new run after a ready one is waiting again
    assert stack.nav_phase(wait + '  준비됨. 맵: /x.yaml\n' + wait) == 'wait_pose'


def test_save_ok_regex():
    m = stack.SAVE_OK.search('Converting...\nSaved Nav2 map: /home/jetson/maps/cartographer/a.yaml\n')
    assert m and m.group(1).endswith('a.yaml')
