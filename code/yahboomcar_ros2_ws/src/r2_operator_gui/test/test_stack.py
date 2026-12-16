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


def test_save_ok_regex():
    m = stack.SAVE_OK.search('Converting...\nSaved Nav2 map: /home/jetson/maps/cartographer/a.yaml\n')
    assert m and m.group(1).endswith('a.yaml')


def test_map_label():
    m = {'ACTIVE_MAP_ID': '20261130_091200', 'ACTIVE_MAP_NAME': '',
         'ACTIVE_MAP_YAML': '/home/jetson/maps/cartographer/20261130_091200_clean1214.yaml'}
    assert stack.map_label(m) == '20261130_091200_clean1214'
    m['ACTIVE_MAP_NAME'] = '사무실'
    assert stack.map_label(m) == '사무실 (20261130_091200_clean1214)'
    assert stack.map_label({}) == '(없음)'
