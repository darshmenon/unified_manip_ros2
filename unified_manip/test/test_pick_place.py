from unified_manip.pick_place.grasp import pick_place_steps


def test_sequence():
    q = [1.0, 0.0, 0.0, 0.0]
    steps = pick_place_steps([0.4, 0.0, 0.05], q, [0.3, -0.3, 0.05], q, approach=0.1, grasp_depth=0.02, lift=0.1)
    assert [s.name for s in steps] == ['open', 'pre_grasp', 'grasp', 'lift', 'pre_place', 'place', 'retreat']
    z = {s.name: s.position[2] for s in steps if s.position}
    assert z['pre_grasp'] > z['grasp'] and z['lift'] > z['grasp']
    assert abs(z['grasp'] - 0.03) < 1e-9          # 2 cm below the top
    assert [s.gripper for s in steps if s.gripper] == ['open', 'close', 'open']


def test_tcp_offset_raises_tool_frame():
    q = [1.0, 0.0, 0.0, 0.0]
    a = pick_place_steps([0, 0, 0.05], q, [0, 0, 0.05], q, tcp_offset=0.1)
    b = pick_place_steps([0, 0, 0.05], q, [0, 0, 0.05], q)
    assert abs(a[2].position[2] - b[2].position[2] - 0.1) < 1e-9
