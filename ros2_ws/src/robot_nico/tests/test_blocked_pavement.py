"""Something cuts the pavement. A street with road for y in (0, 4), pavements of 1.5 m at both sides and walls."""
import math
from pathlib import Path
import sys

import numpy as np
from PIL import Image
import pytest

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from blocked_pavement import back_to_axis, course_at, gap_axis, gap_sides, heading_at, in_a_gap, line_up, straight_through, blockage, close_off, kerb_height, moved, place, roomiest, strip, way_round, way_up  # noqa: E402
from outdoor_grid import open_road  # noqa: E402
from walk_route import BLOCKED, CROSSING, FOOT, OTHER, ROADWAY, Ground, NoWalkway, plan  # noqa: E402

RES = 0.25


def street(calm=True, crossings=(), length=80.0):
    """Row 0 is y = 7; the south pavement is y in (-1.5, 0) and the north one (4, 5.5)."""
    y = 7.0-(np.arange(48)+0.5)*RES
    classes = np.full((48, int(length/RES)), OTHER, np.uint8)
    classes[(y > 0) & (y < 4)] = ROADWAY
    classes[((y > -1.5) & (y < 0)) | ((y > 4) & (y < 5.5))] = FOOT
    classes[(y < -1.5) | (y > 5.5)] = BLOCKED
    mask = classes == ROADWAY
    lines = []
    for x in crossings:
        column = int(x/RES)
        classes[mask[:, column], column-4:column+4] = CROSSING
        lines.append((x, -0.4, x, 4.4, 105))
    return Ground(classes, RES, (0.0, 7.0), '', lines, [True]*len(lines), mask if calm else np.zeros_like(mask))


def spot(x=40.0, long=2.0, after=True):
    return dict(at=(x, -0.75), before=(x-0.1, -0.75), after=(x+long, -0.75) if after else None, heading=0.0)


def costs(blocks, resolution=0.05, margin=0.2):
    """What Nav2 publishes for x in (0, 30), y in (-3, 3): only the pavement y in (-1.5, 0) can be used."""
    rows, columns = np.indices((120, 600))
    x, y = (columns+0.5)*resolution, -3.0+(rows+0.5)*resolution
    cost = np.where((y > -1.5+margin) & (y < 0-margin), 20, 100)
    for x0, y0, x1, y1 in blocks:
        cost[(x > x0-margin) & (x < x1+margin) & (y > y0-margin) & (y < y1+margin)] = 100
    return cost


def cut(blocks, robot=(5.0, -0.75), end=28.0):
    return blockage(costs(blocks), 0.05, (0.0, -3.0), [(0.0, -0.75), (end, -0.75)], robot)


def test_free_pavement_or_lamp_post_with_room_is_not_cut():
    assert cut([]) is None
    assert cut([(12.0, -0.9, 12.24, -0.6)]) is None or cut([(12.0, -0.9, 12.24, -0.6)])['at'][0] > 11
    assert cut([(12.0, -1.5, 12.24, -0.7)]) is None, '70 cm are left'


def test_finds_where_it_is_cut_and_where_it_goes_on():
    found = cut([(12.0, -1.5, 14.0, 0.0)])
    assert 10.8 < found['before'][0] < found['at'][0] <= 12.0
    assert 13.5 < found['after'][0] < 15.0 and abs(found['heading']) < 0.05
    assert cut([(12.0, -1.5, 14.0, 0.0)], robot=(16.0, -0.75)) is None, 'it is behind'
    assert cut([(12.0, -1.5, 31.0, 0.0)])['after'] is None, 'its end is not seen'
    assert cut([(27.6, -1.5, 28.5, 0.0)]) is None, 'the destination itself: near enough'
    back = blockage(costs([(12.0, -1.5, 14.0, 0.0)]), 0.05, (0.0, -3.0), [(28.0, -0.75), (1.0, -0.75)], (20.0, -0.75))
    assert back['at'][0] > 14.0 > back['after'][0] and abs(abs(back['heading'])-math.pi) < 0.05
    assert moved(found, 100.0, 10.0)['at'] == pytest.approx((found['at'][0]+100, found['at'][1]+10))


def test_prefers_a_zebra_crossing_to_the_road():
    ground = street(crossings=(25.0, 60.0))
    robot = (37.0, -0.75)
    closed = close_off(ground, [spot()])
    way = way_round(ground, spot(), robot)
    walk = plan(closed, robot, (70.0, -0.75), ways_round=[way])
    assert [c.get('kind') for c in walk['crossings']] == [None, None], 'two crossings nearby'
    far = plan(close_off(street(crossings=(2.0, 79.0)), [spot()]), robot, (70.0, -0.75), ways_round=[way])
    assert [c.get('kind') for c in far['crossings']] == ['bypass'], 'much longer'


def test_goes_round_by_the_road_only_where_people_have_priority():
    robot = (37.0, -0.75)
    ground = street()
    way = way_round(ground, spot(), robot)
    assert way['side'] == 1 and way['start'][0] == pytest.approx(38.4) and way['end'][0] == pytest.approx(50.4)
    walk = plan(close_off(ground, [spot()]), robot, (70.0, -0.75), ways_round=[way])
    crossing, = walk['crossings']
    assert crossing['kind'] == 'bypass' and crossing['unlit'] and crossing['side'] == 1
    assert 11.0 < crossing['length'] < 13.0 and abs(crossing['yaw']) < 0.1
    assert way_round(street(calm=False), spot(), robot) is None, 'a normal street'
    assert way_round(ground, spot(after=False), robot) is None, 'its end is not seen'
    assert way_round(ground, spot(long=20.0), robot) is None, 'too long'
    with pytest.raises(NoWalkway):
        plan(close_off(street(calm=False), [spot()]), robot, (70.0, -0.75))


def test_the_other_way_along_the_street_and_already_beside_it():
    back = dict(at=(42.0, -0.75), before=(42.1, -0.75), after=(40.0, -0.75), heading=math.pi)
    way = way_round(street(), back, (42.6, -0.75))
    assert way['side'] == -1 and way['start'][0] == pytest.approx(42.9) and way['end'][0] == pytest.approx(30.9)


def test_a_road_with_a_busy_piece_is_not_used():
    ground = street()
    ground.calm[:, int(41.0/RES):] = False
    assert way_round(ground, spot(), (37.0, -0.75)) is None


def test_goes_down_the_kerb_straight():
    # The dog of Gazebo went down askew, stopped with two legs on each side, turned and fell.
    ground = street()
    way = way_round(ground, spot(), (38.4, -0.75))
    walk = plan(close_off(ground, [spot()]), (38.4, -0.75), (60.0, -0.75), ways_round=[way])
    crossing = walk['crossings'][0]
    k = next(k for k, p in enumerate(walk['points']) if p == crossing['down'])
    (x, y), (u, v) = walk['points'][k-1], walk['points'][k]
    assert abs(math.degrees(math.atan2(v-y, u-x))-90) < 15 and 0.7 < v < 1.3, 'straight, with the whole body on the road'
    assert 40.0-u > 1.2, 'and with room to turn before what cuts the pavement'
    assert walk['points'][k+1] == crossing['beside'] and walk['points'][k+1][1] == pytest.approx(v), 'along the pavement'
    assert walk['points'][k+2][1] < 0, 'and then back to it'


def test_goes_back_up_as_soon_as_the_pavement_beside_is_free():
    # In Gazebo it went on for 5 m by the road, and then turned on the edge of the kerb and fell.
    way = way_round(street(), spot(), (38.4, -0.75))
    way = dict(way, x=way['start'][0], y=way['start'][1], yaw=0.0)
    assert way['cut'] == pytest.approx(1.6) and way['free'] == pytest.approx(3.6)
    assert place(way, 40.0, 0.9) == (pytest.approx(1.6), pytest.approx(0.9, abs=0.15))

    def cost(x, y):  # the skip is at x in (40, 42) with the size of the body around, and the wall is at y = -1.6
        return 100 if 39.8 < x < 42.2 and y < 0.2 or y < -1.3 else 88 if y > -0.25 else 60+int(20*max(0.0, -0.75-y))
    assert way_up(way, 38.4, 0.9, cost) is None, 'where it has just gone down'
    assert way_up(way, 41.0, 0.9, cost) is None and way_up(way, 42.2, 0.9, cost) is None, 'still beside it'
    x, y, yaw = way_up(way, 42.6, 0.9, cost)
    assert y == pytest.approx(-0.75, abs=0.06) and 43.0 < x < 44.0 and math.degrees(yaw) == pytest.approx(-55)
    assert way_up(way, 42.6, 0.9, lambda x, y: cost(x, y) if x < 43.0 else 100) is None, 'something else a bit further on'
    # In Gazebo the line of the route went 45 cm from a wall: there is room a bit nearer the kerb.
    x, y, yaw = way_up(way, 42.6, 0.9, lambda x, y: 100 if y < -0.7 else cost(x, y))
    assert -0.7 < y < -0.4
    assert way_up(way, 42.6, -0.75, cost) is None, 'it is already up'


def test_waits_where_there_is_most_room():
    # The pavement of Gazebo: kerb at 0, wall at 1.5, and the line of the route at 1.03.
    def cost(x, y):
        return 100 if y < 0 or y > 1.5 else int(max(50, 99-80*(min(y, 1.5-y)-0.2)))
    assert roomiest(5.0, 1.03, 0.0, cost) == (5.0, pytest.approx(0.78, abs=0.06))
    assert roomiest(5.0, 1.03, math.pi, cost)[1] == pytest.approx(0.78, abs=0.06), 'walking the other way'
    assert roomiest(5.0, 0.75, 0.0, cost)[1] == pytest.approx(0.75, abs=0.06), 'already in the middle'
    assert roomiest(5.0, 1.0, 0.0, lambda x, y: 100 if 0 < y < 0.5 else 60 if y > 0 else 1)[1] > 0.5, 'not across a kerb'


def test_opens_only_the_road_beside_the_cut():
    ground = street()
    way = way_round(ground, spot(), (37.0, -0.75))
    crossing, = plan(close_off(ground, [spot()]), (37.0, -0.75), (70.0, -0.75), ways_round=[way])['crossings']
    rows, columns = np.nonzero(strip(ground, crossing))
    x, y = (columns+0.5)*RES, 7.0-(rows+0.5)*RES
    assert 37.4 < x.min() < 38.0 and x.max() < 51.0 and y.min() > 0 and y.max() < 2.3
    assert not strip(street(calm=False), crossing).any()


def test_beside_the_open_road_the_middle_of_the_pavement_is_the_cheapest(tmp_path):
    # It came back from the road and walked for 5 m along the edge of the kerb: only the houses pushed it.
    ground = street()
    np.savez(tmp_path/'walkable.npz', classes=ground.classes, resolution=RES, origin=ground.origin, crs='',
             crossings=np.empty((0, 5)), unlit=[], calm=ground.calm)
    gray = np.where(np.isin(ground.classes, (ROADWAY, BLOCKED)), 0, 254).astype(np.uint8)
    Image.fromarray(np.dstack([gray]*3+[np.full_like(gray, 255)])).save(tmp_path/'costmap_nav2.png')
    (tmp_path/'costmap_nav2.yaml').write_text('image: costmap_nav2.png\n')
    way = dict(way_round(ground, spot(), (30.0, -0.75)), kind='bypass')
    open_road(tmp_path/'costmap_nav2.yaml', [dict(x=way['start'][0], y=way['start'][1], yaw=0.0, length=math.dist(
        way['start'], way['end']), kind='bypass', side=way['side'], kerb=way['kerb'])])
    gray = np.array(Image.open(tmp_path/'costmap_nav2.png'))[:, :, 0].astype(int)

    def cost(y):  # with what the houses at y = -1.5 add in Nav2
        return max(254-gray[ground.cell(40.0, y)], 252*math.exp(-1.2*(y+1.5-0.165)))
    assert 100 < cost(0.6) < 200 and gray[ground.cell(40.0, 0.6)] > 3, 'the road is open, and dear'
    assert min(cost(-0.6), cost(-0.9)) < min(cost(-0.1), cost(0.6))-15 and cost(-0.6) < cost(-1.4)
    assert gray[ground.cell(20.0, -0.1)] == 254 and gray[ground.cell(20.0, 0.6)] == 0, 'only beside what is cut'


def test_a_blocked_crossing_is_not_used_again():
    ground = street(crossings=(25.0, 60.0))
    on_it = dict(at=(25.0, 0.5), before=(25.0, 0.3), after=None, heading=math.pi/2)
    closed = close_off(ground, [on_it])
    assert len(closed.crossings) == 1 and closed.crossings[0][0] == 60.0 and len(closed.unlit) == 1
    walk = plan(closed, (25.0, -0.75), (25.0, 4.75))
    assert [round(c['x']) for c in walk['crossings']] == [60]


def cloud(kerb, slope=0.0, noise=0.01, tilt=0.0, seed=0):
    """Rings of a LiDAR 40 cm over a pavement whose kerb is 70 cm to the left."""
    rng, height = np.random.default_rng(seed), 0.40
    angles, down = np.meshgrid(np.radians(np.arange(-180, 180, 0.5)), np.radians(np.arange(4, 60, 1.5)))
    points = []
    for a, d in zip(angles.ravel(), down.ravel()):
        for drop, low, high in ((0.0, -math.inf, 0.7), (kerb, 0.7, math.inf)):
            r = (height+drop)/math.tan(d)
            y = r*math.sin(a)
            if low <= y < high:
                points.append((r*math.cos(a), y, -0.32-drop-slope*y))
                break
        else:
            points.append((0.7/math.tan(a), 0.7, -0.32-kerb/2))  # the face of the kerb
    points = np.array(points)+rng.normal(0, noise, (len(points), 3))
    points[:, 2] += tilt*points[:, 1]
    return points


@pytest.mark.parametrize('kerb', [0.0, 0.03, 0.08, 0.14, 0.18])
@pytest.mark.parametrize('slope, tilt', [(0.0, 0.0), (0.02, 0.0), (0.02, 0.03)])
def test_measures_the_kerb(kerb, slope, tilt):
    for seed in range(3):
        assert abs(kerb_height(cloud(kerb, slope, tilt=tilt, seed=seed))-kerb) < 0.03


def test_a_kerb_that_is_not_seen_is_unknown():
    points = cloud(0.1)
    assert kerb_height(points[points[:, 1] < 0.6]) is None
    assert kerb_height(np.empty((0, 3))) is None


def test_crosses_straight_from_the_middle_of_one_pavement_to_the_other():
    walk = plan(street(calm=False, crossings=(40.0,)), (30.0, -0.75), (50.0, 4.75))
    crossing, = walk['crossings']
    assert math.dist(crossing['foot'], (40.0, -0.75)) < 0.4 and math.dist(crossing['landing'], (40.0, 4.75)) < 0.4
    assert abs(crossing['foot'][0]-crossing['landing'][0]) < 0.3, 'straight across'
    k = walk['points'].index(crossing['foot'])
    assert walk['points'][k+1] == crossing['landing']


def test_without_room_in_front_of_a_crossing_the_route_is_as_before():
    ground = street(calm=False, crossings=(40.0,))
    y = 7.0-(np.arange(48)+0.5)*RES
    ground.classes[(y > 4.5) & (y < 5.5)] = BLOCKED  # the other pavement has half a metre
    try:
        crossing, = plan(ground, (30.0, -0.75), (50.0, 4.25))['crossings']
    except NoWalkway:
        return
    assert 'foot' not in crossing and 'landing' not in crossing


def gap(x, y):
    """A lamp post at (0, 0) and a wall at y = 0.75: cost for the centre of a body that needs 0.2 m at each side."""
    return 100 if math.hypot(x, y) < 0.27 or y > 0.55 or y < -0.42 else 20


def test_the_middle_of_a_gap_is_found_from_a_jammed_place():
    x, y = gap_axis(-0.35, 0.33, 0.0, gap)
    assert abs(y-0.41) < 0.06 and abs(x) < 0.3
    assert gap_axis(-0.35, 0.33, 0.0, lambda x, y: 100) is None


def test_gets_in_line_before_a_narrow_gap():
    x, y, gx, gy = line_up((-3.0, 0.0, 0.0), 0.0, gap)
    assert abs(y-gy) < 0.16 and abs(gy-0.41) < 0.06 and -1.9 < x < -1.4 and abs(gx) < 0.3
    assert line_up((-3.0, 0.41, 0.0), 0.0, gap)[0] < -1.4, 'in line, but still far'
    assert line_up((-1.7, 0.36, 0.1), 0.0, gap)[:2] == (-1.7, 0.36), 'it can start from here'
    assert line_up((-1.7, 0.36, 0.6), 0.0, gap) is None, 'too askew, and too near to go to the place before it'
    assert line_up((-1.0, 0.0, 0.0), 0.0, gap) is None, 'too late'
    assert line_up((-3.0, 0.0, 0.0), 0.0, lambda x, y: 100 if abs(y) > 0.5 else 20) is None, 'a normal pavement'
    turned = line_up((0.0, -3.0, math.pi/2), math.pi/2, lambda x, y: gap(y, -x))
    assert abs(turned[0]+0.41) < 0.16 and -1.9 < turned[1] < -1.4


def test_between_the_post_and_the_wall_better_than_by_the_kerb():
    def cost(x, y):  # a post at (0, 0): 20 cm for the centre by the kerb, y < 0, and 10 by the wall
        return 100 if abs(x) < 0.25 and not (0.3 < y < 0.42 or -0.52 < y < -0.28) or abs(y) > 0.55 else 20
    assert line_up((-3.0, 0.0, 0.0), 0.0, cost)[3] < 0
    assert line_up((-3.0, 0.0, 0.0), 0.0, cost, road=lambda x, y: y < -0.7)[3] > 0


def lidar(x, y, yaw):
    """What the LiDAR sees, in the axes of the body, of a lamp post at (0, 0) and a wall at y = 0.7: 60 cm between them."""
    post = [[0.1*math.cos(a), 0.1*math.sin(a)] for a in np.arange(0, 2*math.pi, 0.2)]
    points = np.array(post+[[a, 0.7] for a in np.arange(-3, 3, 0.03)])-[x, y]
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[c, -s], [s, c]])


def test_the_lidar_sees_both_sides_of_a_gap():
    for x, y, yaw in ((-1.6, 0.4, 0.0), (-1.2, 0.5, -0.3), (-0.2, 0.42, 0.05)):
        side, width = gap_sides(lidar(x, y, yaw), yaw, -x, 0.36-y)
        assert abs(side-(0.4-y)) < 0.02 and abs(width-0.6) < 0.02, (x, y, yaw)
    assert gap_sides(lidar(-3.0, 0.4, 0.0), 0.0, 1.0, 0.0) is None, 'only the wall'


def test_goes_straight_through_a_gap_without_touching_its_sides():
    for x, y, yaw in ((-1.6, 0.4, 0.0), (-2.0, 0.25, 0.3), (-1.6, 0.5, -0.3), (-1.3, 0.3, 0.2)):
        aside = lean = 0.0
        for _ in range(600):
            v, w = straight_through(-x, 0.4-y, yaw)
            x, y, yaw = x+v*math.cos(yaw)*0.05, y+v*math.sin(yaw)*0.05, yaw+w*0.05
            if x > -0.5:
                aside, lean = max(aside, abs(y-0.4)), max(lean, abs(yaw))
            if x > 0.65:
                break
        assert x > 0.65 and aside < 0.03 and lean < 0.08, (aside, lean)


def test_what_is_a_narrow_gap():
    assert in_a_gap(-0.35, 0.33, 0.0, gap) and in_a_gap(0.4, 0.41, 0.0, gap)
    assert not in_a_gap(-2.5, 0.0, 0.0, gap), 'still far'
    assert not in_a_gap(-0.5, 0.0, 0.0, lambda x, y: 100 if x > 0 else 20), 'cut from side to side'


def test_goes_back_onto_the_middle_of_the_gap_and_looks_along_it():
    for y, yaw in ((0.32, 0.35), (0.5, -0.3), (0.41, 0.0), (0.2, 0.5)):
        x = -0.35
        for _ in range(int(1.2/0.15/0.05)):
            v, w = back_to_axis((x, y, yaw), (0.0, 0.41, 0.0))
            assert v == -0.15
            x, y, yaw = x+v*math.cos(yaw)*0.05, y+v*math.sin(yaw)*0.05, yaw+w*0.05
        assert abs(y-0.41) < 0.06 and abs(yaw) < 0.1, (y, yaw)


def test_direction_of_the_nearest_stretch_of_the_route():
    route = [(0, 0), (10, 0), (10, 10), (10, 10)]
    assert heading_at(route, 4, 0.5) == 0 and abs(heading_at(route, 10.5, 6)-math.pi/2) < 1e-9



def test_the_direction_of_the_pavement_is_not_the_one_of_a_short_stretch_after_a_corner():
    # Seen in the trip to the bakery: a stretch of 1 m, 14 degrees askew, and then 37 m straight.
    route = [(-6.0, -10.6), (0.23, -10.67), (-0.02, -11.71), (-0.02, -48.32)]
    down = -math.pi/2
    assert abs(heading_at(route, 0.1, -11.2)-down) > 0.2 and abs(course_at(route, 0.1, -11.2)-down) < 0.1
    assert abs(course_at(route, 0.0, -30.0)-down) < 1e-6 and abs(course_at(route, 0.0, -48.2)-down) < 1e-6  # and at the end
    assert abs(course_at(route, -6.0, -10.6)) < 0.05


def test_does_not_go_through_a_gap_that_leads_off_the_pavement():
    # Free 20 cm at each side of the axis until 30 cm after the gap; then the kerb cuts across.
    lane = lambda until: lambda x, y: 0 if abs(y) < (0.1 if 2.0 < x < 2.4 else 0.5) and x < until else 100  # noqa: E731
    assert line_up((0.4, 0.0, 0.0), 0.0, lane(9.0)) is not None
    assert line_up((0.4, 0.0, 0.0), 0.0, lane(2.6)) is None
