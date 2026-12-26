"""Nico walks on pavements and only steps on a road along a crossing."""
import math
from pathlib import Path
import sys

import numpy as np
from PIL import Image
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from crossing_core import CrossingFSM, crossing_ahead  # noqa: E402
from outdoor_grid import both_ways, grid_map, mapped_crossings, open_road  # noqa: E402
from walk_route import CROSSING, FOOT, ROADWAY, SHARED, Ground, NoWalkway, far_from_traffic, plan  # noqa: E402


def street(crossings=((30.0, -11.5, 30.0, -18.5, 105),)):
    """60 x 30 m: a road along x between y = -12 and y = -18, with a pavement of 2 m on each side."""
    classes = np.zeros((120, 240), np.uint8)
    classes[40:80] = FOOT
    classes[48:72] = ROADWAY
    for x, y, u, v, _ in crossings:
        classes[48:72, int(x*4)-4:int(x*4)+4] = CROSSING
    return Ground(classes, 0.25, (0.0, 0.0), 'EPSG:32630', crossings)


def on_road(ground, walk):
    return [p for p in walk['track'] if ground.at(*p) == ROADWAY]


def test_same_side_never_steps_on_the_road():
    ground = street()
    walk = plan(ground, (5.0, -11.0), (55.0, -11.0))
    assert not walk['crossings'] and not on_road(ground, walk)


def test_other_side_goes_to_the_crossing_and_crosses_straight():
    ground = street()
    walk = plan(ground, (5.0, -11.0), (5.0, -19.0))
    assert len(walk['crossings']) == 1 and not on_road(ground, walk)
    crossing = walk['crossings'][0]
    assert crossing['unlit'] is False, 'the map does not say'
    plain = street()
    plain.unlit = [True]
    assert plan(plain, (5.0, -11.0), (5.0, -19.0))['crossings'][0]['unlit'] is True
    assert abs(crossing['x']-30.0) < 0.5 and abs(math.degrees(crossing['yaw'])+90.0) < 5.0
    plain.unlit, plain.lit = [False], [True]
    found = plan(plain, (5.0, -11.0), (5.0, -19.0))['crossings'][0]
    assert found['lit'] is True and found['unlit'] is False and crossing['lit'] is False
    # A leg of the route ends before the kerb and another starts after it.
    assert any(abs(x-30) < 1.5 and -11.8 < y < -10 for x, y in walk['points'])
    assert any(abs(x-30) < 1.5 and -20 < y < -18.2 for x, y in walk['points'])


def test_places_far_from_traffic():
    ground = street()  # the road is between y = -12 and y = -18
    assert far_from_traffic(ground, [(5.0, -11.0), (55.0, -11.0)]) == [], 'the pavement beside the road'
    away = far_from_traffic(ground, [(5.0, -4.0), (15.0, -4.0)])
    assert len(away) == 11 and away[0] == (5.0, -4.0) and away[-1] == (15.0, -4.0)
    # On the way to the road, only until 5 m before it.
    assert min(y for _, y in far_from_traffic(ground, [(30.0, -1.0), (30.0, -11.0)])) == -6.0
    ground.classes[0:8, 60:80] = SHARED  # a car park
    assert far_from_traffic(ground, [(5.0, -4.0), (15.0, -4.0)])[-1][0] < 11.0
    assert far_from_traffic(ground, [(-20.0, 10.0), (-10.0, 10.0)]) == [], 'outside of the map nothing is known'


def test_prefers_a_zebra_crossing_although_it_is_farther():
    corner, zebra = (8.0, -11.5, 8.0, -18.5, 150), (45.0, -11.5, 45.0, -18.5, 105)
    both = plan(street((corner, zebra)), (5.0, -11.0), (5.0, -19.0))
    assert [round(c['x']) for c in both['crossings']] == [45]
    assert [round(c['x']) for c in plan(street((corner,)), (5.0, -11.0), (5.0, -19.0))['crossings']] == [8]


def test_without_a_crossing_there_is_no_route():
    with pytest.raises(NoWalkway):
        plan(street(()), (5.0, -11.0), (5.0, -19.0))


def test_destination_in_the_middle_of_the_road_ends_on_the_side_of_the_door():
    ground = street()
    for door in (-5.0, -25.0):
        end = plan(ground, (5.0, -11.0), (50.0, -15.0), (50.0, door))['points'][-1]
        assert ground.at(*end) == FOOT and (end[1] > -12.0) == (door > -15.0)


def test_starting_on_the_road_leaves_by_the_shortest_way():
    ground = street(())
    walk = plan(ground, (10.0, -13.0), (55.0, -11.0))
    assert len(on_road(ground, walk))*0.25 < 2.0


def test_starting_on_the_road_uses_the_lowered_kerb_of_a_crossing():
    ground = street()
    walk = plan(ground, (22.0, -13.0), (55.0, -11.0))
    leaves = next(p for p in walk['track'] if ground.at(*p) == FOOT)
    assert abs(leaves[0]-30.0) < 2.0 and not walk['crossings']


def test_map_opens_the_road_only_around_a_robot_that_is_on_it(tmp_path):
    ground = street(())
    np.savez(tmp_path/'walkable.npz', classes=ground.classes, resolution=0.25, origin=ground.origin,
             crs=ground.crs, crossings=ground.crossings)
    pixels = np.full((120, 240, 4), 255, np.uint8)
    pixels[ground.classes == ROADWAY, :3] = 0
    Image.fromarray(pixels).save(tmp_path/'costmap_nav2.png')
    (tmp_path/'costmap_nav2.yaml').write_text(yaml.safe_dump(dict(image='costmap_nav2.png', origin=[0.0, -30.0, 0.0])))

    def image(robot):
        data = yaml.safe_load(Path(grid_map(tmp_path/'costmap_nav2.yaml', (0, 0), robot)).read_text())
        return np.array(Image.open(tmp_path/data['image']))[:, :, 0]
    assert (image((5.0, -11.0)) == pixels[:, :, 0]).all()
    opened = image((10.0, -13.0)) != pixels[:, :, 0]
    assert opened[ground.cell(10.0, -12.5)] and not opened[ground.cell(10.0, -17.0)] and not opened[ground.cell(20.0, -15.0)]


def test_stops_at_a_corner_without_white_lines():
    crossings = [dict(x=30.0, y=-11.5, yaw=-math.pi/2, length=7.0)]
    assert crossing_ahead(crossings, (30.2, -10.3, -math.pi/2)) == (pytest.approx(1.2), 7.0)
    assert crossing_ahead(crossings, (20.0, -11.0, 0.0)) is None  # walking along the pavement
    assert crossing_ahead(crossings, (30.0, -20.0, -math.pi/2)) is None  # already on the other side
    fsm = CrossingFSM()
    said = fsm.update(0.0, (30.0, -10.3, -math.pi/2), dict(crosswalk_confirmed=True, crosswalk_distance=1.2,
                      from_route=True, half_fov=1.0), dict(tracks=[], traffic_light=False))
    assert said == ['found_corner'] and fsm.phase == 'inspect'


def saved(ground, folder):
    np.savez(folder/'walkable.npz', classes=ground.classes, resolution=ground.resolution, origin=ground.origin,
             crs=ground.crs, crossings=ground.crossings)
    pixels = np.full((*ground.classes.shape, 4), 255, np.uint8)
    pixels[ground.classes == ROADWAY, :3] = 0
    Image.fromarray(pixels).save(folder/'costmap_nav2.png')
    path = folder/'costmap_nav2.yaml'
    path.write_text(yaml.safe_dump(dict(image='costmap_nav2.png', origin=[0.0, -30.0, 0.0])))
    return path


def test_the_map_of_a_route_only_opens_its_own_crossings(tmp_path):
    # With all of them open, Nav2 went round something by two crossings that nobody was watching.
    ground = street(((10.0, -11.5, 10.0, -18.5, 105), (45.0, -11.5, 45.0, -18.5, 105)))
    path = saved(ground, tmp_path)
    walk = plan(ground, (42.0, -11.0), (42.0, -19.0))
    assert [round(c['x']) for c in walk['crossings']] == [45]
    open_road(path, walk['crossings'])
    gray = np.array(Image.open(tmp_path/'costmap_nav2.png'))[:, :, 0]
    column = [gray[ground.cell(x, -15.0)] for x in (10.0, 45.0)]
    assert column == [0, 255] and gray[ground.cell(10.0, -11.0)] == 255, 'the pavement is as it was'
    # Somebody standing on the closed one gets a way out.
    opened = yaml.safe_load(Path(grid_map(path, (0, 0), (10.0, -13.0))).read_text())['image']
    assert np.array(Image.open(tmp_path/opened))[ground.cell(10.0, -12.5)][0] > 0
    open_road(path, [])
    assert not np.array(Image.open(tmp_path/'costmap_nav2.png'))[ground.classes == CROSSING][:, 0].any()


def test_without_a_route_the_crossings_of_the_map_are_known_from_both_sides(tmp_path):
    known = mapped_crossings(saved(street(), tmp_path))
    assert len(known) == 2 and all(abs(c['x']-30) < 0.3 and 5.0 < c['length'] < 6.5 for c in known)
    assert crossing_ahead(known, (30.0, -11.0, -math.pi/2))[0] == pytest.approx(1.0, abs=0.3)
    assert crossing_ahead(known, (30.0, -19.0, math.pi/2))[0] == pytest.approx(1.0, abs=0.3)
    assert crossing_ahead(known, (29.0, -11.0, math.radians(-30))) is None, 'walking past it'
    assert both_ways([dict(known[0], kind='bypass')]) == []


def fenced(gate=True):
    """The street with a fenced place on the upper pavement: from x = 20 to 40, with a gate at x = 30."""
    ground = street(())
    classes, gates = ground.classes.copy(), np.zeros(ground.classes.shape, bool)
    classes[8:40, 80:160] = FOOT  # inside
    classes[7:9, 80:160] = classes[39, 80:160] = classes[7:40, 80] = classes[7:40, 159] = 5  # the fence
    if gate:
        classes[39, 118:122], gates[39, 118:122] = FOOT, True
    return Ground(classes, 0.25, (0.0, 0.0), 'EPSG:32630', (), (), None, gates)


def test_gets_into_a_fenced_place_by_its_gate_and_otherwise_stops_as_near_as_possible():
    inside, start = (30.0, -5.0), (5.0, -11.0)
    walk = plan(fenced(), start, inside)
    assert math.dist(walk['points'][-1], inside) < 0.5 and walk['short'] == 0.0
    with pytest.raises(NoWalkway):  # what a cut in the pavement needs: it waits or looks for another way
        plan(fenced(gate=False), start, inside)
    walk = plan(fenced(gate=False), start, inside, short=40.0)
    assert fenced().at(*walk['points'][-1]) == FOOT and abs(walk['short']-5.1) < 0.4, walk['short']
    with pytest.raises(NoWalkway):
        plan(fenced(gate=False), start, inside, short=3.0)
    # The side of the street of the door still decides when that pavement can be reached.
    crossing = street()
    end = plan(crossing, start, (50.0, -15.0), (50.0, -25.0), short=40.0)
    assert end['points'][-1][1] < -18.0 and end['short'] == 0.0
    # And if it cannot, it stays on this side and says how far the door is.
    end = plan(street(()), start, (50.0, -15.0), (50.0, -25.0), short=40.0)
    assert end['points'][-1][1] > -12.0 and 12.0 < end['short'] < 14.0


def test_a_fenced_place_is_not_a_short_cut():
    ground = fenced()
    ground.classes[7:40, 80], ground.gates[24:28, 80], ground.gates[24:28, 159] = 5, True, True
    ground.classes[24:28, 80] = ground.classes[24:28, 159] = FOOT
    ground.classes[4:7, 60:180] = ground.classes[4:40, 60:63] = ground.classes[4:40, 177:180] = FOOT  # round it
    ground.classes[24:28, 60:80] = ground.classes[24:28, 160:180] = FOOT
    walk = plan(ground, (15.5, -6.5), (44.5, -6.5))
    assert not any(ground.gates[ground.cell(*p)] for p in walk['track'])
