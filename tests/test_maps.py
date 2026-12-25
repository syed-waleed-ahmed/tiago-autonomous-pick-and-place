"""The recorded map and station poses can be used in place of an own run."""

from pathlib import Path

import yaml

MAPS = Path(__file__).parents[1] / 'maps'


def load(name):
    return yaml.safe_load((MAPS / name).read_text(encoding='utf-8'))


def test_the_map_file_names_an_image_in_the_repository():
    assert (MAPS / load('map.yaml')['image']).is_file()


def test_the_station_poses_have_what_task_3_reads():
    poses = load('found_markers.yaml')
    for marker in ('marker_26', 'marker_238'):
        assert {'x', 'y', 'qz', 'qw'} <= poses[marker].keys()
