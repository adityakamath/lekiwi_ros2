"""Tests for the files that a switch to localization saves, and for clearing the map."""

import asyncio
from unittest.mock import AsyncMock, MagicMock, patch

from lekiwi_navigation.slam_swap import is_saved, MAP_FILES, map_stem, merge_save, SlamSwap
import pytest
import yaml


def _write_save(folder, stem, tag):
    folder.mkdir()
    for ext in MAP_FILES:
        (folder / f'{stem}{ext}').write_text(tag)
    (folder / f'{stem}.yaml').write_text(f'image: {stem}.pgm\nresolution: 0.05\n')
    (folder / 'starting_pose.yaml').write_text(f'x: 0\ny: 0\ntheta: 0\n# {tag}\n')


def test_a_map_counts_as_saved_only_with_every_file_filled(tmp_path):
    _write_save(tmp_path / 'save', 'map', 'x')
    assert is_saved(str(tmp_path / 'save'))
    (tmp_path / 'save' / 'map.posegraph').write_text('')
    assert not is_saved(str(tmp_path / 'save'))


def test_merge_keeps_the_names_every_old_version_and_the_filters(tmp_path):
    origin = tmp_path / 'room'
    _write_save(origin, 'room', 'first')
    (origin / 'filters').mkdir()
    for name in ('second', 'third'):
        _write_save(tmp_path / name, 'map', name)
        merge_save(str(tmp_path / name), str(origin))
        assert not (tmp_path / name).exists()
    assert map_stem(str(origin)) == 'room'
    assert (origin / 'room.pgm').read_text() == 'third'
    assert (origin / 'previous' / 'second' / 'room.pgm').read_text() == 'first'
    assert (origin / 'previous' / 'third' / 'room.pgm').read_text() == 'second'
    assert yaml.safe_load((origin / 'room.yaml').read_text())['image'] == 'room.pgm'
    assert (origin / 'filters').is_dir()


def _swap(folder):
    swap = SlamSwap(MagicMock())
    swap._folder = folder
    for name in ('save', 'call', 'wait', 'sleep', 'pose'):
        setattr(swap._node, name, AsyncMock())
    return swap


def _fake_save(swap, tmp_path, name):
    def save():
        folder = tmp_path / name
        _write_save(folder, 'map', name)
        return str(folder)
    swap._node.save.side_effect = save


def test_save_makes_a_new_map_only_while_there_is_none(tmp_path):
    swap = _swap('')
    _fake_save(swap, tmp_path, 'first')
    assert asyncio.run(swap._save()) == 'New map saved'
    _fake_save(swap, tmp_path, 'second')
    assert asyncio.run(swap._save()) == 'Current map overwritten'
    assert swap._folder == str(tmp_path / 'first')
    assert (tmp_path / 'first' / 'map.pgm').read_text() == 'second'


def test_no_save_while_localizing_not_even_when_switching_back():
    swap = _swap('/maps/room')
    swap.localizing = True
    response = asyncio.run(swap.handle_save(MagicMock(data=True), MagicMock()))
    assert not response.success and response.message == 'Save map works in Mapping only'
    swap.stop_slam, swap._start_slam = AsyncMock(), AsyncMock()
    assert asyncio.run(swap._to_mapping()) == 'Switched to Mapping'
    swap._node.save.assert_not_awaited()


def test_clear_empties_the_map_while_mapping_and_reloads_it_while_localizing():
    swap = _swap('/maps/room')
    swap._node.call.return_value = MagicMock(result=0)
    assert asyncio.run(swap._handle_clear(None, MagicMock())).success
    assert swap._folder == ''

    swap._node.call.reset_mock()
    swap.localizing, swap._folder = True, '/maps/room'
    swap.stop_slam, swap._start_slam = AsyncMock(), AsyncMock()
    assert asyncio.run(swap._handle_clear(None, MagicMock())).success
    swap._start_slam.assert_awaited_once_with('localization', swap._node.pose.return_value)
    swap._node.call.assert_not_awaited()  # the reset service would empty the saved map's graph
    assert swap._folder == '/maps/room'


def _start(exits):
    """Start slam_toolbox with one faked process per entry of `exits`: its exit code, or None."""
    swap = _swap('/maps/room')
    swap.stop_slam = AsyncMock()
    swap._node.get_parameter.return_value.value = 'map'
    children = [MagicMock(**{'poll.return_value': code}) for code in exits]
    # A process that exited never answers.
    swap._node.wait.side_effect = lambda *_: swap._child.poll() is None
    with patch('subprocess.Popen', side_effect=children) as popen, \
            patch('lekiwi_navigation.slam_swap.get_package_prefix', return_value='/opt'), \
            patch('lekiwi_navigation.slam_swap.get_package_share_directory', return_value='/opt'):
        asyncio.run(swap._start_slam('mapping', (0.0, 0.0, 0.0)))
    return popen


def test_a_node_that_crashes_at_start_is_started_once_more():
    assert _start([-11, None]).call_count == 2


def test_a_second_crash_is_reported():
    with pytest.raises(RuntimeError, match='crashed'):
        _start([-11, -11])
