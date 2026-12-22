#!/usr/bin/env python3
"""
Tests for lekiwi_audio's phrases.yaml structure and rendered audio.

Validates the config file's shape without starting any nodes, and cross-checks that every
phrase it references actually has a rendered WAV under sounds/ - catching exactly the kind of
bug a phrase edit without a rebuild would cause.
"""

import hashlib
import os

import yaml

# Resolve source package root (works with both symlink-install and regular install).
_PKG_SRC = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
_PHRASES_PATH = os.path.join(_PKG_SRC, 'config', 'phrases.yaml')
_SOUNDS_DIR = os.path.join(_PKG_SRC, 'sounds')


def _phrase_filename(phrase):
    # Must match render_phrases.phrase_filename() / indicator_node._phrase_filename().
    return hashlib.sha1(phrase.encode('utf-8')).hexdigest()[:12] + '.wav'


def _load_data():
    with open(_PHRASES_PATH) as f:
        return yaml.safe_load(f)


def _load_phrases():
    return _load_data()['services']


def _load_goal_status_phrases():
    return _load_data().get('goal_status', {})


def test_service_phrases_config():
    services = _load_phrases()
    assert isinstance(services, dict) and len(services) > 0
    for service, state_map in services.items():
        assert not service.startswith(
            '/'
        ), f'{service!r} must be relative so it follows the robot namespace'
        assert set(state_map).issubset(
            {'true', 'false'}
        ), f'{service}: unexpected keys {set(state_map) - {"true", "false"}}'
        for state, outcome_map in state_map.items():
            unexpected = set(outcome_map) - {'success', 'failure'}
            assert not unexpected, f'{service}.{state}: unexpected keys {unexpected}'
            for outcome, phrase in outcome_map.items():
                assert (
                    isinstance(phrase, str) and phrase.strip()
                ), f'{service}.{state}.{outcome}: phrase must be a non-empty string'


def test_goal_status_phrases_config():
    allowed = {'success', 'failure', 'canceled'}
    for name, outcome_map in _load_goal_status_phrases().items():
        unexpected = set(outcome_map) - allowed
        assert not unexpected, f'goal_status.{name}: unexpected keys {unexpected}'
        for outcome, phrase in outcome_map.items():
            assert (
                isinstance(phrase, str) and phrase.strip()
            ), f'goal_status.{name}.{outcome}: phrase must be a non-empty string'


def test_rendered_audio_matches_the_phrases():
    services = _load_phrases()
    phrases = {
        phrase
        for state_map in services.values()
        for outcome_map in state_map.values()
        for phrase in outcome_map.values()
    }
    for outcome_map in _load_goal_status_phrases().values():
        phrases.update(outcome_map.values())
    missing = {
        p: _phrase_filename(p)
        for p in phrases
        if not os.path.exists(os.path.join(_SOUNDS_DIR, _phrase_filename(p)))
    }
    assert (
        not missing
    ), f'{len(missing)} phrase(s) have no rendered audio - run colcon build: {missing}'
    orphaned = set(os.listdir(_SOUNDS_DIR)) - {_phrase_filename(p) for p in phrases}
    assert not orphaned, (
        f'{len(orphaned)} sound file(s) no longer match any phrase - '
        f'run colcon build: {orphaned}'
    )
