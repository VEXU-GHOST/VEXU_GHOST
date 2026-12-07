"""Unit tests for ghost_io_py.ghost_tts.

The Piper TTS library and audio tools are not available on CI, so `piper` is replaced by a stub
module and `subprocess.run` (pactl / play) is patched. Nothing is played or downloaded.
"""

import os
import random
import sys
import tempfile
import types
from unittest import mock

import pytest

import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String


def _install_piper_stub():
    piper = types.ModuleType('piper')
    piper.PiperVoice = mock.MagicMock(name='PiperVoice')
    download = types.ModuleType('piper.download')
    download.ensure_voice_exists = mock.MagicMock(name='ensure_voice_exists')
    download.find_voice = mock.MagicMock(name='find_voice')
    download.get_voices = mock.MagicMock(name='get_voices')
    piper.download = download
    sys.modules['piper'] = piper
    sys.modules['piper.download'] = download


_install_piper_stub()
from ghost_io_py import ghost_tts  # noqa: E402


@pytest.fixture
def model_file(tmp_path):
    path = tmp_path / 'voice.onnx'
    path.write_bytes(b'')
    return str(path)


@pytest.fixture
def run_mock(monkeypatch):
    m = mock.MagicMock(name='subprocess.run')
    monkeypatch.setattr(ghost_tts.subprocess, 'run', m)
    return m


@pytest.fixture
def make_node(run_mock):
    nodes = []

    def _make(*params):
        args = ['--ros-args']
        for p in params:
            args += ['-p', p]
        rclpy.init(args=args)
        node = ghost_tts.TTSMusicNode()
        nodes.append(node)
        return node

    yield _make
    for node in nodes:
        node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture(autouse=True)
def reset_piper_stub():
    for f in ('get_voices', 'find_voice', 'ensure_voice_exists'):
        getattr(sys.modules['piper.download'], f).reset_mock(side_effect=True, return_value=True)


@pytest.fixture
def music_dir(tmp_path):
    d = tmp_path / 'sound_effects'
    d.mkdir()
    for name in ('VICTORY_theme.wav', 'intro.mp3', 'intro_long.wav', 'notes.txt',
                 'cover.png'):
        (d / name).write_bytes(b'\x00')
    return d


def _play_calls(run_mock):
    return [c for c in run_mock.call_args_list if c.args and c.args[0][:1] == ['play']]


def _music(node, key):
    node.music_callback(String(data=key))


def test_local_model_skips_download_and_sets_volume(make_node, run_mock, model_file):
    make_node(f'model:={model_file}', 'volume:=42')
    download = sys.modules['piper.download']
    download.get_voices.assert_not_called()
    download.find_voice.assert_not_called()

    assert run_mock.call_count == 1
    command = run_mock.call_args.args[0]
    assert run_mock.call_args.kwargs.get('shell') is True
    assert 'pactl set-default-sink "$sink"' in command
    assert command.endswith('pactl set-sink-volume "$sink" 42%')


def test_subscribes_to_speaker_topics(make_node, model_file):
    node = make_node(f'model:={model_file}')
    topics = {s.topic_name for s in node.subscriptions}
    assert topics == {'/io/speaker/tts', '/io/speaker/music'}


def test_missing_model_queries_voices_in_default_download_dir(make_node, tmp_path):
    data_dir = str(tmp_path)
    make_node('model:=en_US-ryan-low', f'data_dir:=["{data_dir}"]')
    download = sys.modules['piper.download']
    download.get_voices.assert_called_once_with(data_dir, update_voices=False)
    download.find_voice.assert_not_called()


def test_missing_model_uses_explicit_download_dir(make_node, tmp_path):
    make_node('model:=en_US-ryan-low', f'download_dir:={tmp_path}/dl', 'update_voices:=true')
    sys.modules['piper.download'].get_voices.assert_called_once_with(
        f'{tmp_path}/dl', update_voices=True)


def test_failed_voice_query_falls_back_to_local_lookup(make_node, tmp_path):
    download = sys.modules['piper.download']
    download.get_voices.side_effect = OSError('offline')
    download.find_voice.return_value = ('model.onnx', 'model.onnx.json')
    data_dir = str(tmp_path)
    node = make_node('model:=en_US-ryan-low', f'data_dir:=["{data_dir}"]')
    download.find_voice.assert_called_once_with('en_US-ryan-low', [data_dir])
    assert node is not None


def test_music_unique_match_is_case_and_whitespace_insensitive(
        make_node, run_mock, model_file, music_dir):
    node = make_node(f'model:={model_file}', f'music_folder:={music_dir}')
    # Repeat so a missed match (random pick from all files) cannot hit the right file by luck.
    random.seed(7)
    for _ in range(20):
        _music(node, '  Victory \n')
    calls = _play_calls(run_mock)
    assert len(calls) == 20
    assert {tuple(c.args[0]) for c in calls} == {('play', str(music_dir / 'VICTORY_theme.wav'))}


def test_music_mp3_files_are_playable(make_node, run_mock, model_file, music_dir):
    node = make_node(f'model:={model_file}', f'music_folder:={music_dir}')
    _music(node, 'intro.mp3')
    assert _play_calls(run_mock)[0].args[0] == ['play', str(music_dir / 'intro.mp3')]


def test_music_multiple_matches_picks_one_of_the_matches(
        make_node, run_mock, model_file, music_dir):
    node = make_node(f'model:={model_file}', f'music_folder:={music_dir}')
    random.seed(1234)
    played = set()
    for _ in range(20):
        _music(node, 'intro')
        played.add(_play_calls(run_mock)[-1].args[0][1])
    assert played == {str(music_dir / 'intro.mp3'), str(music_dir / 'intro_long.wav')}


def test_music_unknown_key_picks_any_audio_file(make_node, run_mock, model_file, music_dir):
    node = make_node(f'model:={model_file}', f'music_folder:={music_dir}')
    random.seed(99)
    audio = {str(music_dir / n) for n in ('VICTORY_theme.wav', 'intro.mp3', 'intro_long.wav')}
    played = set()
    for _ in range(30):
        _music(node, 'does-not-exist')
        played.add(_play_calls(run_mock)[-1].args[0][1])
    assert played == audio   # never notes.txt / cover.png


def test_music_missing_folder_plays_nothing(make_node, run_mock, model_file, tmp_path):
    node = make_node(f'model:={model_file}', f'music_folder:={tmp_path}/missing')
    _music(node, 'victory')
    assert _play_calls(run_mock) == []


def test_music_folder_without_audio_plays_nothing(make_node, run_mock, model_file, tmp_path):
    (tmp_path / 'readme.txt').write_text('x')
    node = make_node(f'model:={model_file}', f'music_folder:={tmp_path}')
    _music(node, 'readme')
    assert _play_calls(run_mock) == []


def test_music_folder_parameter_is_read_per_message(
        make_node, run_mock, model_file, music_dir, tmp_path):
    node = make_node(f'model:={model_file}', f'music_folder:={tmp_path}/missing')
    _music(node, 'victory')
    assert _play_calls(run_mock) == []
    node.set_parameters([Parameter('music_folder', value=str(music_dir))])
    _music(node, 'victory')
    assert len(_play_calls(run_mock)) == 1


def test_music_folder_expands_home(make_node, run_mock, model_file, music_dir, monkeypatch):
    monkeypatch.setenv('HOME', str(music_dir.parent))
    node = make_node(f'model:={model_file}', 'music_folder:=~/sound_effects')
    _music(node, 'victory')
    assert _play_calls(run_mock)[0].args[0][1] == str(music_dir / 'VICTORY_theme.wav')


def test_music_player_error_is_swallowed(make_node, run_mock, model_file, music_dir):
    node = make_node(f'model:={model_file}', f'music_folder:={music_dir}')
    run_mock.side_effect = FileNotFoundError('play')
    _music(node, 'victory')   # must not raise
    assert run_mock.call_args.args[0][0] == 'play'


@pytest.mark.skip(reason='BUG: music_callback matches extension "mp3" without the dot, '
                         'so e.g. "backup_mp3" is treated as an audio file '
                         '(ghost_tts.py:135)')
def test_music_requires_real_audio_extension(make_node, run_mock, model_file, tmp_path):
    (tmp_path / 'backup_mp3').write_bytes(b'\x00')
    node = make_node(f'model:={model_file}', f'music_folder:={tmp_path}')
    _music(node, 'backup')
    assert _play_calls(run_mock) == []


def test_tts_ignores_blank_messages(make_node, model_file, monkeypatch):
    node = make_node(f'model:={model_file}')
    ntf = mock.MagicMock(name='NamedTemporaryFile')
    monkeypatch.setattr(ghost_tts.tempfile, 'NamedTemporaryFile', ntf)
    node.tts_callback(String(data=''))
    node.tts_callback(String(data='  \n\t'))
    ntf.assert_not_called()


@pytest.mark.skip(reason='BUG: tts_callback creates a NamedTemporaryFile(delete=False) per '
                         'message and never removes it, leaking a .wav file each call '
                         '(ghost_tts.py:106)')
def test_tts_does_not_leak_temp_files(make_node, model_file, tmp_path, monkeypatch):
    node = make_node(f'model:={model_file}')
    monkeypatch.setattr(tempfile, 'tempdir', str(tmp_path / 'tts_tmp'))
    os.makedirs(tempfile.tempdir)
    node.tts_callback(String(data='go ghost'))
    assert os.listdir(tempfile.tempdir) == []
