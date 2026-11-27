"""Windows camera streams offered in the GUI's camera list."""
import socket

import pytest

from fastener_detector.video_source_node import parse_stream_cameras, stream_is_up


def test_names_and_addresses_are_read_in_order():
    text = 'Fastener=http://localhost:8082/video; Overhead=http://localhost:8081/video'
    assert parse_stream_cameras(text) == [('Fastener', 'http://localhost:8082/video'),
                                          ('Overhead', 'http://localhost:8081/video')]


def test_only_the_first_equals_sign_splits_an_entry():
    assert parse_stream_cameras('Cam=http://host/video?id=2') == [
        ('Cam', 'http://host/video?id=2')]


@pytest.mark.parametrize('text', ['', '   ', ' ; ;'])
def test_empty_setting_means_no_streams(text):
    assert parse_stream_cameras(text) == []


@pytest.mark.parametrize('text', ['no equals sign', '=http://host/video', 'Name='])
def test_bad_entry_is_reported(text):
    with pytest.raises(ValueError, match='want name=url'):
        parse_stream_cameras(text)


def test_running_stream_is_up():
    with socket.socket() as server:
        server.bind(('127.0.0.1', 0))
        server.listen()
        assert stream_is_up(f'http://localhost:{server.getsockname()[1]}/video')


def test_stopped_stream_is_not_up():
    with socket.socket() as unused:
        unused.bind(('127.0.0.1', 0))
        port = unused.getsockname()[1]
    assert not stream_is_up(f'http://localhost:{port}/video')


def test_bad_address_is_not_up():
    assert not stream_is_up('http://localhost:notaport/video')
