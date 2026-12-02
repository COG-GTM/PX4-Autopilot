#!/usr/bin/env python3
"""
Tests for upload_log.py against a local stand-in for the Flight Review server.

Usage:
  pip install pytest requests six
  python3 -m pytest Tools/test_upload_log.py
"""

import os
import subprocess
import sys
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

import pytest

SUBPROCESS_TIMEOUT_S = 60  # far above a local upload, only stops a hung run
UPLOAD_LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'upload_log.py')


class UploadHandler(BaseHTTPRequestHandler):
    """Answers each upload with the response registered for the file name."""

    def do_POST(self):
        request_body = self.rfile.read(int(self.headers['Content-Length']))
        self.server.upload_count += 1

        for file_name, (status, location, body) in self.server.responses.items():
            if file_name.encode() in request_body:
                break
        else:
            status, location, body = 500, None, 'unexpected file'

        self.send_response(status)
        if location is not None:
            self.send_header('Location', location)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body.encode())

    def log_message(self, format, *args):
        pass


@pytest.fixture
def server():
    httpd = HTTPServer(('127.0.0.1', 0), UploadHandler)
    httpd.responses = {}
    httpd.upload_count = 0
    thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    thread.start()
    yield httpd
    httpd.shutdown()
    httpd.server_close()


def upload(server, tmp_path, responses):
    """Run upload_log.py on one file per entry of responses, in order."""
    server.responses = responses
    files = []
    for file_name in responses:
        path = tmp_path / file_name
        path.write_bytes(b'ULog')
        files.append(str(path))

    return subprocess.run(
        [sys.executable, UPLOAD_LOG, '--quiet', '--source', 'CI',
         '--server', 'http://127.0.0.1:{}'.format(server.server_port)] + files,
        capture_output=True, text=True, timeout=SUBPROCESS_TIMEOUT_S)


def test_successful_upload_prints_url_and_exits_zero(server, tmp_path):
    result = upload(server, tmp_path, {'ok.ulg': (302, '/plot_app?log=abc', '')})

    assert result.returncode == 0
    assert result.stdout == 'URL: http://127.0.0.1:{}/plot_app?log=abc\n'.format(server.server_port)
    assert result.stderr == ''


@pytest.mark.parametrize('status, body', [
    (400, 'Invalid ULog file'),
    (413, 'File too large'),
    (500, 'Internal Server Error'),
])
def test_failed_upload_reports_error_and_exits_nonzero(server, tmp_path, status, body):
    result = upload(server, tmp_path, {'bad.ulg': (status, None, body)})

    assert result.returncode != 0
    assert 'URL:' not in result.stdout
    assert 'bad.ulg' in result.stderr
    assert str(status) in result.stderr
    assert body in result.stderr


def test_long_error_body_is_truncated(server, tmp_path):
    result = upload(server, tmp_path, {'bad.ulg': (500, None, 'x' * 10000)})

    assert result.returncode != 0
    assert 'bad.ulg' in result.stderr
    assert '500' in result.stderr
    assert 'x' * 100 in result.stderr
    assert len(result.stderr) < 1000


def test_control_characters_in_error_body_are_not_printed(server, tmp_path):
    result = upload(server, tmp_path, {'bad.ulg': (500, None, 'oops\x1b[2J\x07 done')})

    assert result.returncode != 0
    assert 'oops' in result.stderr
    assert 'done' in result.stderr
    assert '\x1b' not in result.stderr
    assert '\x07' not in result.stderr


def test_redirect_without_location_is_a_failure(server, tmp_path):
    result = upload(server, tmp_path, {'bad.ulg': (302, None, '')})

    assert result.returncode != 0
    assert 'bad.ulg' in result.stderr
    assert '302' in result.stderr
    assert 'Location' in result.stderr


def test_remaining_files_are_uploaded_after_a_failure(server, tmp_path):
    result = upload(server, tmp_path, {
        'first_bad.ulg': (400, None, 'Invalid ULog file'),
        'second_ok.ulg': (302, '/plot_app?log=def', ''),
    })

    assert server.upload_count == 2
    assert result.returncode != 0
    assert 'first_bad.ulg' in result.stderr
    assert 'second_ok.ulg' not in result.stderr
    assert result.stdout == 'URL: http://127.0.0.1:{}/plot_app?log=def\n'.format(server.server_port)
