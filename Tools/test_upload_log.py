#!/usr/bin/env python3

"""
Tests for the --public option of upload_log.py.

Run with: python3 -m pytest Tools/test_upload_log.py
"""

import os
import sys
from unittest import mock

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import upload_log


def run_upload(tmp_path, extra_args):
    """ run upload_log.main() against a mocked server and return the posted payload """
    log_file = tmp_path / 'log.ulg'
    log_file.write_bytes(b'ULog')
    argv = ['upload_log.py', '--quiet', '--description', '', '--feedback', '',
            '--email', ''] + extra_args + [str(log_file)]

    with mock.patch.object(sys, 'argv', argv), \
            mock.patch.object(upload_log.requests, 'post') as post:
        post.return_value.status_code = 200
        upload_log.main()

    assert post.call_count == 1
    return post.call_args.kwargs['data']


def test_default_is_public(tmp_path):
    assert run_upload(tmp_path, [])['public'] == 'true'


@pytest.mark.parametrize('value', ['True', 'true', 'TRUE', '1', 'yes', 'Yes', 'y', 'on'])
def test_true_spellings_upload_public(tmp_path, value):
    assert run_upload(tmp_path, ['--public', value])['public'] == 'true'


@pytest.mark.parametrize('value', ['False', 'false', 'FALSE', '0', 'no', 'No', 'n', 'off'])
def test_false_spellings_upload_non_public(tmp_path, value):
    assert run_upload(tmp_path, ['--public', value])['public'] == 'false'


@pytest.mark.parametrize('value', ['maybe', '2', '', 'tru', 'private'])
def test_other_values_are_rejected(tmp_path, capsys, value):
    with pytest.raises(SystemExit) as excinfo:
        run_upload(tmp_path, ['--public', value])

    assert excinfo.value.code == 2
    assert 'argument --public: invalid boolean value' in capsys.readouterr().err


def test_help_explains_non_public_upload(capsys):
    with mock.patch.object(sys, 'argv', ['upload_log.py', '--help']):
        with pytest.raises(SystemExit):
            upload_log.main()

    help_text = ' '.join(capsys.readouterr().out.split())
    assert '--public false' in help_text
    assert 'non-public' in help_text
