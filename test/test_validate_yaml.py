#!/usr/bin/env python3
"""Tests for Tools/validate_yaml.py handling of documents that are not mappings.

Run with: python3 -m pytest test/test_validate_yaml.py
"""

import os
import subprocess
import sys

import pytest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPT = os.path.join(REPO_ROOT, 'Tools', 'validate_yaml.py')
SCHEMA = os.path.join(REPO_ROOT, 'validation', 'module_schema.yaml')
VALID_MODULE_CONFIG = os.path.join(REPO_ROOT, 'src', 'drivers', 'pwm_out', 'module.yaml')


def run_validate(*yaml_files):
    return subprocess.run(
        [sys.executable, SCRIPT, '--schema-file', SCHEMA] + [str(f) for f in yaml_files],
        capture_output=True, text=True)


@pytest.mark.parametrize('content, reason', [
    ('', 'document is empty'),
    ('# only a comment\n', 'document is empty'),
    ('- a\n- b\n', 'top level must be a mapping'),
    ('just a string\n', 'top level must be a mapping'),
])
def test_non_mapping_document_reports_file(tmp_path, content, reason):
    yaml_file = tmp_path / 'module.yaml'
    yaml_file.write_text(content)

    result = run_validate(yaml_file)

    assert result.returncode != 0
    assert result.stdout == ''
    assert result.stderr == 'Validation of {:} failed: {:}\n'.format(yaml_file, reason)


def test_valid_file_passes():
    result = run_validate(VALID_MODULE_CONFIG)

    assert result.returncode == 0, result.stderr
    assert result.stderr == ''


def test_schema_violation_still_fails(tmp_path):
    yaml_file = tmp_path / 'module.yaml'
    yaml_file.write_text('not_a_schema_key: 1\n')

    result = run_validate(yaml_file)

    assert result.returncode != 0
    assert 'Validation Errors:' in result.stdout
    assert 'Validation of {:} failed'.format(yaml_file) in result.stderr
