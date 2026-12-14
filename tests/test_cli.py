"""The qbi_<command> scripts each start one runnable module."""

import tomllib

import pytest

from qbi import cli, paths
from tests.test_apps import MODULES


def test_every_command_runs_a_module_whose_help_is_tested():
    assert set(cli.MODULES.values()) <= set(MODULES)


def test_pyproject_installs_exactly_the_listed_commands():
    with open(paths.REPO / "pyproject.toml", "rb") as fh:
        scripts = tomllib.load(fh)["project"]["scripts"]
    assert scripts.pop("qbi") == "qbi.cli:main"
    assert set(scripts) == set(cli.MODULES)
    assert set(scripts.values()) == {"qbi.cli:run"}


def test_command_names_are_unique():
    names = [name for name, module, _ in cli.COMMANDS if module]
    assert len(names) == len(set(names))


def test_qbi_alone_lists_them_all(capsys):
    assert cli.main([]) == 0
    out = capsys.readouterr().out
    assert all(name in out for name in cli.MODULES)


def test_unknown_command_is_refused(capsys):
    assert cli.run("qbi_barkk", []) == 2
    assert "unknown command" in capsys.readouterr().err


@pytest.mark.parametrize("argv0", ["qbi_bark", "/home/x/.local/bin/qbi_bark"])
def test_the_script_name_picks_the_module(monkeypatch, argv0):
    calls = []
    monkeypatch.setattr(cli.os, "execv", lambda exe, args: calls.append(args))
    monkeypatch.setattr(cli.sys, "argv", [argv0, "--hardware", "--stream"])
    cli.run()
    assert calls[0][1:] == ["-m", "qbi.demos.bark", "--hardware", "--stream"]
