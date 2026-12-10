import os.path as osp

from rcb4.data import _data


def test_env_var_wins(monkeypatch, tmp_path):
    monkeypatch.setenv("RCB4_CACHE_DIR", str(tmp_path / "custom"))
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path / "xdg"))
    assert _data.get_cache_dir() == str(tmp_path / "custom")


def test_xdg_cache_home(monkeypatch, tmp_path):
    monkeypatch.delenv("RCB4_CACHE_DIR", raising=False)
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path))
    assert _data.get_cache_dir() == osp.join(str(tmp_path), "rcb4")


def test_default_is_dot_cache(monkeypatch, tmp_path):
    monkeypatch.delenv("RCB4_CACHE_DIR", raising=False)
    monkeypatch.delenv("XDG_CACHE_HOME", raising=False)
    monkeypatch.setenv("HOME", str(tmp_path))
    assert _data.get_cache_dir() == osp.join(str(tmp_path), ".cache", "rcb4")


def test_legacy_notice_once(monkeypatch, tmp_path, capsys):
    legacy = tmp_path / ".rcb4"
    legacy.mkdir()
    monkeypatch.setattr(_data, "_legacy_cache_dir", str(legacy))
    monkeypatch.setattr(_data, "_legacy_notice_shown", False)
    monkeypatch.delenv("RCB4_CACHE_DIR", raising=False)
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path / "xdg"))
    _data.get_cache_dir()
    _data.get_cache_dir()
    assert capsys.readouterr().err.count("no longer used") == 1
