"""Validate process counters/CPU normalization without simulator dependencies."""
import json
import os

import pytest

import localization_resources as resources


def test_process_stat_handles_parenthesized_names_and_kernel_units(tmp_path):
    directory = tmp_path/"123"
    directory.mkdir()
    fields = ["0"]*50  # Kernel fields 3 through 52.
    fields[0], fields[11], fields[12], fields[19], fields[21] = "R", "100", "25", "9", "10"
    (directory/"stat").write_text("123 (worker (long) name) "+" ".join(fields))
    (directory/"status").write_text("Name:\tworker\nVmHWM:\t8192 kB\n")
    (directory/"cmdline").write_bytes(b"example\0--test\0")
    value = resources.read_process(123, tmp_path)
    assert value["cpu_seconds"] == 125/os.sysconf("SC_CLK_TCK")
    assert value["rss_bytes"] == 10*os.sysconf("SC_PAGE_SIZE")
    assert value["peak_rss_bytes"] == 8192*1024
    assert value["start_ticks"] == 9
    assert resources.read_process(456, tmp_path) is None


def test_cpu_percent_uses_one_core_and_excludes_first_sample(monkeypatch, tmp_path):
    ticks = iter([10., 11.])
    cpus = iter([1., 2.])
    monkeypatch.setattr(resources.time, "monotonic", lambda: next(ticks))
    monkeypatch.setattr(resources, "read_process", lambda pid: dict(
        pid=pid, start_ticks=9, cpu_seconds=next(cpus), rss_bytes=4096,
        peak_rss_bytes=8192, command="observer"))
    path = tmp_path/"resources.jsonl"
    recorder = resources.ResourceRecorder(path)
    recorder.sample(1, [])
    recorder.sample(2, [])
    recorder.close()
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert rows[1]["cpu_one_core_percent"] is None
    assert rows[2]["cpu_one_core_percent"] == pytest.approx(100.)
