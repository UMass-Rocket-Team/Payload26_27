"""Passive Linux process profiling for opt-in validation, never rover runtime."""
import json
import os
from pathlib import Path
import time


def read_process(pid, proc_root=Path("/proc")):
    directory = proc_root/str(pid)
    try:
        # comm may contain spaces or parentheses: fields after its final ')'
        # start at proc field 3; utime/stime are fields 14/15, RSS is field 24.
        fields = (directory/"stat").read_text().rsplit(")", 1)[1].split()
        status = dict(line.split(":", 1) for line in (directory/"status").read_text().splitlines() if ":" in line)
        return dict(pid=pid, start_ticks=int(fields[19]),
                    cpu_seconds=(int(fields[11])+int(fields[12]))/os.sysconf("SC_CLK_TCK"),
                    rss_bytes=int(fields[21])*os.sysconf("SC_PAGE_SIZE"),
                    peak_rss_bytes=int(status["VmHWM"].split()[0])*1024,
                    command=(directory/"cmdline").read_bytes().replace(b"\0", b" ").decode())
    except (FileNotFoundError, ProcessLookupError, KeyError):
        return None


class ResourceRecorder:
    def __init__(self, path):
        self.stream = Path(path).open("x")
        self.previous = {}
        self.roles = {"observer": os.getpid()}
        self.next_sample = 0
        self.stream.write(json.dumps(dict(type="metadata", logical_cpu_count=os.cpu_count(),
            cpu_normalization="100 percent = one logical CPU; multithreaded processes can exceed 100",
            period_wall_s=1, source="Linux /proc stat RSS and VmHWM; no debugger/dependency instrumentation"))+"\n")

    def sample(self, sim_ns, started):
        wall = time.monotonic()
        if wall < self.next_sample:
            return
        self.next_sample = wall+1
        if "estimator" not in self.roles or "gazebo" not in self.roles:
            for name, pid in started:
                value = read_process(int(pid))
                if value is None:
                    continue
                if name.startswith("pointlio_mapping-"):
                    self.roles["estimator"] = int(pid)
                if "gz sim -s" in value["command"]:
                    self.roles["gazebo"] = int(pid)
        for role, pid in self.roles.items():
            value = read_process(pid)
            if value is None:
                continue
            prior = self.previous.get(role)
            cpu_percent = None
            if prior and prior["start_ticks"] == value["start_ticks"]:
                cpu_percent = 100*(value["cpu_seconds"]-prior["cpu_seconds"])/(wall-prior["wall"])
            self.previous[role] = dict(value, wall=wall)
            self.stream.write(json.dumps(dict(value, type="sample", role=role,
                wall_monotonic_s=wall, latest_received_sim_ns=sim_ns,
                cpu_one_core_percent=cpu_percent))+"\n")
        self.stream.flush()

    def close(self):
        self.stream.close()
