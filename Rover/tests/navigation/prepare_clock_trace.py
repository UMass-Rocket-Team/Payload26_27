#!/usr/bin/env python3
"""Prepare an isolated ros_gz_bridge 1.0.25 diagnostic source, without building.

Input is the matching upstream package directory, never /opt or an overlay.
Output must not exist. No runtime QoS, time conversion or backend changes.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
from xml.etree import ElementTree


def replace_once(text, before, after):
    assert text.count(before)==1, f'upstream source mismatch: {before[:80]}'
    return text.replace(before,after,1)


def prepare(upstream, output, record_thread_id=False):
    assert ElementTree.parse(upstream/'package.xml').findtext('version')=='1.0.25'
    assert not output.exists()
    shutil.copytree(upstream,output)
    shutil.copy2(Path(__file__).with_name('clock_trace.hpp'),output/'src/clock_trace.hpp')
    path = output/'src/factory.hpp'
    source = replace_once(path.read_text(),'#include <array>',
        '#include <array>\n#include "clock_trace.hpp"\n#include <rosgraph_msgs/msg/clock.hpp>')
    source = replace_once(source,'    ROS_T ros_msg;\n    convert_gz_to_ros(gz_msg, ros_msg);',
        '    uint64_t trace_stamp = 0;\n'
        '    if constexpr (std::is_same_v<ROS_T, rosgraph_msgs::msg::Clock>) {\n'
        '      trace_stamp = uint64_t(gz_msg.sim().sec()) * 1000000000 + gz_msg.sim().nsec();\n'
        '      rover_clock_trace::journal.mark(1, trace_stamp);\n'
        '    }\n    ROS_T ros_msg;\n    convert_gz_to_ros(gz_msg, ros_msg);')
    source = replace_once(source,'    ros_pub->publish(ros_msg);',
        '    if constexpr (std::is_same_v<ROS_T, rosgraph_msgs::msg::Clock>)\n'
        '      rover_clock_trace::journal.mark(2, trace_stamp);\n'
        '    ros_pub->publish(ros_msg);\n'
        '    if constexpr (std::is_same_v<ROS_T, rosgraph_msgs::msg::Clock>)\n'
        '      rover_clock_trace::journal.mark(3, trace_stamp);')
    path.write_text(source)
    if record_thread_id:
        path = output/'src/convert/rosgraph_msgs.cpp'
        source = replace_once(path.read_text(),'#include <rclcpp/time.hpp>',
            '#include <rclcpp/time.hpp>\n#include <cstdio>\n#include <cstdlib>\n#include <unistd.h>\n#include <sys/syscall.h>')
        source = replace_once(source,'  ros_msg.clock = rclcpp::Time',
            '  static thread_local bool recorded = false;\n'
            '  const char * path = std::getenv("ROVER_CLOCK_THREAD");\n'
            '  if (path && !recorded) {\n'
            '    FILE * file = std::fopen(path, "a");\n'
            '    if (!file) std::abort();\n'
            '    std::fprintf(file, "%d %ld\\n", getpid(), syscall(SYS_gettid));\n'
            '    std::fclose(file);\n'
            '    recorded = true;\n'
            '  }\n  ros_msg.clock = rclcpp::Time')
        path.write_text(source)
    return {str(p.relative_to(output)):hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(output.rglob('*')) if p.is_file()}


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--upstream',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--record-thread-id',action='store_true')
    args = parser.parse_args()
    manifest = prepare(args.upstream,args.output,args.record_thread_id)
    with args.output.with_suffix('.manifest.json').open('x') as dest:
        dest.write(json.dumps(manifest,indent=2)+'\n')
