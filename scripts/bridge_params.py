#!/usr/bin/env python3
"""
Prints haptx_bridge's ROS arguments from the glove program's own settings, so
the two always agree on the ports and the hands:

    -p hands:=<haptx.hand> -p stream_port:=<stream.port> -p feedback_port:=<feedback.port>

Usage: bridge_params.py "<the program's arguments, as in --run-config>"

Same precedence as the program: its command line (--stream.port 9000 or
--stream.port=9000) wins over its YAML file (-c FILE), which wins over the
defaults below -- the defaults of libs/haptx, libs/stream and libs/feedback.
"""

import shlex
import sys

import yaml

DEFAULTS = {"haptx.hand": "both", "stream.port": 9871, "feedback.port": 9873}


def lookup(root, key):
    node = root
    for part in key.split("."):
        if not isinstance(node, dict) or part not in node:
            return None
        node = node[part]
    return node


def option(args, names):
    """Value of the last --name VALUE / --name=VALUE in args, or None."""
    value = None
    for i, arg in enumerate(args):
        for name in names:
            if arg == name and i + 1 < len(args):
                value = args[i + 1]
            elif arg.startswith(name + "="):
                value = arg.split("=", 1)[1]
    return value


def main():
    args = shlex.split(sys.argv[1] if len(sys.argv) > 1 else "")
    values = dict(DEFAULTS)

    path = option(args, ["-c", "--config"])
    if path:
        try:
            with open(path) as f:
                root = yaml.safe_load(f) or {}
        except (OSError, yaml.YAMLError) as e:
            sys.exit(f"bridge_params: cannot read {path}: {e}")
        for key in DEFAULTS:
            found = lookup(root, key)
            if found is not None:
                values[key] = found

    for key in DEFAULTS:
        found = option(args, ["--" + key])
        if found is not None:
            values[key] = found

    try:
        stream_port, feedback_port = int(values["stream.port"]), int(values["feedback.port"])
    except ValueError:
        sys.exit(f"bridge_params: the ports must be numbers, got {values}")
    print(f"-p hands:={values['haptx.hand']} -p stream_port:={stream_port} "
          f"-p feedback_port:={feedback_port}")


if __name__ == "__main__":
    main()
